"""Grade the matched Gazebo source/worker course on the signed 1 ms DART tape."""

import argparse
from collections import deque
from contextlib import nullcontext
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
from struct import Struct

from grade import Geometry


PHYSICS = Struct("<Qqq4I15d")
STATE = Struct("<QqII6d")
DT_NS = 1_000_000
GUEST_ROOT = Path("//wsl.localhost/QNXResearch-IMETRO-CPU/opt/imetro-bundle/rootfs")


def open_tape(path):
    return gzip.open(path, "rb") if path.suffix == ".gz" else path.open("rb")


def inputs(directory):
    recorded = [directory / name for name in ("physics.bin.gz", "physics-state.bin.gz", "commands.jsonl.gz")]
    if all(path.is_file() for path in recorded):
        return recorded
    stage = json.loads((directory / "stage.json").read_bytes())
    evidence = GUEST_ROOT / stage["workspace_execution"].lstrip("/")
    command = GUEST_ROOT / stage["wsl_staging_path"].lstrip("/") / "controller/commands.jsonl"
    return evidence / "physics.bin", evidence / "physics-state.bin", command


def observer_input(directory):
    recorded = directory / "temperature.jsonl.gz"
    if recorded.is_file():
        return recorded, False
    stage = json.loads((directory / "stage.json").read_bytes())
    return GUEST_ROOT / stage["wsl_staging_path"].lstrip("/") / "observer/temperature.jsonl.gz", True


def commands_through(path, elapsed_ms, finish_ns):
    with open_tape(path) as handle:
        for line in handle:
            if not line.endswith(b"\n"):
                return
            item = json.loads(line)
            if (finish_ns is None and item["elapsed_ms"] >= elapsed_ms
                    or finish_ns is not None and item["sim_stamp_ns"] >= finish_ns):
                return
            yield item, line


def score_observer(path, live, origin, finish, cap, prefix):
    if not path.is_file():
        return None
    records, peak, first_over, last_seen = 0, None, None, None
    save = gzip.open(prefix / "temperature.jsonl.gz", "xb") if prefix else nullcontext(None)
    with gzip.open(path, "rb") as observer, save as retained:
        # A live gzip member has no end marker and may withhold a few buffered rows.
        while True:
            try:
                line = observer.readline()
            except EOFError:
                if not live:
                    raise
                break
            if not line.endswith(b"\n"):
                break
            row = json.loads(line)
            stamp = row["sim_ns"]
            if stamp > finish:
                break
            if prefix:
                retained.write(line)
            if row["kind"] != "temperature" or stamp < origin:
                continue
            value = max(row["supplied_temperature_deg_c"])
            records += 1
            last_seen = stamp
            peak = value if peak is None else max(peak, value)
            if first_over is None and value > cap + 1e-10:
                first_over = (stamp - origin) / 1e9
    return {"publication_count": records, "peak_published_c": peak,
            "first_published_cap_crossing_s": first_over, "last_published_sim_ns": last_seen,
            "publication_tape_was_live": live}


def grade(physics_path, state_path, commands_path, geometry, spec, seconds, prefix, observer=None, origin_ns=None):
    thermal = spec["protocol"]
    target = spec["target_m"]
    ambient, cap = thermal["ambient_c"], thermal["cap_c"]
    alpha, beta = thermal["alpha"], thermal["beta"]
    window_ns = seconds * 1000 * DT_NS
    fixed_finish = origin_ns + window_ns if origin_ns is not None else None
    commands = list(commands_through(commands_path, seconds * 1000, fixed_finish))
    if not commands:
        raise ValueError("No complete controller decisions in the requested clock window")
    first_command = commands[0][0]
    origin = origin_ns if origin_ns is not None else first_command["sim_stamp_ns"] - DT_NS * first_command["elapsed_ms"]
    finish = origin + window_ns
    prior = None
    errors = deque(maxlen=1000)
    start_q = None
    previous_q, travel = None, 0.
    heat = [ambient] * 3
    max_heat, max_speed, max_effort, peak_error = ambient, 0., 0., 0.
    first, last, points, squared = None, None, 0, 0.
    over_heat = over_speed = over_effort = over_position = 0
    first_over_heat = None
    all_force_rows, all_wrench_rows = 0, 0
    if prefix:
        prefix.mkdir(parents=True, exist_ok=False)
    physics_save = gzip.open(prefix / "physics.bin.gz", "xb") if prefix else nullcontext(None)
    state_save = gzip.open(prefix / "physics-state.bin.gz", "xb") if prefix else nullcontext(None)
    with open_tape(physics_path) as physics, open_tape(state_path) as states, physics_save as p_out, state_save as s_out:
        tags = (physics.read(8), states.read(8))
        if tags != (b"KICPHY01", b"KICJNT01"):
            raise ValueError("Expected signed Gazebo force command and joint-state tapes")
        if prefix:
            p_out.write(tags[0])
            s_out.write(tags[1])
        while True:
            p, s = physics.read(PHYSICS.size), states.read(STATE.size)
            if len(p) != PHYSICS.size or len(s) != STATE.size:
                break
            n, stamp, dt, motor_mask, force_mask, wrench_mask, _, *effort = PHYSICS.unpack(p)
            sn, s_stamp, pos_mask, vel_mask, *joint = STATE.unpack(s)
            if n != sn or stamp != s_stamp or dt != DT_NS or (prior is not None and stamp != prior + DT_NS):
                raise ValueError("Physics and joint-state tapes lack a common contiguous 1 ms clock")
            if stamp > finish:
                break
            prior = stamp
            if prefix:
                p_out.write(p)
                s_out.write(s)
            heat = [t + .001 * (-alpha * (t - ambient) + beta * abs(tau))
                    for t, tau in zip(heat, effort[:3])]
            if stamp <= origin:
                if pos_mask == 7:
                    previous_q = joint[:3]
                continue
            if motor_mask != 7 or pos_mask != 7 or vel_mask != 7:
                raise ValueError("A motor-state field was unavailable after controller release")
            points += 1
            if first is None:
                first = stamp
                start_q = list(joint[:3])
            last = stamp
            if not all(math.isfinite(value) for value in (*joint, *effort[:3])):
                raise ValueError("Nonfinite signed physics sample")
            if previous_q is not None:
                travel += sum(abs(q - old) for old, q in zip(previous_q, joint[:3]))
            previous_q = joint[:3]
            tool_error = math.dist(geometry.forward(joint[:3]), target)
            squared += tool_error * tool_error
            errors.append(tool_error * tool_error)
            speed = max(map(abs, joint[3:]))
            request = max(map(abs, effort[:3]))
            max_speed, max_effort = max(max_speed, speed), max(max_effort, request)
            max_heat, peak_error = max(max_heat, max(heat)), max(peak_error, tool_error)
            if max(heat) > cap + 1e-10:
                over_heat += 1
                if first_over_heat is None:
                    first_over_heat = (stamp - origin) / 1e9
            over_speed += speed > 2. + 1e-10
            over_effort += request > 2.7 + 1e-10
            over_position += any(q < lo - 1e-10 or q > hi + 1e-10
                                 for q, (lo, hi) in zip(joint[:3], geometry.joint_bounds))
            all_force_rows += force_mask == 7
            all_wrench_rows += wrench_mask == 7
    if not points:
        raise ValueError("The signed physics tape has yet to reach the first controller interval")
    if prefix:
        with gzip.open(prefix / "commands.jsonl.gz", "xb") as data:
            for _, line in commands:
                data.write(line)
    max_observed_t = max(max(row["measured_heat_c"]) for row, _ in commands)
    first_observed_over = next(((row["sim_stamp_ns"] - origin) / 1e9 for row, _ in commands
                                if max(row["measured_heat_c"]) > cap + 1e-10), None)
    clocks = [(row["sim_stamp_ns"] - origin) // DT_NS for row, _ in commands]
    details = {
        "requested_s": seconds, "scored_physics_ticks": points,
        "complete_contiguous_requested_horizon": points == seconds * 1000 and first == origin + DT_NS and last == finish,
        "field_clock_origin_ns": origin, "first_and_last_scored_physics_clock_ns": [first, last],
        "first_scored_post_step_q_rad": start_q, "whole_course_tool_rmse_mm": 1000 * math.sqrt(squared / points),
        "peak_tool_error_mm": 1000 * peak_error, "last_recorded_second_rmse_mm": 1000 * math.sqrt(sum(errors) / len(errors)),
        "maximum_joint_speed_rad_s": max_speed, "maximum_actuator_boundary_effort_nm": max_effort,
        "total_absolute_joint_travel_rad": travel,
        "delivered_effort_thermal_model_peak_c": max_heat,
        "delivered_effort_thermal_model_first_cap_crossing_s": first_over_heat,
        "observed_thermal_topic_peak_at_control_callbacks_c": max_observed_t,
        "first_received_thermal_topic_cap_crossing_at_control_callbacks_s": first_observed_over,
        "joint_effort_source": "Gazebo JointForceCmd before each signed DART physics step",
        "physics_ticks_with_full_engine_reaction_and_wrench_channels": [all_force_rows, all_wrench_rows],
        "over_temperature_ms": over_heat, "over_speed_ms": over_speed, "over_effort_ms": over_effort,
        "over_position_ms": over_position,
        "source_control_callbacks": len(commands),
        "expected_control_callbacks_over_full_window": 400 * seconds,
        "first_command_elapsed_ms": clocks[0],
        "last_command_elapsed_ms": clocks[-1],
        "max_sim_command_gap_ms": max((right - left for left, right in zip(clocks, clocks[1:])), default=0),
        "max_joint_state_age_ms": max((row["sim_stamp_ns"] - row["joint_stamp_ns"]) / 1e6 for row, _ in commands),
        "max_thermal_receipt_age_ms": max((row["sim_stamp_ns"] - row["heat_observed_sim_ns"]) / 1e6 for row, _ in commands),
        "reported_thermal_state": "Fitted source observer on the asynchronous ROS effort command topic",
    }
    if observer:
        details["source_observer_publications"] = score_observer(*observer, origin, finish, cap, prefix)
    if prefix:
        details["checkpoint_files_sha256"] = {
            path.name: sha256(path.read_bytes()).hexdigest() for path in sorted(prefix.glob("*.gz"))
        }
    return details


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("run", "urdf", "model", "score"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--seconds", type=int, required=True)
    parser.add_argument("--retain-prefix", type=Path)
    parser.add_argument("--origin-ns", type=int, help="Score from a common verified Gazebo clock epoch")
    args = parser.parse_args()
    raw = inputs(args.run)
    report = grade(*raw, Geometry(args.urdf), json.loads(args.model.read_bytes()), args.seconds,
                   args.retain_prefix, observer_input(args.run), args.origin_ns)
    with args.score.open("x", encoding="utf-8") as file:
        json.dump(report, file, indent=2, allow_nan=False)
        file.write("\n")
    print(json.dumps(report), flush=True)
