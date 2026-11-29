"""Independently score complete recorded prefixes of the loaded cold runs."""

import argparse
from collections import deque
import gzip
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
from struct import Struct
import tarfile


TRACE = Struct("<IQ18d")


def kinematic_tip(q):
    x, z, angle = .19, 0., 0.
    for value in q:
        angle += value
        x += .19 * math.sin(angle)
        z -= .19 * math.cos(angle)
    return x, -.16, z


def plant_check(urdf, config):
    import numpy as np
    import pinocchio as pin

    if sha256(urdf.read_bytes()).hexdigest() != config["published_urdf_sha256"]:
        raise ValueError("Independent dynamics check requires the published URDF")
    model = pin.buildModelFromUrdf(str(urdf))
    frame = model.frames[model.getFrameId(config["point_payload_frame"])]
    model.appendBodyToJoint(frame.parentJoint, pin.Inertia(config["point_payload_kg"], np.zeros(3),
                                                           np.zeros((3, 3))), frame.placement)
    data = model.createData()
    dt = config["physics_dt_s"]

    def check(q, v, effort, expected_q, expected_v):
        q, v, effort = np.asarray(q), np.asarray(v), np.asarray(effort)
        a0 = pin.aba(model, data, q, v, effort).copy()
        half_v = v + .5 * dt * a0
        half_q = pin.integrate(model, q, .5 * dt * v)
        a_half = pin.aba(model, data, half_q, half_v, effort)
        q1 = pin.integrate(model, q, dt * half_v)
        v1 = v + dt * a_half
        residual = float(max(np.max(abs(q1 - expected_q)), np.max(abs(v1 - expected_v))))
        return residual, dt * float(np.sum(abs(effort * half_v)))

    return check


def grade(member, config, count, check):
    thermal = config["thermal_model"]
    dt, cap = config["physics_dt_s"], thermal["cap_c"]
    ambient, alpha, beta = (thermal[key] for key in ("ambient_c", "alpha", "beta"))
    target, park = config["target_m"], config["park_q_rad"]
    q, v = tuple(config["initial_q_rad"]), tuple(config["initial_v_rad_s"])
    h = (ambient,) * 3
    peak = list(h)
    max_effort = max_speed = travel = impulse = work = max_dynamics_residual = 0.
    squared_errors = []
    last = deque(maxlen=1000)
    hits = releases = late_wall = 0
    first = sustained = first_park = sustained_park = None
    limits = {"over_speed_ms": 0, "over_heat_ms": 0, "effort_clipped_ms": 0, "out_of_joint_bounds_ms": 0}
    current = None
    digest = sha256()
    with gzip.GzipFile(fileobj=member) as stream:
        for tick in range(count):
            encoded = stream.read(TRACE.size)
            if len(encoded) != TRACE.size:
                raise EOFError("The archived trajectory ends before the requested physical horizon")
            digest.update(encoded)
            index, decision_ns, *state = TRACE.unpack(encoded)
            if index != tick + 1:
                raise ValueError("A physical step index was omitted or reordered")
            next_q, next_v, requested, motor, heat, xyz = (
                tuple(state[i:i + 3]) for i in range(0, 18, 3))
            due = tick % 5 in config["control_release_ms_mod_5"]
            if due != (decision_ns > 0):
                raise ValueError("A command release is missing or off the 3/2 ms schedule")
            if due:
                current = requested
                releases += 1
                late_wall += decision_ns > 2_500_000
            if current != requested:
                raise ValueError("Requested effort changed between command releases")
            bound = config["effort_limit_nm"]
            applied = tuple(min(bound, max(-bound, u)) for u in requested)
            if motor != applied:
                raise ValueError("Applied effort differs from the required clamp")
            h = tuple(t + dt * (-alpha * (t - ambient) + beta * abs(u)) for t, u in zip(h, applied))
            if any(not math.isclose(t, obs, rel_tol=0., abs_tol=1e-10) for t, obs in zip(h, heat)):
                raise ValueError("Archived feedback heat differs from the actual applied effort history")
            if check is not None:
                residual, local_work = check(q, v, applied, next_q, next_v)
                max_dynamics_residual = max(max_dynamics_residual, residual)
                work += local_work
            expected_tip = kinematic_tip(next_q)
            if math.dist(expected_tip, xyz) > 1e-9:
                raise ValueError("Archived endpoint does not reproduce the published planar geometry")
            distance = math.dist(expected_tip, target)
            squared_errors.append(distance**2)
            if distance <= .0035:
                hits += 1
                if first is None:
                    first = (tick + 1) * dt
                if sustained is None:
                    sustained = (tick + 1) * dt
            else:
                sustained = None
            travel += sum(abs(x - y) for x, y in zip(next_q, q))
            impulse += dt * sum(abs(u) for u in applied)
            speed = max(map(abs, next_v))
            max_speed = max(max_speed, speed)
            max_effort = max(max_effort, *map(abs, applied))
            peak = [max(x, y) for x, y in zip(h, peak)]
            limits["over_speed_ms"] += speed > config["peak_speed_rad_s"] + 1e-10
            limits["over_heat_ms"] += max(h) > cap + 1e-10
            limits["effort_clipped_ms"] += any(abs(u) > bound + 1e-10 for u in requested)
            limits["out_of_joint_bounds_ms"] += any(abs(x) > 3.141592 for x in next_q)
            park_error = max(abs(a - b) for a, b in zip(next_q, park))
            if park_error <= 1e-5 and speed <= 1e-5:
                now_s = (tick + 1) * dt
                if first_park is None:
                    first_park = now_s
                if sustained_park is None:
                    sustained_park = now_s
            else:
                sustained_park = None
            last.append((distance**2, park_error, speed))
            q, v = next_q, next_v
    if check is not None and max_dynamics_residual > 1e-11:
        raise ValueError(f"Loaded Pinocchio integration failed independent replay at {max_dynamics_residual}")
    return {"physics_ticks": count, "releases": releases, "physics_prefix_sha256": digest.hexdigest(),
            "first_in_3_5_mm_s": first, "final_contiguous_3_5_mm_entry_s": sustained, "inside_3_5_mm_ticks": hits,
            "first_park_capture_s": first_park, "final_contiguous_park_capture_s": sustained_park,
            "whole_rmse_mm": 1000 * math.sqrt(math.fsum(squared_errors) / count),
            "last_second_rmse_mm": 1000 * math.sqrt(math.fsum(row[0] for row in last) / len(last)),
            "last_second_peak_joint_park_error_rad": max(row[1] for row in last),
            "last_second_peak_speed_rad_s": max(row[2] for row in last),
            "peak_heat_c_by_motor": peak, "peak_speed_rad_s": max_speed, "peak_applied_effort_nm": max_effort,
            "total_joint_travel_rad": travel, "absolute_effort_integral_nm_s": impulse,
            "absolute_mechanical_work_j": work if check is not None else None,
            "loaded_dynamics_max_step_disagreement": max_dynamics_residual if check is not None else None,
            "releases_over_2_5ms_wall": late_wall, **limits}


def verify(audit, expected):
    for key in ("physics_ticks", "releases", "over_speed_ms", "over_heat_ms", "effort_clipped_ms",
                "out_of_joint_bounds_ms"):
        original = expected["ticks" if key == "physics_ticks" else key]
        if audit[key] != original:
            raise ValueError(f"The independently counted {key} differs")
    for key in ("whole_rmse_mm", "last_second_rmse_mm", "total_joint_travel_rad", "peak_applied_effort_nm"):
        if not math.isclose(audit[key], expected[key], rel_tol=0., abs_tol=1e-8):
            raise ValueError(f"The independent {key} differs")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("protocol", type=Path)
    parser.add_argument("seconds", type=int, choices=(60, 300))
    parser.add_argument("output", type=Path)
    parser.add_argument("--urdf", type=Path)
    args = parser.parse_args()
    protocol = args.protocol.read_bytes()
    config = json.loads(protocol)
    check = plant_check(args.urdf, config) if args.urdf else None
    result = {"protocol_sha256": sha256(protocol).hexdigest(), "seconds": args.seconds, "controllers": {}}
    with tarfile.open(args.archive, "r:gz") as trace:
        summary = json.load(trace.extractfile(f"result/checkpoint-{args.seconds}s.json"))
        for mission in summary["missions"]:
            name = mission["policy"]
            if mission["ticks"] != args.seconds * 1000:
                result["controllers"][name] = {"incomplete": True, "recorded_ticks": mission["ticks"],
                                               "failure": mission["failure"]}
                continue
            raw = trace.extractfile(f"result/{name}.bin.gz").read()
            audit = grade(BytesIO(raw), config, args.seconds * 1000, check)
            verify(audit, mission)
            result["controllers"][name] = audit
    with args.output.open("x", encoding="utf-8") as handle:
        json.dump(result, handle, indent=2, allow_nan=False)
        handle.write("\n")
    print(json.dumps(result), flush=True)
