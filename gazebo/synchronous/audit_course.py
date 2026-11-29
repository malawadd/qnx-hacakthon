"""Independently grade an archived DART witness and controller wire tape on Windows."""

import argparse
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
from struct import Struct
import tarfile


PHYSICS = Struct("<Qqq4I15d")
JOINTS = Struct("<Qq2I6d")
NATIVE_REQ = Struct("<4IQ24d")
NATIVE_REP = Struct("<4IQ15d")
NATIVE_MAGIC = 0x3243524f
INITIAL = (-.6, .6, .6)


def unpack(payload, header, structure, expected):
    if not payload.startswith(header) or len(payload) != len(header) + structure.size * expected:
        raise ValueError("Physical witness is missing complete versioned frames")
    return structure.iter_unpack(memoryview(payload)[len(header):])


def tool_point(q, parameters):
    x, y, z = (parameters[name] for name in ("base_x", "plane_y", "base_z"))
    length = parameters["length"]
    angle = 0.
    for joint in q:
        angle += joint
        x += length * math.sin(angle)
        z -= length * math.cos(angle)
    return x, y, z


def verify_native(tar, rows, target, parking):
    inputs, outputs = (gzip.decompress(tar.extractfile(f"course/native.{part}.bin.gz").read())
                       for part in ("requests", "replies"))
    prefix_ops = [5, 7] if parking else [5]
    expected = len(rows) + len(prefix_ops)
    if len(inputs) != expected * NATIVE_REQ.size or len(outputs) != expected * NATIVE_REP.size:
        raise ValueError("Native wire frames were lost or duplicated")
    for i, (request, reply) in enumerate(zip(NATIVE_REQ.iter_unpack(inputs), NATIVE_REP.iter_unpack(outputs))):
        magic, seq, operation, _, tick = request[:5]
        if (magic, seq) != (NATIVE_MAGIC, i) or reply[:3] != (NATIVE_MAGIC, i, 0) or request[-3:] != target:
            raise ValueError("Wrong native request target, sequence, status, or frame contract")
        if i < len(prefix_ops):
            if operation != prefix_ops[i]:
                raise ValueError("Native preflight sequence changed")
            continue
        index = i - len(prefix_ops)
        row = rows[index]
        mode = (8 if parking else 15) if index == 0 else 4
        qv_heat = tuple(row["q"] + row["v"] + row["heat"])
        if (operation, tick, request[5:14], reply[14:17]) != (mode, row["tick"], qv_heat, tuple(row["requested"])):
            raise ValueError("Native wire observation or effort differs from the independently witnessed release")
    return {"request_sha256": sha256(inputs).hexdigest(), "reply_sha256": sha256(outputs).hexdigest(),
            "preflight_frames": len(prefix_ops), "scheduled_effort_frames": len(rows)}


def grade(tar, model, expected, parking):
    score = json.load(tar.extractfile("course/score.json"))
    phy = tar.extractfile("course/physics.bin").read()
    joints = tar.extractfile("course/joints.bin").read()
    rows = [json.loads(line) for line in tar.extractfile("course/controller.jsonl")]
    releases = [tick for tick in range(expected) if tick % 5 in (0, 3)]
    if [row["tick"] for row in rows] != releases:
        raise ValueError("Control decisions violate the original 3/2 ms absolute release schedule")
    if json.load(tar.extractfile("course/authority.json"))["world_gravity_m_s2"] != [0., 0., -9.8]:
        raise ValueError("Actual engine gravity differs from the authored world")
    protocol = model["protocol"]
    alpha, beta, ambient, cap = (protocol[name] for name in ("alpha", "beta", "ambient_c", "cap_c"))
    parameters, target = model["parameters"], tuple(model["target_m"])
    bounds = tuple(zip(parameters["lower"], parameters["upper"]))
    heat = (ambient,) * 3
    peak_heat = list(heat)
    q, v = INITIAL, (0.,) * 3
    cursor = 0
    command = effort = None
    breaches = {"over_speed_ms": 0, "over_heat_ms": 0, "effort_clipped_ms": 0, "out_of_joint_bounds_ms": 0}
    effort_peak = velocity_peak = 0.
    squared_errors = []
    first_at_target = None
    complete_wrench = 0
    physics = unpack(phy, b"KICPHY01", PHYSICS, expected)
    states = unpack(joints, b"KICJNT01", JOINTS, expected)
    for tick, (record, state) in enumerate(zip(physics, states)):
        end = (tick + 1) * 1_000_000
        if record[:4] != (state[0], end, 1_000_000, 7) or state[1:4] != (end, 7, 7):
            raise ValueError("Signed q/v, clocks, or admitted effort witness disappeared")
        if cursor < len(releases) and tick == releases[cursor]:
            row = rows[cursor]
            if tuple(row["q"]) != q or tuple(row["v"]) != v or not all(
                    math.isclose(t, observed, abs_tol=1e-10, rel_tol=0.) for t, observed in zip(heat, row["heat"])):
                raise ValueError("Control release consumed stale state or different thermal feedback")
            command = tuple(row["requested"])
            if not all(map(math.isfinite, command)):
                raise ValueError("Nonfinite requested effort in the archived release")
            effort = tuple(max(-2.7, min(2.7, value)) for value in command)
            if tuple(row["applied"]) != effort:
                raise ValueError("Reported applied effort ignored the authored 2.7 N·m limit")
            cursor += 1
        if tuple(record[7:10]) != effort:
            raise ValueError("The physical actuator did not consume the held effort")
        if record[4] == 7 and not all(math.isclose(x, y, rel_tol=0., abs_tol=1e-12)
                                      for x, y in zip(record[10:13], effort)):
            raise ValueError("Reported direct actuator force disagreed with the admitted torque")
        complete_wrench += record[5] == 7
        heat = tuple(value + .001 * (-alpha * (value - ambient) + beta * abs(applied))
                     for value, applied in zip(heat, effort))
        peak_heat = [max(peak, value) for peak, value in zip(peak_heat, heat)]
        q, v = state[4:7], state[7:10]
        speed = max(map(abs, v))
        velocity_peak = max(velocity_peak, speed)
        effort_peak = max(effort_peak, *map(abs, effort))
        breaches["over_speed_ms"] += speed > 2. + 1e-10
        breaches["over_heat_ms"] += max(heat) > cap + 1e-10
        breaches["effort_clipped_ms"] += command != effort
        breaches["out_of_joint_bounds_ms"] += any(not lower <= value <= upper
                                                   for value, (lower, upper) in zip(q, bounds))
        error = math.dist(tool_point(q, parameters), target)
        if error <= .0035 and first_at_target is None:
            first_at_target = end / 1e9
        squared_errors.append(error ** 2)
    if cursor != len(rows) or complete_wrench != expected or any(score[key] != value for key, value in breaches.items()):
        raise ValueError("Independent constraint or witness count differs")
    whole_rmse = 1000. * math.sqrt(math.fsum(squared_errors) / expected)
    final_rmse = 1000. * math.sqrt(math.fsum(squared_errors[-1000:]) / 1000)
    for key, value in (("whole_course_rmse_mm", whole_rmse), ("last_second_rmse_mm", final_rmse),
                       ("peak_speed_rad_s", velocity_peak), ("peak_applied_effort_nm", effort_peak)):
        if not math.isclose(score[key], value, abs_tol=1e-8, rel_tol=0.):
            raise ValueError(f"Independent grade differs in {key}")
    if not all(math.isclose(a, b, abs_tol=1e-10, rel_tol=0.) for a, b in zip(score["peak_heat_c_by_motor"], peak_heat)):
        raise ValueError("Independent thermal peak differs")
    native = verify_native(tar, rows, target, parking) if score["policy"] != "source" else None
    return {"policy": score["policy"], "physics_ticks": expected, "control_releases": len(rows),
            "complete_transmitted_wrench_ticks": complete_wrench,
            "physics_sha256": sha256(phy).hexdigest(), "joint_state_sha256": sha256(joints).hexdigest(),
            "whole_course_rmse_mm": whole_rmse, "last_second_rmse_mm": final_rmse,
            "first_entry_in_3_5_mm_s": first_at_target, "peak_temperature_c_by_motor": peak_heat,
            "peak_speed_rad_s": velocity_peak, "peak_applied_effort_nm": effort_peak, **breaches,
            "native_wire": native}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("course", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("seconds", type=int)
    parser.add_argument("output", type=Path)
    parser.add_argument("--parking", action="store_true")
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300:
        parser.error("Use a declared 1–300 second duration")
    model = json.loads(args.model.read_bytes())
    with tarfile.open(args.course / "guest-evidence.tar.gz", "r:gz") as tar:
        result = grade(tar, model, args.seconds * 1000, args.parking)
    with args.output.open("x", encoding="utf-8") as file:
        json.dump(result, file, indent=2, allow_nan=False)
        file.write("\n")
    print(json.dumps(result), flush=True)
