"""Independently regrade a transported prefix without the live Gazebo runtime."""

import argparse
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
import tarfile

from audit_course import INITIAL, JOINTS, PHYSICS, tool_point, unpack, verify_native


def grade(tar, model):
    def payload(name):
        return tar.extractfile("course/" + name).read()

    snapshot = json.loads(payload("snapshot.json"))
    if json.loads(payload("authority.json"))["world_gravity_m_s2"] != [0., 0., -9.8]:
        raise ValueError("The signed world gravity differs from the planned run")
    count = snapshot["ticks"]
    phi, joints = payload("physics.bin"), payload("joints.bin")
    rows = [json.loads(line) for line in payload("controller.jsonl").splitlines()]
    release_ticks = [i for i in range(count) if i % 5 in (0, 3)]
    if len(rows) != snapshot["releases"] or [row["tick"] for row in rows] != release_ticks:
        raise ValueError("The physical prefix is missing scheduled controller releases")
    native = snapshot.get("policy") != "source"
    wire = verify_native(tar, rows, tuple(model["target_m"]), parking=False) if native else None
    params, target = model["parameters"], model["target_m"]
    protocol = model["protocol"]
    alpha, beta, ambient, cap = (protocol[name] for name in ("alpha", "beta", "ambient_c", "cap_c"))
    temperatures = (ambient,) * 3
    peak_temperatures = list(temperatures)
    q, v = INITIAL, (0.,) * 3
    squared_errors = []
    speed_violations = heat_violations = effort_clips = position_violations = complete_wrench = 0
    max_speed = max_effort = 0.
    cursor = 0
    force = raw = None
    first_entry = None
    bounds = tuple(zip(params["lower"], params["upper"]))
    for tick, (phys, state) in enumerate(zip(unpack(phi, b"KICPHY01", PHYSICS, count),
                                              unpack(joints, b"KICJNT01", JOINTS, count))):
        clock = (tick + 1) * 1_000_000
        if phys[:4] != (state[0], clock, 1_000_000, 7) or state[1:4] != (clock, 7, 7):
            raise ValueError("The retained physics/state clocks or required masks do not match")
        if cursor < len(rows) and release_ticks[cursor] == tick:
            row = rows[cursor]
            if tuple(row["q"]) != q or tuple(row["v"]) != v or not all(
                    math.isclose(x, y, rel_tol=0., abs_tol=1e-10) for x, y in zip(row["heat"], temperatures)):
                raise ValueError("A prefix release used stale state or mismatched heat")
            raw = tuple(row["requested"])
            if not all(map(math.isfinite, raw)):
                raise ValueError("Nonfinite effort in delivered prefix")
            force = tuple(max(-2.7, min(value, 2.7)) for value in raw)
            if tuple(row["applied"]) != force:
                raise ValueError("The controller journal missed the authored actuator bound")
            cursor += 1
        if phys[7:10] != force:
            raise ValueError("Signed boundary force does not equal the clipped and held effort")
        if phys[4] == 7 and not all(math.isclose(x, y, rel_tol=0., abs_tol=1e-12)
                                    for x, y in zip(phys[10:13], force)):
            raise ValueError("An available motor-force sample disagrees with the admitted command")
        complete_wrench += phys[5] == 7
        q, v = state[4:7], state[7:10]
        temperatures = tuple(t + .001 * (-alpha * (t - ambient) + beta * abs(u))
                             for t, u in zip(temperatures, force))
        peak_temperatures = [max(a, b) for a, b in zip(peak_temperatures, temperatures)]
        speed = max(map(abs, v))
        max_speed = max(max_speed, speed)
        max_effort = max(max_effort, *map(abs, force))
        speed_violations += speed > 2. + 1e-10
        heat_violations += max(temperatures) > cap + 1e-10
        effort_clips += raw != force
        position_violations += any(not lo <= angle <= hi for angle, (lo, hi) in zip(q, bounds))
        distance = math.dist(tool_point(q, params), target)
        if first_entry is None and distance <= .0035:
            first_entry = clock / 1e9
        squared_errors.append(distance ** 2)
    if complete_wrench != count or cursor != len(rows):
        raise ValueError("The selected prefix missed a wrench row or a native release")
    return {
        "requested_ticks": snapshot["requested_ticks"], "retained_physics_ticks": count,
        "retained_course_seconds": count / 1000, "control_releases": len(rows),
        "native_effort_releases": len(rows) if native else 0,
        "platform": "native" if native else "source",
        "complete_transmitted_wrench_ticks": complete_wrench,
        "physics_sha256": sha256(phi).hexdigest(), "state_sha256": sha256(joints).hexdigest(),
        "whole_prefix_rmse_mm": 1000. * math.sqrt(math.fsum(squared_errors) / count),
        "last_second_rmse_mm": 1000. * math.sqrt(math.fsum(squared_errors[-1000:]) / min(count, 1000)),
        "first_entry_in_3_5_mm_s": first_entry,
        "peak_heat_c_by_motor": peak_temperatures, "peak_speed_rad_s": max_speed, "peak_effort_nm": max_effort,
        "over_speed_ms": speed_violations, "over_heat_ms": heat_violations,
        "effort_clipped_ms": effort_clips, "out_of_joint_bounds_ms": position_violations,
        "complete_60_second_course": count == 60_000, "native_wire": wire,
    }

def source_window(archive, seconds):
    source = json.load(archive.extractfile("course/score.json"))
    if source["policy"] != "source" or source["seconds"] < seconds:
        raise ValueError("The signed source recording does not cover the requested physical window")
    count = seconds * 1000
    releases = sum(i % 5 in (0, 3) for i in range(count))
    files = {name: archive.extractfile("course/" + name).read()
             for name in ("physics.bin", "joints.bin", "controller.jsonl", "authority.json")}
    files["physics.bin"] = files["physics.bin"][:8 + count * PHYSICS.size]
    files["joints.bin"] = files["joints.bin"][:8 + count * JOINTS.size]
    files["controller.jsonl"] = b"".join(files["controller.jsonl"].splitlines(keepends=True)[:releases])
    files["snapshot.json"] = json.dumps({"ticks": count, "releases": releases, "requested_ticks": count,
                                         "policy": "source"}).encode()
    data = BytesIO()
    with tarfile.open(fileobj=data, mode="w") as target:
        for name, raw in files.items():
            entry = tarfile.TarInfo("course/" + name)
            entry.size = len(raw)
            target.addfile(entry, BytesIO(raw))
    data.seek(0)
    return data


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("model", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--source-seconds", type=int, choices=(15, 30, 60))
    args = parser.parse_args()
    with tarfile.open(args.archive, "r:gz") as archive:
        model = json.loads(args.model.read_bytes())
        if args.source_seconds:
            with tarfile.open(fileobj=source_window(archive, args.source_seconds), mode="r") as window:
                result = grade(window, model)
        else:
            result = grade(archive, model)
    report = json.dumps(result, indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x", encoding="utf-8") as output:
            output.write(report)
    print(report, end="")
