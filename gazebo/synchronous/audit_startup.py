"""Compare the observed asynchronous startup with a fixed-delay DART intervention."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import tarfile

from audit_course import INITIAL, JOINTS, PHYSICS, grade, tool_point, unpack


def summarize(torque, joints, model, count):
    commands = list(unpack(torque, b"KICPHY01", PHYSICS, count))
    states = list(unpack(joints, b"KICJNT01", JOINTS, count))
    speed = [max(map(abs, state[7:10])) for state in states]
    first_effort = next(index for index, row in enumerate(commands) if any(row[7:10]))
    prefix = states[:165]
    previous = INITIAL
    travel = 0.
    for row in prefix:
        q = row[4:7]
        travel += sum(abs(a - b) for a, b in zip(q, previous))
        previous = q
    error = [math.dist(tool_point(row[4:7], model["parameters"]), model["target_m"]) for row in prefix]
    first_violation = next((i for i, s in enumerate(speed) if s > 2. + 1e-10), None)
    grade = dict(first_nonzero_effort_end_ms=commands[first_effort][1] / 1e6,
                 first_speed_violation_end_ms=states[first_violation][1] / 1e6 if first_violation is not None else None,
                 prefix_duration_ms=165, prefix_samples=165, prefix_travel_rad=travel,
                 prefix_rmse_mm=1000. * math.sqrt(math.fsum(s*s for s in error) / len(error)),
                 prefix_peak_speed_rad_s=max(speed[:165]),
                 prefix_peak_speed_end_ms=states[speed[:165].index(max(speed[:165]))][1] / 1e6,
                 prefix_violation_ticks=sum(s > 2. + 1e-10 for s in speed[:165]),
                 physics_sha256=hashlib.sha256(torque).hexdigest(), joints_sha256=hashlib.sha256(joints).hexdigest())
    return grade, states


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("startup", type=Path, help="Directory with zero.tar.gz and gravity.tar.gz")
    parser.add_argument("native", type=Path, help="Original recorded asynchronous native guard")
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    model = json.loads(args.model.read_bytes())
    result = {"design": "Fixed 165 ms handoff on identical cold five-second DART missions; standard gravity compensation."}
    observations = {}
    for case in ("zero", "gravity"):
        with tarfile.open(args.startup / (case + ".tar.gz"), "r:gz") as tar:
            full = grade(tar, model, 5000, False)
            prefix, observations[case] = summarize(tar.extractfile("course/physics.bin").read(),
                       tar.extractfile("course/joints.bin").read(), model, 5000)
        result[case] = {"five_seconds": full, "startup": prefix}
    torques, states = [gzip.decompress((args.native / name).read_bytes()) for name in ("physics.bin.gz","physics-state.bin.gz")]
    count = (len(states) - 8) // JOINTS.size
    prefix, asynchronous = summarize(torques, states, model, count)
    result["observed_asynchronous_guard"] = prefix
    # Compare before the earlier first nonzero actuator effort in either course.
    # The held-zero window and absolute timestamp select samples without fitting a phase.
    last_zero = min(prefix["first_nonzero_effort_end_ms"],result["zero"]["startup"]["first_nonzero_effort_end_ms"]) - 1
    paired = [(left,right) for left,right in zip(asynchronous, observations["zero"]) if left[1] / 1e6 <= last_zero]
    if not paired or any(left[1] != right[1] for left,right in paired):
        raise ValueError("The two DART startup epochs do not coincide")
    result["shared_zero_effort_window"] = {
        "ticks":len(paired), "last_end_ms":last_zero,
        "max_abs_joint_position_difference_rad":max(abs(a-b) for l,r in paired for a,b in zip(l[4:7],r[4:7])),
        "max_abs_joint_speed_difference_rad_s":max(abs(a-b) for l,r in paired for a,b in zip(l[7:10],r[7:10]))}
    # The asynchronous course includes the initial paused release tick. Report both
    # neighboring clock alignments explicitly, retaining all equal-clock results above.
    alignment = []
    for offset in (-1, 0, 1):
        neighbors = [(asynchronous[i], observations["zero"][i+offset]) for i in range(1, len(paired)-1)]
        alignment.append({"fixed_trace_index_minus_asynchronous": offset, "ticks": len(neighbors),
                    "max_abs_q_rad": max(abs(a-b) for l,r in neighbors for a,b in zip(l[4:7],r[4:7])),
                    "max_abs_v_rad_s": max(abs(a-b) for l,r in neighbors for a,b in zip(l[7:10],r[7:10]))})
    result["adjacent_physics_tick_diagnostic"] = alignment
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n",encoding="utf-8")


if __name__ == "__main__":
    main()
