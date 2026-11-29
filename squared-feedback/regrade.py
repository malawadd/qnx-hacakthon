"""Independently score a square-law trace against the published original node 73 point."""

import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path

import numpy as np


HERE = Path(__file__).resolve().parent
PACKET = np.dtype([("tick", "<u4"), ("state", "<f8", (24,))])
EPSILON = 1e-10


def score(x, start, model):
    q, v, desired, torque, heat, tip, reference, _ = np.split(x, 8, axis=1)
    if not np.all(reference == np.array(model["grading_target_m"])):
        raise ValueError("Physical trace was not recorded against the original point")
    error = 1000. * np.linalg.norm(tip - reference, axis=1)
    if not np.isfinite(x).all():
        raise ValueError("Physical trace contains nonfinite states")
    parameters = model["parameters"]
    changes = np.diff(np.vstack((start["q_rad"], q)), axis=0)
    work = changes * torque
    cap = model["protocol"]["cap_c"]
    flags = {
        "temperature": (heat > cap + EPSILON).any(axis=1),
        "velocity": (np.abs(v) > np.array(parameters["velocity"]) + EPSILON).any(axis=1),
        "clipping": (np.abs(desired - torque) > EPSILON).any(axis=1),
        "effort": (np.abs(torque) > np.array(parameters["effort"]) + EPSILON).any(axis=1),
        "position": (np.any(q < np.array(parameters["lower"]) - EPSILON, axis=1) |
                     np.any(q > np.array(parameters["upper"]) + EPSILON, axis=1)),
    }
    valid = ~np.logical_or.reduce(list(flags.values()))
    return dict(qualification=bool(valid.all()), physical_ticks=len(x),
                original_point_rmse_mm=float(np.sqrt(np.mean(error ** 2))),
                original_point_final_second_rmse_mm=float(np.sqrt(np.mean(error[-1000:] ** 2))),
                peak_temperature_c=float(np.max(heat)), modeled_temperature_margin_c=float(cap - np.max(heat)),
                peak_abs_joint_speed_rad_s=float(np.max(np.abs(v))), peak_applied_effort_nm=float(np.max(np.abs(torque))),
                aggregate_joint_travel_rad=float(np.abs(changes).sum()),
                absolute_mechanical_joint_work_j=float(np.abs(work).sum()),
                applied_squared_torque_integral_nm2_s=float(.001 * np.square(torque).sum()),
                qualified_seconds_in_band_mm={str(limit): .001 * int(np.count_nonzero((error <= limit + EPSILON) & valid))
                                             for limit in (3.5, 8.7, 9., 10.)},
                violation_ticks={name: int(mask.sum()) for name, mask in flags.items()})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trace", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    run = json.loads((args.trace / "run.json").read_bytes())
    cases = json.loads((HERE / "cases.json").read_bytes())
    model_raw = (HERE / cases[run["case"]]["model"]).read_bytes()
    if sha256(model_raw).hexdigest() != run["model_sha256"]:
        raise ValueError("Source model differs between run and score")
    model = json.loads(model_raw)
    raw = gzip.decompress((args.trace / "physics.bin.gz").read_bytes())
    if sha256(raw).hexdigest() != run["bitwise_physics_sha256"]:
        raise ValueError("Source physics evidence differs from the recorded run")
    rows = np.frombuffer(raw, dtype=PACKET)
    if not np.array_equal(rows["tick"], np.arange(1, 1000 * run["seconds"] + 1)):
        raise ValueError("Trace does not contain every planned source millisecond")
    horizons = dict()
    for seconds in sorted({n for n in (5, 60, 300, run["seconds"]) if n <= run["seconds"]}):
        horizons[str(seconds)] = score(rows["state"][:1000 * seconds], run["startup"], model)
    report = dict(case=run["case"], original_target_m=model["grading_target_m"],
                  native_control_target_m=model["target_m"], settled_target_m=run["settled_target_m"],
                  startup=run["startup"], source_physics_sha256=run["bitwise_physics_sha256"], horizons=horizons)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
