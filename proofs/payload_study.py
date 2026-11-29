"""Test the previous unloaded holding motions with a point mass at the tool."""
import argparse
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
import pinocchio as pin
from power_family import periodic_peak, sampled_state


def check(row, model):
    position, speed, accel = sampled_state(row)
    frame = model.getFrameId("EE")
    loaded = model.copy()
    tool = loaded.frames[frame]
    inertia = tool.placement.act(pin.Inertia(.5, np.zeros(3), np.zeros((3, 3))))
    loaded.inertias[tool.parentJoint] = loaded.inertias[tool.parentJoint] + inertia
    free_data, loaded_data = model.createData(), loaded.createData()
    unloaded_effort, actual_loaded, per_kilo = [], [], []
    max_error = 0.
    for q, v, a in zip(position, speed, accel, strict=True):
        unloaded_effort.append(pin.rnea(model, free_data, q, v, a).copy())
        actual_loaded.append(pin.rnea(loaded, loaded_data, q, v, a).copy())
        J = pin.computeFrameJacobian(model, free_data, q, frame, pin.ReferenceFrame.LOCAL_WORLD_ALIGNED)
        per_kilo.append(J[:3].T @ -model.gravity.linear)
        pin.framesForwardKinematics(model, free_data, q)
        max_error = max(max_error, float(np.linalg.norm(free_data.oMf[frame].translation - row["target_m"])))
    unloaded_effort, actual_loaded, per_kilo = map(np.asarray, (unloaded_effort, actual_loaded, per_kilo))
    err = float(np.max(np.abs(actual_loaded - (unloaded_effort + .5 * per_kilo))))
    if err > 1e-8 or max_error > 1e-10:
        raise ValueError("Loaded inverse dynamics disagrees with the fixed-tip wrench cross-check")
    alpha, beta = .0451, 1.848
    rating = 10. * alpha/beta
    result = []
    for grams in (0, 1, 5, 10, 25, 50, 100, 250, 500):
        effort = actual_loaded if grams == 500 else unloaded_effort + per_kilo * grams/1000.
        maximum = float(np.abs(effort).max())
        absolute = periodic_peak(np.abs(effort), alpha, beta).tolist()
        square = periodic_peak(effort*effort/rating, alpha, beta).tolist()
        result.append(dict(added_grams=grams, peak_effort_nm=maximum,
                           absolute_peak_c=absolute, squared_peak_c=square))
    return dict(period_ms=row["period_ms"], tip_closure_m=max_error, peak_speed_rad_s=float(np.abs(speed).max()),
                loaded_rnea_jacobian_effort_difference_nm=err, masses=result)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("urdf", type=Path)
    p.add_argument("frontier", type=Path)
    p.add_argument("exact", type=Path)
    args = p.parse_args()
    spec, *rows = map(json.loads, args.frontier.read_bytes().splitlines())
    if sha256(args.urdf.read_bytes()).hexdigest() != spec["source_urdf_sha256"]:
        raise ValueError("Wrong upstream arm")
    original = json.loads(args.exact.read_bytes())
    exact = dict(coefficients=original["coefficients"],target_m=original["target_m"],
                 period_ms=round(1000*original["period_s"]))
    robust = next(r for r in rows if r["corner"] == "adverse")
    model = pin.buildModelFromUrdf(str(args.urdf))
    print(json.dumps(dict(pinocchio_version=pin.__version__, masses_are_point_loads_at="EE",
                   timestep_s=.001, gravity_m_s2=model.gravity.linear.tolist(),
                   input_hashes={k:sha256(v.read_bytes()).hexdigest() for k,v in vars(args).items()},
                   exact_target=check(exact, model), robust_offset=check(robust, model)), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
