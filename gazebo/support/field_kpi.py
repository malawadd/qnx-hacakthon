"""Independently score complete original Keep It Cool logger archives."""

import argparse
import json
from pathlib import Path

import numpy as np


VECTOR_FIELDS = ("joint_positions", "joint_velocities", "joint_torques", "temperatures", "ee_position", "reference_position")


def score(path, cap=40.0):
    with np.load(path, allow_pickle=False) as log:
        times = np.asarray(log["times"], dtype=float)
        arrays = {field: np.asarray(log[field], dtype=float) for field in VECTOR_FIELDS}
    assert times.ndim == 1 and len(times) >= 2
    assert all(array.shape == (len(times), 3) for array in arrays.values())
    finite = {name: int(np.sum(~np.isfinite(array))) for name, array in {"times": times, **arrays}.items()}
    steps = np.diff(times)
    report = {"rows": len(times), "nonfinite_values": finite, "strict_monotonic_time": bool(np.all(steps > 0)),
              "first_s": float(times[0]), "last_s": float(times[-1]), "elapsed_s": float(times[-1] - times[0]),
              "median_period_s": float(np.median(steps)), "min_period_s": float(steps.min()),
              "max_period_s": float(steps.max()), "modeled_temperature_cap_deg_c": cap}
    if any(finite.values()):
        return report
    position_distance = np.linalg.norm(arrays["ee_position"] - arrays["reference_position"], axis=1)
    temp = arrays["temperatures"]
    report.update(ee_rmse_m=float(np.linalg.norm(position_distance) / np.sqrt(len(position_distance))),
                  ee_max_m=float(position_distance.max()), temp_max_deg_c=temp.max(axis=0).tolist(),
                  temp_mean_deg_c=temp.mean(axis=0).tolist(), samples_over_cap_by_joint=np.sum(temp > cap, axis=0).tolist(),
                  max_cap_excess_deg_c=float(max(0.0, temp.max() - cap)),
                  joint_state_reported_effort_abs_max_nm=np.max(np.abs(arrays["joint_torques"]), axis=0).tolist())
    return report


def compare_author(path, cap=40.0):
    from logger.kpi import KPI

    expected = score(path, cap)
    if any(expected["nonfinite_values"].values()):
        return {"independent": expected, "author_kpi_matched": False}
    author = KPI(path.parent.name)
    rmse, peak = author.compute_ee_error()
    temps_max, temps_mean = author.compute_temp_max_and_mean()
    np.testing.assert_allclose([rmse, peak], [expected["ee_rmse_m"], expected["ee_max_m"]], rtol=0, atol=1e-12)
    np.testing.assert_allclose(temps_max, expected["temp_max_deg_c"], rtol=0, atol=1e-12)
    np.testing.assert_allclose(temps_mean, expected["temp_mean_deg_c"], rtol=0, atol=1e-12)
    return {"independent": expected, "author_kpi_matched": True}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--cap", type=float, default=40.0)
    parser.add_argument("--compare-author", action="store_true")
    args = parser.parse_args()
    result = compare_author(args.path, args.cap) if args.compare_author else score(args.path, args.cap)
    print(json.dumps(result, allow_nan=False), flush=True)


if __name__ == "__main__":
    main()
