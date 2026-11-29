"""Bound the 100 g point-load motions over continuous time and test stationary controls."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE / "referee"), str(HERE / "thermal_kic/acceleration_audit")]
from audit_fitted_driver import continuous_mechanics, exact_target, stationary_bracket
from kic_circle_interval import TargetBox, decimal, model_properties
from kic_fitted_continuous_thermal import audit
from positive_filter import block_peak


def with_point_mass(bodies, kilograms):
    # The published wrist is 0.19 m along the last body's negative local Z.
    # The lateral offset has no effect on planar gravity or inertia about Y.
    mass, moment, x, z = bodies[-1]
    point = decimal(kilograms)
    total = mass + point
    radius = decimal("0.19")
    shift = mass*point/total * (x.square() + (z + radius).square())
    return [*bodies[:-1], (total, moment + shift, mass*x/total, (mass*z - point*radius)/total)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "frontier", "exact", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--substeps", type=int, default=8)
    args = parser.parse_args()
    import xml.etree.ElementTree as et
    wrist = et.parse(args.urdf).find("joint[@name='WRIST']")
    if (wrist.attrib["type"],wrist.find("origin").attrib["xyz"]) != ("fixed","0 -0.028 -0.19"):
        raise ValueError("Point mass is not at the published wrist")
    spec, *rows = map(json.loads, args.frontier.read_bytes().splitlines())
    if sha256(args.urdf.read_bytes()).hexdigest() != spec["source_urdf_sha256"]:
        raise ValueError("The pinned arm has changed")
    robust = next(row for row in rows if row["corner"] == "adverse")
    exact = json.loads(args.exact.read_bytes())
    center, _ = exact_target(73, exact["target_m"])
    offset = TargetBox(decimal(robust["target_m"][0]), decimal(robust["target_m"][2]))
    bodies = model_properties(args.urdf)
    loaded = with_point_mass(bodies, ".100")
    report = dict(payload_kg=.1, source_urdf_sha256=spec["source_urdf_sha256"], substeps=args.substeps,
                  fitted_thermal_coefficients=[.0451, 1.848], stationary_tests={}, moving={})
    for name, target, coeff, period, laws in (
        ("exact_target", center, exact["coefficients"], round(1000*exact["period_s"]), ("absolute",)),
        ("robust_offset", offset, robust["coefficients"], robust["period_ms"], ("absolute", "squared"))):
        mechanics = continuous_mechanics(target, coeff, period, loaded)
        heat = {law:audit(target, coeff, period, loaded, args.substeps, peak_solver=block_peak,
                          quadratic_fraction=float(law == "squared")) for law in laws}
        report["moving"][name] = dict(period_ms=period, continuous_mechanics=mechanics, thermal=heat,
                         passed=mechanics["full_cover"] and all(r["passes_cap"] for r in heat.values()))
    # A stationary feasible posture under an added mass would change the comparison
    # with the unloaded case, even if the moving witness itself still passed.
    for grams in (0, 25, 50, 100, 500):
        plant = with_point_mass(bodies, str(grams/1000.)) if grams else bodies
        bounds, witness = stationary_bracket(center, plant, 1e-4)
        report["stationary_tests"][str(grams)] = dict(
            minimum_peak_stationary_torque_nm=[float(bounds.lo),float(bounds.hi)], **witness)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n", encoding="utf8")


if __name__ == "__main__":
    main()
