"""Check intermediate fixed torque-loss exponents against the certified endpoint bound."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np
import pinocchio as pin
from scipy.signal import lfilter

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE / "referee"), str(HERE / "thermal_kic/acceleration_audit")]
from audit_fitted_driver import fourier_jet
from kic_circle_interval import TargetBox, circle_geometry, decimal, interval


def midpoint(value):
    return (value.lo + value.hi) * .5


def sampled_state(row):
    period_ms = row["period_ms"]
    phases = interval(np.arange(period_ms) / period_ms)
    target = row["target_m"]
    tip = TargetBox(decimal(target[0]), decimal(target[2]))
    directions = circle_geometry(tip, fourier_jet(phases, row["coefficients"], period_ms))
    angles, speeds, accelerations = [], [], []
    for sine, cosine in directions:
        angles.append(np.arctan2(midpoint(sine.value), midpoint(cosine.value)))
        speeds.append(midpoint(cosine.value * sine.first - sine.value * cosine.first))
        accelerations.append(midpoint(cosine.value * sine.second - sine.value * cosine.second))
    def relative(columns):
        absolute = np.asarray(columns).T
        return np.column_stack((absolute[:, 0], np.diff(absolute, axis=1)))
    return relative(angles), relative(speeds), relative(accelerations)


def sampled_load(row, model):
    positions, speeds, accelerations = sampled_state(row)
    target = row["target_m"]
    data = model.createData()
    frame = model.getFrameId("EE")
    if frame >= model.nframes:
        raise ValueError("Missing source tool frame")
    torques = []
    closure = 0.
    for q, v, a in zip(positions, speeds, accelerations, strict=True):
        torques.append(pin.rnea(model, data, q, v, a).copy())
        pin.framesForwardKinematics(model, data, q)
        closure = max(closure, float(np.linalg.norm(data.oMf[frame].translation - target)))
    if closure > 1e-10:
        raise ValueError("Reconstructed motion misses the constant tool location")
    return np.abs(torques), closure


def periodic_peak(load, alpha, beta):
    decay = 1. - .001 * alpha
    driven = lfilter([.001 * beta], [1., -decay], load, axis=0)
    initial = driven[-1] / (-np.expm1(len(load) * np.log(decay)))
    return np.max(25. + driven + decay ** np.arange(1, len(load) + 1)[:, None] * initial, axis=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("certificate", type=Path)
    args = parser.parse_args()
    spec, *rows = map(json.loads, args.certificate.read_bytes().splitlines())
    if spec["source_urdf_sha256"] != sha256(args.urdf.read_bytes()).hexdigest():
        raise ValueError("The certificate applies to a different robot")
    model = pin.buildModelFromUrdf(str(args.urdf))
    cases = []
    for row in rows:
        if not row["certified"]:
            raise ValueError("Incomplete endpoint certificate")
        load, closure = sampled_load(row, model)
        alpha, beta = float(row["alpha"]), float(row["beta"])
        rating = 10. * alpha / beta
        exponents = []
        for exponent in np.linspace(1., 2., 21):
            f = rating * (load / rating) ** exponent
            envelope = (2. - exponent) * load + (exponent - 1.) * load**2 / rating
            if np.any(f > envelope + 1e-14):
                raise ArithmeticError("The weighted AM–GM bound failed at an observed torque")
            temperatures = periodic_peak(f, alpha, beta)
            if np.max(temperatures) >= 35.:
                raise ValueError("Sampled equilibrium exceeded the thermal limit")
            exponents.append(dict(p=float(exponent), peak_c_by_motor=temperatures.tolist()))
        cases.append(dict(corner=row["corner"], samples=len(load), closure_m=closure, exponents=exponents))
    print(json.dumps(dict(pinocchio_version=pin.__version__,
          certificate_sha256=sha256(args.certificate.read_bytes()).hexdigest(),
          method="1 ms source Euler thermal model and Pinocchio RNEA. The continuous endpoint certificate and weighted AM–GM establish the continuum result.", cases=cases), indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
