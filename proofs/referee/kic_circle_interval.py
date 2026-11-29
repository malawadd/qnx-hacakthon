"""Enclose exact planar inverse dynamics for one frozen harmonic over a target arc."""

import argparse
from dataclasses import dataclass
from hashlib import sha256
import json
import math
from pathlib import Path
from xml.etree import ElementTree

import numpy as np


def down(value):
    return np.nextafter(value, -np.inf)


def up(value):
    return np.nextafter(value, np.inf)


@dataclass(frozen=True)
class Interval:
    lo: object
    hi: object

    def __add__(self, rhs):
        b = interval(rhs)
        return Interval(down(self.lo + b.lo), up(self.hi + b.hi))

    __radd__ = __add__

    def __neg__(self):
        return Interval(-self.hi, -self.lo)

    def __sub__(self, rhs):
        return self + -interval(rhs)

    def __rsub__(self, rhs):
        return interval(rhs) + -self

    def __mul__(self, rhs):
        b = interval(rhs)
        values = (self.lo * b.lo, self.lo * b.hi, self.hi * b.lo, self.hi * b.hi)
        return Interval(down(np.minimum.reduce(values)), up(np.maximum.reduce(values)))

    __rmul__ = __mul__

    def reciprocal(self):
        if np.any((self.lo <= 0.) & (self.hi >= 0.)):
            raise ValueError("Division interval contains zero")
        return Interval(down(1. / self.hi), up(1. / self.lo))

    def __truediv__(self, rhs):
        return self * interval(rhs).reciprocal()

    def absolute_upper(self):
        return np.maximum(abs(self.lo), abs(self.hi))

    def square(self):
        left, right = self.lo * self.lo, self.hi * self.hi
        crosses = (self.lo <= 0) & (self.hi >= 0)
        return Interval(np.where(crosses, 0., down(np.minimum(left, right))), up(np.maximum(left, right)))

    def sqrt(self):
        if np.any(self.lo <= 0.):
            raise ValueError("Nonpositive lower enclosure under an analytic square root")
        return Interval(down(np.sqrt(self.lo)), up(np.sqrt(self.hi)))

    def expand(self, distance):
        return Interval(down(self.lo - distance), up(self.hi + distance))


def interval(value):
    return value if isinstance(value, Interval) else Interval(np.asarray(value, dtype=float), np.asarray(value, dtype=float))


def decimal(value):
    return interval(float(value)).expand(0.)


def polynomial_trig(value):
    """Use order-49 Taylor at centers, plus a global one-Lipschitz enclosure."""
    middle = (value.lo + value.hi) / 2.
    if np.max(abs(middle)) > 7.:
        raise ValueError("Trig Taylor domain exceeded")
    radius = up(np.maximum(abs(middle - value.lo), abs(value.hi - middle)))
    center = interval(middle)
    square = -center.square()
    cos_term, sin_term = interval(1.), center
    cosine, sine = cos_term, sin_term
    for j in range(1, 25):
        cos_term = cos_term * square / ((2 * j - 1) * (2 * j))
        sin_term = sin_term * square / ((2 * j) * (2 * j + 1))
        cosine, sine = cosine + cos_term, sine + sin_term
    # 7**50/50! < 10**-22, including the next sine term.
    extra = up(radius + 1e-22)
    return sine.expand(extra), cosine.expand(extra)


def acos(value):
    if value.lo <= -1. or value.hi >= 1.:
        raise ValueError("Target lies outside the regular released chart")
    # The library call proposes endpoint locations only. Verified inequalities
    # against enclosed cosines make the accepted boundary independent of libm.
    lower = math.acos(float(value.hi)) - 1e-10
    upper = math.acos(float(value.lo)) + 1e-10
    if not (polynomial_trig(interval(lower))[1].lo >= value.hi and polynomial_trig(interval(upper))[1].hi <= value.lo):
        raise ValueError("acos endpoint verification failed")
    return Interval(lower, upper)


@dataclass(frozen=True)
class TimeJet:
    value: Interval
    first: Interval
    second: Interval

    def __add__(self, rhs):
        b = jet(rhs)
        return TimeJet(self.value + b.value, self.first + b.first, self.second + b.second)

    __radd__ = __add__

    def __neg__(self):
        return TimeJet(-self.value, -self.first, -self.second)

    def __sub__(self, rhs):
        return self + -jet(rhs)

    def __rsub__(self, rhs):
        return jet(rhs) + -self

    def __mul__(self, rhs):
        b = jet(rhs)
        return TimeJet(self.value * b.value, self.first * b.value + self.value * b.first,
                       self.second * b.value + self.first * b.first * 2. + self.value * b.second)

    __rmul__ = __mul__

    def __truediv__(self, rhs):
        b = jet(rhs)
        x = b.value.reciprocal()
        return self * b.compose(x, -x.square(), 2. * x.square() * x)

    def compose(self, value, first, second):
        return TimeJet(value, first * self.first, first * self.second + second * self.first.square())

    def square(self):
        return self.compose(self.value.square(), 2. * self.value, interval(2.))

    def sqrt(self):
        v = self.value.sqrt()
        d = interval(0.5) / v
        return self.compose(v, d, -d / (2. * self.value))

    def trig(self):
        s, c = polynomial_trig(self.value)
        return self.compose(s, c, -s), self.compose(c, -s, -c)

    def sinc(self):
        x = self.value
        if np.max(x.absolute_upper()) > 2.:
            raise ValueError("sinc radius exceeds support of the analytic tail bound")
        z = x.square()
        polynomial, dp, ddp = interval(0.), interval(0.), interval(0.)
        for k in range(12, -1, -1):
            a = interval((-1.)**k) / decimal(math.factorial(2 * k + 1))
            polynomial = polynomial * z + a
            if k >= 1:
                dp = dp * z + 2 * k * a
                ddp = ddp * z + (2 * k) * (2 * k - 1) * a
        # At |x|<=2 all three tails are below 1e-16, even after two differentiations.
        return self.compose(polynomial.expand(1e-16), (x * dp).expand(1e-16), ddp.expand(1e-16))


def jet(value):
    return value if isinstance(value, TimeJet) else TimeJet(interval(value), interval(0.), interval(0.))


def model_properties(path):
    robot = ElementTree.parse(path)
    body = []
    for index, name in enumerate(("MODULE_2", "MODULE_3", "MODULE_EE"), 1):
        current = robot.find(f"joint[@name='JOINT_{index}']")
        inertial = robot.find(f"link[@name='{name}']/inertial")
        if (current.find("axis").attrib["xyz"], current.find("origin").attrib["rpy"], inertial.find("origin").attrib["rpy"]) != ("0 -1 0", "0 0 0", "0 0 0"):
            raise ValueError("The released plane and inertial-axis convention changed")
        if current.find("limit").attrib["upper"] != "3.141592" or current.find("limit").attrib["lower"] != "-3.141592":
            raise ValueError("The released joint box changed")
        expected_position = "0.19 -0.044 0" if index == 1 else "0 -0.044 -0.19"
        if current.find("origin").attrib["xyz"] != expected_position:
            raise ValueError("The original planar link distances changed")
        x, _, z = inertial.find("origin").attrib["xyz"].split()
        body.append((decimal(inertial.find("mass").attrib["value"]), decimal(inertial.find("inertia").attrib["iyy"]), decimal(x), decimal(z)))
    return body


@dataclass(frozen=True)
class TargetBox:
    x_m: Interval
    z_m: Interval


def circle_geometry(theta, phase):
    # In the source plane the second component points down, for the unit
    # direction [sin(theta_world), cos(theta_world)].
    if isinstance(theta, TargetBox):
        x = (theta.x_m - decimal("0.19")) / decimal("0.19")
        y = -theta.z_m / decimal("0.19")
    else:
        st, ct = polynomial_trig(theta)
        x = (decimal("0.11") + decimal("0.10") * ct) / decimal("0.19")
        y = (decimal("0.40") - decimal("0.10") * st) / decimal("0.19")
    r = (x.square() + y.square()).sqrt()
    limit = acos((r.square() - 3.) / (2. * r))
    s, c = phase.trig()
    last_s, last_c = (c * limit).trig()
    wrist_x = last_c * (x / r) + last_s * (y / r)
    wrist_y = last_c * (y / r) - last_s * (x / r)
    mid_x, mid_y = -wrist_x + x, -wrist_y + y
    length = (mid_x.square() + mid_y.square()).sqrt()
    sinc_a = ((c + 1.) * limit * 0.5).sinc()
    sinc_b = ((1. - c) * limit * 0.5).sinc()
    shift = s * limit * (sinc_a * sinc_b * r).sqrt() / length
    dx, dy = -mid_y * shift, mid_x * shift
    return ((mid_x + dx) * 0.5, (mid_y + dy) * 0.5), ((mid_x - dx) * 0.5, (mid_y - dy) * 0.5), (wrist_x, wrist_y)


def planar_dynamics(theta, phase, mass_model):
    direction = circle_geometry(theta, phase)
    length = decimal("0.19")
    angle_speed = [c.value * s.first - s.value * c.first for s, c in direction]
    angle_acceleration = [c.value * s.second - s.value * c.second for s, c in direction]
    joint_speed = [angle_speed[0], angle_speed[1] - angle_speed[0], angle_speed[2] - angle_speed[1]]
    joint_cos = [direction[0][1].value]
    for (s1, c1), (s2, c2) in zip(direction, direction[1:]):
        joint_cos.append(s1.value * s2.value + c1.value * c2.value)
    torque = [interval(0.) for _ in mass_model]
    link_vector = [(s * length, c * -length) for s, c in direction]
    for i, ((m, inertia, xc, zc), (s, c)) in enumerate(zip(mass_model, direction)):
        points = [*link_vector[:i], (c * xc - s * zc, s * xc + c * zc)]
        center_x = sum(x.second for x, _ in points)
        center_z = sum(z.second for _, z in points) + decimal("9.81")
        for j in range(i + 1):
            virtual_x = -sum(z.value for _, z in points[j:])
            virtual_z = sum(x.value for x, _ in points[j:])
            torque[j] += m * (virtual_x * center_x + virtual_z * center_z) + inertia * angle_acceleration[i]
    return joint_speed, joint_cos, torque


def harmonic(witness):
    if witness.get("waveform_basis") != "fourier_periodic" or len(witness["coefficients"]) != 4:
        raise ValueError("Only the frozen degree-one geometric oscillator is admitted")
    center, amplitude, quadrature, _ = map(decimal, witness["coefficients"])
    two_pi = 2. * decimal(math.pi)
    angle = interval(np.arange(len(witness["rows"]))) * two_pi / len(witness["rows"])
    rad_s = two_pi / decimal(witness["period_s"])
    s, c = polynomial_trig(angle)
    return TimeJet(center + amplitude * c + quadrature * s, rad_s * (-amplitude * s + quadrature * c),
                   -rad_s.square() * (amplitude * c + quadrature * s))


def temp_upper(effort):
    factor = float((1. - decimal("0.1") * decimal("0.001")).hi)
    gain = float((decimal("10") * decimal("0.001")).hi)
    forcing = up(np.column_stack([x.absolute_upper() for x in effort]) * gain)
    carry, decay = np.zeros(3), 1.
    for row in forcing:
        carry = up(up(factor * carry) + row)
        decay = up(decay * factor)
    state = up(carry / down(1. - decay))
    peak = state
    for row in forcing:
        state = up(up(factor * state) + row)
        peak = np.maximum(peak, state)
    return up(peak + 25.)


def degrees_to_radians(angle):
    return decimal(angle) * decimal(math.pi) / 180.


def cells():
    # Dense, fixed local boundary grid, chosen before calculating arc dynamics.
    edge = [239.0625 + k * 0.005 for k in range(-32, 33)]
    return list(zip(edge, edge[1:]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    for name in ("witness", "urdf", "output"):
        p.add_argument(name, type=Path)
    args = p.parse_args()
    raw = args.witness.read_bytes()
    witness = json.loads(raw)
    phase = harmonic(witness)
    masses = model_properties(args.urdf)
    reference = degrees_to_radians(239.0625)
    _, _, check = planar_dynamics(reference, phase, masses)
    torque_mid = np.column_stack([(row.lo + row.hi) * 0.5 for row in check])
    error = float(np.max(abs(torque_mid - np.asarray(witness["rows"])[:, 12:15])))
    if error >= 2e-7:
        raise ValueError(f"Independent analytic inverse dynamics disagrees with the released Pinocchio sample: {error} Nm")
    report = []
    for lo, hi in cells():
        theta = Interval(degrees_to_radians(lo).lo, degrees_to_radians(hi).hi)
        speed, box, effort = planar_dynamics(theta, phase, masses)
        speed_max = max(float(np.max(row.absolute_upper())) for row in speed)
        effort_max = max(float(np.max(row.absolute_upper())) for row in effort)
        joint_cos_min = min(float(np.min(row.lo)) for row in box)
        qmax_cos = float(polynomial_trig(decimal("3.141592"))[1].hi)
        heat = temp_upper(effort)
        legal = speed_max < 2. and effort_max < 2.7 and joint_cos_min > qmax_cos and float(max(heat)) < 39.99
        report.append({"interval_degrees": [lo, hi], "certified": legal, "speed_upper_rad_s": speed_max,
                       "effort_upper_nm": effort_max, "temperature_peak_upper_c": heat.tolist(), "joint_cos_lower": joint_cos_min})
    result = {"witness_sha256": sha256(raw).hexdigest(), "urdf_sha256": sha256(args.urdf.read_bytes()).hexdigest(),
              "analytic_vs_PIN_torque_max_disagreement_nm": error, "certified_angular_extent_deg": sum(row["interval_degrees"][1] - row["interval_degrees"][0]
                                                                                                      for row in report if row["certified"]),
              "source_cycle": "Steady thermal regime, 1 ms sampled speed, effort and analytic torques",
              "cells": report}
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"{sum(row['certified'] for row in report)}/{len(report)} cells certified, width {result['certified_angular_extent_deg']:.6f} deg. Analytic vs Pinocchio residual {error:.3g} Nm.")


if __name__ == "__main__":
    main()
