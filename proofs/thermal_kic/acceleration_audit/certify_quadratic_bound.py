"""Cover the entire fixed-tool curve with an outward-rounded dissipation certificate."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np

from verify_periodic_urdf import read_planar_robot

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "referee"))
from kic_circle_interval import Interval, TimeJet, acos, decimal, down, interval, model_properties, polynomial_trig, up


TWO_PI = 2.0 * decimal(math.pi)
LENGTH = decimal("0.19")
GRAVITY = decimal("9.81")
ORDERS = (4, 8, 12)
PAIRS = ((0, 1), (0, 2), (1, 2))
JOINT_LIMIT_COS_UPPER = polynomial_trig(decimal("3.141592"))[1].hi


def reduced_trig(angle):
    mid = (angle.lo + angle.hi) * 0.5
    turns = np.rint(mid / (2.0 * math.pi))
    return polynomial_trig(angle - TWO_PI * turns)


def safe_positive(value):
    valid = value.lo > 0.0
    return Interval(np.where(valid, value.lo, 1.0), np.where(valid, value.hi, 1.0)), valid


def abs_lower(value):
    return np.maximum(0.0, np.maximum(value.lo, -value.hi))


class Chart:
    """All inverse-kinematic branch points for an exposed fixed tool position."""

    def __init__(self, urdf, target):
        origin, spans, _ = read_planar_robot(urdf)
        if origin[0] != 0.19 or origin[2] != 0 or any(span[0] != 0 or span[2] != -0.19 for span in spans):
            raise ValueError("The proof uses the released three equal downward spans from the fixed shoulder")
        if abs(origin[1] + sum(span[1] for span in spans) - target[1]) > 1e-15:
            raise ValueError("The author point leaves the fixed physical link plane")
        self.physical = model_properties(urdf)
        self.x = (decimal(target[0]) - decimal("0.19")) / LENGTH
        self.y = -decimal(target[2]) / LENGTH
        self.radius = (self.x.square() + self.y.square()).sqrt()
        if not 1.0 < self.radius.lo <= self.radius.hi < 3.0:
            raise ValueError("The exact geometry must admit the two connected equal-link IK branches")
        self.limit = acos((self.radius.square() - 3.0) / (2.0 * self.radius))
        if not 0.0 < self.limit.lo <= self.limit.hi < math.pi:
            raise ValueError("Invalid verified principal arccos branch")
        self.center_sine, self.center_cosine = self.x / self.radius, self.y / self.radius

    def directions(self, phase):
        motion = TimeJet(phase, interval(1.0), interval(0.0))
        sine, cosine = motion.trig()
        w_s, w_c = (cosine * self.limit).trig()
        wrist_x = w_c * self.center_sine + w_s * self.center_cosine
        wrist_y = w_c * self.center_cosine - w_s * self.center_sine
        mid_x = -wrist_x + self.x
        mid_y = -wrist_y + self.y
        length = (mid_x.square() + mid_y.square()).sqrt()
        sinc_low = ((cosine + 1.0) * self.limit * 0.5).sinc()
        sinc_high = ((1.0 - cosine) * self.limit * 0.5).sinc()
        shift = sine * self.limit * (sinc_low * sinc_high * self.radius).sqrt() / length
        dx, dy = -mid_y * shift, mid_x * shift
        return ((mid_x + dx) * 0.5, (mid_y + dy) * 0.5), ((mid_x - dx) * 0.5, (mid_y - dy) * 0.5), (wrist_x, wrist_y)

    def terms(self, phase):
        direction = self.directions(phase)
        absolute_speed = [cosine.value * sine.first - sine.value * cosine.first for sine, cosine in direction]
        absolute_acceleration = [cosine.value * sine.second - sine.value * cosine.second for sine, cosine in direction]
        joint_speed = [absolute_speed[0], absolute_speed[1] - absolute_speed[0], absolute_speed[2] - absolute_speed[1]]
        joint_cosine = [direction[0][1].value]
        for (s_prev, c_prev), (s_next, c_next) in zip(direction, direction[1:]):
            joint_cosine.append(s_prev.value * s_next.value + c_prev.value * c_next.value)
        vectors = [(sine * LENGTH, cosine * -LENGTH) for sine, cosine in direction]
        acceleration_torque, velocity_torque, gravity_torque = ([interval(0.0) for _ in self.physical] for _ in range(3))
        for i, ((mass, inertia, cx, cz), (sine, cosine)) in enumerate(zip(self.physical, direction, strict=True)):
            points = [*vectors[:i], (cosine * cx - sine * cz, sine * cx + cosine * cz)]
            velocity_x, velocity_z = sum(x.first for x, _ in points), sum(z.first for _, z in points)
            acceleration_x, acceleration_z = sum(x.second for x, _ in points), sum(z.second for _, z in points)
            for j in range(i + 1):
                jacobian_x = -sum(z.value for _, z in points[j:])
                jacobian_z = sum(x.value for x, _ in points[j:])
                acceleration_torque[j] += mass * (jacobian_x * velocity_x + jacobian_z * velocity_z) + inertia * absolute_speed[i]
                velocity_torque[j] += mass * (jacobian_x * acceleration_x + jacobian_z * acceleration_z) + inertia * absolute_acceleration[i]
                gravity_torque[j] += mass * jacobian_z * GRAVITY
        return acceleration_torque, velocity_torque, gravity_torque, joint_speed, joint_cosine


class Storage:
    def __init__(self, record):
        self.order = record["order"]
        weights = [decimal(weight) for weight in record["weights"]]
        if len(weights) != 3 or min(weight.lo for weight in weights) <= 0.0:
            raise ValueError("This certificate uses strictly positive frozen weights")
        total = sum(weights)
        self.weights = [weight / total for weight in weights]
        coeff = [decimal(value) / total for value in record["coefficients"]]
        if len(coeff) != 2 * self.order + 1:
            raise ValueError("Invalid frozen Fourier coefficient count")
        self.constant = coeff[0]
        self.cosine = coeff[1:self.order + 1]
        self.sine = coeff[self.order + 1:]

    def terms(self, phase):
        value, slope = self.constant, interval(0.0)
        for i, (c, s) in enumerate(zip(self.cosine, self.sine, strict=True), 1):
            sine, cosine = reduced_trig(phase * i)
            value += c * cosine + s * sine
            slope += (s * cosine - c * sine) * i
        return value, slope


def minimum_interval_quadratic(constant, linear, dilation, cap):
    # Minimizing the polynomial formed from the coefficient lower bounds is
    # valid on z >= 0. The exact vertex of this lower polynomial is enclosed.
    a, b, c = np.maximum(0.0, dilation.lo), linear.lo, constant.lo
    divisor = 2.0 * interval(np.where(a > 0.0, a, 1.0))
    vertex = -interval(b) / divisor
    vertex_low = np.clip(vertex.lo, 0.0, cap)
    vertex_high = np.clip(vertex.hi, 0.0, cap)
    linear_minimizer = np.where(b < 0.0, cap, 0.0)
    x = Interval(np.where(a > 0.0, vertex_low, linear_minimizer),
                 np.where(a > 0.0, vertex_high, linear_minimizer))
    return (interval(c) + interval(b) * x + interval(a) * x.square()).lo


def cell_bound(chart, storage, phase, threshold):
    A, B, g, speed, joint_cosine = chart.terms(phase)
    h, h_prime = storage.terms(phase)
    weights = storage.weights
    a = sum(weight * component.square() for weight, component in zip(weights, A, strict=True))
    bg = sum(weight * left * right for weight, left, right in zip(weights, A, g, strict=True))
    bv = sum(weight * left * right for weight, left, right in zip(weights, A, B, strict=True))
    p0 = -h * bg - h.square() * 0.25 - a * threshold
    p1 = a * h_prime - h * bv
    p2 = interval(0.0)
    for i, j in PAIRS:
        dg, dv = A[i] * g[j] - A[j] * g[i], A[i] * B[j] - A[j] * B[i]
        factor = weights[i] * weights[j]
        p0 += factor * dg.square()
        p1 += 2.0 * factor * dg * dv
        p2 += factor * dv.square()
    sensitivity = np.maximum.reduce([abs_lower(part) for part in speed])
    safe_sensitivity, phase_regular = safe_positive(interval(sensitivity))
    cap = (interval(2.0) / safe_sensitivity).square().hi
    bound = minimum_interval_quadratic(p0, p1, p2, cap)
    valid = phase_regular & (a.lo > 0.0) & np.isfinite(bound)
    regular_bound = np.where(valid, bound, -np.inf)
    return regular_bound, a.lo, a.hi, cap, np.vstack([component.lo for component in joint_cosine]), sensitivity


def certify(chart, candidate, limit, starting_depth, max_depth):
    storage = Storage(candidate)
    threshold = decimal(limit)
    pending = np.arange(2**starting_depth, dtype=np.int64)
    covered, min_a, max_cap, minimum = 0, math.inf, 0.0, math.inf
    joint_min = np.full(3, np.inf)
    min_phase_sensitivity = math.inf
    groups = []
    fingerprint = hashlib.sha256()
    for depth in range(starting_depth, max_depth + 1):
        remaining = []
        accepts = 0
        scale = 2**depth
        for offset in range(0, len(pending), 4096):
            indices = pending[offset:offset + 4096]
            phase = Interval(indices / scale, (indices + 1) / scale) * TWO_PI
            lower, a_lo, a_hi, cap, cos_min, sensitivity = cell_bound(chart, storage, phase, threshold)
            admitted = lower >= 0.0
            remaining.extend(indices[~admitted].tolist())
            if not admitted.any():
                continue
            retained = indices[admitted]
            stronger = threshold + interval(lower[admitted]) / interval(a_hi[admitted])
            min_a = min(min_a, float(np.min(a_lo[admitted])))
            max_cap = max(max_cap, float(np.max(cap[admitted])))
            minimum = min(minimum, float(np.min(stronger.lo)))
            joint_min = np.minimum(joint_min, np.min(cos_min[:, admitted], axis=1))
            min_phase_sensitivity = min(min_phase_sensitivity, float(np.min(sensitivity[admitted])))
            fingerprint.update(np.asarray([depth, len(retained)], dtype="<u8").tobytes())
            fingerprint.update(np.asarray(retained, dtype="<u8").tobytes())
            fingerprint.update(np.asarray(lower[admitted], dtype="<f8").tobytes())
            accepts += len(retained)
            covered += len(retained) * 2**(max_depth - depth)
        groups.append(dict(depth=depth, admitted=accepts, retained_for_refinement=len(remaining)))
        if not remaining or depth == max_depth:
            break
        retry = np.asarray(remaining, dtype=np.int64)
        pending = np.column_stack((2 * retry, 2 * retry + 1)).ravel()
    full_cover = not remaining and covered == 2**max_depth
    unresolved = []
    if remaining:
        sample_indexes = np.asarray(remaining[:20], dtype=np.int64)
        points = interval((sample_indexes + 0.5) / 2**depth) * TWO_PI
        point_lower, point_a, _, _, _, _ = cell_bound(chart, storage, points, threshold)
        unresolved = [dict(phase_turn_interval=[int(index) / 2**depth, (int(index) + 1) / 2**depth],
                           midpoint_polynomial_lower=float(value) if np.isfinite(value) else None,
                           midpoint_denominator_lower=float(a))
                      for index, value, a in zip(sample_indexes, point_lower, point_a, strict=True)]
    return dict(order=storage.order, certified_full_cover=full_cover, candidate_threshold_nm2=float(limit),
                source_sampled_min_nm2=candidate["validation_sampled_min_nm2"],
                uniform_dual_lower_bound_nm2=minimum if full_cover else None,
                uniform_equivalent_rms_lower_nm=float(down(np.sqrt(minimum))) if full_cover else None,
                covered_integer_units=covered, complete_cover_units=2**max_depth, certified_leaf_digest=fingerprint.hexdigest(),
                minimum_positive_weighted_acceleration_curvature=min_a if covered else None,
                conservative_max_phase_speed_squared=max_cap if covered else None,
                minimum_lower_bound_on_max_joint_sensitivity=min_phase_sensitivity if covered else None,
                joint_cosine_global_lower=joint_min.tolist() if full_cover else None,
                complete_principal_joint_chart_within_released_limits=bool(full_cover and np.all(joint_min > JOINT_LIMIT_COS_UPPER)),
                dyadic_depths=groups, unresolved_leaf_count=len(remaining), first_unresolved_intervals=unresolved)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ("urdf", "source-witness", "screen", "output"):
        parser.add_argument(f"--{key}", type=Path, required=True)
    parser.add_argument("--threshold", default="0.0226")
    parser.add_argument("--starting-depth", type=int, default=8)
    parser.add_argument("--max-depth", type=int, default=21)
    args = parser.parse_args()
    if not 5 <= args.starting_depth <= args.max_depth <= 28 or not 0.0225 < float(args.threshold) < 0.025:
        parser.error("Use a positive copper-cap gap and a safe dyadic phase subdivision")
    inputs = {key: getattr(args, key).read_bytes() for key in ("urdf", "source_witness", "screen")}
    hashes = {key: hashlib.sha256(value).hexdigest() for key, value in inputs.items()}
    witness = json.loads(inputs["source_witness"])
    if witness["input_sha256"]["arm.urdf"] != hashes["urdf"]:
        raise ValueError("The URDF differs from the released source witness")
    target = witness["target_m"]
    chart = Chart(args.urdf, target)
    candidates = [json.loads(line) for line in inputs["screen"].splitlines() if line]
    if tuple(row["order"] for row in candidates) != ORDERS or any(row["target_m"] != target for row in candidates):
        raise ValueError("Audit exactly the frozen storage functions for this source waypoint")
    results = []
    for row in candidates:
        result = certify(chart, row, args.threshold, args.starting_depth, args.max_depth)
        short = {key: result[key] for key in ("order", "certified_full_cover", "uniform_dual_lower_bound_nm2", "unresolved_leaf_count")}
        print(json.dumps(short), flush=True)
        results.append(result)
    report = dict(target_m=target, input_sha256=hashes, source_gravity_mps2=9.81, calibrated_torque_rms_cap_nm=0.15,
                  position_domain="complete equal-link exact fixed-position two-branch IK loop, orientation free",
                  motion_domain="source 2 rad/s each joint, unrestricted phase acceleration, no contacts or external loads",
                  numerical_method="outward-rounded binary64 interval arithmetic with analytic trigonometric and sinc enclosures and exact dyadic coverage",
                  normalized_source_target_radius_interval=[float(chart.radius.lo), float(chart.radius.hi)],
                  legal_wrist_angle_limit_interval_rad=[float(chart.limit.lo), float(chart.limit.hi)],
                  certificates=results)
    with args.output.open("x", encoding="utf-8") as output:
        output.write(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
