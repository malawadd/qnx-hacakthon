"""Certify a cubic-in-velocity storage function over the entire fixed-tip chart."""

import argparse
import hashlib
from itertools import combinations
import json
from pathlib import Path

from screen_mixed_occupation import RATING, separate
import numpy as np

from certify_quadratic_bound import Chart, Interval, PAIRS, Storage, TWO_PI, abs_lower, decimal, interval, safe_positive, up


def midpoint(value):
    return (value.lo + value.hi) * 0.5


def worst_sign_slope(A, B, g, h, hp, k, kp, weights, fraction, lo, hi):
    """Choose a legal affine lower support for |torque| on one speed box."""
    shifted = dict(A=A, B=B, g=g + B * lo[:, None], cap=hi - lo)
    _, position, a = separate(shifted, h + 3.0 * k * lo, hp + 2.0 * kp * lo, k, kp, weights, fraction)
    x = position + lo
    tau = A * a[:, None] + B * x[:, None] + g
    rho, mu = fraction / RATING, 1.0 - fraction
    fixed = np.sign(tau)
    ca, cx = A * weights * mu, B * weights * mu
    base_a = h + 3.0 * k * x + 2.0 * rho * ((A * tau) @ weights)
    base_x = hp + 2.0 * kp * x + 3.0 * k * a + 2.0 * rho * ((B * tau) @ weights)
    aaa = rho * ((A * A) @ weights)
    aax = rho * ((A * B) @ weights) + 1.5 * k
    quadratic = rho * ((B * B) @ weights) + kp - aax**2 / aaa
    best, d = np.full(len(h), -np.inf), np.zeros_like(tau)

    def choose(proposed):
        safe = np.clip(np.nan_to_num(proposed, nan=0.0, posinf=1.0, neginf=-1.0), -1.0, 1.0)
        da, dx = base_a + np.sum(ca * safe, axis=1), base_x + np.sum(cx * safe, axis=1)
        slope = dx - da * aax / aaa
        constant = (mu * safe * tau + rho * tau**2) @ weights + (h + 3.0 * k * x) * a + (hp + kp * x) * x - da**2 / (4.0 * aaa)
        lower, upper = lo - x, hi - x
        at_lower, at_upper = constant + slope * lower + quadratic * lower**2, constant + slope * upper + quadratic * upper**2
        vertex = np.clip(np.divide(-slope, 2.0 * quadratic, out=np.zeros_like(slope), where=quadratic > 0), lower, upper)
        at_vertex = constant + slope * vertex + quadratic * vertex**2
        score = np.minimum(np.minimum(at_lower, at_upper), np.where(quadratic > 0.0, at_vertex, np.inf))
        better = score > best
        best[better], d[better] = score[better], safe[better]

    choose(fixed)
    for i in range(3):
        for fill in (-1.0, 0.0, 1.0):
            signs = np.where(np.abs(tau) < 1e-9, fill, fixed)
            signs[:, i] = 0.0
            signs[:, i] = np.divide(-base_a - np.sum(ca * signs, axis=1), ca[:, i], out=np.zeros(len(h)), where=np.abs(ca[:, i]) > 1e-16)
            choose(signs)
    for i, j in combinations(range(3), 2):
        signs = fixed.copy()
        signs[:, [i, j]] = 0.0
        a_resid, x_resid = -base_a - np.sum(ca * signs, axis=1), -base_x - np.sum(cx * signs, axis=1)
        determinant = ca[:, i] * cx[:, j] - ca[:, j] * cx[:, i]
        valid = np.abs(determinant) > 1e-20
        signs[:, i] = np.divide(a_resid * cx[:, j] - x_resid * ca[:, j], determinant, out=np.zeros(len(h)), where=valid)
        signs[:, j] = np.divide(x_resid * ca[:, i] - a_resid * cx[:, i], determinant, out=np.zeros(len(h)), where=valid)
        choose(signs)
    corrected_acceleration = a - (base_a + np.sum(ca * d, axis=1)) / (2.0 * aaa)
    return d, np.clip(x, lo, hi), corrected_acceleration


def minimum_lower_quadratic(p0, p1, p2, lo, hi):
    # On nonnegative speeds, coefficient lower endpoints yield a valid pointwise
    # polynomial lower bound. Its concave cases require both endpoint tests.
    a, b, c = p2.lo, p1.lo, p0.lo
    divisor = 2.0 * interval(np.where(a > 0.0, a, 1.0))
    vertex = -interval(b) / divisor
    interior = Interval(np.clip(vertex.lo, lo, hi), np.clip(vertex.hi, lo, hi))

    def evaluate(x):
        return (interval(c) + interval(b) * x + interval(a) * x.square()).lo

    return np.minimum(np.minimum(evaluate(interval(lo)), evaluate(interval(hi))),
                      np.where(a > 0.0, evaluate(interior), np.inf))


def centered_polynomial_lower(A, B, g, h, hp, k, kp, weight, rho, mu, signs, threshold, x0, a0, xlo, xhi):
    phase_position, phase_acceleration = interval(x0), interval(a0)
    anchor = [gi + bi * phase_position + ai * phase_acceleration for gi, bi, ai in zip(g, B, A, strict=True)]
    shift = [2.0 * rho * ti + mu * di for ti, di in zip(anchor, signs, strict=True)]
    h0 = h + 3.0 * k * phase_position
    c0 = sum(wi * (rho * ti.square() + mu * di * ti) for wi, ti, di in zip(weight, anchor, signs, strict=True))
    c0 += h0 * phase_acceleration + (hp + kp * phase_position) * phase_position - threshold
    c1 = sum(wi * ti * bi for wi, ti, bi in zip(weight, shift, B, strict=True))
    c1 += 3.0 * k * phase_acceleration + hp + 2.0 * kp * phase_position
    c2 = rho * sum(wi * bi.square() for wi, bi in zip(weight, B, strict=True)) + kp
    d0 = sum(wi * ti * ai for wi, ti, ai in zip(weight, shift, A, strict=True)) + h0
    d1 = 2.0 * rho * sum(wi * ai * bi for wi, ai, bi in zip(weight, A, B, strict=True)) + 3.0 * k
    q, normal = safe_positive(rho * sum(wi * ai.square() for wi, ai in zip(weight, A, strict=True)))
    p0 = c0 - d0.square() / (4.0 * q)
    p1 = c1 - d0 * d1 / (2.0 * q)
    p2 = c2 - d1.square() / (4.0 * q)
    zero = np.zeros_like(x0)
    negative = minimum_lower_quadratic(p0, -p1, p2, zero, np.maximum(0.0, up(x0 - xlo)))
    positive = minimum_lower_quadratic(p0, p1, p2, zero, np.maximum(0.0, up(xhi - x0)))
    margin = np.minimum(negative, positive)
    return normal & (margin >= 0.0), (threshold + interval(np.maximum(0.0, margin))).lo


def cell_box(A, B, g, h, hp, k, kp, weight, fraction, threshold, xlo, xhi, centered):
    data = [np.column_stack([midpoint(item) for item in values]) for values in (A, B, g)]
    slopes, x0, a0 = worst_sign_slope(*data, midpoint(h), midpoint(hp), midpoint(k), midpoint(kp),
                                    np.asarray([float(midpoint(x)) for x in weight]), fraction, xlo, xhi)
    signs = [interval(row) for row in slopes.T]
    rho = decimal(fraction) / decimal("0.15")
    mu = 1.0 - decimal(fraction)
    scaled_h, scaled_k = h / rho, 3.0 * k / rho
    scaled_hp, scaled_kp = hp / rho, kp / rho
    shift = [gi + mu * di / (2.0 * rho) for gi, di in zip(g, signs, strict=True)]
    shift_loss = mu.square() / (4.0 * rho) * sum(w * d.square() for w, d in zip(weight, signs, strict=True))
    curvature = sum(w * ai.square() for w, ai in zip(weight, A, strict=True))
    cross_g = sum(w * ai * gi for w, ai, gi in zip(weight, A, shift, strict=True))
    cross_b = sum(w * ai * bi for w, ai, bi in zip(weight, A, B, strict=True))
    p0 = -scaled_h * cross_g - scaled_h.square() * 0.25 - curvature * (threshold + shift_loss) / rho
    p1 = curvature * scaled_hp - scaled_k * cross_g - scaled_h * cross_b - scaled_h * scaled_k * 0.5
    p2 = curvature * scaled_kp - scaled_k * cross_b - scaled_k.square() * 0.25
    for i, j in PAIRS:
        dg = A[i] * shift[j] - A[j] * shift[i]
        db = A[i] * B[j] - A[j] * B[i]
        factor = weight[i] * weight[j]
        p0 += factor * dg.square()
        p1 += 2.0 * factor * dg * db
        p2 += factor * db.square()
    low = minimum_lower_quadratic(p0, p1, p2, xlo, xhi)
    certified_normal = safe_positive(curvature)[1]
    bound = (threshold + rho * interval(np.maximum(0.0, low)) / interval(np.where(certified_normal, curvature.hi, 1.0))).lo
    valid = certified_normal & (low >= 0.0)
    if not centered:
        return valid, bound
    other_valid, other_value = centered_polynomial_lower(A, B, g, h, hp, k, kp, weight, rho, mu, signs, threshold, x0, a0, xlo, xhi)
    return valid | other_valid, np.maximum(np.where(valid, bound, -np.inf), np.where(other_valid, other_value, -np.inf))


def bound_cells(chart, stores, phases, fraction, threshold, max_speed_depth, centered):
    A, B, g, speed, _ = chart.terms(phases)
    h, hp = stores[0].terms(phases)
    k, kp = stores[1].terms(phases)
    weight = stores[0].weights
    sensitivity = np.maximum.reduce([abs_lower(x) for x in speed])
    denominator, regular = safe_positive(interval(sensitivity))
    xmax = (interval(2.0) / denominator).square().hi
    count = len(xmax)
    result = np.full(count, np.inf)
    open_count = np.zeros(count, dtype=np.int64)
    phase_indices, speed_indices = np.arange(count), np.zeros(count, dtype=np.int64)
    failed = 0
    for depth in range(max_speed_depth + 1):
        xtop = xmax[phase_indices]
        low = np.maximum(0.0, (interval(xtop) * (speed_indices / 2**depth)).lo)
        high = np.minimum(xtop, (interval(xtop) * ((speed_indices + 1) / 2**depth)).hi)
        select = lambda value: Interval(value.lo[phase_indices], value.hi[phase_indices])
        coeff = [[select(item) for item in values] for values in (A, B, g)]
        ok, value = cell_box(*coeff, *(select(item) for item in (h, hp, k, kp)), weight, fraction, threshold, low, high, centered)
        np.minimum.at(result, phase_indices[ok], value[ok])
        failed += int(np.sum(~ok))
        phase_indices, speed_indices = phase_indices[~ok], speed_indices[~ok]
        if len(phase_indices) == 0:
            break
        if depth == max_speed_depth:
            np.add.at(open_count, phase_indices, 1)
            break
        phase_indices = np.repeat(phase_indices, 2)
        speed_indices = np.c_[2 * speed_indices, 2 * speed_indices + 1].ravel()
    return regular & (open_count == 0), result, failed


def certify(chart, candidate, args):
    stores = [Storage(dict(order=candidate["order"], weights=candidate["weights"], coefficients=candidate[name]))
              for name in ("h_coefficients", "k_coefficients")]
    threshold, fraction = decimal(args.threshold), candidate["fraction"]
    pending = np.arange(2**args.start_depth, dtype=np.int64)
    accepted_sum, best, levels = 0, float("inf"), []
    digest = hashlib.sha256()
    for depth in range(args.start_depth, args.max_depth + 1):
        unresolved, accepted, speed_boxes_subdivided = [], 0, 0
        for start in range(0, len(pending), 512):
            indices = pending[start:start + 512]
            phases = Interval(indices / 2**depth, (indices + 1) / 2**depth) * TWO_PI
            speed_depth = args.speed_depth if depth >= args.speed_split_start_depth else 0
            ok, minimum, rejected = bound_cells(chart, stores, phases, fraction, threshold, speed_depth, args.centered)
            speed_boxes_subdivided += rejected
            unresolved.extend(indices[~ok].tolist())
            accepted += int(ok.sum())
            if ok.any():
                best = min(best, float(minimum[ok].min()))
                digest.update(np.array([depth, ok.sum()], dtype="<u8").tobytes())
                digest.update(np.asarray(indices[ok], dtype="<u8").tobytes())
        accepted_sum += accepted * 2**(args.max_depth - depth)
        levels.append(dict(depth=depth, accepted=accepted, open=len(unresolved), speed_boxes_not_immediately_proven=speed_boxes_subdivided))
        print(fraction, levels[-1], flush=True)
        if not unresolved or depth == args.max_depth:
            break
        indices = np.asarray(unresolved, dtype=np.int64)
        pending = np.c_[2 * indices, 2 * indices + 1].ravel()
    full = accepted_sum == 2**args.max_depth and not unresolved
    return dict(full_cover=full, fraction=fraction, true_source_cap_nm=RATING, threshold_nm=float(args.threshold),
                uniform_lower_bound_nm=best if full else None, levels=levels, coverage_digest=digest.hexdigest(),
                first_unresolved_turn_intervals=[[i / 2**depth, (i + 1) / 2**depth] for i in unresolved[:24]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "screen", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--fraction", type=float, required=True)
    parser.add_argument("--threshold", type=str, default="0.15003")
    parser.add_argument("--start-depth", type=int, default=8)
    parser.add_argument("--max-depth", type=int, default=21)
    parser.add_argument("--speed-split-start-depth", type=int, default=15)
    parser.add_argument("--speed-depth", type=int, default=3)
    parser.add_argument("--centered", action="store_true")
    args = parser.parse_args()
    if not 6 <= args.start_depth <= args.max_depth <= 24 or not 0 <= args.speed_depth <= 5 or float(args.threshold) <= RATING:
        parser.error("Use a complete bounded cover and a threshold above the source rating")
    rows = [json.loads(line) for line in args.screen.read_text(encoding="utf-8").splitlines() if line]
    candidate, = (row for row in rows if row["fraction"] == args.fraction and row["kinetic_order"] == 1)
    raw_urdf = args.urdf.read_bytes()
    if candidate["input_sha256"]["urdf"] != hashlib.sha256(raw_urdf).hexdigest():
        raise ValueError("The rounded proof must use the exact sampled source arm")
    chart = Chart(args.urdf, candidate["target_m"])
    result = certify(chart, candidate, args)
    result.update(source_urdf_sha256=hashlib.sha256(raw_urdf).hexdigest(), screen_sha256=hashlib.sha256(args.screen.read_bytes()).hexdigest(),
                  target_m=candidate["target_m"], storage_fourier_order=candidate["order"], squared_speed_order=1,
                  centered_lower_bound_enabled=args.centered)
    with args.output.open("x", encoding="utf-8") as output:
        output.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
