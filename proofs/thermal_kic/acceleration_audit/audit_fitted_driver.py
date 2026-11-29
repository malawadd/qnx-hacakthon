"""Round the static and moving fitted-driver comparison at two original circle nodes."""

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
from scipy.optimize import minimize_scalar

from certify_quadratic_bound import JOINT_LIMIT_COS_UPPER, Interval, TWO_PI, abs_lower, decimal, interval, reduced_trig
from kic_circle_interval import TimeJet, model_properties, planar_dynamics, polynomial_trig


TARGETS = (74, 43)
CORNER = {"nominal": (".0456", "1.839"), "favorable": (".0461", "1.830"), "adverse": (".0451", "1.848")}
DT = decimal(".001")
CAP, AMBIENT = 35.0, 25.0


def limits(value):
    return [float(value.lo), float(value.hi)]


def absolute(value):
    return Interval(abs_lower(value), value.absolute_upper())


def motor_max(values):
    return Interval(np.maximum.reduce([v.lo for v in values]), np.maximum.reduce([v.hi for v in values]))


def exact_target(index, stored):
    theta = TWO_PI * index / 128.0
    sin_t, cos_t = polynomial_trig(theta)
    actual = [decimal(".30") + decimal(".10") * cos_t, decimal("-.16"), decimal("-.40") + decimal(".10") * sin_t]
    if any(not (coordinate.lo <= value <= coordinate.hi) for coordinate, value in zip(actual, stored, strict=True)):
        raise ValueError(f"Archived target {index} disagrees with the exact released circle")
    return theta, actual


def stationary_torque(theta, phase, model):
    zero = interval(np.zeros_like(phase.lo))
    _, joint_cos, effort = planar_dynamics(theta, TimeJet(phase, zero, zero), model)
    return joint_cos, effort


def stationary_bracket(theta, model, tolerance_nm):
    coarse = np.arange(4096) * 2.0 * np.pi / 4096.0
    torques = stationary_torque(theta, interval(coarse), model)[1]
    costs = motor_max([absolute(t) for t in torques])
    index = int(np.argmin(costs.hi))
    seed = coarse[index]

    def objective(s):
        _, effort = stationary_torque(theta, interval(float(s) % (2.0 * np.pi)), model)
        return max(float(t.absolute_upper()) for t in effort)

    space = 2.0 * np.pi / len(coarse)
    fine = minimize_scalar(objective, bounds=(seed - space, seed + space), method="bounded", options={"xatol": 1e-13})
    chosen = float(min((seed, fine.x), key=objective) % (2.0 * np.pi))
    joint_cos, effort = stationary_torque(theta, interval(chosen), model)
    upper = max(float(t.absolute_upper()) for t in effort)
    if min(float(c.lo) for c in joint_cos) <= float(JOINT_LIMIT_COS_UPPER) or upper > 2.7:
        raise ValueError("The proposed static upper witness is not inside the source bounds")
    requested = upper - tolerance_nm
    pending = np.arange(2**8, dtype=np.int64)
    deepest, smallest_verified, results = 26, float("inf"), []
    digest = hashlib.sha256()
    for depth in range(8, deepest + 1):
        unresolved, good = [], 0
        for i in range(0, len(pending), 512):
            ids = pending[i:i + 512]
            phases = Interval(ids / 2**depth, (ids + 1) / 2**depth) * TWO_PI
            torques = stationary_torque(theta, phases, model)[1]
            local = motor_max([absolute(t) for t in torques]).lo
            safe = local >= requested
            accepted = ids[safe]
            unresolved.extend(ids[~safe].tolist())
            if len(accepted):
                good += len(accepted)
                smallest_verified = min(smallest_verified, float(local[safe].min()))
                digest.update(np.asarray([depth, len(accepted)], dtype="<u8").tobytes())
                digest.update(np.asarray(accepted, dtype="<u8").tobytes())
        results.append(dict(depth=depth, accepted=good, open=len(unresolved)))
        if not unresolved:
            break
        open_array = np.asarray(unresolved, dtype=np.int64)
        pending = np.c_[2 * open_array, 2 * open_array + 1].ravel()
    if unresolved:
        raise ArithmeticError("Unable to establish the requested static bracket on the complete chart")
    return Interval(smallest_verified, upper), dict(witness_phase_rad=chosen, witness_gravity_effort_nm=[limits(t) for t in effort],
                                                   cover=results, cover_digest=digest.hexdigest())


def fourier_jet(clock, coeff, milliseconds):
    degree = (len(coeff) - 1) // 2
    if not 1 <= degree <= 20 or len(coeff) != 1 + 2 * degree:
        raise ValueError("Expected a finite real Fourier coefficient vector")
    duration = interval(milliseconds) / 1000.0
    angle = TWO_PI * clock
    phase, speed, accel = decimal(coeff[0]), interval(np.zeros_like(clock.lo)), interval(np.zeros_like(clock.lo))
    for k, (co, si) in enumerate(zip(coeff[1:1 + degree], coeff[1 + degree:], strict=True), 1):
        cs, ss = decimal(co), decimal(si)
        s, c = reduced_trig(k * angle)
        omega = k * TWO_PI / duration
        component = cs * c + ss * s
        phase += component
        speed += omega * (-cs * s + ss * c)
        accel -= omega.square() * component
    return TimeJet(phase, speed, accel)


def tuple_mechanics(speed, joint_cos, effort):
    return (motor_max([absolute(v) for v in speed]),
            np.minimum.reduce([j.lo for j in joint_cos]), motor_max([absolute(e) for e in effort]))


def continuous_mechanics(theta, coeff, milliseconds, model):
    pending = np.arange(milliseconds, dtype=np.int64)
    levels, speed_hi, effort_hi, cos_lo = [], 0.0, 0.0, 1.0
    for depth in range(12):
        denominator = float(milliseconds * 2**depth)
        unresolved, proved_violation, accepted = [], 0, 0
        for start in range(0, len(pending), 512):
            ids = pending[start:start + 512]
            left, right = interval(ids) / denominator, interval(ids + 1) / denominator
            time = Interval(left.lo, right.hi)
            rat, cosine, tor = tuple_mechanics(*planar_dynamics(theta, fourier_jet(time, coeff, milliseconds), model))
            ok = (rat.hi <= 2.0) & (tor.hi <= 2.7) & (cosine >= JOINT_LIMIT_COS_UPPER)
            violation = (rat.lo > 2.0) | (tor.lo > 2.7)
            proved_violation += int(violation.sum())
            unresolved.extend(ids[~ok & ~violation].tolist())
            accepted += int(ok.sum())
            if ok.any():
                speed_hi = max(speed_hi, float(rat.hi[ok].max()))
                effort_hi = max(effort_hi, float(tor.hi[ok].max()))
                cos_lo = min(cos_lo, float(cosine[ok].min()))
        levels.append(dict(subdivision_depth=depth, accepted=accepted, open=len(unresolved), proved_violation_intervals=proved_violation))
        if proved_violation or not unresolved:
            break
        indices = np.asarray(unresolved, dtype=np.int64)
        pending = np.c_[2 * indices, 2 * indices + 1].ravel()
    return dict(full_cover=not unresolved and not proved_violation, proved_mechanical_violation=bool(proved_violation), levels=levels,
                verified_speed_upper_radps=speed_hi, verified_effort_upper_nm=effort_hi, verified_joint_angle_cosine_lower=cos_lo)


def thermal_periodic(effort, alpha, beta):
    factor, gain = 1.0 - decimal(alpha) * DT, decimal(beta) * DT
    lower = np.column_stack([absolute(x).lo for x in effort])
    upper = np.column_stack([absolute(x).hi for x in effort])
    forced = Interval(lower, upper) * gain
    carry, decay = interval(np.zeros(lower.shape[1])), interval(1.0)
    for a, b in zip(forced.lo, forced.hi, strict=True):
        carry = factor * carry + Interval(a, b)
        decay *= factor
    state = carry / (1.0 - decay)
    peak = state
    for a, b in zip(forced.lo, forced.hi, strict=True):
        state = factor * state + Interval(a, b)
        peak = Interval(np.maximum(peak.lo, state.lo), np.maximum(peak.hi, state.hi))
    return peak


def decay_steps(alpha, number):
    factor, acc = 1.0 - decimal(alpha) * DT, interval(1.0)
    while number:
        if number & 1:
            acc *= factor
        factor = factor.square()
        number //= 2
    return acc


def moving_report(theta, model, selected, static):
    coeff, period = selected["coefficients"], selected["period_s"]
    milliseconds = round(period * 1000.0)
    if milliseconds <= 0 or abs(period - milliseconds / 1000.0) > 1e-10:
        raise ValueError("The supplied waveform must retain its integer millisecond clock")
    ticks = interval(np.arange(milliseconds)) / float(milliseconds)
    speed, joint_cos, effort = planar_dynamics(theta, fourier_jet(ticks, coeff, milliseconds), model)
    motion = tuple_mechanics(speed, joint_cos, effort)
    heat = {name: thermal_periodic(effort, *pair) for name, pair in CORNER.items()}
    hottest = Interval(np.max(heat["adverse"].lo), np.max(heat["adverse"].hi))
    cool_alpha, cool_beta = map(decimal, CORNER["favorable"])
    favorable = static * (cool_beta / cool_alpha)
    necessary_window = (CAP - hottest) - (CAP - interval(favorable.hi))
    assured_window = (CAP - hottest) - (CAP - interval(favorable.lo))
    return dict(period_s=milliseconds / 1000.0, coefficients=coeff,
                source_candidate=selected, sampled_speed_peak_bracket_radps=[float(motion[0].lo.max()), float(motion[0].hi.max())],
                sampled_effort_peak_bracket_nm=[float(motion[2].lo.max()), float(motion[2].hi.max())],
                sampled_joint_angle_cosine_lower=float(motion[1].min()), mechanical_continuous=continuous_mechanics(theta, coeff, milliseconds, model),
                thermal_peak_intervals_c={name: np.c_[(AMBIENT + hot).lo, (AMBIENT + hot).hi].tolist() for name, hot in heat.items()},
                ambient_threshold_to_exclude_static_c=limits(CAP - favorable),
                ambient_ceiling_to_admit_moving_adverse_c=limits(CAP - hottest),
                verified_common_ambient_window_width_c=float(assured_window.lo),
                possible_common_ambient_window_width_upper_c=float(necessary_window.hi))


def choose_waves(path, index):
    rows = [json.loads(line) for line in path.read_bytes().splitlines() if line]
    eligible = [r for r in rows if r["index"] == index and r.get("mechanically_admissible", True)]
    if not eligible:
        return []
    key = lambda r: max(r["hottest_parameter_corner_c"])
    first = min(eligible, key=key)
    converged = [row for row in eligible if row.get("solver_success", row.get("optimizer_success", False))]
    best_converged = min(converged, key=key) if converged else None
    result = [("lowest_adverse_peak", first)]
    if best_converged is not None and best_converged != first:
        result.append(("lowest_adverse_peak_with_converged_optimizer", best_converged))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "circle", "stationary", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--waveforms", type=Path, action="append", required=True)
    parser.add_argument("--nodes", type=int, nargs="+", choices=(73, 74, 43), default=TARGETS)
    parser.add_argument("--retime-failed-mechanics", action="store_true")
    args = parser.parse_args()
    original = json.loads(args.circle.read_bytes())["periodic_nodes"]
    previous = json.loads(args.stationary.read_bytes())["rows"]
    if len(original) != len(previous) or len(original) != 128:
        raise ValueError("The original 128-node frozen geometry is required")
    model, output = model_properties(args.urdf), []
    for index in args.nodes:
        target = original[index]["target_m"]
        if previous[index]["index"] != index or previous[index]["target_m"] != target:
            raise ValueError("Nominal and stationary geometry must be identical")
        theta, physical_target = exact_target(index, target)
        bound, proof = stationary_bracket(theta, model, 1e-6)
        equilibrium = {name: AMBIENT + bound * (decimal(beta) / decimal(alpha)) for name, (alpha, beta) in CORNER.items()}
        hot_alpha, hot_beta = CORNER["adverse"]
        cold_60 = AMBIENT + interval(bound.hi) * (decimal(hot_beta) / decimal(hot_alpha)) * (1.0 - decay_steps(hot_alpha, 60_000))
        motion = []
        for path in args.waveforms:
            for label, selected in choose_waves(path, index):
                exact = moving_report(theta, model, selected, bound)
                attempts = []
                if args.retime_failed_mechanics and not exact["mechanical_continuous"]["full_cover"]:
                    original_ms = round(selected["period_s"] * 1000.0)
                    for step in (1, 2, 4):
                        recomputed = moving_report(theta, model, dict(selected, period_s=(original_ms + step) / 1000.0), bound)
                        recomputed.pop("source_candidate")
                        attempts.append(dict(applied_period_increase_ms=step, **recomputed))
                        if recomputed["mechanical_continuous"]["full_cover"]:
                            break
                motion.append(dict(input=path.name, candidate_selection=label, retimed_attempts=attempts, **exact))
        output.append(dict(index=index, target_m=target, exact_analytic_target_m=[limits(x) for x in physical_target],
                           previous_static_temperature_bracket_c=previous[index]["static_temperature_bracket_c"],
                           static_minimax_effort_bracket_nm=limits(bound), static_cover=proof,
                           static_equilibrium_intervals_c={name: limits(x) for name, x in equilibrium.items()},
                           static_exact_tip_witness_adverse_ambient_start_upper_c_at_60s=float(cold_60.hi), movement=motion))
        print(index, limits(equilibrium["favorable"]), [m["thermal_peak_intervals_c"]["adverse"] for m in motion], flush=True)
    inputs = (args.urdf, args.circle, args.stationary, *args.waveforms)
    result = dict(input_sha256={path.name: hashlib.sha256(path.read_bytes()).hexdigest() for path in inputs},
                  modeled_ambient_c=AMBIENT, physical_model_limit_c=CAP, reported_calibration_rmse_c=1.03,
                  accepted_thermal_coefficients=CORNER, nodes=output)
    with args.output.open("x", encoding="utf-8") as file:
        file.write(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
