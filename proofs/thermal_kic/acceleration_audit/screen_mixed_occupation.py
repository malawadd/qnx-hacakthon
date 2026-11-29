"""Pair candidate mixed-loss bounds with their finite kinetic occupation LPs."""

import argparse
import hashlib
from itertools import combinations, product
import json
import os
from pathlib import Path
import sys

for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[variable] = "1"

import numpy as np
from scipy.optimize import linprog

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from mixed_heating import RATING, worst as linear_storage_worst
from quadratic_bound import Plant, basis, path


SIGNS = np.asarray(list(product((-1.0, 1.0), repeat=3)))
TOLERANCE = 1e-9
MIN_WEIGHT = 1e-8
SOLVER_OPTIONS = {"dual_feasibility_tolerance": TOLERANCE, "primal_feasibility_tolerance": TOLERANCE}


def quotient(numerator, denominator):
    return np.divide(numerator, denominator, out=np.full_like(numerator, np.nan), where=np.abs(denominator) > 1e-20)


def separate(row, h, hp, k, kp, weights, fraction):
    """Numerically minimize over |phase speed| and acceleration at every phase."""
    A, B, G, cap = (row[name] for name in ("A", "B", "g", "cap"))
    rho = fraction / RATING
    Haa = 2.0 * rho * ((A * A) @ weights)
    Hax = 2.0 * rho * ((A * B) @ weights) + 3.0 * k
    Hxx = 2.0 * rho * ((B * B) @ weights) + 2.0 * kp
    ga = 2.0 * rho * ((A * G) @ weights) + h
    gx = 2.0 * rho * ((B * G) @ weights) + hp
    best = np.full(len(h), np.inf)
    best_x, best_a = np.zeros_like(h), np.zeros_like(h)

    def consider(a, x):
        nonlocal best, best_x, best_a
        valid = np.isfinite(a) & np.isfinite(x) & (x >= -1e-9) & (x <= cap + 1e-9)
        x = np.where(valid, np.clip(x, 0.0, cap), 0.0)
        a = np.where(valid, a, 0.0)
        torque = A * a[:, None] + B * x[:, None] + G
        cost = (rho * torque**2 + (1.0 - fraction) * np.abs(torque)) @ weights
        total = cost + (h + 3.0 * k * x) * a + (hp + kp * x) * x
        better = valid & (total < best)
        best, best_x, best_a = (np.where(better, now, old) for now, old in zip((total, x, a), (best, best_x, best_a), strict=True))

    zero, one = np.zeros_like(h), np.ones_like(h)
    faces = list(zip(A.T, B.T, G.T, strict=True)) + [(zero, one, zero), (zero, one, -cap)]
    for (p, q, c), (j, l, d) in combinations(faces, 2):
        determinant = p * l - j * q
        consider(quotient(q * d - l * c, determinant), quotient(j * c - p * d, determinant))
    determinant = Haa * Hxx - Hax**2
    normals = [(-c * p, -c * q, p * p + q * q, p, q) for p, q, c in faces]
    for signs in SIGNS:
        linear = weights * signs * (1.0 - fraction)
        E, F = ga + A @ linear, gx + B @ linear
        consider(quotient(Hax * F - Hxx * E, determinant), quotient(Hax * E - Haa * F, determinant))
        for a0, x0, norm, p, q in normals:
            a, x = quotient(a0, norm), quotient(x0, norm)
            curvature = Haa * q * q - 2.0 * Hax * q * p + Hxx * p * p
            step = quotient(p * (Hax * a + Hxx * x + F) - q * (Haa * a + Hax * x + E), curvature)
            consider(a + q * step, x - p * step)
    if not np.isfinite(best).all():
        raise ArithmeticError("A phase had no finite objective candidate")
    return best, best_x, best_a


def blocks(row, F, D, idx, x, a, fraction, kinetic_order):
    torque = row["A"][idx] * a[:, None] + row["B"][idx] * x[:, None] + row["g"][idx]
    heat = (1.0 - fraction) * np.abs(torque) + fraction / RATING * torque**2
    generators = [(D[idx] * x[:, None] + F[idx] * a[:, None])]
    if kinetic_order:
        generators.append(D[idx] * x[:, None]**2 + 3.0 * F[idx] * (x * a)[:, None])
    return np.c_[heat, *generators], np.c_[row["s"][idx], x, a, torque]


def finite_primal(columns, atoms):
    size = len(columns)
    normalize_and_invariants = np.vstack((np.ones(size), columns[:, 3:].T))
    stationary = np.r_[1.0, np.zeros(columns.shape[1] - 3)]
    # The small positive margins on lambda in the legacy dual contribute the
    # fixed term below. The unadjusted all-motor maximum is also reported.
    objective = np.r_[MIN_WEIGHT * columns[:, :3].sum(axis=1), 1.0 - 3 * MIN_WEIGHT]
    constraints = np.c_[columns[:, :3].T, -np.ones(3)]
    arguments = dict(A_ub=constraints, b_ub=np.zeros(3), A_eq=np.c_[normalize_and_invariants, np.zeros(len(stationary))],
                     b_eq=stationary, bounds=[(0.0, None)] * size + [(None, None)], options=SOLVER_OPTIONS)
    primal = linprog(objective, method="highs", **arguments)
    solver, initial_failure = "highs", None
    if not primal.success:
        initial_failure = primal.message
        solver = "highs-ipm"
        primal = linprog(objective, method=solver, **arguments)
    if not primal.success:
        raise RuntimeError(primal.message)
    mass = primal.x[:-1]
    support = np.flatnonzero(mass > 0.0)
    error = normalize_and_invariants @ mass - stationary
    heat = columns[:, :3].T @ mass
    return dict(objective_nm=float(primal.fun), maximum_motor_mean_nm=float(heat.max()), mean_motor_heat_nm=heat.tolist(),
                primal_solver=solver, initial_solver_failure=initial_failure,
                mass_normalization_error=abs(float(error[0])), max_generator_mean_error=float(np.max(np.abs(error[1:]))),
                normalized_torque_support_outside_original_2p7_nm=float(mass[np.max(np.abs(atoms[:, 3:]), axis=1) > 2.7].sum()),
                support_columns=["mass", "phase_rad", "speed_squared", "acceleration", "torque_1_nm", "torque_2_nm", "torque_3_nm"],
                support=np.c_[mass[support], atoms[support]].tolist())


def optimize(train, validation, args, fraction, kinetic_order, prior):
    F, D = basis(train["s"], args.order)
    Fs, Ds = basis(validation["s"], args.order)
    count = F.shape[1]
    initial = np.arange(len(F))
    cuts = [blocks(train, F, D, initial, train["cap"] * x, np.full(len(F), a), fraction, kinetic_order)
            for x, a in product((0.0, 0.5, 1.0), (-20.0, 0.0, 20.0))]
    search, Fx, Dx = train, F, D
    if prior is not None:
        if prior["fraction"] != fraction or prior["kinetic_order"] != kinetic_order or prior["order"] != args.order:
            raise ValueError("The dense refinement must keep its original fraction and storage family")
        search, Fx, Dx = validation, Fs, Ds
        support = np.asarray(prior["paired_finite_primal"]["support"])
        idx = np.rint(support[:, 1] * len(Fx) / (2.0 * np.pi)).astype(int)
        if np.max(np.abs(search["s"][idx] - support[:, 1])) > 1e-12:
            raise ValueError("The paired finite support must align with the interlaced phase grid")
        cuts.append(blocks(search, Fx, Dx, idx, support[:, 2], support[:, 3], fraction, kinetic_order))
        h0, k0, weights0 = (np.asarray(prior[column]) for column in ("h_coefficients", "k_coefficients", "weights"))
        values, x0, a0 = separate(search, Fx @ h0, Dx @ h0, Fx @ k0, Dx @ k0, weights0, fraction)
        idx = np.argsort(values)[:192]
        cuts.append(blocks(search, Fx, Dx, idx, x0[idx], a0[idx], fraction, kinetic_order))
    eq = np.r_[np.ones(3), np.zeros(count * (kinetic_order + 1) + 1)][None, :]
    objective = np.zeros(eq.size)
    objective[-1] = -1.0
    h_bounds = [(None, None)] * (count * (kinetic_order + 1))
    trace, best = [], None
    for exchange in range(args.iterations):
        columns = np.concatenate([block[0] for block in cuts])
        lp = linprog(objective, A_ub=np.c_[-columns, np.ones(len(columns))], b_ub=np.zeros(len(columns)),
                     A_eq=eq, b_eq=[1.0], bounds=[(MIN_WEIGHT, 1.0)] * 3 + h_bounds + [(None, None)],
                     method=args.dual_solver, options=SOLVER_OPTIONS)
        if not lp.success:
            raise RuntimeError(lp.message)
        weights, h, estimate = lp.x[:3], lp.x[3:3 + count], float(lp.x[-1])
        k = lp.x[3 + count:-1] if kinetic_order else np.zeros(count)
        value, x, a = separate(search, Fx @ h, Dx @ h, Fx @ k, Dx @ k, weights, fraction)
        low = float(value.min())
        trace.append(dict(exchange=exchange, constraint_count=len(columns), finite_dual_nm=estimate, train_worst_nm=low))
        if exchange % 10 == 0:
            print(f"f={fraction}, squared-speed order={kinetic_order}, exchange={exchange}, gap={estimate - low:.3e}", flush=True)
        if best is None or low > best[0]:
            best = (low, weights.copy(), h.copy(), k.copy())
        if exchange == args.iterations - 1 or estimate - low < 1e-8:
            break
        violated = np.flatnonzero(value < estimate - 1e-9)
        keep = violated[np.argsort(value[violated])[:192]]
        cuts.append(blocks(search, Fx, Dx, keep, x[keep], a[keep], fraction, kinetic_order))
    primal = finite_primal(columns, np.concatenate([block[1] for block in cuts]))
    if abs(primal["objective_nm"] - estimate) > 2e-8:
        raise ArithmeticError("The independently solved finite primal and dual must agree")
    _, weights, h, k = best
    vals, xx, aa = separate(validation, Fs @ h, Ds @ h, Fs @ k, Ds @ k, weights, fraction)
    legacy_error = None
    if not kinetic_order:
        legacy = linear_storage_worst(validation, Fs, Ds, weights, h, fraction)[0]
        legacy_error = float(np.max(abs(vals - legacy)))
        if legacy_error > 1e-10:
            raise ArithmeticError("The h-only objective did not reproduce the original enumerator")
    worst = int(vals.argmin())
    return dict(fraction=fraction, kinetic_order=kinetic_order, order=args.order, weights=weights.tolist(),
                h_coefficients=h.tolist(), k_coefficients=k.tolist(), best_sampled_bound_nm=float(vals[worst]),
                validation_worst_point=[float(validation["s"][worst]), float(xx[worst]), float(aa[worst])],
                legacy_validation_max_objective_difference_nm=legacy_error, validation_phase_points=len(vals), separation_phase_points=len(Fx),
                paired_finite_primal=primal, exchanges=trace)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "witness", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--training", type=int, default=1024)
    parser.add_argument("--validation", type=int, default=24576)
    parser.add_argument("--iterations", type=int, default=65)
    parser.add_argument("--order", type=int, default=12)
    parser.add_argument("--fractions", type=float, nargs="+", default=(0.40, 0.50))
    parser.add_argument("--kinetic-orders", type=int, choices=(0, 1), nargs="+", default=(0, 1))
    parser.add_argument("--dual-solver", choices=("highs", "highs-ipm"), default="highs")
    parser.add_argument("--refine-from", type=Path)
    args = parser.parse_args()
    witness = json.loads(args.witness.read_bytes())
    target = np.asarray(witness["target_m"])
    plant = Plant(args.urdf)
    train, validate = (path(plant, target, n) for n in (args.training, args.validation))
    fingerprints = {name: hashlib.sha256(getattr(args, name).read_bytes()).hexdigest() for name in ("urdf", "witness")}
    prior = None
    if args.refine_from:
        raw = args.refine_from.read_bytes()
        prior = json.loads(raw)
        if prior["input_sha256"] != fingerprints or prior["target_m"] != witness["target_m"]:
            raise ValueError("The dense refinement must use the frozen inputs and target")
        fingerprints["prior_screen"] = hashlib.sha256(raw).hexdigest()
    with args.output.open("x", encoding="utf-8") as output:
        for fraction, order in product(args.fractions, args.kinetic_orders):
            if not 0.0 < fraction <= 1.0:
                raise ValueError("positive torque curvature required")
            result = optimize(train, validate, args, fraction, order, prior)
            result.update(input_sha256=fingerprints, target_m=witness["target_m"], largest_geometry_error_m=validate["closure"],
                          numerical_screen_only=True, dual_solver=args.dual_solver)
            print(json.dumps(result, allow_nan=False), file=output, flush=True)
            print(f"f={fraction}, storage velocity degree={1 + order * 2}, sampled lower={result['best_sampled_bound_nm']:.9f}, "
                  f"sampled primal={result['paired_finite_primal']['maximum_motor_mean_nm']:.9f}", flush=True)


if __name__ == "__main__":
    main()
