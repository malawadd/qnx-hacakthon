"""Screen the full fitted driver circle with an equilibrium matched square loss."""

import argparse
from decimal import Decimal
import hashlib
import json
import os
from pathlib import Path
import sys

for setting in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS"):
    os.environ[setting] = "1"

import numpy as np

from certify_quadratic_bound import Chart, certify

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from quadratic_bound import Plant, optimize_bound, path


RATING = {
    "nominal": Decimal("10") * Decimal(".0456") / Decimal("1.839"),
    "favorable": Decimal("10") * Decimal(".0461") / Decimal("1.830"),
    "adverse": Decimal("10") * Decimal(".0451") / Decimal("1.848"),
}


def lines(source):
    return [json.loads(line) for line in source.splitlines() if line]


def screen(args, source, urdf):
    nodes = lines(source)
    if len(nodes) != 128 or any(row["index"] != i for i, row in enumerate(nodes)):
        raise ValueError("The complete released 128-node sequence is required")
    plant = Plant(urdf)
    for row in nodes:
        target = row["target_m"]
        lower, upper = row["static_best_nm"]
        static = {corner: dict(complete_static_exclusion=lower > float(r), explicit_static_witness_passes=upper <= float(r))
                  for corner, r in RATING.items()}
        outcome = dict(index=row["index"], target_m=target, static_best_effort_bracket_nm=[lower, upper],
                       fitted_square_generalized_rms_rating_nm={k: float(v) for k, v in RATING.items()},
                       matched_static_temperature_corners=static, previous_frozen_sinusoid_nominal_square_peak_c=max(row["matched_square_c"]),
                       input_urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(), quadratic_candidate=None)
        if static["nominal"]["complete_static_exclusion"]:
            train, validation = (path(plant, np.asarray(target), n) for n in (args.train, args.validation))
            result = optimize_bound(train, validation, args.order, args)
            outcome["quadratic_candidate"] = result
            print(row["index"], result["equivalent_rms_nm"], flush=True)
        yield outcome


def verify(args, source, urdf):
    fingerprint = hashlib.sha256(urdf.read_bytes()).hexdigest()
    for row in lines(source):
        if row["input_urdf_sha256"] != fingerprint:
            raise ValueError("A cycle screen from a different URDF cannot be verified")
        candidate = row["quadratic_candidate"]
        if candidate is None:
            yield dict(index=row["index"], target_m=row["target_m"], classification="not_nominated_static_exclusion", proof_attempts=[])
            continue
        chart = Chart(urdf, row["target_m"])
        points = candidate["validation_sampled_min_nm2"]
        attempts = []
        proven = None
        if points > float(RATING["nominal"]**2):
            for corner in ("favorable", "nominal"):
                cap = RATING[corner]**2
                gap = Decimal(str(points)) - cap
                if gap <= 0:
                    continue
                threshold = cap + min(gap / 5, Decimal(".000002"))
                proof = certify(chart, candidate, str(threshold), args.start_depth, args.max_depth)
                attempts.append(dict(calibration_corner=corner, rounded_cap_gap_nm2=float(threshold - cap), **proof))
                if proof["certified_full_cover"]:
                    proven = corner
                    break
        print(row["index"], proven or "no complete proof", flush=True)
        yield dict(index=row["index"], target_m=row["target_m"],
                   classification="indefinite_excluded" if proven else "unresolved",
                   most_generous_proven_corner=proven, proof_attempts=attempts,
                   sampled_equivalent_rms_nm=candidate["equivalent_rms_nm"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    for mode in ("screen", "verify"):
        sub = modes.add_parser(mode)
        for name in ("input", "urdf", "output"):
            sub.add_argument(f"--{name}", type=Path, required=True)
    modes.choices["screen"].add_argument("--train", type=int, default=128)
    modes.choices["screen"].add_argument("--validation", type=int, default=4096)
    modes.choices["screen"].add_argument("--order", type=int, default=4)
    modes.choices["screen"].add_argument("--iterations", type=int, default=20)
    modes.choices["verify"].add_argument("--start-depth", type=int, default=8)
    modes.choices["verify"].add_argument("--max-depth", type=int, default=17)
    args = parser.parse_args()
    raw = args.input.read_bytes()
    evaluator = screen if args.mode == "screen" else verify
    with args.output.open("x", encoding="utf-8") as file:
        for row in evaluator(args, raw, args.urdf):
            row["raw_input_sha256"] = hashlib.sha256(raw).hexdigest()
            print(json.dumps(row, allow_nan=False), file=file, flush=True)


if __name__ == "__main__":
    main()
