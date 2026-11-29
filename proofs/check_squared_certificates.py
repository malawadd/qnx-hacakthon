"""Audit the units, coverage arithmetic and node accounting of the square-loss certificates."""

import argparse
from collections import Counter
from decimal import Decimal
from fractions import Fraction
from hashlib import sha256
import json
from pathlib import Path


def require(condition, error):
    if not condition:
        raise ValueError(error)


def dyadic_cover(levels, admitted_key, retained_key):
    cover = Fraction()
    previous_depth = levels[0]["depth"] - 1
    pending = 2 ** previous_depth
    for row in levels:
        depth = row["depth"]
        admitted, retained = row[admitted_key], row[retained_key]
        require(depth == previous_depth + 1 and admitted >= 0 and retained >= 0 and admitted + retained == 2 * pending,
                "A phase subdivision is missing or double-counted")
        cover += Fraction(admitted, 2 ** depth)
        previous_depth, pending = depth, retained
    require(cover == 1 and pending == 0, "Phase coverage has unresolved cells")
    return {"phase_coverage_fraction": str(cover), "max_observed_depth": previous_depth,
            "accepted_phase_cells": sum(row[admitted_key] for row in levels), "unresolved_phase_cells": pending}


def reader(folder, name, hashes):
    raw = (folder / name).read_bytes()
    hashes[name] = sha256(raw).hexdigest()
    return raw


def rows(raw):
    return {item["index"]: item for item in (json.loads(line, parse_float=Decimal) for line in raw.splitlines())}


def ratings(rate_alpha, rate_beta, allow):
    return Decimal(allow) * Decimal(rate_alpha) / Decimal(rate_beta)


def audit_node_43(read, hashes, urdf_hash, target, nominal, favorable, stronger=False):
    selected = "square43-trust-selected-v1.jsonl"
    journal = "square43-trust-12-v1.jsonl"
    proof_name = "square43-trust-stronger-certificate-v1.json" if stronger else "square43-trust-certificate-v1.json"
    proof = json.loads(read(proof_name), parse_float=Decimal)
    candidate, = (json.loads(line, parse_float=Decimal) for line in read(selected).splitlines())
    frozen = [json.loads(line, parse_float=Decimal) for line in read(journal).splitlines()]
    raw_target = json.loads(read("target-43.json"), parse_float=Decimal)
    require(raw_target == {"index": 43, "target_m": target} and proof["target_m"] == candidate["target_m"] == target,
            "Node 43 candidate, exact target and original inventory disagree")
    require(proof["screen_sha256"] == hashes[selected]
            and candidate["parent_journal_sha256"] == hashes[journal]
            and proof["source_urdf_sha256"] == candidate["input_sha256"]["urdf"] == urdf_hash,
            "Node 43 inputs disagree with the independently hashed evidence")
    require({key: value for key, value in candidate.items() if key != "parent_journal_sha256"}
            == max(frozen, key=lambda row: row["best_sampled_bound_nm"]),
            "The selected Node 43 row is not the frozen best journal candidate")
    require(candidate["fraction"] == proof["fraction"] == 1 and candidate["order"] == proof["storage_fourier_order"] == 12
            and candidate["kinetic_order"] == proof["squared_speed_order"] == 1
            and proof["centered_lower_bound_enabled"] and proof["full_cover"] and not proof["first_unresolved_turn_intervals"]
            and min(candidate["weights"]) > 0 and len(candidate["weights"]) == 3
            and len(candidate["h_coefficients"]) == len(candidate["k_coefficients"]) == 25,
            "Node 43 does not have a valid full-coverage cubic storage witness")
    require(all(level["speed_boxes_not_immediately_proven"] >= level["open"] for level in proof["levels"])
            and proof["levels"][-1]["speed_boxes_not_immediately_proven"] == 0,
            "Node 43 reports outstanding admissible speed boxes at its final phase level")
    cover = dyadic_cover(proof["levels"], "accepted", "open")
    scale = proof["true_source_cap_nm"]
    lower = scale * proof["uniform_lower_bound_nm"]
    threshold = scale * proof["threshold_nm"]
    expected_normalized = Decimal(".4106") if stronger else Decimal(".4099")
    require(scale == Decimal(".15") and proof["threshold_nm"] == expected_normalized
            and nominal ** 2 < threshold <= lower < favorable ** 2,
            "Node 43 threshold and directed lower bound must exceed the correct nominal squared cap")
    return {**cover, "target_index": 43, "target_m_exact_decimal": list(map(str, target)),
            "source_urdf_sha256": urdf_hash, "selected_candidate_sha256": hashes[selected],
            "directed_certificate_sha256": hashes[proof_name],
            "parent_candidate_journal_sha256": hashes[journal], "directed_phase_cover_sha256": proof["coverage_digest"],
            "squared_torque_lower_nm2": str(lower), "squared_torque_threshold_nm2": str(threshold),
            "converted_rms_bound_nm": str(lower.sqrt()), "nominal_matched_cap_rms_nm": str(nominal),
            "gap_nm": str(lower.sqrt() - nominal)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--node-43", action="store_true")
    parser.add_argument("--stronger-node-43", action="store_true")
    args = parser.parse_args()
    hashes = {}

    def read(name):
        return reader(args.evidence, name, hashes)

    circle_name = "fitted-square-circle-screen-v1.jsonl"
    circle = rows(read(circle_name))
    low_order = rows(read("fitted-square-circle-verify-v1.jsonl"))
    require(sorted(circle) == list(range(128)) and low_order.keys() == circle.keys(), "The circle inventory changed")
    require(all(item["raw_input_sha256"] == hashes[circle_name] for item in low_order.values()), "Circle input hash changed")
    nominated = {idx for idx, item in circle.items()
                 if item["matched_static_temperature_corners"]["nominal"]["complete_static_exclusion"]}
    counts = Counter(low_order[idx]["classification"] for idx in nominated)
    require(len(nominated) == 32 and counts == {"indefinite_excluded": 30, "unresolved": 2},
            "The low-order nominated-case accounting changed")
    remaining_before_refinement = sorted(idx for idx in nominated if low_order[idx]["classification"] == "unresolved")

    order8_name = "fitted-square-circle-order8-v1.jsonl"
    order8 = rows(read(order8_name))
    fine = rows(read("fitted-square-circle-order8-fine-verify-v1.jsonl"))
    ref73 = fine[73]
    require(ref73["raw_input_sha256"] == hashes[order8_name] and ref73["target_m"] == order8[73]["target_m"] == circle[73]["target_m"],
            "The node 73 refinement does not bind its registered input and target")
    proof73, = (row for row in ref73["proof_attempts"] if row["calibration_corner"] == "favorable")
    require(proof73["certified_full_cover"] and proof73["covered_integer_units"] == proof73["complete_cover_units"]
            and proof73["unresolved_leaf_count"] == 0 and not proof73["first_unresolved_intervals"]
            and proof73["minimum_positive_weighted_acceleration_curvature"] > 0
            and proof73["minimum_lower_bound_on_max_joint_sensitivity"] > 0
            and proof73["complete_principal_joint_chart_within_released_limits"], "Node 73 lacks a regular complete cover")
    cover73 = dyadic_cover(proof73["dyadic_depths"], "admitted", "retained_for_refinement")
    favorable = ratings(".0461", "1.830", "10")
    rms73 = proof73["uniform_dual_lower_bound_nm2"].sqrt()
    reported73 = proof73["uniform_equivalent_rms_lower_nm"]
    require(favorable < reported73 <= rms73 and abs(rms73 - reported73) < Decimal("1e-14"),
            "Node 73 RMS or favorable threshold has inconsistent units")

    cubic_name = "square-cubic-74-v1.jsonl"
    read(cubic_name)
    proof74 = json.loads(read("square-cubic-74-certificate-v1.json"), parse_float=Decimal)
    urdf_hash = sha256(args.urdf.read_bytes()).hexdigest()
    require(proof74["full_cover"] and proof74["fraction"] == 1 and not proof74["first_unresolved_turn_intervals"]
            and proof74["screen_sha256"] == hashes[cubic_name] and proof74["target_m"] == circle[74]["target_m"]
            and proof74["source_urdf_sha256"] == urdf_hash,
            "Node 74 certificate does not match the frozen target, loss or source")
    cover74 = dyadic_cover(proof74["levels"], "accepted", "open")
    scale = proof74["true_source_cap_nm"]
    require(scale == Decimal(".15"), "Unexpected old torque normalization")
    nominal = ratings(".0456", "1.839", "10")
    lower_nm2 = scale * proof74["uniform_lower_bound_nm"]
    rms74 = lower_nm2.sqrt()
    require(nominal < rms74 < favorable and scale * proof74["threshold_nm"] > nominal ** 2,
            "Node 74 is expected to exclude the nominal matched loss")
    require(remaining_before_refinement == [43, 74] and fine[43]["classification"] == "unresolved",
            "The outstanding circle cases changed")
    artifact = {
        "scope": "Arithmetic, source commitments and dyadic cover audit of matched-equilibrium squared torque heating",
        "source_sha256": hashes,
        "circle": {"source_nodes": len(circle), "nominal_static_exclusion_nominations": len(nominated),
                   "initial_nominal_dynamic_exclusions": counts["indefinite_excluded"],
                   "nominal_exclusions_after_node_74": 31, "remaining_unresolved_nodes": [43]},
        "node_73": {**cover73, "source_cover_integer_units": proof73["complete_cover_units"],
                    "squared_torque_lower_nm2": str(proof73["uniform_dual_lower_bound_nm2"]),
                    "rms_lower_nm": str(reported73), "favorable_matched_cap_rms_nm": str(favorable),
                    "gap_nm": str(reported73 - favorable)},
        "node_74": {**cover74, "old_loss_normalization_nm": str(scale),
                    "old_normalized_lower_bound_nm": str(proof74["uniform_lower_bound_nm"]),
                    "squared_torque_lower_nm2": str(lower_nm2),
                    "converted_rms_bound_nm": str(rms74), "nominal_matched_cap_rms_nm": str(nominal),
                    "gap_nm": str(rms74 - nominal)},
    }
    if args.node_43 or args.stronger_node_43:
        verified_low_order = {}
        for idx in sorted(nominated - {43, 74}):
            item = low_order[idx]
            best_corner = item["most_generous_proven_corner"]
            attempt, = (row for row in item["proof_attempts"] if row["calibration_corner"] == best_corner)
            corner_cap = {"nominal": nominal, "favorable": favorable}[best_corner]
            require(item["target_m"] == circle[idx]["target_m"] and attempt["certified_full_cover"]
                    and attempt["complete_cover_units"] == attempt["covered_integer_units"]
                    and attempt["unresolved_leaf_count"] == 0 and not attempt["first_unresolved_intervals"]
                    and attempt["minimum_lower_bound_on_max_joint_sensitivity"] > 0
                    and attempt["minimum_positive_weighted_acceleration_curvature"] > 0
                    and attempt["uniform_dual_lower_bound_nm2"] > corner_cap ** 2,
                    f"Low-order nominal node {idx} lacks a regular certified cover above the squared cap")
            cover = dyadic_cover(attempt["dyadic_depths"], "admitted", "retained_for_refinement")
            verified_low_order[str(idx)] = {**cover, "covered_calibration_corner": best_corner}
        artifact["node_43"] = audit_node_43(read, hashes, urdf_hash, circle[43]["target_m"], nominal, favorable,
                                            stronger=args.stronger_node_43)
        artifact["circle"].update(nominal_exclusions_after_node_43=len(verified_low_order) + 2,
                                  remaining_unresolved_nodes=[], low_order_exclusion_covers=verified_low_order,
                                  verified_nominal_exclusion_indices=sorted(nominated))
        print("Node 43 nominal gap in Nm", artifact["node_43"]["gap_nm"], flush=True)
    with args.output.open("x", encoding="utf-8") as file:
        json.dump(artifact, file, indent=2)
        file.write("\n")
    print("Node 73 favorable gap in Nm", reported73 - favorable, flush=True)
    print("Node 74 nominal gap in Nm", rms74 - nominal, flush=True)


if __name__ == "__main__":
    main()
