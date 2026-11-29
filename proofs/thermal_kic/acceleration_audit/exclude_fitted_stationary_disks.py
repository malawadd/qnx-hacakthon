"""Exclude stationary holds within declared Cartesian tolerances under the cool fitted corner."""

import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from static_interval_check import constants, exclusion, iv


DISKS = {73: ".0035", 74: ".00025"}


def tile_excludes(geometry, target, cap):
    pending = [(-4.0, 4.0, -4.0, 4.0, 0)]
    reasons, checked = Counter(), 0
    while pending:
        a, b, c, d, depth = pending.pop()
        checked += 1
        reason = exclusion(geometry, [a, b], [c, d], cap, target)
        if reason:
            reasons[reason] += 1
            continue
        if depth >= 45 or checked >= 100000:
            return False, checked, reasons
        if depth % 2 == 0:
            x = (a + b) * 0.5
            pending.extend(((a, x, c, d, depth + 1), (x, b, c, d, depth + 1)))
        else:
            z = (c + d) * 0.5
            pending.extend(((a, b, c, z, depth + 1), (a, b, z, d, depth + 1)))
    return True, checked, reasons


def disk_excludes(geometry, target, cap, radius, max_position_depth=7):
    pending = [(-1.0, 1.0, -1.0, 1.0, 0)]
    positions, angles, exterior, deepest = 0, 0, 0, 0
    eliminated = Counter()
    while pending:
        a, b, c, d, depth = pending.pop()
        deepest = max(depth, deepest)
        if max(a, -b, 0.0)**2 + max(c, -d, 0.0)**2 > 1.0:
            exterior += 1
            continue
        point = (target[0] + radius * iv.mpf([a, b]), target[1] + radius * iv.mpf([c, d]))
        ok, checked, reasons = tile_excludes(geometry, point, cap)
        positions += 1
        angles += checked
        eliminated.update(reasons)
        if ok:
            continue
        if depth >= max_position_depth:
            return dict(excluded=False, position_cells=positions, visited_angle_boxes=angles, discarded=dict(eliminated),
                        first_unresolved_unit_cell=[a, b, c, d], position_depth=deepest)
        x, z = (a + b) * 0.5, (c + d) * 0.5
        pending.extend((l, h, pl, ph, depth + 1) for l, h in ((a, x), (x, b)) for pl, ph in ((c, z), (z, d)))
    return dict(excluded=True, position_cells=positions, visited_angle_boxes=angles, discarded=dict(eliminated),
                disk_exterior_cells=exterior, position_depth=deepest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "nearby", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    iv.dps = 40
    geometry = constants(args.urdf)
    cap = 10 * iv.mpf(".0461") / iv.mpf("1.830")
    recorded = json.loads(args.nearby.read_bytes())
    source_urdf_sha256 = hashlib.sha256(args.urdf.read_bytes()).hexdigest()
    if recorded["source_sha256"][args.urdf.name] != source_urdf_sha256:
        raise ValueError("The nearby witness must use the same released arm")
    cases = []
    for node in recorded["controls"]:
        index = node["index"]
        theta = 2 * iv.pi * index / 128
        target = (iv.mpf(".30") + iv.mpf(".10") * iv.cos(theta), iv.mpf("-.40") + iv.mpf(".10") * iv.sin(theta))
        best = next(c for c in node["controls"] if c["corner"] == "favorable")
        j1, j2, _ = best["joint_angles_rad"]
        box = [j1 - 1e-10, j1 + 1e-10], [j1 + j2 - 1e-10, j1 + j2 + 1e-10]
        witness_target = tuple(iv.mpf(best["position_bounds_m"][i]) for i in (0, 2))
        if exclusion(geometry, *box, cap, witness_target) is not None:
            raise ArithmeticError("Rounded exclusion incorrectly discarded the verified feasible nearby witness")
        radius = iv.mpf(DISKS[index])
        proof = disk_excludes(geometry, target, cap, radius)
        cases.append(dict(index=index, radius_m=float(radius.mid), verified_feasible_static_offset_upper_m=best["certified_tool_error_upper_m"],
                          positive_control_retained=True, **proof))
        print(index, proof["excluded"], proof["position_cells"], proof["visited_angle_boxes"], flush=True)
    artifact = dict(source_urdf_sha256=source_urdf_sha256,
                    nearby_witness_sha256=hashlib.sha256(args.nearby.read_bytes()).hexdigest(),
                    ambient_c=25.0, limit_c=35.0, favorable_rating_nm=str(cap), exact_tool_position_disks=cases)
    with args.output.open("x", encoding="utf-8") as file:
        file.write(json.dumps(artifact, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
