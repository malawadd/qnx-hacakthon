"""Enclose a fixed oscillation on every target of a planar square and at every time."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "referee"))
sys.path.insert(0, str(HERE / "thermal_kic/acceleration_audit"))
from audit_fitted_driver import continuous_mechanics, exact_target
from kic_circle_interval import Interval, TargetBox, decimal, interval, model_properties
from kic_fitted_continuous_thermal import audit, peak_interval
from positive_filter import block_peak


def coordinate(center, radius_m, tile, divisions):
    left = center + radius_m * (interval(2 * tile) / divisions - 1.)
    right = center + radius_m * (interval(2 * tile + 2) / divisions - 1.)
    return Interval(left.lo, right.hi)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--radius-um", type=int, required=True, help="Half-width in each axis")
    parser.add_argument("--tiles", type=int, default=1, help="Number of boxes per axis")
    parser.add_argument("--cells",nargs="+",metavar="ROW,COL",
                        help="Prove these grid cells and report their coverage separately")
    parser.add_argument("--substeps", type=int, default=16, help="Thermal intervals per millisecond")
    parser.add_argument("--period-ms", type=int, default=3040)
    parser.add_argument("--node", type=int, choices=(73,74), default=73)
    parser.add_argument("--blocked", action="store_true", help="Use rigorously bounded positive prefix sums")
    parser.add_argument("--wave", type=Path, help="Use a separate publicly fitted trajectory JSONL")
    parser.add_argument("--grid", type=int, default=128, help="Frozen fit lattice for --wave")
    parser.add_argument("--quadratic-fraction", type=float, default=0., help="Equilibrium-matched squared load fraction")
    args = parser.parse_args()
    if args.radius_um < 0 or min(args.tiles, args.substeps, args.period_ms) <= 0 or not 0 <= args.quadratic_fraction <= 1:
        parser.error("Expected a nonnegative radius, positive grid and a loss fraction from 0 to 1")
    source = HERE / "inputs/fitted-driver-interval-optimized-v1.json"
    frozen = json.loads(source.read_bytes())
    urdf_hash = sha256(args.urdf.read_bytes()).hexdigest()
    if urdf_hash != frozen["input_sha256"]["arm.urdf"]:
        raise ValueError("Pinned source URDF required")
    node = next(row for row in frozen["nodes"] if row["index"] == args.node)
    original_period={73:3.023,74:3.013}[args.node]
    wave = next(row for row in node["movement"] if row["period_s"] == original_period and row["mechanical_continuous"]["full_cover"])
    if args.wave:
        rows=list(map(json.loads,args.wave.read_bytes().splitlines()))
        initial=next(row for row in rows if row["kind"]=="frozen")
        if initial["target"]!=node["target_m"]:
            raise ValueError("Candidate fitted for a different target")
        wave,= [row["result"] for row in rows if row["kind"]=="fitted" and row["grid"]==args.grid]
        if round(wave["period_s"]*1000)!=args.period_ms:
            raise ValueError("Use the frozen fitted period")
    _, center = exact_target(args.node, node["target_m"])
    radius_m = interval(args.radius_um) / 1000000
    model = model_properties(args.urdf)
    chosen=None
    if args.cells:
        chosen={tuple(map(int,pair.split(","))) for pair in args.cells}
        if any(len(cell)!=2 or any(i<0 or i>=args.tiles for i in cell) for cell in chosen):
            parser.error("Cell outside the specified target grid")
    tiles = []
    with args.output.open("x", encoding="utf-8") as log:
        def save(row):
            log.write(json.dumps(row, allow_nan=False) + "\n")
            log.flush()

        save(dict(kind="specification", source_wave_sha256=sha256((args.wave or source).read_bytes()).hexdigest(),
                  urdf_sha256=urdf_hash, node=args.node, center_m=node["target_m"], half_width_um=args.radius_um,
                  cells_per_axis=args.tiles, period_ms=args.period_ms, substeps_per_ms=args.substeps,
                  selected_cells=sorted(chosen) if chosen else None,
                  thermal_filter="positive blocks" if args.blocked else "sequential intervals",
                  quadratic_fraction=args.quadratic_fraction,
                  method="Outward-rounded closed boxes tile the target square at fixed y=-0.16 m. "
                         "Time intervals cover a full periodic orbit with exact-model continuous heating."))
        for j in range(args.tiles):
            for k in range(args.tiles):
                if chosen is not None and (j,k) not in chosen:
                    continue
                region = TargetBox(coordinate(center[0], radius_m, j, args.tiles),
                                   coordinate(center[2], radius_m, k, args.tiles))
                thermal = audit(region,wave["coefficients"],args.period_ms,model,args.substeps,
                                peak_solver=block_peak if args.blocked else peak_interval,
                                quadratic_fraction=args.quadratic_fraction)
                # A failed enclosure leaves the cell undecided. Additional mechanical
                # subdivision could not turn it into a joint thermal/mechanical proof.
                mechanics = (continuous_mechanics(region, wave["coefficients"], args.period_ms, model)
                             if thermal["passes_cap"] else None)
                passed = bool(mechanics and mechanics["full_cover"] and thermal["passes_cap"])
                tiles.append(passed)
                save(dict(kind="cell", index=[j, k], x_m=[float(region.x_m.lo), float(region.x_m.hi)],
                          z_m=[float(region.z_m.lo), float(region.z_m.hi)], thermal=thermal,
                          mechanics=mechanics, certified=passed))
                print("cell", j, k, "thermal upper", thermal["peak_upper_global_c"], "proved", passed, flush=True)
        save(dict(kind="conclusion", full_cover=all(tiles) and len(tiles)==args.tiles**2,
                  selected_cells_proved=all(tiles),cells_proved=sum(tiles),cells_total=len(tiles)))


if __name__ == "__main__":
    main()
