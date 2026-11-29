"""Verify the tool offset, mechanics and both heating laws, or its stationary exclusion disk."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE/"referee"),str(HERE/"thermal_kic/acceleration_audit")]
from audit_fitted_driver import continuous_mechanics, exact_target
from kic_circle_interval import TargetBox, decimal, model_properties
from kic_fitted_continuous_thermal import audit
from positive_filter import block_peak

CORNERS={"favorable":("0.0461","1.830","0.0040"),
         "nominal":("0.0456","1.839","0.0067"),
         "adverse":("0.0451","1.848","0.0089")}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode",choices=("moving","stationary"))
    for key in ("urdf","journal","nearby","output"):
        p.add_argument(key,type=Path)
    p.add_argument("--corner",choices=CORNERS,action="append")
    p.add_argument("--substeps",type=int,default=32)
    p.add_argument("--frontier",type=Path,help="Select the smallest independently resampled feasible public offset")
    p.add_argument("--tight-static",action="store_true",help="Check disks within thirty micrometres of the verified static positive controls")
    args=p.parse_args()
    if args.tight_static and args.mode!="stationary":
        p.error("Tighter stationary disks apply to the stationary proof")
    spec,*rows=map(json.loads,args.journal.read_bytes().splitlines())
    near=json.loads(args.nearby.read_bytes())
    urdf_digest=sha256(args.urdf.read_bytes()).hexdigest()
    if spec["input_sha256"][args.urdf.name]!=urdf_digest or near["source_sha256"][args.urdf.name]!=urdf_digest:
        raise ValueError("URDF differs from the frozen source")
    _,center=exact_target(73,spec["original_target"])
    frontier=[]
    if args.frontier:
        header,*frontier=map(json.loads,args.frontier.read_bytes().splitlines())
        if header["inputs"][args.journal.name]!=sha256(args.journal.read_bytes()).hexdigest():
            raise ValueError("Frontier and seed journal disagree")
    with args.output.open("x",encoding="utf8") as log:
        def save(item):
            log.write(json.dumps(item,allow_nan=False)+"\n")
            log.flush()
        save(dict(kind="specification",original_node=73,original_target=spec["original_target"],
                  source_urdf_sha256=urdf_digest,journal_sha256=sha256(args.journal.read_bytes()).hexdigest(),
                  nearby_sha256=sha256(args.nearby.read_bytes()).hexdigest(),mode=args.mode,
                  substeps=args.substeps,declared_cases=CORNERS,
                  frontier_sha256=sha256(args.frontier.read_bytes()).hexdigest() if args.frontier else None,
                  tighter_stationary_disks=args.tight_static))
        model=model_properties(args.urdf)
        for key in args.corner or CORNERS:
            alpha,beta,radius=CORNERS[key]
            if args.tight_static:
                radius={"favorable":"0.00460","nominal":"0.00687","adverse":"0.00910"}[key]
            candidates=[r for r in rows if r["kind"]=="fitted" and r["corner"]==key and r["sampled_both_laws_feasible"]]
            selected=min(candidates,key=lambda r:max(r["squared_peak_c"],r["absolute_peak_c"]))
            raw=selected["test_target"]
            ticks=round(selected["period_s"]*1000)
            if frontier:
                nearest=min((r for r in frontier if r["corner"]==key and r.get("sampled_both_laws_feasible")),
                            key=lambda r:r["error_m"])
                if nearest["selected_seed"]!=selected["seed"]:
                    raise ValueError("Frontier used different frozen Fourier coefficients")
                raw=nearest["target_m"]
                ticks=nearest["period_ms"]
            # Decimal encloses the exact serialized target coordinate, including its representation boundary.
            target=TargetBox(decimal(raw[0]),decimal(raw[2]))
            if raw[1]!=-.16:
                raise ValueError("Target lies outside the authored plane")
            distance=((target.x_m-center[0]).square()+(target.z_m-center[2]).square()).sqrt()
            if distance.hi>=decimal(radius).lo:
                raise ValueError("Moving target is outside proposed excluded disk")
            common=dict(corner=key,target_m=raw,moving_target_distance_upper_m=float(distance.hi),
                        alpha=alpha,beta=beta,static_disk_radius_m=radius,selected_seed=selected["seed"])
            if args.mode=="moving":
                coeff=selected["coefficients"]
                mechanical=continuous_mechanics(target,coeff,ticks,model)
                thermal={}
                for name,fraction in (("absolute",0.),("squared",1.)):
                    thermal[name]=audit(target,coeff,ticks,model,args.substeps,peak_solver=block_peak,
                                        quadratic_fraction=fraction,thermal_coefficients=(alpha,beta))
                passed=mechanical["full_cover"] and all(r["passes_cap"] for r in thermal.values())
                data=dict(period_ms=ticks,coefficients=coeff,mechanics=mechanical,thermal=thermal)
            else:
                from exclude_fitted_stationary_disks import constants,disk_excludes,exclusion,iv
                iv.dps=40
                geometry=constants(args.urdf)
                angle=2*iv.pi*73/128
                original=(iv.mpf(".30")+iv.mpf(".10")*iv.cos(angle),iv.mpf("-.40")+iv.mpf(".10")*iv.sin(angle))
                rating=10*iv.mpf(alpha)/iv.mpf(beta)
                source_controls=next(r for r in near["controls"] if r["index"]==73)["controls"]
                witness=next(r for r in source_controls if r["corner"]==key)
                q1,q2,_=witness["joint_angles_rad"]
                wtarget=tuple(iv.mpf(witness["position_bounds_m"][k]) for k in (0,2))
                if exclusion(geometry,[q1-1e-10,q1+1e-10],[q1+q2-1e-10,q1+q2+1e-10],rating,wtarget) is not None:
                    raise ArithmeticError("The positive control was excluded")
                proof=disk_excludes(geometry,original,rating,iv.mpf(radius),12 if args.tight_static else 7)
                passed=proof["excluded"]
                data=dict(static_check=proof,positive_control_distance_upper_m=witness["certified_tool_error_upper_m"])
            save(dict(kind="result",certified=bool(passed),**common,**data))
            print(key,args.mode,"certified",passed,"offset upper m",distance.hi,flush=True)


if __name__=="__main__":
    main()
