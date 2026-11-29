"""Draw the certified moving arm and display the three matched stationary exclusions."""
import argparse
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE/"proofs/referee"),str(HERE/"proofs/thermal_kic/acceleration_audit")]
from audit_fitted_driver import fourier_jet
from kic_circle_interval import TargetBox, circle_geometry, decimal, interval


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("output",type=Path)
    cli.add_argument("--frontier",action="store_true",help="Draw the final refined moving and stationary bounds")
    args=cli.parse_args()
    evidence=HERE/"proofs/inputs"
    moving_file="robust-offset-frontier-certified-v1.jsonl" if args.frontier else "squared-offset-moving-v1.jsonl"
    static_file="robust-offset-tight-static-v1.jsonl" if args.frontier else "squared-offset-stationary-v1.jsonl"
    _,*moving=map(json.loads,(evidence/moving_file).read_bytes().splitlines())
    _,*static=map(json.loads,(evidence/static_file).read_bytes().splitlines())
    if not all(r["certified"] for r in [*moving,*static]):
        raise ValueError("Both moving and stationary intervals must have complete coverage")
    rows={r["corner"]:r for r in moving}
    frozen=rows["adverse"]
    location=np.asarray(frozen["target_m"])[[0,2]]
    box=TargetBox(decimal(location[0]),decimal(location[1]))
    phases=interval(np.arange(10)/10)
    directions=circle_geometry(box,fourier_jet(phases,frozen["coefficients"],frozen["period_ms"]))
    x=np.full(10,.19)
    z=np.zeros(10)
    xs=[x];zs=[z]
    for sine,cosine in directions:
        x=x+.19*(sine.value.lo+sine.value.hi)/2
        z=z-.19*(cosine.value.lo+cosine.value.hi)/2
        xs.append(x);zs.append(z)
    if np.max(np.hypot(x-location[0],z-location[1]))>1e-8:
        raise ValueError("Reconstructed end effector differs from the proved command")
    both=np.array([[1000*rows[r["corner"]]["moving_target_distance_upper_m"],
                    1000*float(r["static_disk_radius_m"]),1000*r["positive_control_distance_upper_m"]] for r in static])
    fig,(arm,bounds)=plt.subplots(1,2,figsize=(10.8,4.05),gridspec_kw={"width_ratios":[.95,1.65]})
    ink,teal,red="#21393d","#006e68","#a14b2b"
    for i in range(1,10):
        arm.plot(np.array(xs)[:,i],np.array(zs)[:,i],color="#a5bbb5",lw=1.15)
    arm.plot(np.array(xs)[:,0],np.array(zs)[:,0],"-o",color=teal,lw=2.5,ms=4.2)
    arm.plot(*location,"X",color=red,ms=8)
    arm.set_aspect("equal")
    arm.set_xlabel("Horizontal position (m)")
    arm.set_ylabel("Vertical position (m)")
    arm.set_title("Ten phases of the same cycle",loc="left",color=ink,weight="bold",fontsize=11)
    bounds.set_title("Distance from the requested point (mm)",loc="left",color=ink,weight="bold",fontsize=11)
    y=np.array([2.,1.,0.])
    for yi,(move,radius,witness) in zip(y,both):
        bounds.plot([0,radius],[yi,yi],color="#e0e7e1",lw=10,solid_capstyle="butt")
        bounds.plot(move,yi,"o",color=teal,ms=6,zorder=3)
        bounds.plot(radius,yi,"|",color=red,ms=16,mew=2)
        bounds.plot(witness,yi,"D",mfc="white",mec=ink,ms=4.5)
        bounds.annotate(f"{move:.1f} mm moving",(move,yi),(-4,11),textcoords="offset points",ha="right",fontsize=8,color=teal)
        bounds.annotate(f"{radius:.2f} mm excluded",(radius,yi),(4,-16),textcoords="offset points",ha="center",fontsize=8,color=red)
    bounds.set_yticks(y,labels=[r["corner"].title() for r in static])
    bounds.set_xticks(np.arange(0,11,2))
    bounds.set_xlim(0,10.6);bounds.set_ylim(-.52,2.55)
    bounds.plot([],[],"D",mfc="white",mec=ink,ms=4.5,label="Verified sustainable stationary posture")
    bounds.legend(loc="upper left",bbox_to_anchor=(0,-.12),frameon=False,fontsize=8.5)
    for ax in (arm,bounds):
        ax.spines[["top","right"]].set_visible(False)
        ax.grid(True,color="#e4eae6",lw=.7,zorder=0)
        ax.tick_params(length=2,colors=ink,labelsize=9)
    fig.subplots_adjust(left=.075,right=.98,top=.87,bottom=.21,wspace=.40)
    fig.savefig(args.output,dpi=175,facecolor="white")
    plt.close(fig)


if __name__=="__main__":
    main()
