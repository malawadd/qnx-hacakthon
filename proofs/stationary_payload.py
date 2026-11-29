"""Enclose the tool payloads admitting a stationary posture at published node 73."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE / "referee"), str(HERE / "thermal_kic/acceleration_audit")]
from audit_fitted_driver import exact_target
from certify_quadratic_bound import JOINT_LIMIT_COS_UPPER, TWO_PI
from kic_circle_interval import Interval, TimeJet, circle_geometry, decimal, down, interval, model_properties, planar_dynamics, up


def constrain(low, high, coefficient, rhs):
    """Apply coefficient*m <= rhs in real arithmetic to nonnegative m intervals."""
    positive, negative = coefficient > 0, coefficient < 0
    bound = rhs / np.where(coefficient == 0, 1., coefficient)
    high = np.where(positive, np.minimum(high, up(bound)), high)
    low = np.where(negative, np.maximum(low, down(bound)), low)
    return low, np.where((coefficient == 0) & (rhs < 0.), -1., high)


def components(center, phases, bodies):
    zero = interval(np.zeros_like(phases.lo))
    phase = TimeJet(phases,zero,zero)
    _, joints, base = planar_dynamics(center,phase,bodies)
    directions = circle_geometry(center,phase)
    arms = [sum(d[0].value for d in directions[j:]) * decimal("0.19") * decimal("9.81") for j in range(3)]
    return base, arms, np.minimum.reduce([j.lo for j in joints])


def allowed(parts, rating, inner):
    base, arms, joint_cosine = parts
    low, high = np.zeros_like(joint_cosine), np.full_like(joint_cosine,.5)
    if inner:
        high = np.where(joint_cosine > JOINT_LIMIT_COS_UPPER,high,-1.)
    for free, slope in zip(base,arms):
        # Existence within an angle box needs the low edge below +rating and high
        # edge above -rating. A fixed witness must satisfy both inequalities at
        # the least favorable edges. Payload mass is nonnegative.
        if inner:
            for coeff, rhs in ((slope.hi, down(rating.lo-free.hi)),(-slope.lo, down(rating.lo+free.lo))):
                positive, negative = coeff > 0, coeff < 0
                quotient=rhs / np.where(coeff == 0,1.,coeff)
                high=np.where(positive,np.minimum(high,down(quotient)),high)
                low=np.where(negative,np.maximum(low,up(quotient)),low)
                high=np.where((coeff==0) & (rhs<0),-1.,high)
        else:
            low, high = constrain(low, high, slope.lo, up(rating.hi-free.lo))
            low, high = constrain(low, high,-slope.hi, up(rating.hi+free.hi))
    return low,high


def union(intervals):
    merged=[]
    for lo,hi in sorted(intervals):
        if merged and lo <= merged[-1][1]:
            merged[-1][1]=max(merged[-1][1],hi)
        else:
            merged.append([lo,hi])
    return merged


def run(args):
    case=json.loads(args.exact.read_bytes())
    center,_=exact_target(73,case["target_m"])
    bodies=model_properties(args.urdf)
    n=2**args.depth
    ratings={name:decimal("10")*decimal(a)/decimal(b) for name,a,b in
             (("favorable",".0461","1.830"),("nominal",".0456","1.839"),("adverse",".0451","1.848"))}
    answer={}
    collected={key:([],[],[]) for key in ratings}
    for i in range(0,n,512):
        ids=np.arange(i,min(i+512,n))
        boxes=components(center,Interval(ids/n,(ids+1)/n)*TWO_PI,bodies)
        points=components(center,interval((ids+.5)/n)*TWO_PI,bodies)
        for key,rating in ratings.items():
            covers,witnesses,poses=collected[key]
            wide=allowed(boxes,rating,False)
            narrow=allowed(points,rating,True)
            covers.extend((float(l),float(h)) for l,h in zip(*wide) if l<=h)
            for idx,l,h in zip(ids,*narrow):
                if l<=h:
                    witnesses.append((float(l),float(h)))
                    poses.append((int(idx),float(l),float(h)))
    for key,rating in ratings.items():
        covers,witnesses,poses=collected[key]
        inner,outer=union(witnesses),union(covers)
        if not inner or any(not any(a<=l and h<=b for a,b in outer) for l,h in inner):
            raise ValueError("A certified mass is outside the covering relaxation")
        # A reader can independently recheck a small exact list of phase witnesses
        # spanning the full certified inner union.
        chosen=[]
        for l,h in inner:
            tip=l
            while tip<h:
                reach=max((p for p in poses if p[1]<=tip<p[2]),key=lambda p:p[2])
                chosen.append({"phase_numerator_at_denominator_2N":2*reach[0]+1,
                               "admissible_mass_kg":[reach[1],reach[2]]})
                tip=reach[2]
        answer[key]=dict(rating_nm=[float(rating.lo),float(rating.hi)],certainly_feasible_mass_kg=inner,
                         possibly_feasible_mass_kg=outer,certified_poses=chosen)
    args.output.write_text(json.dumps(dict(target_index=73,phase_cells=n,mass_domain_kg=[0,.5],corners=answer),
                                    indent=2,allow_nan=False)+"\n",encoding="utf8")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for field in ("urdf","exact","output"):
        p.add_argument(field,type=Path)
    p.add_argument("--depth",type=int,default=12,choices=range(10,17))
    run(p.parse_args())
