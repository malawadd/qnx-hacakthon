"""Bound periodic continuous heating along the frozen fitted-driver node-73 route."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np

from kic_circle_interval import Interval, decimal, interval, model_properties, planar_dynamics

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"thermal_kic/acceleration_audit"))
from audit_fitted_driver import exact_target, fourier_jet


def decay(alpha, step):
    x=alpha*step
    if x.hi >= .001 or x.lo <= 0.:
        raise ValueError("Exponential Taylor bound is limited to positive short steps")
    term,total=interval(1.),interval(1.)
    for k in range(1,9):
        term=term*(-x)/k
        total+=term
    remainder=abs(float((term*(-x)/9).absolute_upper()))
    return total.expand(remainder)


def absolute_range(a):
    crosses=(a.lo<=0.)&(a.hi>=0.)
    return Interval(np.where(crosses,0.,np.minimum(np.abs(a.lo),np.abs(a.hi))),a.absolute_upper())


def peak_interval(forcings, factor):
    past=interval(np.zeros(3))
    cycle_decay=interval(1.)
    for lo,hi in zip(forcings.lo,forcings.hi,strict=True):
        past=factor*past+Interval(lo,hi)
        cycle_decay*=factor
    initial=past/(1.-cycle_decay)
    state=initial
    peak=initial
    peak_idx=np.zeros(3,dtype=int)
    for j,(lo,hi) in enumerate(zip(forcings.lo,forcings.hi,strict=True),1):
        state=factor*state+Interval(lo,hi)
        peak_idx=np.where(state.hi>peak.hi,j,peak_idx)
        peak=Interval(np.maximum(state.lo,peak.lo),np.maximum(state.hi,peak.hi))
    return initial,peak,peak_idx


def audit(theta,shape,milliseconds,model,substeps,*,peak_solver=peak_interval,quadratic_fraction=0.,
          thermal_coefficients=("0.0451","1.848")):
    n=milliseconds*substeps
    step=decimal("0.001")/interval(substeps)
    alpha,beta=map(decimal,thermal_coefficients)
    factor=decay(alpha,step)
    gain=(beta/alpha)*(1.-factor)
    low,high = [],[]
    for i in range(0,n,512):
        k=np.arange(i,min(i+512,n))
        phases=Interval((interval(k)/n).lo,(interval(k+1)/n).hi)
        _,_,torques=planar_dynamics(theta,fourier_jet(phases,shape,milliseconds),model)
        loads=[absolute_range(t) for t in torques]
        if quadratic_fraction:
            fraction=decimal(quadratic_fraction)
            rating=decimal("10")*alpha/beta
            loads=[(1.-fraction)*load+fraction*load.square()/rating for load in loads]
        enclosures=[load*gain for load in loads]
        low.append(np.column_stack([t.lo for t in enclosures]))
        high.append(np.column_stack([t.hi for t in enclosures]))
    initial,peak,idx=peak_solver(Interval(np.vstack(low),np.vstack(high)),factor)
    ambient=decimal("25")
    return {"source_substeps_per_ms":substeps,"thermal_enclosure_cells":n,
            "periodic_initial_c_by_motor":np.c_[(ambient+initial).lo,(ambient+initial).hi].tolist(),
            "periodic_peak_c_by_motor":np.c_[(ambient+peak).lo,(ambient+peak).hi].tolist(),
            "peak_upper_global_c":float((ambient+peak).hi.max()),
            "source_time_s_where_upper_envelope_peaks_by_motor":(idx*.001/substeps).tolist(),
            "passes_cap":bool((ambient+peak).hi.max()<=35.)}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("urdf","source_certificate","output"):
        p.add_argument(name,type=Path)
    p.add_argument("--substeps",type=int,nargs="+",default=[2,4,8])
    a=p.parse_args()
    data=json.loads(a.source_certificate.read_bytes())
    urdf_digest=sha256(a.urdf.read_bytes()).hexdigest()
    if data["input_sha256"]["arm.urdf"]!=urdf_digest or any(not 1<=n<=64 for n in a.substeps):
        raise ValueError("Expected the pinned source URDF and 1–64 intervals per physical millisecond")
    node=next(n for n in data["nodes"] if n["index"]==73)
    source=next(m for m in node["movement"] if m["period_s"]==3.023 and m["mechanical_continuous"]["full_cover"])
    theta,_=exact_target(73,node["target_m"])
    model=model_properties(a.urdf)
    reports=[audit(theta,source["coefficients"],3023,model,n) for n in a.substeps]
    out={"source_certificate_sha256":sha256(a.source_certificate.read_bytes()).hexdigest(),
         "source_urdf_sha256":urdf_digest,"node":73,"duration_s":3.023,
         "scope":"Continuous exact-model heating along analytically defined continuous mechanics, from periodic steady state.",
         "condition":{"alpha":.0451,"beta":1.848,"ambient_c":25.,"driver_limit_c":35.},
         "proof":"Over each interval enclose absolute torque. Positive exact exponential evolution with bounding piecewise-constant forcing encloses the true periodic trajectory. Each comparison solution is monotone over an interval, so its endpoints enclose the continuous peak.",
         "enclosures":reports}
    with a.output.open("x",encoding="utf-8") as output:
        json.dump(out,output,indent=2,allow_nan=False)
    print(reports,flush=True)


if __name__=="__main__":
    main()
