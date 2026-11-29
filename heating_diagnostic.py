"""Reconstruct heat from archived native torques and test a family of matched heating laws."""
import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path

import numpy as np
from scipy.signal import lfilter

HERE=Path(__file__).resolve().parent
HEADER=[("magic","<u4"),("sequence","<u4"),("third","<u4"),("fourth","<u4"),("clock","<u8")]


def data(path,fields):
    raw=path.read_bytes()
    return np.frombuffer(gzip.decompress(raw),dtype=np.dtype(HEADER+[("values","<f8",fields)])),sha256(raw).hexdigest()


def first(condition):
    found=np.flatnonzero(condition)
    return int(found[0]+1) if len(found) else None


def analyze(policy):
    path=HERE/"evidence"/policy
    requests,request_hash=data(path/"native.requests.bin.gz",24)
    replies,reply_hash=data(path/"native.replies.bin.gz",15)
    if not np.array_equal(requests["sequence"],replies["sequence"]) or np.any(replies["third"]):
        raise ValueError("Mismatched or refused native messages")
    selected=~np.isin(requests["third"],[5,7])
    ticks=requests["clock"][selected].astype(np.int64)
    total=300000
    if not np.array_equal(ticks,np.flatnonzero(np.isin(np.arange(total)%5,[0,3]))):
        raise ValueError("Expected the complete original actuator schedule")
    efforts=np.clip(replies["values"][selected,9:12],-2.7,2.7)
    torque=np.repeat(efforts,np.diff(np.r_[ticks,total]),axis=0)
    alpha,beta=.0451,1.848
    rating=10*alpha/beta
    def temperature(load):
        return 25.+lfilter([.001*beta],[1.,-(1.-.001*alpha)],load,axis=0)
    absolute=temperature(np.abs(torque))
    square=temperature(torque**2/rating)
    actual=requests["values"][selected,6:9]
    original_at_decision=np.vstack((np.full(3,25.),absolute))[ticks]
    discrepancy=float(np.max(np.abs(original_at_decision-actual)))
    if discrepancy>1e-9:
        raise ValueError("Reconstructed heat disagrees with the native observed source heat")
    difference=square-absolute
    crossing=np.full(difference.shape,np.inf)
    np.divide(35.-absolute,difference,out=crossing,where=difference>0)
    i,j=np.unravel_index(np.argmin(crossing),crossing.shape)
    k,m=np.unravel_index(np.argmax(np.abs(difference)),difference.shape)
    both_under=(absolute.max(axis=1)<=35)&(square.max(axis=1)<=35)
    envelopes=[]
    for seconds in [1,5,10,15,20,30,60,120,300]:
        index=seconds*1000-1
        envelopes.append(dict(seconds=seconds,absolute_c=absolute[index].tolist(),matched_square_c=square[index].tolist()))
    return dict(policy=policy,physics_ticks=total,native_decisions=len(ticks),
                request_sha256=request_hash,reply_sha256=reply_hash,
                alpha=alpha,beta=beta,constant_torque_at_cap_nm=rating,
                max_error_reconstructing_native_observed_heat_c=discrepancy,
                peak_absolute_c_by_motor=absolute.max(axis=0).tolist(),peak_square_c_by_motor=square.max(axis=0).tolist(),
                first_square_cap_exceed_ms=first(square.max(axis=1)>35.),
                first_difference_above_source_fit_rmse_ms=first(np.max(np.abs(difference),axis=1)>1.03),
                first_difference_above_source_fit_rmse_while_both_within_cap_ms=first(both_under&(np.max(np.abs(difference),axis=1)>1.03)),
                largest_model_separation_c=float(abs(difference[k,m])),largest_separation_tick_ms=int(k+1),
                largest_separation_motor=int(m+1),maximum_feasible_mixture_fraction=float(np.clip(crossing[i,j],0,1)),
                limiting_fraction_tick_ms=int(i+1),limiting_fraction_motor=int(j+1),snapshots=envelopes)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    out=dict(scope="Identical observed actuator commands for both laws. Dynamics and decisions are frozen. "
             "Squared heating is normalized at the 35 C equilibrium torque; its coefficients are hypothetical. "
             "The reported 1.03 C calibration RMSE supplies a descriptive scale, not a statistical detection boundary.",
             runs=[analyze("direct-phase"),analyze("adaptive-static")])
    with a.output.open("x",encoding="utf-8") as f:
        json.dump(out,f,indent=2,allow_nan=False)
    for item in out["runs"]:
        print(item["policy"],item["maximum_feasible_mixture_fraction"],item["first_square_cap_exceed_ms"],
              item["largest_model_separation_c"],flush=True)


if __name__=="__main__":
    main()
