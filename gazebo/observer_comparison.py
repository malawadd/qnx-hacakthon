"""Compare the source observer and two causal time corrections against measured applied efforts."""
import argparse
import gzip
import json
import math
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parent/"support"))
from score_gazebo_matched import PHYSICS


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("recording",type=Path)
    p.add_argument("model",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("--seconds",type=int,required=True)
    p.add_argument("--plot-samples",type=Path,help="Write at most one publication per 100 simulated milliseconds for plotting")
    a=p.parse_args()
    case=json.loads(a.model.read_bytes())["protocol"]
    ambient,cap=case["ambient_c"],case["cap_c"]
    alpha,beta=case["alpha"],case["beta"]
    origin=1
    finish=origin+1000*a.seconds
    zero=[0.]*3
    def tape(name):
        with gzip.open(a.recording/name,"rt",encoding="utf8") as stream:
            yield from (json.loads(line) for line in stream)
    def evolve(heat,effort,steps):
        rise=-math.expm1(steps*math.log1p(-alpha*.001))
        return [t+rise*(ambient+abs(u)*beta/alpha-t) for t,u in zip(heat,effort)]
    def clock_tick(stamp):
        tick,rem=divmod(stamp,1_000_000)
        if rem or tick<0:
            raise ValueError("Expected the source millisecond clock")
        return tick
    observed,effort,thermal=[ambient]*3,zero,origin-1
    reference={}
    with gzip.open(a.recording/"physics.bin.gz","rb") as f:
        if f.read(8)!=b"KICPHY01":
            raise ValueError("Incorrect physical force tape")
        while thermal<finish:
            _,stamp,dt,mask,_,_,_,*actual=PHYSICS.unpack(f.read(PHYSICS.size))
            if stamp!=(thermal+1)*1_000_000 or dt!=1_000_000 or (thermal>=origin and mask!=7):
                raise ValueError("Missing physical force interval")
            thermal+=1
            observed=evolve(observed,actual[:3],1)
            reference[thermal]=observed
    events={}
    for row in tape("commands.jsonl.gz"):
        t=clock_tick(row["sim_stamp_ns"])
        if t>finish:
            break
        events[t]=row["applied_nm"]
    event=[ambient]*3
    held=zero
    command_prediction={}
    for tick in range(1,finish+1):
        event=evolve(event,held,1)
        command_prediction[tick]=event
        held=events.get(tick,held)
    estimates={name:dict(n=0,total_squared_c2=0.,maximum_error_c=0.,peak_c=ambient,first_cap_crossing_s=None)
               for name in ("original","elapsed_last_observed","event_time_released_commands","applied_effort")}
    last=0
    elapsed=[ambient]*3
    plot_samples=[]
    next_plot_tick=origin
    for row in tape("temperature.jsonl.gz"):
        if row["kind"]!="temperature":
            continue
        at=clock_tick(row["sim_ns"])
        if at>finish:
            break
        if at<last:
            raise ValueError("Observer clock went backwards")
        elapsed=evolve(elapsed,effort,at-last)
        effort=row["consumed_effort_nm"]
        last=at
        if at<origin:
            continue
        truth=reference[at]
        samples=(row["supplied_temperature_deg_c"],elapsed,command_prediction[at],truth)
        if a.plot_samples and at>=next_plot_tick:
            plot_samples.append(dict(time_s=(at-origin)/1000.,published_max_c=max(samples[0]),
                elapsed_max_c=max(elapsed),applied_max_c=max(truth),
                elapsed_signed_error_c=max(elapsed)-max(truth)))
            next_plot_tick=origin+100*((at-origin)//100+1)
        for record,sample in zip(estimates.values(),samples):
            errors=[abs(x-y) for x,y in zip(sample,truth)]
            record["n"]+=1
            record["total_squared_c2"]+=sum(e*e for e in errors)
            record["maximum_error_c"]=max(record["maximum_error_c"],*errors)
            record["peak_c"]=max(record["peak_c"],*sample)
            if max(sample)>cap and record["first_cap_crossing_s"] is None:
                record["first_cap_crossing_s"]=(at-origin)/1000.
    if not all(record["n"]>0 for record in estimates.values()):
        raise ValueError("No thermal publications")
    for record in estimates.values():
        record["rmse_c"]=math.sqrt(record.pop("total_squared_c2")/(3*record["n"]))
    result=dict(horizon_s=a.seconds,physical_steps=finish-origin,observer_publications=estimates["original"]["n"],
                comparison="Identical observed publication instants on the same physical trajectory; source commands take effect on the next model interval in the event-time estimator.",
                models=estimates)
    with a.output.open("x",encoding="utf8") as out:
        json.dump(result,out,indent=2,allow_nan=False)
        out.write("\n")
    if a.plot_samples:
        with a.plot_samples.open("x",encoding="utf8") as out:
            json.dump(plot_samples,out,allow_nan=False,separators=(",",":"))
            out.write("\n")
    print(json.dumps(estimates),flush=True)


if __name__=="__main__":
    main()
