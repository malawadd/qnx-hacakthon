"""Export matched five-second Gazebo traces for the offline operator replay."""
import argparse
import base64
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/"support"))
from grade import Geometry
from score_gazebo_matched import PHYSICS, STATE

COURSES=(("qnx-guard-5s","Delay-aware periodic hold","Native QNX 8"),
         ("published-ss-epi-5s","Published SS-Epi","Released controller · ROS 2 Jazzy"),
         ("qnx-periodic-5s","Original periodic hold","Native QNX 8"),
         ("windows-guard-5s","Delay-aware periodic hold (Windows)","Windows · recorded field trial"),
         ("windows-periodic-5s","Original periodic hold (Windows)","Windows · recorded field trial"))


def read_case(folder,label,platform,geometry,model):
    grade=json.loads((folder/"grade.json").read_bytes())["common_physical_release"]
    if grade["field_clock_origin_ns"]!=1_000_000 or grade["scored_physics_ticks"]!=5000:
        raise ValueError("Replay requires the common initial epoch and all 5,000 scored samples")
    protocol=model["protocol"]
    heat=[protocol["ambient_c"]]*3
    travel=0.
    previous=None
    squares=[]
    values=[]
    with gzip.open(folder/"physics.bin.gz","rb") as torques,gzip.open(folder/"physics-state.bin.gz","rb") as joints:
        if torques.read(8)!=b"KICPHY01" or joints.read(8)!=b"KICJNT01":
            raise ValueError("Unrecognized Gazebo physics tape")
        for tick in range(1,5002):
            step,stamp,dt,mask,_,_,_,*u=PHYSICS.unpack(torques.read(PHYSICS.size))
            count,when,pm,vm,*qv=STATE.unpack(joints.read(STATE.size))
            if step!=count or stamp!=when or stamp!=1_000_000*tick or dt!=1_000_000 or pm!=7 or vm!=7 or (tick>1 and mask!=7):
                raise ValueError(f"Incomplete Gazebo state at physical tick {tick}")
            heat=[t+.001*(-protocol["alpha"]*(t-protocol["ambient_c"])+protocol["beta"]*abs(tau))
                  for t,tau in zip(heat,u)]
            q,v=qv[:3],qv[3:]
            if previous is not None:
                travel+=sum(abs(new-old) for new,old in zip(q,previous))
            previous=q
            tip=geometry.forward(q)
            dx,dy,dz=(1000*(x-y) for x,y in zip(tip,model["target_m"]))
            if tick>1:
                squares.append(dx*dx+dy*dy+dz*dz)
            values.append([*q,*heat,dx,dz,travel,max(map(abs,v))])
    rmse=math.sqrt(sum(squares)/len(squares))
    if abs(rmse-grade["whole_course_tool_rmse_mm"])>1e-8 or abs(travel-grade["total_absolute_joint_travel_rad"])>1e-8:
        raise ValueError("Displayed samples disagree with the independent field evaluator")
    metrics=dict(whole_rmse_mm=rmse,peak_temperature_c=grade["delivered_effort_thermal_model_peak_c"],
                 peak_speed_rad_s=grade["maximum_joint_speed_rad_s"],total_joint_travel_rad=travel,
                 violations_ms=dict(speed=grade["over_speed_ms"],temperature=grade["over_temperature_ms"]))
    status_file=folder/"execution-status.json"
    if status_file.is_file():
        status=json.loads(status_file.read_bytes())
        if not status["course_completed_by_field_runner"]:
            platform+=f" · last command at {status['last_command_ns']/1e9:.3f} s"
    return dict(label=label,execution=platform,metrics=metrics,samples=len(values),sample_s=.001,
                physics_sha256=sha256((folder/"physics.bin.gz").read_bytes()).hexdigest(),
                data=base64.b64encode(np.asarray(values,dtype="<f4").tobytes()).decode("ascii"))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("urdf",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    geometry=Geometry(args.urdf)
    model=json.loads((HERE.parent/"model/model.json").read_bytes())
    rows=[(name,read_case(HERE/"recordings"/name,label,platform,geometry,model))
          for name,label,platform in COURSES if (HERE/"recordings"/name/"grade.json").is_file()]
    lookup=dict(rows)
    first="qnx-guard-5s" if "qnx-guard-5s" in lookup else "windows-guard-5s"
    ordered=[lookup[first],*[r for name,r in rows if name!=first]]
    public=dict(duration_s=5,sample_s=.001,target=model["target_m"],length=geometry.lengths[0],
                base=[geometry.origin_x,geometry.origin_z],controllers=ordered)
    args.output.write_text("globalThis.GAZEBO_EVIDENCE="+json.dumps(public,separators=(",",":"))+";\n",encoding="utf8")
    print("Prepared",len(rows),"full-rate field recordings",flush=True)


if __name__=="__main__":
    main()
