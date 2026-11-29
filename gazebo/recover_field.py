"""Save complete physical samples from a closed asynchronous course, including a timeout."""
import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path
import sys

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/"support"))
from score_gazebo_matched import Geometry, PHYSICS, grade


def recover(run, urdf, model, seconds, output):
    engine=run/"execution/field"
    result=json.loads((engine/"result.json").read_bytes())
    torques,states=engine/"physics.bin",engine/"physics-state.bin"
    commands=run/"controller/commands.jsonl"
    observer=run/"observer/temperature.jsonl.gz"
    report=grade(torques,states,commands,Geometry(urdf),json.loads(model.read_bytes()),seconds,output,
                 (observer,True),origin_ns=1_000_000)
    with gzip.open(output/"commands.jsonl.gz","rb") as f:
        stamps=[json.loads(line)["sim_stamp_ns"] for line in f]
    end=report["first_and_last_scored_physics_clock_ns"][1]
    last_stamp=max(s for s in stamps if s<=end)
    tail=0
    previous=None
    with gzip.open(output/"physics.bin.gz","rb") as f:
        if f.read(8)!=b"KICPHY01":
            raise ValueError("Missing signed effort trace")
        while block:=f.read(PHYSICS.size):
            row=PHYSICS.unpack(block)
            if row[1]>last_stamp:
                command=row[7:10]
                tail=tail+1 if previous==command else 1
                previous=command
    source_digests={}
    for name,file in (("physics",torques),("joints",states),("commands",commands),("observer",observer)):
        if file.is_file():
            source_digests[name]=sha256(file.read_bytes()).hexdigest()
    completion=dict(requested_seconds=seconds, field_runner_completed=result["completed"],
          wall_s=result["wall_elapsed_s"],reported_error=result.get("error"),
          last_physical_end_ns=end,physical_window_fully_scored=report["complete_contiguous_requested_horizon"],
          commands_in_scored_window=sum(s<=end for s in stamps),last_command_within_scored_physics_ns=last_stamp,
          tail_without_new_command_ms=(end-last_stamp)/1e6,trailing_identical_actuator_ticks_after_last_command=tail,
          original_tape_sha256=source_digests)
    for name,payload in (("field-grade",report),("coverage",completion)):
        (output/(name+".json")).write_text(json.dumps(payload,indent=2,allow_nan=False)+"\n",encoding="utf8")
    print(json.dumps({**completion,"rmse_mm":report["whole_course_tool_rmse_mm"]}),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("run","urdf","model","output"):
        p.add_argument(name,type=Path)
    p.add_argument("--seconds",type=int,required=True)
    a=p.parse_args()
    recover(a.run,a.urdf,a.model,a.seconds,a.output)
