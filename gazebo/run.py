"""Run the frozen point task with the released headless ROS 2/Gazebo graph on Linux."""
import argparse
import gzip
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

HERE=Path(__file__).resolve().parent
PACKAGE=HERE.parent
SUPPORT=HERE/"support"
RELEASE_ARGS=("task:=point","single_shooting:=True","epigraph:=True","nc:=3","dt:=0.05",
              "kp:=1000.0","kd:=10.0","ki:=0.0")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("policy",choices=("source","direct-phase","adaptive-static"))
    p.add_argument("output",type=Path)
    p.add_argument("--urdf",type=Path,required=True)
    p.add_argument("--tools",type=Path,required=True,help="Compiled witness, attach and paused-state probe")
    p.add_argument("--seconds",type=int,default=5)
    p.add_argument("--wall-timeout",type=int,default=1200)
    p.add_argument("--domain",type=int,default=107)
    p.add_argument("--applied-temperature",action="store_true",help="Feed measured applied-effort model heat back to the robot")
    p.add_argument("--elapsed-temperature",action="store_true",help="Integrate elapsed time using the previous consumed effort")
    p.add_argument("--flush-witness",action="store_true",help="Use the same per-tick recorder flush on the original observation control")
    p.add_argument("--delay-guard",action="store_true",help="Use the DART gravity observation adapter with the guard or handoff executable")
    route=p.add_mutually_exclusive_group()
    route.add_argument("--worker-json",type=Path,help="JSON array of arguments launching the QNX worker over SSH")
    route.add_argument("--port",type=int,help="Existing loopback peer or QNX relay")
    a=p.parse_args()
    if not (1<=a.seconds<=300 and 1<=a.domain<=230 and a.wall_timeout>0):
        p.error("Invalid horizon, local ROS domain or wall allowance")
    if (a.worker_json is None and a.port is None)!=(a.policy=="source"):
        p.error("Select a worker route for native control, or source for the released control")
    if a.elapsed_temperature and a.applied_temperature:
        p.error("Use one observed temperature method per mission")
    if a.delay_guard and a.policy!="direct-phase":
        p.error("The delay guard requires the direct-phase wire protocol")
    a.urdf=a.urdf.resolve(strict=True)
    a.tools=a.tools.resolve(strict=True)
    out=a.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    evidence=out/"evidence"
    evidence.mkdir()
    shutil.copyfile(SUPPORT/"arm_headless.launch.py",evidence/"arm_headless.launch.py")
    shutil.copyfile(SUPPORT/("arm_matched_start.py" if a.policy=="source" else "worker_matched_start.py"),
                    evidence/"arm_matched_start.py")
    (out/"step-dev").symlink_to(a.tools,target_is_directory=True)
    # Matching code imports the selected per-policy gate through this local path.
    # Invoke the runner using -c so its file's directory does not outrank evidence.
    env=os.environ.copy()
    env.update(ROS_DOMAIN_ID=str(a.domain),GZ_PARTITION="hold_position_"+str(os.getpid()),
               ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",OPENBLAS_NUM_THREADS="1",OMP_NUM_THREADS="1",
               PYTHONUNBUFFERED="1",KIC_OUTAGE_COMPLETION=str(out/"controller/completion.json"))
    env["PYTHONPATH"]=os.pathsep.join((str(evidence),str(SUPPORT),str(PACKAGE/"native"),env.get("PYTHONPATH","")))
    nodes=[sys.executable,"-B",str(SUPPORT/"gazebo_fitted_nodes.py")]
    model=PACKAGE/"model/model.json"
    if a.policy=="source":
        env.pop("KIC_OUTAGE_WORKER",None)
        controller=[*nodes,"source",str(model),str(out/"controller"),"--seconds",str(a.seconds)]
    else:
        env["KIC_OUTAGE_WORKER"]="1"
        worker_route=["--port",str(a.port)] if a.port is not None else ["--worker-json",str(a.worker_json.resolve(strict=True))]
        bridge="async_bridge.py" if a.delay_guard else "outage_gazebo_bridge.py"
        controller=[sys.executable,"-B",str(SUPPORT/bridge),str(a.urdf),str(model),
                    str(out/"controller"),"--seconds",str(a.seconds),"--policy",a.policy,*worker_route]
        # A ROS launch prefix receives the original executable and its generated ROS
        # arguments. Match our tested peer launch by executing only the worker argv.
        cfg=out/"worker.json"
        cfg.write_text(json.dumps(controller),encoding="utf8")
        controller=[sys.executable,"-c","import json,os,sys; a=json.load(open(sys.argv[1])); os.execvp(a[0],a)",str(cfg)]
    prefixes={"wbc_node":controller,"temperature_node":[*nodes,"temperature",str(model),str(out/"observer"),
                                                        "--seconds",str(a.seconds)]}
    if a.flush_witness or a.applied_temperature:
        env["KIC_PHYSICS_FLUSH_EACH_STEP"]="1"
    if a.applied_temperature:
        prefixes["temperature_node"].extend(["--applied-tape",str(out/"execution/field/physics.bin")])
    if a.elapsed_temperature:
        prefixes["temperature_node"].append("--elapsed-temperature")
    code=(SUPPORT/"arm_plant_run.py").read_bytes()
    cmd=[sys.executable,"-B","-",str(out),"field","smoke",str(a.wall_timeout),*RELEASE_ARGS,
         "--ros-world-service","--matched-start","--engine-start-state","--passive-task-tape",
         "--node-prefixes-json",json.dumps(prefixes,separators=(",",":")),"--physics-witness"]
    with (out/"field.log").open("xb") as log:
        result=subprocess.run(cmd,input=code,env=env,stdout=log,stderr=subprocess.STDOUT,cwd=out)
    if result.returncode:
        field=out/"execution/field"
        if all(item.is_file() for item in (field/"result.json",field/"physics.bin",field/"physics-state.bin",
                                           out/"controller/commands.jsonl")):
            from recover_field import recover
            recover(out,a.urdf,model,a.seconds,out/"recovered")
        raise SystemExit(f"Gazebo course exited {result.returncode}. See {out/'field.log'}.")
    field=out/"execution/field"
    for source,name in ((field/"physics.bin","physics.bin.gz"),(field/"physics-state.bin","physics-state.bin.gz"),
                        (out/"controller/commands.jsonl","commands.jsonl.gz")):
        with source.open("rb") as data,gzip.open(out/name,"xb",compresslevel=2) as zipped:
            shutil.copyfileobj(data,zipped)
    shutil.copyfile(out/"observer/temperature.jsonl.gz",out/"temperature.jsonl.gz")
    shutil.copyfile(out/"controller/completion.json",out/"completion.json")
    sys.path.insert(0,str(SUPPORT))
    from score_gazebo_matched import Geometry, grade, inputs, observer_input
    report=grade(*inputs(out),Geometry(a.urdf),json.loads(model.read_bytes()),a.seconds,None,
                 observer_input(out),origin_ns=1_000_000)
    if not report["complete_contiguous_requested_horizon"]:
        raise RuntimeError("The field tape did not cover the full declared horizon")
    (out/"field-grade.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf8")
    print(json.dumps(report,indent=2))


if __name__=="__main__":
    main()
