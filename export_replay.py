"""Generate the public replay and full-resolution scores from native QNX source-plant traces."""
import argparse
import base64
import gzip
from hashlib import sha256
import json
from pathlib import Path

import numpy as np


def read_course(directory, name, *, published=False):
    report = json.loads((directory/"course.json").read_bytes())
    launch = json.loads((directory/"launch.json").read_bytes())
    hashes = json.loads((directory/"readback.json").read_bytes())
    tape, = directory.glob("point_*.bin.gz")
    compressed = tape.read_bytes()
    if sha256(compressed).hexdigest() != hashes[tape.name]:
        raise ValueError("Physical tape differs from its readback")
    if published:
        case=json.loads((directory/"case.json").read_bytes())
        if case["mode"]!="fitted-ss-epi" or case["protocol"]!={"name":"identified-driver-static-hold",
                "alpha":.0451,"beta":1.848,"ambient_c":25.,"cap_c":35.}:
            raise ValueError("Unrecognized published controller or thermal law")
        source={"execution":"Published SS-Epi · Linux","source_adapter_sha256":launch["members"]["source_run.py"]}
    else:
        if launch["guest"] != "QNX 8.0.0 x86pc":
            raise ValueError("Unrecognized native guest")
        source={"execution":"Native QNX 8","binary_sha256":launch["sha256"]}
    dt = np.dtype([("tick","<u4"),("state","<f8",(24,))])
    rows = np.frombuffer(gzip.decompress(compressed), dtype=dt)
    if report["outcome"] != "complete" or len(rows) != 300000 or not np.array_equal(rows["tick"], np.arange(1,300001)):
        raise ValueError("Expected a complete five-minute point mission")
    state = rows["state"]
    error = 1000*(state[:,15:18]-state[:,18:21])
    error_mm = np.linalg.norm(error,axis=1)
    speed = np.abs(state[:,3:6]).max(axis=1)
    travel = np.abs(np.diff(state[:,:3], axis=0, prepend=[[-.6,.6,.6]])).cumsum(axis=0)
    heat = state[:,12:15]
    primary = report["metrics"]
    if abs(float(np.sqrt(np.mean(error_mm**2)))-1000*primary["position_rmse_m"]) > 1e-9:
        raise ValueError("Trace and primary evaluator disagree")
    m = dict(whole_rmse_mm=float(np.sqrt(np.mean(error_mm**2))), final_second_rmse_mm=float(np.sqrt(np.mean(error_mm[-1000:]**2))),
             peak_temperature_c=float(heat.max()), peak_speed_rad_s=float(speed.max()),
             violations_ms=dict(temperature=primary["over_cap_ms"], speed=primary["over_speed_ms"],
                                clipping=primary["torque_clipped_ms"]), total_joint_travel_rad=float(travel[-1].sum()),
             travel_by_joint_rad=travel[-1].tolist(), controller_updates=report["updates"], physics_steps=len(state))
    if not published:
        m["total_native_decisions"]=report["updates"]
    samples = np.column_stack((state[:,:3],heat,error[:,0],error[:,2],travel.sum(axis=1),speed))
    ix = np.r_[0, np.arange(49,len(state),50)]
    return dict(label=name, **source, physics_sha256=hashes[tape.name],metrics=m,
                columns=["q1","q2","q3","T1","T2","T3","error_x_mm","error_z_mm","joint_travel_rad","speed_rad_s"],
                samples=len(ix), first_tick=1, then_every_ms=50, dtype="float32le",
                data=base64.b64encode(samples[ix].astype("<f4").tobytes()).decode())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("direct",type=Path); p.add_argument("adaptive",type=Path); p.add_argument("output",type=Path)
    p.add_argument("--published",type=Path,help="Audited original fitted SS-Epi source course")
    p.add_argument("--reserve",type=Path,help="Audited matched-acquisition reserve course")
    a=p.parse_args()
    model=json.loads((Path(__file__).parent/"model/model.json").read_bytes())
    records=[read_course(a.direct,"Periodic hold"),read_course(a.adaptive,"Adaptive park")]
    if a.published:
        records.append(read_course(a.published,"Published SS-Epi",published=True))
    if a.reserve:
        records.append(read_course(a.reserve,"Reserve then move"))
    artifact=dict(target=model["target_m"],base=[model["parameters"]["base_x"],model["parameters"]["base_z"]],
                  length=model["parameters"]["length"],cap=35.,duration_s=300,controllers=records)
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/"evidence.js").write_text("globalThis.HOLD_EVIDENCE="+json.dumps(artifact,separators=(",",":"))+";\n")
    summary={r["label"]:{k:v for k,v in r.items() if k in ("execution","source_adapter_sha256","binary_sha256","physics_sha256","metrics")} for r in records}
    (a.output/"comparison.json").write_text(json.dumps(summary,indent=2))
    for label,r in summary.items():
        print(label, json.dumps(r["metrics"]),flush=True)


if __name__ == "__main__":
    main()
