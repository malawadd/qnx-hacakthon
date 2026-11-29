"""Export an offline, equal-duration comparison from the public signed DART fixtures."""
import argparse
from array import array
from base64 import b64encode
from hashlib import sha256
import json
import math
from pathlib import Path
import sys
import tarfile

from audit_course import INITIAL, JOINTS, PHYSICS, tool_point

HERE = Path(__file__).resolve().parent


def read_curve(name, spec, horizon):
    model = json.loads((HERE / spec["model"]).read_bytes())
    folder = HERE / "recordings" / name
    archive = folder / "guest-evidence.tar.gz"
    if sha256(archive.read_bytes()).hexdigest() != spec["archive_sha256"]:
        raise ValueError(f"Archive digest mismatch for {name}")
    with tarfile.open(archive, "r:gz") as tape:
        params = model["parameters"]
        course = json.load(tape.extractfile("course/score.json"))
        scored = course["policy"]
        if scored not in ("qnx", "windows", "source"):
            raise ValueError("Unexpected controller platform")
        phy = tape.extractfile("course/physics.bin").read()
        joints = tape.extractfile("course/joints.bin").read()
    if not phy.startswith(b"KICPHY01") or not joints.startswith(b"KICJNT01"):
        raise ValueError("Invalid tape header")
    count = 1000*horizon
    if len(phy)<8+count*PHYSICS.size or len(joints)<8+count*JOINTS.size:
        raise ValueError("Fixture ends before the paired horizon")
    protocol = model["protocol"]
    ambient = protocol["ambient_c"]
    heat = [ambient]*3
    peak_heat = ambient
    target = model["target_m"]
    travel = worst_speed = sum_squared = 0.
    hot = fast = 0
    prior = INITIAL
    points = array("f")
    def append(q, signed, velocity):
        points.extend([*q, *heat, signed[0], signed[2], travel, velocity])
    def offset(q):
        return [1000*(a-b) for a,b in zip(tool_point(q,params), target, strict=True)]
    append(prior,offset(prior),0.)
    for i in range(count):
        physical=PHYSICS.unpack_from(phy,8+i*PHYSICS.size)
        state=JOINTS.unpack_from(joints,8+i*JOINTS.size)
        if physical[0]!=state[0] or physical[1:4]!=((i+1)*1_000_000,1_000_000,7) or state[1:4]!=(physical[1],7,7):
            raise ValueError("Invalid physical-state alignment")
        heat=[t+.001*(-protocol["alpha"]*(t-ambient)+protocol["beta"]*abs(u)) for t,u in zip(heat,physical[7:10])]
        q=state[4:7]
        speed=max(map(abs,state[7:10]))
        worst_speed=max(worst_speed,speed)
        peak_heat=max(peak_heat,*heat)
        fast+=speed>2.+1e-10
        hot+=max(heat)>protocol["cap_c"]+1e-10
        travel+=sum(abs(x-y) for x,y in zip(q,prior))
        prior=q
        signed=offset(q)
        sum_squared+=sum(x*x for x in signed)
        if (i+1)%10==0:
            append(q,signed,speed)
    rmse=math.sqrt(sum_squared/count)
    if horizon==spec["seconds"] and (abs(rmse-course["whole_course_rmse_mm"])>1e-8 or fast!=course["over_speed_ms"] or hot!=course["over_heat_ms"]):
        raise ValueError("Exported trace disagrees with the signed course")
    if points.itemsize!=4:
        raise ValueError("Expected 32-bit floating point")
    if sys.byteorder!="little":
        points.byteswap()
    label="Published SS-Epi" if scored=="source" else ("Adaptive parking" if spec["parking"] else "Periodic hold")
    execution={"source":"Released solver","qnx":"Native QNX 8","windows":"Windows build"}[scored]
    return dict(label=label,execution=execution+" · fixed release schedule",samples=len(points)//10,
                metrics=dict(whole_rmse_mm=rmse,peak_temperature_c=peak_heat,peak_speed_rad_s=worst_speed,
                            total_joint_travel_rad=travel,violations_ms=dict(speed=fast,temperature=hot)),
                source_fixture=name,source_sha256=spec["archive_sha256"],data=b64encode(points.tobytes()).decode())


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    specs=json.loads((HERE/"recordings/manifest.json").read_bytes())["fixtures"]
    candidates=[n for n in specs if "travel" in n and specs[n]["seconds"]>=15]
    lead=max(candidates,key=lambda n:("qnx" in n,specs[n]["seconds"]))
    source=next(n for n in specs if n.startswith("released-"))
    horizon=min(specs[lead]["seconds"],specs[source]["seconds"])
    parking=[n for n,s in specs.items() if s["parking"] and s["seconds"]>=horizon]
    order=[lead,source]
    if parking:
        order.append(max(parking,key=lambda n:("qnx" in n,specs[n]["seconds"])))
    rows=[read_curve(n,specs[n],horizon) for n in order]
    model=json.loads((HERE/specs[lead]["model"]).read_bytes())
    params=model["parameters"]
    result=dict(duration_s=horizon,sample_s=.01,base=[params["base_x"],params["base_z"]],
                length=params["length"],target=model["target_m"],controllers=rows)
    a.output.write_text("globalThis.SYNC_EVIDENCE="+json.dumps(result,separators=(",",":"))+";\n",encoding="utf8")
    print("Exported",horizon,"s",[(r["execution"],r["metrics"]["whole_rmse_mm"]) for r in rows])


if __name__=="__main__":
    main()
