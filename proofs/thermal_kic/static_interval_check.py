"""Exclude stationary holds by interval arithmetic on two absolute link angles."""
import argparse
from collections import Counter
from decimal import Decimal
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import mpmath as mp

iv=mp.iv


def gravity_from_world(path):
    if path is None:
        return "9.81", {"model": "Pinocchio source default", "vertical_acceleration_m_s2": "-9.81"}
    world = ET.parse(path).getroot().find("world")
    if world is None or world.findtext("gravity") is None:
        raise ValueError("World contains no explicit gravity vector")
    x, y, z = map(Decimal, world.findtext("gravity").split())
    if x != 0 or y != 0 or not z.is_finite() or z >= 0:
        raise ValueError("This proof requires vertical downward gravity")
    return str(-z), {"model": "SDF world", "file": path.name,
                     "sha256": sha256(path.read_bytes()).hexdigest(),
                     "vertical_acceleration_m_s2": str(z)}


def constants(urdf):
    root=ET.parse(urdf).getroot()
    mass=[];cx=[];cz=[]
    for i in range(1,4):
        j=root.find(f"joint[@name='JOINT_{i}']")
        inertial=root.find("link[@name='"+j.find("child").attrib["link"]+"']/inertial")
        mass.append(iv.mpf(inertial.find("mass").attrib["value"]))
        x,_,z=inertial.find("origin").attrib["xyz"].split()
        cx.append(iv.mpf(x));cz.append(iv.mpf(z))
    return mass,cx,cz


def exclusion(geometry,x_bounds,z_bounds,cap,target,gravity="9.81"):
    # θ1 and θ2 are absolute link headings, independently enclosed. The tool
    # constraint determines sin and cos of the final link without an IK branch.
    m,cx,cz=geometry
    a,b=iv.mpf(x_bounds),iv.mpf(z_bounds)
    c1,c2=iv.cos(a),iv.cos(b)
    s1,s2=iv.sin(a),iv.sin(b)
    L=iv.mpf(".19")
    s3=(target[0]-L)/L-s1-s2
    c3=-target[1]/L-c1-c2
    unit=s3**2+c3**2
    if unit<1 or unit>1:return "third-link length"
    downstream=iv.mpf(0)
    joint=iv.mpf(0)
    for j,(s,c) in reversed(list(enumerate(((s1,c1),(s2,c2),(s3,c3))))):
        joint+=iv.mpf(gravity)*(m[j]*(cx[j]*c-cz[j]*s)+downstream*L*s)
        if joint>cap or joint < -cap: return "motor "+str(j+1)
        downstream+=m[j]
    return None


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("urdf","output"):p.add_argument(key,type=Path)
    p.add_argument("--index",type=int,default=85)
    p.add_argument("--half-width-deg",default="0")
    p.add_argument("--world",type=Path)
    a=p.parse_args()
    iv.dps=40
    geom=constants(a.urdf)
    gravity, provenance = gravity_from_world(a.world)
    if mp.mpf(a.half_width_deg)<0:raise ValueError("Negative half width")
    angle=2*iv.pi*a.index/128+iv.mpf([-1,1])*iv.mpf(a.half_width_deg)*iv.pi/180
    target=(iv.mpf(".3")+iv.mpf(".1")*iv.cos(angle),iv.mpf("-.4")+iv.mpf(".1")*iv.sin(angle))
    cap=iv.mpf(".15")
    # Known sustainable source point checks that valid small boxes survive the test.
    control=exclusion(geom,[-.008825,-.008823],[-.405730,-.405726],cap,(iv.mpf(".30"),iv.mpf("-.40")),gravity)
    if control is not None:raise RuntimeError("Source positive-control box was wrongly excluded: "+control)
    pending=[(-4.,4.,-4.,4.,0)]
    eliminated=Counter();splits=0;unresolved=0;depth=0
    while pending:
        lo,hi,lower,upper,d=pending.pop()
        depth=max(d,depth)
        reason=exclusion(geom,[lo,hi],[lower,upper],cap,target,gravity)
        if reason:
            eliminated[reason]+=1
            continue
        if d>=44:
            unresolved+=1
            if unresolved>=32:break
            continue
        splits+=1
        if d%2==0:
            mid=(lo+hi)*.5;pending.extend(((lo,mid,lower,upper,d+1),(mid,hi,lower,upper,d+1)))
        else:
            mid=(lower+upper)*.5;pending.extend(((lo,hi,lower,mid,d+1),(lo,hi,mid,upper,d+1)))
    report=dict(target_index=a.index,half_width_degrees=a.half_width_deg,target_xz_m=[str(x) for x in target],precision_decimal_digits=iv.dps,
        gravity=provenance,torque_threshold_nm=".15",angle_cover_rad=[-4,4],variables="absolute inclinations of links 1 and 2, modulo 2π",
        initial_box_area_rad2=64,source_feasible_control_retained=control is None,
        discarded=dict(eliminated),bisected=splits,max_depth=depth,unresolved_leaves=unresolved,
        queued_after_stop=len(pending),complete_exclusion=not pending and unresolved==0,
        library_version=mp.__version__,unit_test="third link must have squared length one after eliminating its sine and cosine")
    with a.output.open("x") as f:json.dump(report,f,indent=2)
    print(json.dumps(report,ensure_ascii=True),flush=True)


if __name__=="__main__":main()
