"""Check exact grid coverage when previously undecided target cells were subdivided."""
import argparse
from fractions import Fraction
from hashlib import sha256
import json
from pathlib import Path


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("certificates",type=Path,nargs="+")
    a=p.parse_args()
    keys=("source_wave_sha256","urdf_sha256","node","center_m","half_width_um","period_ms","quadratic_fraction")
    common=None
    proven=[]
    sources=[]
    for src in a.certificates:
        raw=src.read_bytes()
        spec,*rows=(json.loads(line) for line in raw.splitlines())
        if spec["kind"]!="specification" or not rows or rows[-1]["kind"]!="conclusion":
            raise ValueError("A completed component certificate is required")
        protocol={key:spec[key] for key in keys}
        if common is None:
            common=protocol
        if protocol!=common:
            raise ValueError("Component certificates refer to different physics or target regions")
        n=spec["cells_per_axis"]
        listed=set()
        for row in rows[:-1]:
            i,j=row["index"]
            if row["kind"]!="cell" or not (0<=i<n and 0<=j<n) or (i,j) in listed:
                raise ValueError("Unexpected or duplicated target cell")
            listed.add((i,j))
            # Check physical coordinates against the specification independently,
            # allowing only floating representation of the published source center.
            for axis,idx,center in (("x_m",i,common["center_m"][0]),("z_m",j,common["center_m"][2])):
                lo,hi=row[axis]
                half=common["half_width_um"]*1e-6
                expected=(center+half*(2*idx/n-1),center+half*(2*(idx+1)/n-1))
                if abs(lo-expected[0])>1e-13 or abs(hi-expected[1])>1e-13:
                    raise ValueError("Unexpected physical target box")
            if row["certified"]:
                heat,mechanics=row["thermal"],row["mechanics"]
                if not (mechanics["full_cover"] and heat["passes_cap"] and heat["peak_upper_global_c"]<=35.
                        and mechanics["verified_speed_upper_radps"]<=2. and mechanics["verified_effort_upper_nm"]<=2.7):
                    raise ValueError("A component lacks a complete safe mechanical and thermal cover")
                proven.append((Fraction(i,n),Fraction(i+1,n),Fraction(j,n),Fraction(j+1,n),row))
        sources.append(dict(file=src.name,sha256=sha256(raw).hexdigest(),cells_checked=len(listed)))
    if not proven:
        raise ValueError("No certified target cells")
    xknots=sorted({Fraction(0),Fraction(1),*(v for box in proven for v in box[:2])})
    zknots=sorted({Fraction(0),Fraction(1),*(v for box in proven for v in box[2:4])})
    missing=[]
    accepted=[]
    for x0,x1 in zip(xknots,xknots[1:]):
        for z0,z1 in zip(zknots,zknots[1:]):
            covers=[row for l,r,b,t,row in proven if l<=x0<=x1<=r and b<=z0<=z1<=t]
            if covers:
                accepted.append(min(covers,key=lambda row:row["thermal"]["peak_upper_global_c"]))
            else:
                missing.append([str(x0),str(x1),str(z0),str(z1)])
    report=dict(specification=common,sources=sources,full_cover=not missing,missing_normalized_boxes=missing,
                tiles_proved=len(accepted),total_tiles=(len(xknots)-1)*(len(zknots)-1),
                maximum_accepted_temperature_c=max(row["thermal"]["peak_upper_global_c"] for row in accepted),
                maximum_accepted_speed_rad_s=max(row["mechanics"]["verified_speed_upper_radps"] for row in accepted),
                maximum_accepted_effort_nm=max(row["mechanics"]["verified_effort_upper_nm"] for row in accepted))
    with a.output.open("x",encoding="utf8") as out:
        json.dump(report,out,indent=2,allow_nan=False)
        out.write("\n")
    print(json.dumps(report,allow_nan=False),flush=True)


if __name__=="__main__":
    main()
