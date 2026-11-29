"""Compile the DART field tapes and pose observer against Gazebo Harmonic's Jazzy vendor SDK."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parent


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("output",type=Path)
    p.add_argument("--vendor-root",type=Path,action="append",default=[],
                   help="Additional Jazzy opt directory for a split header/library installation")
    p.add_argument("--cxx",default="g++")
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    roots=[*a.vendor_root,Path("/opt/ros/jazzy/opt")]
    includes=[]
    for root in roots:
        for vendor in sorted(root.glob("*/include")):
            includes.extend([vendor,*sorted(d for d in vendor.glob("*") if d.is_dir()),
                             *sorted(d for d in vendor.glob("*/*") if d.is_dir())])
    flags=[element for path in dict.fromkeys(includes) for element in ("-isystem",str(path))]
    libs=[]
    for vendor,name in (("gz_sim_vendor","gz-sim8"),("gz_common_vendor","gz-common5"),
                        ("gz_transport_vendor","gz-transport13"),("gz_msgs_vendor","gz-msgs10"),
                        ("sdformat_vendor","sdformat14"),("gz_math_vendor","gz-math7")):
        locations=[root/vendor/"lib" for root in roots]
        lib=next((folder for folder in locations if (folder/("lib"+name+".so")).exists()),None)
        if lib is None:
            raise FileNotFoundError(f"Install the {vendor} development library, lib{name}.so")
        libs.extend(["-L"+str(lib),"-l"+name])
    libs.append("-lprotobuf")
    evidence={}
    for name in ("arm_physics_witness","arm_physics_attach","arm_pose_probe"):
        is_plugin=name=="arm_physics_witness"
        target=a.output/("libarm_physics_witness.so" if is_plugin else name)
        source=HERE/"support"/(name+".cc")
        cmd=[a.cxx,"-std=c++17","-O1","-Wall","-Wextra",*flags]
        if is_plugin:
            cmd+=["-fPIC","-shared","-Wl,-z,defs"]
        cmd+=[str(source),"-o",str(target),*libs]
        subprocess.run(cmd,check=True)
        deps=subprocess.run(["ldd",str(target)],capture_output=True,text=True,check=True)
        if "not found" in deps.stdout:
            raise RuntimeError(deps.stdout)
        evidence[name]=dict(source_sha256=sha256(source.read_bytes()).hexdigest(),
                            binary_sha256=sha256(target.read_bytes()).hexdigest(),command=cmd,dependencies=deps.stdout)
    (a.output/"build.json").write_text(json.dumps(evidence,indent=2)+"\n",encoding="utf8")


if __name__=="__main__":
    main()
