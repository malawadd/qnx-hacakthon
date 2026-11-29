"""Build the synchronous actuator and the existing Gazebo physics witness."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import subprocess


HERE = Path(__file__).resolve().parent
LIBRARIES = (
    ("gz_sim_vendor", "gz-sim8"), ("gz_common_vendor", "gz-common5"),
    ("gz_msgs_vendor", "gz-msgs10"), ("sdformat_vendor", "sdformat14"),
    ("gz_math_vendor", "gz-math7"),
)


def build(output, roots, cxx):
    include = []
    for root in roots:
        for vendor in sorted(root.glob("*/include")):
            include.extend([vendor, *(p for p in sorted(vendor.glob("*")) if p.is_dir()),
                            *(p for p in sorted(vendor.glob("*/*")) if p.is_dir())])
    flags = [argument for path in dict.fromkeys(include) for argument in ("-isystem", str(path))]
    libraries = []
    for vendor, name in LIBRARIES:
        candidates = [root / vendor / "lib" for root in roots]
        location = next((path for path in candidates if (path / f"lib{name}.so").is_file()), None)
        if location is None:
            raise FileNotFoundError(f"The {vendor} development library lib{name}.so is required")
        libraries.extend([f"-L{location}", f"-l{name}"])
    libraries.append("-lprotobuf")
    output.mkdir(parents=True, exist_ok=False)
    sources = {"liboutage_arm_gate.so": HERE / "arm_gate.cc",
               "libarm_physics_witness.so": HERE.parent / "support/arm_physics_witness.cc"}
    result = {}
    for name, source in sources.items():
        destination = output / name
        command = [cxx, "-std=c++17", "-O1", "-Wall", "-Wextra", "-fPIC", "-shared", "-Wl,-z,defs",
                   *flags, str(source), "-o", str(destination), *libraries]
        subprocess.run(command, check=True)
        dependencies = subprocess.check_output(["ldd", str(destination)], text=True)
        if "not found" in dependencies:
            raise ValueError(dependencies)
        result[name] = {"source_sha256": sha256(source.read_bytes()).hexdigest(),
                        "binary_sha256": sha256(destination.read_bytes()).hexdigest(),
                        "command": command, "dependencies": dependencies}
    (output / "build.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--vendor-root", type=Path, action="append", default=[])
    parser.add_argument("--cxx", default="g++")
    args = parser.parse_args()
    build(args.output, [*args.vendor_root, Path("/opt/ros/jazzy/opt")], args.cxx)
