"""Regrade the shipped synchronous recordings with Python's standard library."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import tarfile

from audit_course import grade


HERE = Path(__file__).resolve().parent


def audit(selected):
    entries = json.loads((HERE / "recordings/manifest.json").read_bytes())["fixtures"]
    if selected:
        entries = {selected: entries[selected]}
    results = {}
    for name, entry in entries.items():
        folder = HERE / "recordings" / name
        model = (HERE / entry["model"]).read_bytes()
        path = folder / "guest-evidence.tar.gz"
        if sha256(path.read_bytes()).hexdigest() != entry["archive_sha256"]:
            raise ValueError(f"Recording digest changed for {name}")
        if sha256(model).hexdigest() != entry["model_sha256"]:
            raise ValueError(f"Model digest changed for {name}")
        with tarfile.open(path, "r:gz") as archive:
            result = grade(archive, json.loads(model), entry["seconds"] * 1000, entry["parking"])
        previous = folder / "independent-audit.json"
        if previous.is_file():
            expected = json.loads(previous.read_bytes())
            exact = ("physics_sha256", "joint_state_sha256", "physics_ticks", "control_releases",
                     "complete_transmitted_wrench_ticks", "over_speed_ms", "over_heat_ms",
                     "effort_clipped_ms", "out_of_joint_bounds_ms", "native_wire")
            if any(result[key] != expected[key] for key in exact):
                raise ValueError(f"Regrade differs from the frozen independent result for {name}")
        results[name] = result
    return results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture", help="Grade just this entry in recordings/manifest.json")
    parser.add_argument("--output", type=Path, help="Optional new output file")
    args = parser.parse_args()
    report = json.dumps(audit(args.fixture), indent=2, allow_nan=False) + "\n"
    if args.output:
        with args.output.open("x", encoding="utf-8") as output:
            output.write(report)
    print(report, end="")
