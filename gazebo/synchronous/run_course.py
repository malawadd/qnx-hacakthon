"""Run the synchronous course from the reader's sourced ROS Jazzy installation."""

import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import tarfile
from time import time
from uuid import uuid4


HERE = Path(__file__).resolve().parent
TRAVEL = HERE.parents[1] / "native/travel/model.json"
TAPE = ("physics.bin", "joints.bin", "controller.jsonl", "score.json", "authority.json",
        "plant-provenance.json", "run-complete.json", "native.requests.bin.gz", "native.replies.bin.gz")


def course(args):
    from ament_index_python.packages import get_package_share_path

    output = args.output.resolve()
    if output.exists():
        raise FileExistsError(output)
    plugins = args.plugins.resolve()
    for name in ("liboutage_arm_gate.so", "libarm_physics_witness.so"):
        if not (plugins / name).is_file():
            raise FileNotFoundError(plugins / name)
    default_model = HERE / "author-model.json" if args.policy == "source" else TRAVEL
    model = args.model or default_model
    arm_share = get_package_share_path("arm_description").parent
    env = {**os.environ, "GZ_PARTITION": f"hold_position_sync_{uuid4().hex[:12]}",
           "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1",
           "GZ_SIM_SYSTEM_PLUGIN_PATH": str(plugins) + os.pathsep + os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
           "GZ_SIM_RESOURCE_PATH": str(arm_share) + os.pathsep + os.environ.get("GZ_SIM_RESOURCE_PATH", "")}
    output.parent.mkdir(parents=True, exist_ok=True)
    argv = [sys.executable, "-Bu", str(HERE / "physics_course.py"), args.policy, str(args.seconds),
            str(model.resolve()), str(output), "--deadline", str(time() + args.wall_timeout)]
    if args.port:
        argv += ["--port", str(args.port)]
    if args.controller_world_gravity:
        argv += ["--controller-world-gravity"]
    if args.parking:
        argv += ["--parking"]
    with subprocess.Popen(argv, env=env, start_new_session=True) as process:
        try:
            rc = process.wait(timeout=args.wall_timeout + 10)
        except (KeyboardInterrupt, subprocess.TimeoutExpired):
            os.killpg(process.pid, signal.SIGTERM)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
            raise
    if output.is_dir():
        with tarfile.open(output / "guest-evidence.tar.gz", "x:gz", compresslevel=5) as archive:
            for name in TAPE:
                item = output / name
                if item.is_file():
                    archive.add(item, arcname=f"course/{name}", recursive=False)
    return rc


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("policy", choices=("source", "windows", "qnx"))
    parser.add_argument("seconds", type=int)
    parser.add_argument("output", type=Path)
    parser.add_argument("--plugins", type=Path, required=True)
    parser.add_argument("--model", type=Path)
    parser.add_argument("--port", type=int)
    parser.add_argument("--controller-world-gravity", action="store_true")
    parser.add_argument("--parking", action="store_true")
    parser.add_argument("--wall-timeout", type=int, default=5400)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300 or args.wall_timeout <= 0 or (args.policy != "source") != bool(args.port):
        parser.error("Use a 1–300 second course and set the native service port for QNX or Windows")
    raise SystemExit(course(args))
