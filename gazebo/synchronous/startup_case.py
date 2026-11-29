"""Run the shared 165 ms startup test using the published SS-Epi solver."""
import argparse
import os
from pathlib import Path
from time import time
from types import SimpleNamespace
from uuid import uuid4

import numpy as np
import physics_course as field


def run(startup, model, output, plugins):
    for name in ("liboutage_arm_gate.so", "libarm_physics_witness.so"):
        if not (plugins / name).is_file():
            raise FileNotFoundError(plugins / name)
    os.environ["GZ_PARTITION"] = "hold_position_startup_" + uuid4().hex[:12]
    for key, directory in (("GZ_SIM_SYSTEM_PLUGIN_PATH", plugins),
                           ("GZ_SIM_RESOURCE_PATH", field.get_package_share_path("arm_description").parent)):
        os.environ[key] = str(directory.resolve()) + os.pathsep + os.environ.get(key, "")
    output = output.resolve()
    output.parent.mkdir(parents=True, exist_ok=True)
    solver = field.ReleasedController

    class StartupController:
        def __init__(self, case):
            self.solver = solver(case)
            self.arm = field.pin.buildModelFromUrdf(str(field.ARM / "arm.urdf"))
            self.arm.gravity.linear = np.asarray(field.GRAVITY)
            self.data = self.arm.createData()

        def command(self, tick, q, v, heat):
            if tick >= 165:
                return self.solver.command(tick - 165, q, v, heat)
            if startup == "gravity":
                return field.pin.computeGeneralizedGravity(self.arm, self.data, q).copy()
            return np.zeros(3)

    field.ReleasedController = StartupController
    try:
        field.run(SimpleNamespace(policy="source", seconds=5, model=model, output=output, deadline=time()+850,
                                 omit_scene_services=False, controller_world_gravity=False,
                                 parking=False, port=None, grade_only=False, defer_grade=False))
    finally:
        field.ReleasedController = solver


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("startup", choices=("zero", "gravity"))
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--plugins", type=Path, required=True)
    args = parser.parse_args()
    run(args.startup, args.model, args.output, args.plugins)
