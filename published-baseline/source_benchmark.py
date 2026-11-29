"""Run the released SS-Epi/HQP arm controller on the matched Pinocchio plant."""

import argparse
from importlib.metadata import version
import gzip
from hashlib import sha256
import json
import math
import os
from pathlib import Path
from struct import Struct
from types import SimpleNamespace


for setting in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[setting] = "1"

import numpy as np
import pinocchio as pin
from ament_index_python.packages import get_package_share_directory
from hierarchical_qp import hierarchical_qp
from whole_body_controller.arm import control_tasks_ss_epi
from whole_body_controller.arm import whole_body_controller
from whole_body_controller import wbc_node
from whole_body_controller.utils.temperature_node import ActuatorsTemperature


SOURCE_SHA256 = {
    "arm.urdf": "c7536ced7ed3823c83824b428850ac8cfa8c7272583deef232961bb8209730ec",
    "wbc_node.py": "b640d8d27f73ae4ee5744baab8a8a0ac111328a74d281c1e84d73aaab952563d",
    "control_tasks_ss_epi.py": "5eae4832b8cbd7af991b8a46b3ae4f5879873940480d3ad20a5fd895267a2a5b",
    "whole_body_controller.py": "762b6b9453fdca97b1da9aa2664383956fa342449fc5e88bc53183a4cec3051b",
    "hierarchical_qp.py": "797e2dd0eb1bb6e11b90707e592397fa9ddf8cac4dc1e6d99152146da2553518",
}
SOURCE_MODEL = {"alpha": .1, "beta": 10., "ambient_c": 25., "cap_c": 40.}
ROW = Struct("<I24d")


def verify_source():
    urdf = Path(get_package_share_directory("arm_description")) / "urdf/arm.urdf"
    modules = (wbc_node, control_tasks_ss_epi, whole_body_controller, hierarchical_qp)
    paths = (urdf, *(Path(module.__file__) for module in modules))
    for path in paths:
        actual = sha256(path.read_bytes()).hexdigest()
        if SOURCE_SHA256[path.name] != actual:
            raise ValueError(f"Released source digest mismatch for {path.name}")


def run(args, manifest):
    actual = whole_body_controller.WholeBodyController("arm", ss=True, epi=True, cbf=False, hqp=True)
    actual.n_c = 3
    actual.task = "point"
    tasks = actual._control_tasks
    tasks.dt, tasks.k_p, tasks.k_d, tasks.k_i = .05, 1000., 10., 0.
    case = manifest["protocol"] if manifest else SOURCE_MODEL
    alpha, beta, ambient, cap = [case[name] for name in ("alpha", "beta", "ambient_c", "cap_c")]
    if manifest:
        tasks.alpha, tasks.beta, tasks.T_0, tasks.T_max = alpha, beta, np.full(3, ambient), cap
    plant = tasks.robot_wrapper
    model = plant.model
    frame = model.getFrameId(plant.ee_name)
    data = model.createData()
    observed = []
    node = SimpleNamespace(task="point", time=0., timer_period=.0025, ss=True, wbc=actual,
                           k_p=.001, k_d=.0001, joint_command_pub=SimpleNamespace(publish=observed.append))
    target = np.asarray(manifest["target_m"] if manifest else [.30, -.16, -.40])
    zeros = np.zeros(3)
    node.get_ref = (lambda: (target, zeros, zeros)) if manifest else (lambda: wbc_node.WBCController.get_ref(node))
    q, v = np.array([-.6, .6, .6]), np.zeros(3)
    heat = np.full(3, ambient)
    thermal_callback = SimpleNamespace(timer_period=.001, alpha=alpha, beta=beta, temp_0=heat.copy(),
                                       temp=heat.copy(), tau=zeros, temperature_pub=SimpleNamespace(publish=lambda _: None))
    command = zeros
    sq_errors = []
    peak_speed = peak_effort = 0.
    peak_heat = heat.copy()
    over_speed = over_heat = clipped = updates = 0
    with gzip.open(args.trace, "xb", compresslevel=3) as trace:
        for tick in range(args.seconds * 1000):
            if tick % 5 in (0, 3):
                observed.clear()
                node.counter = 1
                node.joint_positions, node.joint_velocities = q, v
                node.temp = heat if manifest else thermal_callback.temp
                wbc_node.WBCController.timer_callback(node)
                if len(observed) != 1:
                    raise RuntimeError("The released simulator callback did not publish one torque decision")
                command = np.asarray(observed[0].data)
                if command.shape != (3,) or not np.isfinite(command).all():
                    raise ValueError("Released controller produced an invalid effort command")
                updates += 1
            applied = np.clip(command, -2.7, 2.7)
            thermal_callback.tau = command.copy()
            ActuatorsTemperature.timer_callback(thermal_callback)
            heat += .001 * (-alpha * (heat - ambient) + beta * np.abs(applied))
            accel = pin.aba(model, data, q, v, applied).copy()
            half_v = v + .0005 * accel
            half_q = pin.integrate(model, q, .0005 * v)
            amid = pin.aba(model, data, half_q, half_v, applied).copy()
            q = pin.integrate(model, q, .001 * half_v)
            v = v + .001 * amid
            pin.framesForwardKinematics(model, data, q)
            xyz = data.oMf[frame].translation.copy()
            row = np.concatenate((q, v, command, applied, heat, xyz, target, thermal_callback.temp))
            trace.write(ROW.pack(tick + 1, *row))
            sq_errors.append(float(np.sum((xyz - target) ** 2)))
            speed = float(np.max(abs(v)))
            peak_speed = max(peak_speed, speed)
            peak_heat = np.maximum(peak_heat, heat)
            peak_effort = max(peak_effort, float(np.max(abs(applied))))
            over_speed += speed > 2. + 1e-10
            over_heat += float(np.max(heat)) > cap + 1e-10
            clipped += bool(np.any(abs(command - applied) > 1e-10))
            if np.any(q < model.lowerPositionLimit) or np.any(q > model.upperPositionLimit):
                raise ValueError(f"Source joint position limit exceeded at tick {tick + 1}")
    return {"mode": "fitted-ss-epi" if manifest else "original-ss-epi", "seconds": args.seconds,
            "physics_ticks": len(sq_errors), "controller_updates": updates, "target_m": target.tolist(),
            "thermal_model": case, "source_sha256": SOURCE_SHA256,
            "source_release": "03bb8817ecaa8c4adbadf67b9f69136495f78cde",
            "hierarchical_qp_revision": "2139fa438300ac0fa14ad514f18a175319a93bab",
            "gain_configuration": {"kp": 1000., "kd": 10., "ki": 0., "nc": 3, "dt_s": .05,
                                   "single_shooting": True, "epigraph": True, "hqp": True, "cbf": False},
            "versions": {"pinocchio": pin.__version__, **{name: version(name) for name in
                         ("numpy", "scipy", "qpsolvers", "quadprog", "PyYAML")}},
            "whole_course_rmse_mm": 1000. * math.sqrt(sum(sq_errors) / len(sq_errors)),
            "last_second_rmse_mm": 1000. * math.sqrt(sum(sq_errors[-1000:]) / 1000),
            "peak_temperature_c_by_motor": peak_heat.tolist(), "peak_speed_rad_s": peak_speed,
            "peak_applied_effort_nm": peak_effort, "overspeed_ms": over_speed,
            "over_temperature_ms": over_heat, "effort_clipped_ms": clipped}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", type=Path, help="The frozen public node-73 adverse model.")
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--score", type=Path, required=True)
    parser.add_argument("--trace", type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.seconds <= (300 if args.model else 60) or args.score.exists() or args.trace.exists():
        parser.error("Use a declared 1–60/300 second horizon and fresh output files")
    verify_source()
    manifest = json.loads(args.model.read_bytes()) if args.model else None
    report = run(args, manifest)
    with args.score.open("x", encoding="utf-8") as handler:
        json.dump(report, handler, indent=2, allow_nan=False)
        handler.write("\n")
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
