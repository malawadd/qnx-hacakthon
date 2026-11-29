"""Matched cold acquisition on the released arm with the known 100 g tip mass."""

import argparse
from collections import deque
from contextlib import ExitStack
from datetime import datetime, timedelta, timezone
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
from struct import Struct
import sys
from time import perf_counter, perf_counter_ns
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "gazebo/synchronous"))
from portable_source_benchmark import (get_package_share_directory, np, pin, verify_source,
                                        wbc_node, whole_body_controller)


TRACE = Struct("<IQ18d")


def save(path, result):
    staging = path.with_suffix(".tmp")
    staging.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    staging.replace(path)


def append_payload(model, config):
    frame_id = model.getFrameId(config["point_payload_frame"])
    if frame_id >= len(model.frames):
        raise ValueError("The released endpoint frame is missing")
    frame = model.frames[frame_id]
    inertia = pin.Inertia(config["point_payload_kg"], np.zeros(3), np.zeros((3, 3)))
    model.appendBodyToJoint(frame.parentJoint, inertia, frame.placement)
    if (model.nq, model.nv) != (3, 3) or not np.array_equal(model.gravity.linear, config["gravity_m_s2"]):
        raise ValueError("Mismatched source joint model or gravity")
    return frame_id


class Stationary:
    def __init__(self, model, config):
        self.model, self.data = model, model.createData()
        profile = config["stationary_acquisition"]
        self.duration = profile["duration_s"]
        self.kp, self.kd = profile["acceleration_feedback_kp"], profile["acceleration_feedback_kd"]
        self.start = np.asarray(config["initial_q_rad"])
        self.delta = np.asarray(config["park_q_rad"]) - self.start

    def command(self, tick, q, v, heat):
        s = min(1., tick * .001 / self.duration)
        phase = s**3 * (10. + s * (-15. + 6. * s))
        velocity = 30. * s**2 * (1. - s)**2 / self.duration
        acceleration = 60. * s * (1. - s) * (1. - 2. * s) / self.duration**2
        desired = (self.delta * acceleration + self.kd * (self.delta * velocity - v)
                   + self.kp * (self.start + self.delta * phase - q))
        return pin.rnea(self.model, self.data, q, v, desired).copy()


class Released:
    def __init__(self, config, actual_plant):
        controller = whole_body_controller.WholeBodyController("arm", ss=True, epi=True, cbf=False, hqp=True)
        controller.n_c = 3
        controller.task = "point"
        tasks = controller._control_tasks
        thermal = config["thermal_model"]
        tasks.dt, tasks.k_p, tasks.k_d, tasks.k_i = .05, 1000., 10., 0.
        tasks.alpha, tasks.beta = thermal["alpha"], thermal["beta"]
        tasks.T_0, tasks.T_max = np.full(3, thermal["ambient_c"]), thermal["cap_c"]
        robot = tasks.robot_wrapper
        append_payload(robot.model, config)
        robot.data = robot.model.createData()
        q, v = np.asarray(config["initial_q_rad"]), np.asarray(config["initial_v_rad_s"])
        probe = actual_plant.createData()
        if (not np.array_equal(robot.mass(q), pin.crba(actual_plant, probe, q))
                or not np.array_equal(robot.nle(q, v), pin.nonLinearEffects(actual_plant, probe, q, v))):
            raise ValueError("Issued source comparator did not receive the loaded plant model")
        self.messages = []
        target, zeros = np.asarray(config["target_m"]), np.zeros(3)
        self.node = SimpleNamespace(task="point", time=0., timer_period=.0025, ss=True, wbc=controller,
                                    k_p=.001, k_d=.0001, counter=1, get_ref=lambda: (target, zeros, zeros),
                                    joint_command_pub=SimpleNamespace(publish=self.messages.append))

    def command(self, tick, q, v, heat):
        self.messages.clear()
        self.node.counter = 1
        self.node.joint_positions, self.node.joint_velocities, self.node.temp = q, v, heat
        wbc_node.WBCController.timer_callback(self.node)
        if len(self.messages) != 1:
            raise ValueError("The released callback issued an unexpected effort count")
        return self.messages[0].data


class Mission:
    def __init__(self, name, control, config, robot, ee, output, stack):
        self.name, self.control, self.robot, self.ee = name, control, robot, ee
        self.config, self.data, self.output = config, robot.createData(), output
        self.target, self.park = np.asarray(config["target_m"]), np.asarray(config["park_q_rad"])
        self.q, self.v = np.asarray(config["initial_q_rad"]), np.asarray(config["initial_v_rad_s"])
        self.heat = np.full(3, config["thermal_model"]["ambient_c"])
        self.requested = self.applied = np.zeros(3)
        self.stream = stack.enter_context(gzip.open(output / f"{name}.bin.gz", "xb", compresslevel=3))
        self.peak_heat = self.heat.copy()
        self.peak_speed = self.peak_effort = self.travel = self.impulse = self.work = 0.
        self.sum_squared = 0.
        self.last = deque(maxlen=1000)
        self.issued = []
        self.first_entry = self.permanent_entry = None
        self.over_speed = self.over_torque = self.over_heat = self.out_of_position = 0
        self.done = 0
        self.failure = None

    def step(self, tick):
        elapsed_ns = 0
        if tick % 5 in (0, 3):
            started = perf_counter_ns()
            self.requested = np.asarray(self.control.command(tick, self.q, self.v, self.heat), dtype=float)
            if self.requested.shape != (3,) or not np.all(np.isfinite(self.requested)):
                raise ValueError("The controller returned incomplete or nonfinite effort")
            elapsed_ns = perf_counter_ns() - started
            self.issued.append(elapsed_ns)
            limit = self.config["effort_limit_nm"]
            self.applied = np.clip(self.requested, -limit, limit)
        thermal = self.config["thermal_model"]
        dt = self.config["physics_dt_s"]
        self.heat += dt * (-thermal["alpha"] * (self.heat - thermal["ambient_c"])
                           + thermal["beta"] * abs(self.applied))
        accel = pin.aba(self.robot, self.data, self.q, self.v, self.applied).copy()
        half_v = self.v + .5 * dt * accel
        half_q = pin.integrate(self.robot, self.q, .5 * dt * self.v)
        accel = pin.aba(self.robot, self.data, half_q, half_v, self.applied).copy()
        now = pin.integrate(self.robot, self.q, dt * half_v)
        self.v = self.v + dt * accel
        if not np.all(np.isfinite(np.r_[now, self.v, self.heat])):
            raise ValueError("The physical step became nonfinite")
        self.travel += float(np.sum(abs(now - self.q)))
        self.work += dt * float(np.sum(abs(self.applied * half_v)))
        self.impulse += dt * float(np.sum(abs(self.applied)))
        self.q = now
        pin.framesForwardKinematics(self.robot, self.data, self.q)
        xyz = self.data.oMf[self.ee].translation.copy()
        sq = float(np.sum((xyz - self.target)**2))
        self.sum_squared += sq
        speed = float(np.max(abs(self.v)))
        self.peak_heat = np.maximum(self.peak_heat, self.heat)
        self.peak_speed = max(self.peak_speed, speed)
        self.peak_effort = max(self.peak_effort, float(np.max(abs(self.applied))))
        self.over_speed += speed > self.config["peak_speed_rad_s"] + 1e-10
        self.over_heat += float(np.max(self.heat)) > thermal["cap_c"] + 1e-10
        self.over_torque += bool(np.any(abs(self.requested) > self.config["effort_limit_nm"] + 1e-10))
        self.out_of_position += bool(np.any(self.q < self.robot.lowerPositionLimit)
                                     or np.any(self.q > self.robot.upperPositionLimit))
        if sq <= .0035**2:
            when = (tick + 1) * dt
            if self.first_entry is None:
                self.first_entry = when
            if self.permanent_entry is None:
                self.permanent_entry = when
        else:
            self.permanent_entry = None
        self.last.append((sq, float(np.max(abs(self.q - self.park))), speed))
        self.stream.write(TRACE.pack(tick + 1, elapsed_ns, *self.q, *self.v, *self.requested,
                                     *self.applied, *self.heat, *xyz))
        self.done = tick + 1
        if self.done % 1000 == 0:
            self.stream.flush()

    def summary(self):
        last_count = len(self.last) or 1
        result = {"policy": self.name, "ticks": self.done, "seconds": self.done * self.config["physics_dt_s"],
                  "releases": len(self.issued), "failure": self.failure,
                  "first_in_3_5_mm_s": self.first_entry, "final_contiguous_3_5_mm_entry_s": self.permanent_entry,
                  "whole_rmse_mm": 1000 * math.sqrt(self.sum_squared / max(1, self.done)),
                  "last_second_rmse_mm": 1000 * math.sqrt(sum(row[0] for row in self.last) / last_count),
                  "last_second_peak_joint_park_error_rad": max((row[1] for row in self.last), default=0.),
                  "last_second_peak_speed_rad_s": max((row[2] for row in self.last), default=0.),
                  "peak_heat_c_by_motor": self.peak_heat.tolist(), "peak_speed_rad_s": self.peak_speed,
                  "peak_applied_effort_nm": self.peak_effort, "total_joint_travel_rad": self.travel,
                  "absolute_effort_integral_nm_s": self.impulse, "absolute_mechanical_work_j": self.work,
                  "over_speed_ms": self.over_speed, "over_heat_ms": self.over_heat,
                  "effort_clipped_ms": self.over_torque, "out_of_joint_bounds_ms": self.out_of_position,
                  "releases_over_2_5ms_wall": sum(t > 2_500_000 for t in self.issued)}
        result["captured_stationary_posture"] = (len(self.last) == 1000
                                                 and result["last_second_peak_joint_park_error_rad"] <= 1e-5
                                                 and result["last_second_peak_speed_rad_s"] <= 1e-5)
        return result


def run(args):
    verify_source()
    started = perf_counter()
    raw = args.protocol.read_bytes()
    config = json.loads(raw)
    witness = args.witness.read_bytes()
    expected = json.loads(witness)["positive_witnesses"]["adverse"]["pose_checks"][0]
    urdf = Path(get_package_share_directory("arm_description")) / "urdf/arm.urdf"
    if (sha256(witness).hexdigest() != config["stationary_witness_sha256"]
            or sha256(urdf.read_bytes()).hexdigest() != config["published_urdf_sha256"]
            or expected["q_rad"] != config["park_q_rad"]):
        raise ValueError("The frozen source model or first adverse stationary witness changed")
    robot = pin.buildModelFromUrdf(str(urdf))
    ee = append_payload(robot, config)
    check = robot.createData()
    park = np.asarray(config["park_q_rad"])
    pin.framesForwardKinematics(robot, check, park)
    park_error = float(np.linalg.norm(check.oMf[ee].translation - config["target_m"]))
    tau = pin.computeGeneralizedGravity(robot, check, park).copy()
    thermal = config["thermal_model"]
    equilibrium = thermal["ambient_c"] + thermal["beta"] * abs(tau) / thermal["alpha"]
    if park_error > 1e-10 or not np.all(equilibrium < thermal["cap_c"]):
        raise ValueError("The loaded plant did not reproduce its certified stationary witness")
    args.output.mkdir(parents=True, exist_ok=False)
    meta = {"protocol_sha256": sha256(raw).hexdigest(), "stationary_tcp_error_m": park_error,
            "stationary_effort_nm": tau.tolist(), "stationary_equilibrium_c": equilibrium.tolist(),
            "pinocchio_version": pin.__version__, "maximum_course_seconds": args.seconds}
    save(args.output / "plant.json", meta)
    stop = datetime.now(timezone.utc) + timedelta(seconds=args.wall_timeout)
    controls = [("stationary-entry", Stationary(robot, config))]
    failures = {}
    try:
        controls.append(("released-ss-epi", Released(config, robot)))
    except Exception as error:
        failures["released-ss-epi"] = f"{type(error).__name__}: {error}"
    with ExitStack() as stack:
        missions = [Mission(name, control, config, robot, ee, args.output, stack) for name, control in controls]
        for tick in range(args.seconds * 1000):
            if datetime.now(timezone.utc) >= stop or all(mission.failure for mission in missions):
                break
            for mission in missions:
                if mission.failure:
                    continue
                try:
                    mission.step(tick)
                except Exception as error:
                    mission.failure = f"{type(error).__name__}: {error}"
            if (tick + 1) % 1000 == 0:
                current = {"ticks_elapsed": tick + 1, "wall_s": perf_counter() - started,
                           "missions": [mission.summary() for mission in missions],
                           "initialization_failures": failures}
                save(args.output / "progress.json", current)
                if (tick + 1) // 1000 in config["requested_recording_horizons_s"]:
                    save(args.output / f"checkpoint-{(tick + 1) // 1000}s.json", current)
                    print(json.dumps(current), flush=True)
    result = {**meta, "wall_s": perf_counter() - started, "initialization_failures": failures,
              "missions": [{**mission.summary(),
                            "trace_sha256": sha256((args.output / f"{mission.name}.bin.gz").read_bytes()).hexdigest()}
                           for mission in missions]}
    save(args.output / "result.json", result)
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("protocol", type=Path)
    parser.add_argument("witness", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, choices=(60, 300), default=300)
    parser.add_argument("--wall-timeout", type=int, default=5400)
    args = parser.parse_args()
    if args.wall_timeout <= 0:
        parser.error("Wall time must be positive")
    run(args)
