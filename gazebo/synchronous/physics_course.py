"""Run the fitted point task through a fixed Gazebo effort and observation schedule."""

import argparse
from contextlib import ExitStack
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import socket
from struct import Struct
import subprocess
import sys
from time import perf_counter, time
from types import SimpleNamespace
from xml.etree import ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_path
from portable_source_benchmark import pin, verify_source, wbc_node, whole_body_controller


sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "native"))
WORLD = get_package_share_path("robot_gazebo") / "worlds/default.world"
ARM = get_package_share_path("arm_description") / "urdf"
INITIAL = np.array([-.6, .6, .6])
VELOCITY = np.zeros(3)
GRAVITY = [0., 0., -9.8]
OBSERVATION = Struct("<Q6d")
EFFORT = Struct("<3d")
PHYSICS = np.dtype([("iteration", "<u8"), ("end", "<i8"), ("dt", "<i8"),
                    ("command_mask", "<u4"), ("force_mask", "<u4"), ("wrench_mask", "<u4"),
                    ("reserved", "<u4"), ("command", "<f8", 3), ("force", "<f8", 3),
                    ("torque", "<f8", (3, 3))])
JOINTS = np.dtype([("iteration", "<u8"), ("end", "<i8"), ("q_mask", "<u4"), ("v_mask", "<u4"),
                   ("q", "<f8", 3), ("v", "<f8", 3)])


def write(path, value):
    with path.open("x", encoding="utf-8") as target:
        json.dump(value, target, indent=2, allow_nan=False)
        target.write("\n")


def body_parameters(urdf):
    values = {}
    for link in urdf.findall("link"):
        element = link.find("inertial")
        if element is not None:
            values[link.attrib["name"]] = tuple(
                (child.tag, sorted((name, tuple(map(float, value.split()))) for name, value in child.attrib.items()))
                for child in element)
    return values


def joint_geometry(urdf):
    geometry = {}
    for index in (1, 2, 3):
        name = f"JOINT_{index}"
        joint = urdf.find(f"joint[@name='{name}']")
        geometry[name] = {field: joint.find(field).attrib["link"] for field in ("parent", "child")}
        geometry[name].update({field: sorted((key, tuple(map(float, value.split())))
                                             for key, value in joint.find(field).attrib.items())
                               for field in ("origin", "axis", "limit")})
    return geometry


def make_world(output, omit_scene_services=False):
    expanded = subprocess.run(["xacro", str(ARM / "arm.xacro"), "use_gazebo:=true"],
                              check=True, capture_output=True).stdout
    source = (ARM / "arm.urdf").read_bytes()
    source_tree, expanded_tree = ET.fromstring(source), ET.fromstring(expanded)
    source_body = body_parameters(source_tree)
    expanded_body = body_parameters(expanded_tree)
    expanded_body.pop("world", None)
    if source_body != expanded_body:
        raise ValueError("Gazebo and released dynamics URDF inertial tensors differ")
    source_joints, expanded_joints = joint_geometry(source_tree), joint_geometry(expanded_tree)
    if source_joints != expanded_joints:
        raise ValueError("Gazebo and released dynamics actuated joint geometry differs")
    for index, expected in enumerate(INITIAL, start=1):
        path = (f"./ros2_control/joint[@name='JOINT_{index}']/state_interface[@name='position']"
                "/param[@name='initial_value']")
        if float(expanded_tree.findtext(path)) != expected:
            raise ValueError("The requested initial joints differ from the authored launch")
    expanded_file = output / "authored-expanded.urdf"
    expanded_file.write_bytes(expanded)
    converted = subprocess.run(["gz", "sdf", "-p", str(expanded_file)], check=True, capture_output=True).stdout
    (output / "authored-model.sdf").write_bytes(converted)
    model = ET.fromstring(converted).find("model")
    original_plugins = [plugin for plugin in model.findall("plugin")
                        if "gz_ros2_control" in plugin.attrib.get("name", "")]
    if len(original_plugins) != 1:
        raise ValueError("Expected the single authored asynchronous controller plugin")
    model.remove(original_plugins[0])
    model.attrib["name"] = "arm"
    if not any(joint.findtext("parent") == "world" and joint.attrib["type"] == "fixed"
               for joint in model.findall("joint")):
        raise ValueError("The converted arm lost its authored fixed-to-world base")
    world = ET.parse(WORLD)
    root = world.find("world")
    if list(map(float, root.findtext("gravity").split())) != GRAVITY:
        raise ValueError("Released world gravity changed")
    if omit_scene_services:
        services = {"gz::sim::systems::UserCommands", "gz::sim::systems::SceneBroadcaster"}
        selected = [plugin for plugin in root.findall("plugin") if plugin.attrib.get("name") in services]
        if {plugin.attrib["name"] for plugin in selected} != services:
            raise ValueError("The stock scene and user-command systems changed")
        for plugin in selected:
            root.remove(plugin)
    root.append(model)
    for filename, name in (("liboutage_arm_gate.so", "outage::ArmGate"),
                           ("libarm_physics_witness.so", "kic::ArmPhysicsWitness")):
        ET.SubElement(root, "plugin", {"filename": filename, "name": name})
    target = output / "synchronous.world"
    world.write(target, encoding="utf-8", xml_declaration=True)
    parameters = {"authored_world_sha256": sha256(WORLD.read_bytes()).hexdigest(),
                  "released_urdf_sha256": sha256(source).hexdigest(),
                  "authored_expanded_urdf_sha256": sha256(expanded).hexdigest(),
                  "converted_model_sha256": sha256(converted).hexdigest(),
                  "synchronous_world_sha256": sha256(target.read_bytes()).hexdigest(),
                  "identical_inertial_links": sorted(source_body), "authored_actuated_joint_geometry": source_joints,
                  "authored_scene_and_user_command_systems": not omit_scene_services}
    write(output / "plant-provenance.json", parameters)
    return target


class ReleasedController:
    def __init__(self, case):
        verify_source()
        controller = whole_body_controller.WholeBodyController("arm", ss=True, epi=True, cbf=False, hqp=True)
        controller.n_c = 3
        controller.task = "point"
        tasks = controller._control_tasks
        tasks.dt, tasks.k_p, tasks.k_d, tasks.k_i = .05, 1000., 10., 0.
        protocol = case["protocol"]
        tasks.alpha, tasks.beta = protocol["alpha"], protocol["beta"]
        tasks.T_0, tasks.T_max = np.full(3, protocol["ambient_c"]), protocol["cap_c"]
        zeros = np.zeros(3)
        self.messages = []
        self.node = SimpleNamespace(task="point", time=0., timer_period=.0025, ss=True, wbc=controller,
                                    k_p=.001, k_d=.0001, counter=1,
                                    get_ref=lambda: (np.asarray(case["target_m"]), zeros, zeros),
                                    joint_command_pub=SimpleNamespace(publish=self.messages.append))

    def command(self, tick, q, v, heat):
        self.messages.clear()
        self.node.counter = 1
        self.node.joint_positions, self.node.joint_velocities, self.node.temp = q, v, heat
        wbc_node.WBCController.timer_callback(self.node)
        if len(self.messages) != 1:
            raise ValueError("The released callback did not issue one effort")
        return self.messages[0].data


class DirectController:
    def __init__(self, stack, port, case, output, world_gravity, parking):
        from orbit_client import connect

        self.worker = stack.enter_context(connect(port, output / "native.jsonl", case["target_m"], compact=True))
        inspection = self.worker.inspect(case["target_m"])
        if parking:
            if self.worker.configure_park(case["static_q"], finite=True)["status"]:
                raise ValueError("The frozen finite static hold failed native qualification")
        elif inspection["issues"]:
            raise ValueError(f"Native periodic inspection failed: {inspection}")
        self.entry = "finite-static" if parking else "direct-phase"
        self.robot = pin.buildModelFromUrdf(str(ARM / "arm.urdf"))
        if world_gravity:
            self.robot.gravity.linear = np.asarray(GRAVITY)
        self.data = self.robot.createData()

    def command(self, tick, q, v, heat):
        mass = np.triu(np.asarray(pin.crba(self.robot, self.data, q)))
        mass += np.triu(mass, 1).T
        bias = np.asarray(pin.nonLinearEffects(self.robot, self.data, q, v)).copy()
        return self.worker.command(self.entry if tick == 0 else "step", tick, q, v, heat, mass, bias)["effort_nm"]


def take(stream, length):
    buffer = stream.read(length)
    if len(buffer) != length:
        raise EOFError("Gazebo ended before the complete scheduled observation")
    return buffer


def decode(path, header, dtype):
    raw = path.read_bytes()
    if not raw.startswith(header):
        raise ValueError("Unexpected physics witness format")
    return np.frombuffer(raw, dtype=dtype, offset=len(header))


def thermal_step(heat, effort, protocol):
    return heat + .001 * (-protocol["alpha"] * (heat - protocol["ambient_c"])
                          + protocol["beta"] * np.abs(effort))


def grade(output, case, ticks, policy, wall_s, controller_world_gravity):
    phy = decode(output / "physics.bin", b"KICPHY01", PHYSICS)
    joints = decode(output / "joints.bin", b"KICJNT01", JOINTS)
    clock = np.arange(1, ticks + 1) * 1000000
    with (output / "controller.jsonl").open(encoding="utf-8") as stream:
        rows = [json.loads(line) for line in stream]
    schedule = np.array([tick for tick in range(ticks) if tick % 5 in (0, 3)])
    if (len(rows) != len(schedule) or not np.array_equal([row["tick"] for row in rows], schedule)
            or not np.array_equal(phy["end"], clock) or not np.array_equal(joints["end"], clock)
            or not np.array_equal(phy["iteration"], joints["iteration"])
            or np.any(phy["dt"] != 1000000) or np.any(phy["command_mask"] != 7)
            or np.any(joints["q_mask"] != 7) or np.any(joints["v_mask"] != 7)):
        raise ValueError("Missing aligned controller or signed DART physics rows")
    if json.loads((output / "authority.json").read_bytes())["world_gravity_m_s2"] != GRAVITY:
        raise ValueError("Signed physics did not report the authored world gravity")
    q = joints["q"]
    v = joints["v"]
    want = np.array([row["applied"] for row in rows])
    raw = np.array([row["requested"] for row in rows])
    groups = np.searchsorted(schedule, np.arange(ticks), side="right") - 1
    if (not np.array_equal(want[groups], phy["command"])
            or not np.array_equal(np.clip(raw, -2.7, 2.7), want)
            or not np.array_equal([row["q"] for row in rows[1:]], q[schedule[1:] - 1])
            or not np.array_equal([row["v"] for row in rows[1:]], v[schedule[1:] - 1])):
        raise ValueError("Controller or physical effort did not match the signed witness")
    force_reported = bool(np.all(phy["force_mask"] == 7))
    applied = phy["force"] if force_reported else phy["command"]
    if force_reported and not np.allclose(applied, phy["command"], rtol=0, atol=1e-12):
        raise ValueError("Direct engine force differed from admitted efforts")
    protocol = case["protocol"]
    heat = np.empty_like(q)
    latest = np.full(3, protocol["ambient_c"])
    for i in range(ticks):
        latest = thermal_step(latest, applied[i], protocol)
        heat[i] = latest
    if not np.allclose([row["heat"] for row in rows[1:]], heat[schedule[1:] - 1], rtol=0, atol=1e-10):
        raise ValueError("Controller heat did not replay from applied efforts")
    robot = pin.buildModelFromUrdf(str(ARM / "arm.urdf"))
    robot.gravity.linear = np.asarray(GRAVITY)
    data = robot.createData()
    aba = np.asarray(pin.aba(robot, data, INITIAL, VELOCITY, applied[0])).copy()
    initial_dart_accel = v[0] / .001
    start_accel_error = float(np.max(np.abs(aba - initial_dart_accel)))
    if not np.allclose(q[0], INITIAL + .001 * v[0], rtol=0, atol=1e-7):
        raise ValueError("First physics state did not integrate from the declared initial joint pose")
    if start_accel_error > .1:
        raise ValueError(f"First DART acceleration disagrees with the released dynamics: {start_accel_error}")
    ee = robot.getFrameId("EE")
    if ee >= len(robot.frames):
        matches = [frame.name for frame in robot.frames if frame.name.casefold() in ("ee", "end_effector", "tip")]
        raise ValueError(f"Released end-effector frame is missing: {matches}")
    target = np.asarray(case["target_m"])
    squared = np.empty(ticks)
    inverse_residual = np.empty_like(q)
    prior_q, prior_v = INITIAL, VELOCITY
    for i in range(ticks):
        accel = (v[i] - prior_v) / .001
        inferred = np.asarray(pin.rnea(robot, data, prior_q, prior_v, accel))
        inverse_residual[i] = inferred - applied[i]
        pin.framesForwardKinematics(robot, data, q[i])
        squared[i] = np.sum((data.oMf[ee].translation - target) ** 2)
        prior_q, prior_v = q[i], v[i]
    result = {"policy": policy, "seconds": ticks / 1000, "wall_s": wall_s, "physics_ticks": ticks,
              "controller_releases": len(schedule), "target_m": target.tolist(), "world_gravity": GRAVITY,
              "controller_world_gravity": controller_world_gravity,
              "world_initial_q_rad": INITIAL.tolist(), "first_dart_q_rad": q[0].tolist(),
              "first_dart_v_rad_s": v[0].tolist(), "initial_dart_accel_rad_s2": initial_dart_accel.tolist(),
              "initial_released_model_accel_rad_s2": aba.tolist(),
              "initial_acceleration_disagreement_rad_s2": start_accel_error,
              "direct_motor_force_observed": force_reported,
              "inverse_dynamics_effort_disagreement_nm": {
                  "maximum": float(np.max(abs(inverse_residual))),
                  "p99": float(np.percentile(abs(inverse_residual), 99)),
                  "ticks_over_point_01_nm": int(np.sum(np.any(abs(inverse_residual) > .01, axis=1))),
              },
              "complete_transmitted_wrench_ticks": int(np.sum(phy["wrench_mask"] == 7)),
              "whole_course_rmse_mm": 1000 * math.sqrt(float(np.mean(squared))),
              "last_second_rmse_mm": 1000 * math.sqrt(float(np.mean(squared[-1000:]))),
              "peak_heat_c_by_motor": np.max(heat, axis=0).tolist(), "peak_speed_rad_s": float(np.max(abs(v))),
              "peak_applied_effort_nm": float(np.max(abs(applied))),
              "effort_clipped_ms": int(np.sum(np.any(abs(raw[groups]) > 2.7, axis=1))),
              "over_speed_ms": int(np.sum(np.any(abs(v) > 2. + 1e-10, axis=1))),
              "over_heat_ms": int(np.sum(np.any(heat > protocol["cap_c"] + 1e-10, axis=1))),
              "out_of_joint_bounds_ms": int(np.sum(np.any((q < robot.lowerPositionLimit)
                                                          | (q > robot.upperPositionLimit), axis=1)))}
    write(output / "score.json", result)
    print(json.dumps(result), flush=True)


def run(args):
    case = json.loads(args.model.read_bytes())
    protocol = case["protocol"]
    ticks = args.seconds * 1000
    args.output.mkdir()
    world = make_world(args.output, args.omit_scene_services)
    heat = np.full(3, protocol["ambient_c"])
    previous, applied = 0, np.zeros(3)
    start = perf_counter()
    with ExitStack() as stack:
        policy = (ReleasedController(case) if args.policy == "source"
                  else DirectController(stack, args.port, case, args.output, args.controller_world_gravity, args.parking))
        log = stack.enter_context((args.output / "gazebo.log").open("xb"))
        journal = stack.enter_context((args.output / "controller.jsonl").open("x", encoding="utf-8"))
        listener = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM))
        address = str(args.output / "control.sock")
        listener.bind(address)
        listener.listen(1)
        listener.settimeout(45)
        paths = {name: str(args.output / filename) for name, filename in {
            "KIC_PHYSICS_TRACE_FILE": "physics.bin", "KIC_PHYSICS_STATE_FILE": "joints.bin",
            "KIC_PHYSICS_AUTHORITY_FILE": "authority.json"}.items()}
        env = {**os.environ, **paths, "KIC_OUTAGE_SYNC_SOCKET": address}
        server = subprocess.Popen(["gz", "sim", "-s", "-r", "-v", "4", "--iterations", str(ticks),
                                   "--physics-engine", "gz-physics-dartsim-plugin", str(world)],
                                  stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, env=env)
        try:
            conn, _ = listener.accept()
            with conn, conn.makefile("rb") as stream:
                conn.settimeout(45)
                for tick in (i for i in range(ticks) if i % 5 in (0, 3)):
                    if time() >= args.deadline:
                        raise TimeoutError("Reached the absolute outage cutoff")
                    number, *coordinates = OBSERVATION.unpack(take(stream, OBSERVATION.size))
                    q, v = np.array(coordinates[:3]), np.array(coordinates[3:])
                    if tick != number or not np.all(np.isfinite(coordinates)):
                        raise ValueError("Invalid physical clock or engine state")
                    for _ in range(tick - previous):
                        heat = thermal_step(heat, applied, protocol)
                    start_release = perf_counter()
                    requested = np.asarray(policy.command(tick, q, v, heat), dtype=float)
                    if requested.shape != (3,) or not np.all(np.isfinite(requested)):
                        raise ValueError("The controller returned an invalid effort")
                    applied = np.clip(requested, -2.7, 2.7)
                    conn.sendall(EFFORT.pack(*applied))
                    row = {"tick": tick, "q": q.tolist(), "v": v.tolist(), "heat": heat.tolist(),
                           "requested": requested.tolist(), "applied": applied.tolist(),
                           "release_wall_s": perf_counter() - start_release}
                    journal.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")
                    if tick % 100 == 0:
                        journal.flush()
                    previous = tick
            if server.wait(timeout=45):
                raise RuntimeError("The signed Gazebo server failed")
        finally:
            if server.poll() is None:
                server.kill()
                server.wait(timeout=10)
            Path(address).unlink(missing_ok=True)
    wall = perf_counter() - start
    write(args.output / "run-complete.json", {"ticks": ticks, "policy": args.policy, "wall_s": wall,
                                             "controller_world_gravity": args.controller_world_gravity})
    if not args.defer_grade:
        grade(args.output, case, ticks, args.policy, wall, args.controller_world_gravity)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("policy", choices=("source", "windows", "qnx"))
    parser.add_argument("seconds", type=int)
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--port", type=int)
    parser.add_argument("--omit-scene-services", action="store_true")
    parser.add_argument("--controller-world-gravity", action="store_true")
    parser.add_argument("--parking", action="store_true")
    parser.add_argument("--defer-grade", action="store_true")
    parser.add_argument("--grade-only", action="store_true")
    parser.add_argument("--deadline", type=float, required=True)
    args = parser.parse_args()
    if not 1 <= args.seconds <= 300 or (not args.grade_only and (args.policy != "source") != bool(args.port)):
        parser.error("Use a 1–300 second course and provide a port only for native controllers")
    if args.policy == "source" and args.parking:
        parser.error("The authored callback uses its released point policy")
    if args.grade_only:
        complete = json.loads((args.output / "run-complete.json").read_bytes())
        if complete["policy"] != args.policy or complete["ticks"] != args.seconds * 1000:
            raise ValueError("The completed plant does not match the deferred grading request")
        grade(args.output, json.loads(args.model.read_bytes()), complete["ticks"], complete["policy"],
              complete["wall_s"], complete["controller_world_gravity"])
    else:
        run(args)
