"""Exercise original headless arm processes and witness the controller/plant interface."""

import argparse
import hashlib
import json
from math import gcd, isfinite
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import zipfile

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix, get_package_share_path
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

from field_kpi import compare_author


DISK_RESERVE_BYTES = 10_000_000_000
TRANSPORT_SERVICE = Path("/tmp/qnx-round-kic-gazebo-v1/opt/ros/jazzy/opt/gz_transport_vendor/libexec/gz/transport13/gz-transport-service")
WORLD_CONTROL_SERVICE = "/world/default/control"


class PhysicsWitness:
    def __init__(self, workspace, trace, *, dynamic):
        self.trace = trace
        self.dynamic = dynamic
        self.argv = [str(workspace / "step-dev" / "arm_physics_attach"),
                     str(workspace / "step-dev" / "libarm_physics_witness.so")]
        if any(not Path(path).is_file() for path in self.argv):
            raise RuntimeError("The isolated physics observer and installer must be compiled first.")
        self.attempts = []
        self.next_try = 0.0
        self.queued_at = None
        self.world = None
        if not dynamic:
            original = (get_package_share_path("robot_gazebo") / "worlds" / "default.world").read_bytes()
            self.world = trace.with_name("default-with-physics-witness.world")
            close = b"</world>"
            if original.count(close) != 1:
                raise ValueError("Expected the original SDF to define one world.")
            plugin = f'<plugin filename="{self.argv[1]}" name="kic::ArmPhysicsWitness"/>\n'.encode()
            derived = original.replace(close, plugin + close)
            if derived.replace(plugin + close, close) != original:
                raise ValueError("The derived world must preserve every byte outside one observer declaration.")
            self.world.write_bytes(derived)
            self.world_sha256 = {"original": hashlib.sha256(original).hexdigest(),
                                 "with_observer": hashlib.sha256(derived).hexdigest()}

    def ready(self, now):
        if self.trace.is_file():
            with self.trace.open("rb") as trace:
                return trace.read(8) == b"KICPHY01"
        if not self.dynamic:
            return False
        if self.queued_at is not None:
            if now - self.queued_at > 30:
                raise RuntimeError("Gazebo did not configure the queued physics witness before motion.")
            return False
        if now < self.next_try:
            return False
        result = subprocess.run(self.argv, capture_output=True, text=True, timeout=20)
        self.attempts.append({"exit_code": result.returncode, "stdout": result.stdout, "stderr": result.stderr})
        if result.returncode == 3:
            self.next_try = time.monotonic() + 2
        elif result.returncode in (0, 5):
            # A missing service reply does not prove that the system was not enqueued.
            self.queued_at = time.monotonic()
        else:
            raise RuntimeError(f"Physics observer attachment failed before motion: {result.returncode}.")
        return False

    def result(self):
        return {"path_in_guest": str(self.trace), "installer": self.argv if self.dynamic else None,
                "witness_world_path": str(self.world) if self.world is not None else None,
                "world_sha256": self.world_sha256 if self.world is not None else None, "attempts": self.attempts,
                "bytes": self.trace.stat().st_size if self.trace.is_file() else 0,
                "command_read": "late PreUpdate, after ros2_control write and before the physics Update",
                "optional_force_and_wrench_read": "PostUpdate, without enabling or creating components"}


class Witness(Node):
    def __init__(self, thermal_tape=None, task_tape=None):
        super().__init__("kic_original_interface_witness")
        self.tick_ns = None
        self.clock_positive_step_gcd_ns = 0
        self.clock_first_positive = None
        self.clock_last_wall = None
        self.topic_stats = {}
        self.publisher_stats = {}
        self.thermal_tape = thermal_tape
        self.task_tape = task_tape
        self.task_latest = {}
        self.task_next_sample_ns = 100_000_000
        sensor_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Clock, "/clock", self.clock, sensor_qos)
        self.observed_topics = (
            ("/joint_states", JointState, self.joint),
            ("/effort_controller/commands", Float64MultiArray, self.vector),
            ("/joint_states/temperature", Float64MultiArray, self.vector),
            ("/ee_position", PointStamped, self.point),
            ("/ee_reference", PointStamped, self.point),
        )
        for name, kind, callback in self.observed_topics:
            self.create_subscription(kind, name, self.observe(name, callback), sensor_qos)

    def observe(self, name, callback):
        def receive(message, message_info):
            raw_gid = message_info.get("publisher_gid")
            gid = bytes(raw_gid).hex() if isinstance(raw_gid, (tuple, list, bytes)) else None
            key = name, gid
            if key not in self.publisher_stats:
                self.publisher_stats[key] = {"topic": name, "publisher_gid": gid, "count": 0,
                                        "first_source_time_ns": message_info.get("source_timestamp")}
            publisher = self.publisher_stats[key]
            publisher["count"] += 1
            publisher["last_source_time_ns"] = message_info.get("source_timestamp")
            publisher["last_received_time_ns"] = message_info.get("received_timestamp")
            publisher["last_publication_sequence_number"] = message_info.get("publication_sequence_number")
            if self.thermal_tape is not None and name == "/joint_states/temperature":
                row = {"kind": "temperature_receipt", "last_witness_clock_ns": self.tick_ns,
                       "receipt_monotonic_ns": time.monotonic_ns(), "publisher_gid": gid,
                       "rmw_source_ns": message_info.get("source_timestamp"),
                       "rmw_received_ns": message_info.get("received_timestamp"),
                       "rmw_publication_sequence": message_info.get("publication_sequence_number"),
                       "temperature_deg_c": [value if isfinite(value) else None for value in message.data]}
                self.thermal_tape.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
            callback(name, message)

        return receive

    @staticmethod
    def stamp(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def record(self, name, data, stamp=None):
        vector = np.asarray(data, dtype=float)
        if name not in self.topic_stats:
            self.topic_stats[name] = {"count": 0, "first_clock_ns": self.tick_ns, "finite_count": 0,
                                 "stamp_backtracks": 0, "first_header_ns": stamp, "last_header_ns": None,
                                 "min": None, "max": None}
        entry = self.topic_stats[name]
        entry["count"] += 1
        entry["last_clock_ns"] = self.tick_ns
        if stamp is not None:
            last = entry["last_header_ns"]
            entry["stamp_backtracks"] += int(last is not None and stamp < last)
            entry["last_header_ns"] = stamp
        if len(vector) and np.isfinite(vector).all():
            entry["finite_count"] += 1
            entry["min"] = vector.tolist() if entry["min"] is None else np.minimum(entry["min"], vector).tolist()
            entry["max"] = vector.tolist() if entry["max"] is None else np.maximum(entry["max"], vector).tolist()
            if self.task_tape is not None and name != "/clock":
                self.task_latest[name] = {"value": vector.tolist(), "header_ns": stamp,
                                          "last_witness_clock_ns": self.tick_ns}

    def clock(self, message):
        previous = self.tick_ns
        self.tick_ns = self.stamp(message.clock)
        self.clock_last_wall = time.monotonic()
        if self.clock_first_positive is None and self.tick_ns > 0:
            self.clock_first_positive = (self.tick_ns, self.clock_last_wall)
        if previous is not None and self.tick_ns > previous:
            self.clock_positive_step_gcd_ns = gcd(self.clock_positive_step_gcd_ns, self.tick_ns - previous)
        self.record("/clock", [self.tick_ns / 1e9], self.tick_ns)
        if self.task_tape is not None and self.tick_ns >= self.task_next_sample_ns:
            interval = 100_000_000
            latest_due = self.tick_ns // interval * interval
            missing = (latest_due - self.task_next_sample_ns) // interval
            self.task_tape.write(json.dumps({"kind": "passive_task_sample", "grid_ns": latest_due,
                                             "witness_clock_ns": self.tick_ns, "skipped_slots": missing,
                                             "latest_receipts": self.task_latest},
                                            allow_nan=False, separators=(",", ":")) + "\n")
            self.task_next_sample_ns = latest_due + interval

    def joint(self, name, message):
        stamp = self.stamp(message.header.stamp)
        joint_order = [message.name.index(f"JOINT_{i}") for i in range(1, 4)]
        for field in ("position", "velocity", "effort"):
            data = getattr(message, field)
            self.record(f"{name}.{field}", [data[i] for i in joint_order] if len(data) else [], stamp)

    def vector(self, name, message):
        self.record(name, message.data)

    def point(self, name, message):
        self.record(name, [message.point.x, message.point.y, message.point.z], self.stamp(message.header.stamp))


def stop(process):
    for signals, timeout in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        if process.poll() is not None:
            return process.returncode
        os.killpg(process.pid, signals)
        try:
            return process.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            pass
    return process.poll()


def checkpoint(evidence, witness, start, allowance, max_timeout, attempts, matched, warm_park, lockstep):
    request = evidence / "wall-allowance.json"
    error = None
    if request.is_file():
        try:
            requested = int(json.loads(request.read_text())["wall_timeout_s"])
            allowance = max(allowance, min(requested, max_timeout))
        except (ValueError, TypeError, KeyError, OSError) as exc:
            error = f"{type(exc).__name__}: {exc}"
    current = {"wall_elapsed_s": time.monotonic() - start, "wall_timeout_s": allowance,
               "max_wall_timeout_s": max_timeout, "last_sim_ns": witness.tick_ns,
               "topic_stats": witness.topic_stats, "allowance_read_error": error,
               "recent_world_control_attempts": attempts[-4:],
               "matched_start": matched.result() if matched is not None else None,
               "warm_park": warm_park.result() if warm_park is not None else None,
               "lockstep": lockstep.result() if lockstep is not None else None}
    temporary = evidence / "progress.writing"
    temporary.write_text(json.dumps(current, allow_nan=False), encoding="utf-8")
    temporary.replace(evidence / "progress.json")
    return allowance


class RosWorldControl:
    def __init__(self, node, console):
        from ros_gz_interfaces.srv import ControlWorld

        executable = Path(get_package_prefix("ros_gz_bridge")) / "lib" / "ros_gz_bridge" / "parameter_bridge"
        self.argv = [str(executable), f"{WORLD_CONTROL_SERVICE}@ros_gz_interfaces/srv/ControlWorld",
                     "--ros-args", "-r", "__node:=kic_world_control_bridge"]
        self.client = node.create_client(ControlWorld, WORLD_CONTROL_SERVICE)
        self.request_type = ControlWorld.Request
        self.process = subprocess.Popen(self.argv, stdout=console, stderr=subprocess.STDOUT, start_new_session=True)
        self.future = None
        self.attempt_started = None
        self.attempt_mode = None
        self.running_acknowledged = False

    def update(self, now, start, attempts, *, requested, pause=False, multi_step=0, run_to_sim_ns=None,
               minimum_spacing=5.0):
        if self.future is not None:
            if self.future.done():
                response = self.future.result()
                attempts.append({"service": WORLD_CONTROL_SERVICE,
                                 "at_wall_s": self.attempt_started - start,
                                 "duration_wall_s": now - self.attempt_started,
                                 "code": 0 if response.success else 1, **self.attempt_mode,
                                 "reply": str(response)})
                self.running_acknowledged |= response.success and not self.attempt_mode["pause"]
            elif now - self.attempt_started > 20:
                self.future.cancel()
                attempts.append({"service": WORLD_CONTROL_SERVICE,
                                 "at_wall_s": self.attempt_started - start,
                                 "duration_wall_s": now - self.attempt_started,
                                 "code": 124, "reply": "ROS service response timed out.", **self.attempt_mode})
            else:
                return False
            self.future = None
        if requested and self.client.service_is_ready() and (
            self.attempt_started is None or now - self.attempt_started >= minimum_spacing
        ):
            self.attempt_started = now
            self.attempt_mode = {"pause": pause, "multi_step": multi_step, "run_to_sim_ns": run_to_sim_ns}
            request = self.request_type()
            request.world_control.pause = pause
            request.world_control.multi_step = multi_step
            if run_to_sim_ns is not None:
                sec, nanosec = divmod(run_to_sim_ns, 1_000_000_000)
                request.world_control.run_to_sim_time.sec = sec
                request.world_control.run_to_sim_time.nanosec = nanosec
            self.future = self.client.call_async(request)
            return True
        return False


def run(args):
    start = time.monotonic()
    target = args.workspace / "log" / "csv" / args.name / "log.npz"
    evidence = args.workspace / "execution" / args.name
    evidence.mkdir(parents=True, exist_ok=False)
    fence_path = evidence / "physics-step.fifo"
    if args.postupdate_fence:
        os.mkfifo(fence_path, 0o600)
    log = evidence / "author-launch.log"
    launch = ["ros2", "launch", str(args.workspace / "evidence" / "arm_headless.launch.py"),
              "log:=True", "use_rviz:=False", f"time:={args.name}", *args.launch_args]
    service_cli = [str(TRANSPORT_SERVICE)] if args.direct_world_service else ["gz", "service"]
    unpause = [*service_cli, "-s", WORLD_CONTROL_SERVICE, "--reqtype", "gz.msgs.WorldControl",
               "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", "pause: false"]
    pacing = None
    if args.real_time_factor is not None:
        pacing = [*service_cli, "-s", "/world/default/set_physics/blocking", "--reqtype", "gz.msgs.Physics",
                  "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req",
                  f"real_time_factor: {args.real_time_factor}"]
    if args.batch_source is not None:
        from arm_batched_source import BatchedSource, ros_arguments

        rclpy.init(args=ros_arguments(args.launch_args, args.name))
    else:
        rclpy.init(args=[])
    thermal_path = evidence / "temperature-passive.jsonl" if args.passive_thermal_tape else None
    thermal_tape = thermal_path.open("x", encoding="utf-8", buffering=64 * 1024) if thermal_path is not None else None
    task_path = evidence / "task-passive.jsonl" if args.passive_task_tape else None
    task_tape = task_path.open("x", encoding="utf-8", buffering=64 * 1024) if task_path is not None else None
    witness = Witness(thermal_tape, task_tape)
    attempts = []
    error = None
    endpoints = {}
    observed_state = False
    finished = False
    kpi = None
    control_bridge_argv = None
    matched = None
    warm_park = None
    lockstep = None
    physics = PhysicsWitness(args.workspace, evidence / "physics.bin", dynamic=args.physics_dynamic_attach) if args.physics_witness else None
    static_start = None
    if args.static_hold:
        from arm_static_hold import gravity_for_world, render_at_pose

        static_start = render_at_pose(evidence / "arm-static-start.urdf", args.static_hold["q_rad"])
        static_effort, gravity = gravity_for_world(args.static_hold["gravity_effort_nm"])
        static_start.update(gravity)
    allowance = args.timeout
    with log.open("wb") as console:
        launch_env = os.environ.copy()
        launch_env.pop("KIC_GZ_SERVER_UPDATE_HZ", None)
        if args.server_update_hz is not None:
            launch_env["KIC_GZ_SERVER_UPDATE_HZ"] = str(args.server_update_hz)
        launch_env["KIC_NODE_PREFIXES"] = json.dumps(args.node_prefixes)
        launch_env["KIC_MATCHED_START"] = "1" if args.matched_start else "0"
        launch_env["KIC_BATCH_SOURCE"] = "1" if args.batch_source is not None else "0"
        if static_start is not None:
            launch_env["KIC_GZ_INITIAL_ARM"] = static_start["rendered_arm_path"]
        if physics is not None:
            launch_env["KIC_PHYSICS_TRACE_FILE"] = str(physics.trace)
            launch_env["KIC_PHYSICS_AUTHORITY_FILE"] = str(evidence / "physics-authority.json")
            launch_env["KIC_PHYSICS_STATE_FILE"] = str(evidence / "physics-state.bin")
            if physics.world is not None:
                launch_env["KIC_GZ_WITNESS_WORLD"] = str(physics.world)
        if args.lockstep_ticks:
            launch_env["KIC_PHYSICS_FLUSH_EACH_STEP"] = "1"
            launch_env["KIC_PHYSICS_STATE_FILE"] = str(evidence / "physics-state.bin")
            if args.batch_source is None:
                launch_env["KIC_LOCKSTEP_ACK_DIR"] = str(evidence)
        if args.local_step_server:
            launch_env["KIC_GZ_LOCAL_STEP_SOCKET"] = str(evidence / "step.sock")
            launch_env["KIC_GZ_LOCAL_STEP_SERVER"] = str(args.workspace / "step-dev" / "arm_resident_step_server")
        if args.postupdate_fence:
            launch_env["KIC_PHYSICS_POSTUPDATE_FENCE"] = str(fence_path)
        plant = subprocess.Popen(launch, cwd=args.workspace, env=launch_env, stdout=console, stderr=subprocess.STDOUT,
                                 start_new_session=True)
        world_control = None
        last_unpause = start
        next_disk_check = start
        try:
            if args.local_step_server:
                from arm_lockstep import LocalStepControl

                world_control = LocalStepControl(evidence / "step.sock")
            elif args.ros_world_service:
                world_control = RosWorldControl(witness, console)
                control_bridge_argv = world_control.argv
                if args.postupdate_fence:
                    from arm_lockstep import BatchedFenceControl, PostUpdateControl

                    fence_type = PostUpdateControl if args.batch_source is None else BatchedFenceControl
                    world_control = fence_type(world_control, fence_path)
            if args.matched_start:
                from arm_matched_start import MatchedStart

                pose_probe = args.workspace / "step-dev" / "arm_pose_probe" if args.engine_start_state else None
                matched = MatchedStart(witness, world_control, log, pose_probe,
                                       release_on_activation=not (args.gravity_preheat or args.lockstep_ticks))
                if args.lockstep_ticks:
                    if args.batch_source is not None:
                        lockstep = BatchedSource(witness, world_control, matched, evidence, args.lockstep_ticks,
                                                 args.logger_rows, args.batch_source)
                    else:
                        from arm_lockstep import ArmLockstep

                        lockstep = ArmLockstep(witness, world_control, matched, evidence, args.lockstep_ticks,
                                               args.lockstep_wbc_journal)
                if args.gravity_preheat:
                    from arm_warm_park import WarmPark

                    if args.static_hold:
                        warm_park = WarmPark(witness, world_control, matched, q_rad=args.static_hold["q_rad"],
                                             effort_nm=static_effort)
                    else:
                        warm_park = WarmPark(witness, world_control, matched)
            while time.monotonic() < start + allowance and plant.poll() is None:
                now = time.monotonic()
                if now >= next_disk_check:
                    if shutil.disk_usage(args.workspace).free < DISK_RESERVE_BYTES:
                        error = "Windows disk reserve reached during launch."
                        break
                    allowance = checkpoint(evidence, witness, start, allowance, args.max_wall_timeout, attempts,
                                           matched, warm_park, lockstep)
                    if (evidence / "stop-requested").exists():
                        error = "The owner requested a checkpoint stop."
                        break
                    next_disk_check = now + 5
                clock_still_paused = witness.tick_ns is None or witness.tick_ns <= 0
                if physics is not None and not physics.ready(now):
                    rclpy.spin_once(witness, timeout_sec=0.02)
                    continue
                if matched is not None:
                    matched.update(now, start, attempts)
                    if lockstep is not None:
                        lockstep.update(now, start, attempts)
                        if lockstep.done and args.mode == "smoke":
                            finished = True
                            break
                    if warm_park is not None:
                        warm_park.update(now, start, attempts)
                        if warm_park.ended:
                            finished = True
                            break
                    if args.park_after_activation and matched.first_common_tick_ns is not None:
                        finished = True
                        break
                elif world_control is not None:
                    world_control.update(now, start, attempts, requested=clock_still_paused and now - start >= 5)
                elif clock_still_paused and now - last_unpause >= 5:
                    for service in (pacing, unpause) if pacing is not None else (unpause,):
                        begin = time.monotonic()
                        try:
                            call = subprocess.run(service, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                                  text=True, timeout=20)
                            code, reply = call.returncode, call.stdout
                        except subprocess.TimeoutExpired as exc:
                            code = 124
                            reply = (exc.stdout or b"").decode("utf-8", errors="replace")
                        attempts.append({"service": service[service.index("-s") + 1], "at_wall_s": begin - start,
                                         "duration_wall_s": time.monotonic() - begin, "code": code, "reply": reply})
                        if code != 0 or "data: true" not in reply:
                            break
                    last_unpause = time.monotonic()
                rclpy.spin_once(witness, timeout_sec=0.002 if args.local_step_server or args.postupdate_fence else 0.02)
                observed_state = witness.tick_ns is not None and witness.tick_ns >= 2_000_000_000 and all(
                    values["count"] >= 4 and values["finite_count"] >= 4 for values in witness.topic_stats.values()
                ) and len(witness.topic_stats) == 8
                completion = Path(os.environ["KIC_OUTAGE_COMPLETION"])
                essential = ("/clock", "/joint_states.position", "/joint_states.velocity",
                             "/joint_states/temperature", "/effort_controller/commands")
                complete_topics = all(witness.topic_stats.get(topic, {}).get("finite_count", 0) >= 4
                                      for topic in essential)
                required_topics_ready = complete_topics if "KIC_OUTAGE_WORKER" in os.environ else observed_state
                if completion.is_file() and required_topics_ready:
                    try:
                        state = json.loads(completion.read_bytes())
                    except (ValueError, OSError):
                        pass
                    else:
                        if state["finished"] and state["controller_callbacks"]:
                            finished = True
                            break
                if args.mode == "mission" and target.is_file() and (lockstep is None or lockstep.done):
                    try:
                        kpi = compare_author(target)
                        finished = True
                        break
                    except (EOFError, ValueError, zipfile.BadZipFile):
                        pass
        except (KeyboardInterrupt, ExternalShutdownException):
            error = "Interrupt during the owned arm attempt."
        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
        finally:
            try:
                if rclpy.ok():
                    for name in ["/clock", *(name for name, _, _ in witness.observed_topics)]:
                        endpoints[name] = [{"node_name": item.node_name, "topic_type": item.topic_type,
                                            "publisher_gid": bytes(item.endpoint_gid).hex()}
                                           for item in witness.get_publishers_info_by_topic(name)]
            finally:
                if world_control is not None and hasattr(world_control, "close"):
                    world_control.close()
                launch_exit = stop(plant)
                if world_control is not None and not args.local_step_server:
                    stop(world_control.process)
                if lockstep is not None:
                    lockstep.close()
                witness.destroy_node()
                rclpy.try_shutdown()
                if thermal_tape is not None:
                    thermal_tape.close()
                if task_tape is not None:
                    task_tape.close()
    allowance = checkpoint(evidence, witness, start, allowance, args.max_wall_timeout, attempts, matched, warm_park, lockstep)
    data = log.read_bytes()
    attained = None
    if witness.clock_first_positive is not None:
        first_tick, first_wall = witness.clock_first_positive
        if witness.clock_last_wall > first_wall:
            attained = (witness.tick_ns - first_tick) / 1e9 / (witness.clock_last_wall - first_wall)
    output = {"mode": args.mode, "actual_launch": launch, "unpause": unpause if control_bridge_argv is None else None,
              "world_control_ros_bridge": control_bridge_argv, "unpause_attempts": attempts,
              "resident_local_step_server": str(args.workspace / "step-dev" / "arm_resident_step_server")
              if args.local_step_server else None,
              "postupdate_fence": str(fence_path) if args.postupdate_fence else None,
              "matched_start": matched.result() if matched is not None else None,
              "warm_park": warm_park.result() if warm_park is not None else None,
              "lockstep": lockstep.result() if lockstep is not None else None,
              "physics_authority": str(evidence / "physics-authority.json") if (evidence / "physics-authority.json").is_file() else None,
              "static_start": static_start,
              "physics_witness": physics.result() if physics is not None else None,
              "passive_temperature_tape": str(thermal_path) if thermal_path is not None else None,
              "passive_task_tape": str(task_path) if task_path is not None else None,
              "registered_logger_window_rows": args.logger_rows,
              "requested_real_time_factor": args.real_time_factor, "pacing_request": pacing,
              "requested_server_update_hz": args.server_update_hz,
              "optional_node_prefixes": args.node_prefixes,
              "author_launch_arguments": args.launch_args,
              "observer_attained_sim_seconds_per_wall_second": attained,
              "observed_gcd_positive_clock_advance_ns": witness.clock_positive_step_gcd_ns,
              "wall_elapsed_s": time.monotonic() - start, "wall_timeout_s": allowance,
              "max_wall_timeout_s": args.max_wall_timeout, "launch_exit": launch_exit,
              "all_original_topics_observed": observed_state, "completed": finished, "error": error,
              "source_log_file": str(target) if target.is_file() else None, "author_kpi": kpi,
              "witness_subscriber_topics": witness.topic_stats, "witness_receipt_clock_is_not_source_time": True,
              "publishers_discovered_at_stop": endpoints, "witness_dds_publishers": list(witness.publisher_stats.values()),
              "launch_output_file": str(log), "launch_output_bytes": len(data),
              "launch_output_sha256": hashlib.sha256(data).hexdigest(),
              "launch_output_excerpt": (data if len(data) <= 36_000 else data[:18_000] + b"\n...\n" + data[-18_000:])
                                        .decode("utf-8", errors="replace")}
    witnessed = observed_state if args.batch_source is None else lockstep is not None and lockstep.done
    output["complete_registered_logger_window"] = args.mode == "mission" and finished and witnessed and (
        kpi is not None and kpi["author_kpi_matched"] and kpi["independent"]["rows"] == args.logger_rows
        and kpi["independent"]["strict_monotonic_time"]
    )
    output["complete_original_benchmark"] = (output["complete_registered_logger_window"] and args.logger_rows == 600
                                             and args.batch_source is None)
    serialized = json.dumps(output, allow_nan=False)
    (evidence / "result.json").write_text(serialized + "\n", encoding="utf-8")
    print("ARM_PLANT_RUN=" + serialized, flush=True)
    return finished if args.mode == "smoke" else output["complete_registered_logger_window"]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workspace", type=Path)
    parser.add_argument("name")
    parser.add_argument("mode", choices=("smoke", "mission"))
    parser.add_argument("timeout", type=int)
    parser.add_argument("--max-wall-timeout", type=int)
    pacing = parser.add_mutually_exclusive_group()
    pacing.add_argument("--real-time-factor", type=float)
    pacing.add_argument("--server-update-hz", type=float)
    world_service = parser.add_mutually_exclusive_group()
    world_service.add_argument("--direct-world-service", action="store_true")
    world_service.add_argument("--ros-world-service", action="store_true")
    parser.add_argument("--matched-start", action="store_true")
    parser.add_argument("--engine-start-state", action="store_true")
    parser.add_argument("--park-after-activation", action="store_true")
    parser.add_argument("--gravity-preheat", action="store_true")
    parser.add_argument("--static-hold", type=json.loads)
    parser.add_argument("--physics-witness", action="store_true")
    parser.add_argument("--physics-dynamic-attach", action="store_true")
    parser.add_argument("--passive-thermal-tape", action="store_true")
    parser.add_argument("--passive-task-tape", action="store_true")
    parser.add_argument("--logger-rows", type=int, default=600)
    parser.add_argument("--lockstep-ticks", type=int)
    parser.add_argument("--lockstep-wbc-journal", default="wbc.jsonl.gz")
    parser.add_argument("--local-step-server", action="store_true")
    parser.add_argument("--postupdate-fence", action="store_true")
    parser.add_argument("--batch-source", type=json.loads)
    parser.add_argument("--node-prefixes-json", type=json.loads, default={})
    parser.add_argument("launch_args", nargs="*")
    args = parser.parse_args()
    if args.max_wall_timeout is None:
        args.max_wall_timeout = args.timeout
    if args.max_wall_timeout < args.timeout:
        parser.error("The maximum allowed wall time must cover the initial allowance.")
    if args.real_time_factor is not None and not 0 < args.real_time_factor <= 1:
        parser.error("The optional wall pacing factor must lie in (0, 1].")
    if args.server_update_hz is not None and not 0 < args.server_update_hz <= 1000:
        parser.error("The optional wall update rate must lie in (0, 1000] Hertz.")
    if args.direct_world_service and not TRANSPORT_SERVICE.is_file():
        parser.error("The signed Gazebo transport service executable is absent.")
    if args.ros_world_service and args.real_time_factor is not None:
        parser.error("The ROS control-world service does not configure physics pacing.")
    if args.matched_start and not args.ros_world_service:
        parser.error("Grouped activation needs the ROS WorldControl bridge for the initial step.")
    if args.engine_start_state and not args.matched_start:
        parser.error("The engine-start check requires a grouped activation tick.")
    if args.park_after_activation and (not args.engine_start_state or args.mode != "smoke"):
        parser.error("A parked activation diagnostic requires smoke mode and the engine-start check.")
    if args.gravity_preheat and (not args.engine_start_state or args.mode != "smoke" or args.park_after_activation):
        parser.error("The physical preheat uses the engine start witness and its dedicated smoke interval.")
    if args.lockstep_ticks is not None:
        if not (2 <= args.lockstep_ticks <= 65000 and args.engine_start_state
                and args.physics_witness and not args.gravity_preheat and not args.park_after_activation):
            parser.error("Lockstep uses the witnessed original arm with 2 to 65,000 completed ticks.")
        if args.mode == "mission" and args.lockstep_ticks < 100 * args.logger_rows:
            parser.error("A lockstep mission must cover all requested original 0.1 s logger sample slots.")
    if args.local_step_server and (not args.lockstep_ticks or args.server_update_hz is not None):
        parser.error("The resident step driver uses a fenced cadence without a separate wall pacing override.")
    if args.batch_source is not None and (not (args.local_step_server or args.postupdate_fence) or args.node_prefixes_json
                                           or not isinstance(args.batch_source, dict)):
        parser.error("Batched source callbacks require a signed step driver and their own registered policy.")
    if args.postupdate_fence and (not args.lockstep_ticks or args.local_step_server or args.server_update_hz is not None):
        parser.error("The continuous fence uses the original world server without additional wall pacing.")
    if args.static_hold:
        if not args.gravity_preheat or not args.physics_witness:
            parser.error("The static hold runs the witnessed fixed-effort fixture from the alternate initial state.")
        for field in ("q_rad", "gravity_effort_nm"):
            values = args.static_hold[field]
            if len(values) != 3 or not all(isfinite(value) for value in values):
                parser.error(f"The static hold requires a finite three-joint {field} vector.")
    args.node_prefixes = args.node_prefixes_json
    if not isinstance(args.node_prefixes, dict) or any(
        name not in ("wbc_node", "temperature_node", "logger") or not isinstance(argv, list) or not argv
        or any(not isinstance(arg, str) or not arg or "\0" in arg for arg in argv)
        for name, argv in args.node_prefixes.items()
    ):
        parser.error("Node prefixes map original WBC, temperature or logger executables to nonempty argument arrays.")
    if (not 2 <= args.logger_rows <= 600 or (args.logger_rows != 600 and args.batch_source is None
                                           and "logger" not in args.node_prefixes)):
        parser.error("A shorter logger case requires the registered original logger prefix.")
    os.chdir(args.workspace)
    if not run(args):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
