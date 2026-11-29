"""Run the released fitted point controller or its simulated driver observer in Gazebo."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
import time
from types import SimpleNamespace

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from whole_body_controller.wbc_node import WBCController
from whole_body_controller.utils.temperature_node import ActuatorsTemperature

from arm_node_trace import Publication, attach_temperature, open_journal


def adapt_source(node, model, journal, seconds):
    protocol = model["protocol"]
    tasks = node.wbc._control_tasks
    tasks.alpha = protocol["alpha"]
    tasks.beta = protocol["beta"]
    tasks.T_0 = np.full(3, protocol["ambient_c"])
    tasks.T_max = protocol["cap_c"]
    reference = np.asarray(model["target_m"])
    node.get_ref = lambda: (reference, np.zeros(3), np.zeros(3))
    state = SimpleNamespace(joint_stamp=None, heat_stamp=None, origin=None, prior_ms=-1,
                            callbacks=0, maximum_gap=0, done=False, command=None)
    old_joint = node.joint_states_subscription.callback
    old_heat = node.temperature_subscription.callback
    old_timer = node.timer.callback
    publisher = node.joint_command_pub

    def receive_joint(message):
        old_joint(message)
        stamp = message.header.stamp
        state.joint_stamp = stamp.sec * 10**9 + stamp.nanosec

    def receive_heat(message):
        old_heat(message)
        state.heat_stamp = node.get_clock().now().nanoseconds

    def publish(message):
        raw = np.asarray(message.data)
        if raw.shape != (3,) or not np.all(np.isfinite(raw)):
            raise ValueError("Source WBC produced a nonfinite or incomplete torque request")
        applied = np.clip(raw, -2.7, 2.7)
        state.command = (raw.tolist(), applied.tolist())
        message.data = state.command[1]
        publisher.publish(message)

    def callback():
        now = node.get_clock().now().nanoseconds
        if state.joint_stamp is None or state.heat_stamp is None or now <= 0:
            return
        if state.origin is None:
            state.origin = now
        elapsed = (now - state.origin) // 1000000
        if elapsed < state.prior_ms:
            raise ValueError("Simulated time moved backward during a source mission")
        if elapsed == state.prior_ms:
            return
        if elapsed >= seconds * 1000:
            state.done = True
            return
        before = time.perf_counter_ns()
        state.command = None
        old_timer()
        wall = time.perf_counter_ns() - before
        if state.command is None:
            raise ValueError("The released callback produced no effort request")
        raw, applied = state.command
        journal.write(json.dumps({
            "sim_stamp_ns": now, "elapsed_ms": elapsed, "joint_stamp_ns": state.joint_stamp,
            "heat_observed_sim_ns": state.heat_stamp, "joint_position_rad": node.joint_positions.tolist(),
            "joint_speed_rad_s": node.joint_velocities.tolist(), "measured_heat_c": node.temp.tolist(),
            "requested_nm": raw, "applied_nm": applied, "host_roundtrip_ns": wall,
        }, separators=(",", ":"), allow_nan=False) + "\n")
        state.callbacks += 1
        if state.callbacks % 128 == 0:
            journal.flush()
        if state.prior_ms >= 0:
            state.maximum_gap = max(state.maximum_gap, elapsed - state.prior_ms)
        state.prior_ms = elapsed

    node.joint_states_subscription.callback = receive_joint
    node.temperature_subscription.callback = receive_heat
    node.joint_command_pub = Publication(publisher, publish)
    node.timer.callback = callback
    return state


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("source", "temperature"))
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, required=True)
    parser.add_argument("--applied-tape", type=Path)
    parser.add_argument("--elapsed-temperature",action="store_true")
    parser.add_argument("original_executable", nargs="?")
    args, ros_args = parser.parse_known_args()
    model = json.loads(args.model.read_bytes())
    args.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=ros_args)
    with ExitStack() as stack:
        state = None
        if args.kind == "source":
            node = WBCController()
            journal = stack.enter_context((args.output / "commands.jsonl").open("x", encoding="utf-8"))
            state = adapt_source(node, model, journal, args.seconds)
        else:
            node = ActuatorsTemperature()
            model_values = model["protocol"]
            node.alpha = model_values["alpha"]
            node.beta = model_values["beta"]
            node.temp_0 = np.full(3, model_values["ambient_c"])
            node.temp = node.temp_0.copy()
            if args.elapsed_temperature:
                from actuator_temperature import ElapsedTemperature
                node.timer.callback=ElapsedTemperature(node).step
            if args.applied_tape:
                from actuator_temperature import AppliedTemperature
                observer=AppliedTemperature(node,args.applied_tape)
                stack.callback(observer.close)
                node.timer.callback=observer.step
            append = stack.enter_context(open_journal(args.output / "temperature.jsonl.gz"))
            attach_temperature(node, append)
        try:
            while rclpy.ok() and (state is None or not state.done):
                rclpy.spin_once(node, timeout_sec=.5)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if args.kind=="temperature" and args.applied_tape:
                (args.output/"applied-observer.json").write_text(json.dumps(dict(
                    last_physics_ns=observer.last_ns,published=observer.releases,
                    maximum_observation_lag_ns=observer.max_lag_ns)),encoding="utf8")
            if state is not None:
                result = {"requested_s": args.seconds, "controller_callbacks": state.callbacks,
                          "mission_sim_origin_ns": state.origin, "final_command_ms": state.prior_ms,
                          "maximum_command_gap_ms": state.maximum_gap, "finished": state.done,
                          "policy": "released-fitted-ss-epi"}
                (args.output / "completion.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
