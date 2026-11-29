"""Trace actual source ROS callbacks with their original publisher and subscription handles."""

import argparse
from contextlib import contextmanager
import gzip
from importlib import import_module
import json
import os
from pathlib import Path
import sys
from time import monotonic_ns

import rclpy
from rclpy.executors import ExternalShutdownException


@contextmanager
def open_journal(path):
    opener = gzip.open if path.suffix == ".gz" else open
    options = {"compresslevel": 1} if opener is gzip.open else {}
    ack_root = os.environ.get("KIC_LOCKSTEP_ACK_DIR")
    ack_path = Path(ack_root) / f"{path.name}.ack.json" if ack_root else None
    acks = {}
    with opener(path, "xt", encoding="utf-8", **options) as stream:
        def append(record):
            try:
                encoded = json.dumps(record, allow_nan=False, separators=(",", ":"))
            except ValueError:
                encoded = json.dumps({"kind": "trace_error", "source_kind": record.get("kind"),
                                      "sim_ns": record.get("sim_ns"), "error": "Nonfinite callback value."})
            stream.write(encoded + "\n")
            kind = record.get("kind")
            if ack_path is not None and kind in ("wbc", "wbc_error", "temperature", "joint_state"):
                count = acks.get(kind, {}).get("count", 0)
                acks[kind] = {"count": count + 1, "last_event": record}
                temporary = ack_path.with_suffix(".pending")
                temporary.write_text(json.dumps(acks, allow_nan=False, separators=(",", ":")), encoding="utf-8")
                temporary.replace(ack_path)

        yield append


class Publication:
    def __init__(self, source, publish):
        self.source = source
        self.publish = publish

    def __getattr__(self, name):
        return getattr(self.source, name)


def middleware(message_info):
    raw_gid = message_info.get("publisher_gid")
    return {"rmw_source_timestamp_ns": message_info.get("source_timestamp"),
            "rmw_received_timestamp_ns": message_info.get("received_timestamp"),
            "publication_sequence_number": message_info.get("publication_sequence_number"),
            "publisher_gid": bytes(raw_gid).hex() if isinstance(raw_gid, (tuple, list, bytes)) else None}


def attach_temperature(node, append):
    """Attach before the optional observation adapter so the trace sees supplied T."""
    publisher = node.temperature_pub
    original_timer = node.timer.callback
    pub_index = 0
    timer_before = None
    sample = None

    def publish(message):
        nonlocal pub_index, sample
        before = monotonic_ns()
        row = {"kind": "temperature", "pub_index": pub_index, "sim_ns": node.get_clock().now().nanoseconds,
               "publication_wall_before_ns": before, "true_temperature_deg_c": node.temp.tolist(),
               "consumed_effort_nm": node.tau.tolist(), "supplied_temperature_deg_c": list(message.data),
               "period_s": node.timer_period, "alpha_per_s": node.alpha, "beta_deg_c_per_nm_s": node.beta}
        publisher.publish(message)
        row["publication_wall_after_ns"] = monotonic_ns()
        if timer_before is None:
            row.update(wall_before_ns=before, wall_after_ns=row["publication_wall_after_ns"],
                       wall_clock_scope="publication")
            append(row)
        else:
            sample = row
        pub_index += 1

    def timer():
        nonlocal timer_before, sample
        timer_before = monotonic_ns()
        sample = None
        try:
            original_timer()
        finally:
            if sample is not None:
                sample.update(wall_before_ns=timer_before, wall_after_ns=monotonic_ns(),
                              wall_clock_scope="temperature_timer_callback")
                append(sample)
            timer_before = None

    node.temperature_pub = Publication(publisher, publish)
    node.timer.callback = timer


def attach_wbc(node, append):
    temperature = node.temperature_subscription.callback
    state = node.joint_states_subscription.callback
    original_timer = node.timer.callback
    reference = node.get_ref
    publisher = node.joint_command_pub
    joint_order = node.wbc._control_tasks.robot_wrapper.joint_names
    inputs = {}
    pending = {}
    callback_index = 0

    def receive_temperature(message, message_info):
        temperature(message)
        details = middleware(message_info)
        inputs.update({f"temperature_rx_{key}": value for key, value in details.items()})
        inputs.update(temperature_rx_sim_ns=node.get_clock().now().nanoseconds,
                      temperature_rx_wall_ns=monotonic_ns())

    def receive_state(message, message_info):
        state(message)
        stamp = message.header.stamp
        torque = list(message.effort)
        sim_stamp = stamp.sec * 1_000_000_000 + stamp.nanosec
        inputs.update(joint_state_rx_wall_ns=monotonic_ns(), joint_state_header_sim_ns=sim_stamp)
        if torque:
            append({"kind": "joint_state", "sim_ns": sim_stamp, **middleware(message_info),
                    "wall_ns": inputs["joint_state_rx_wall_ns"],
                    "q_rad": node.joint_positions.tolist(), "v_rad_s": node.joint_velocities.tolist(),
                    "reported_effort_nm": [torque[message.name.index(name)] for name in joint_order]})

    def remember_reference():
        pos, vel, acc = reference()
        pending.update(reference_position_m=pos.tolist(), reference_velocity_m_s=vel.tolist(),
                       reference_acceleration_m_s2=acc.tolist())
        return pos, vel, acc

    def publish(message):
        pending["requested_effort_nm"] = list(message.data)
        pending["command_wall_before_ns"] = monotonic_ns()
        publisher.publish(message)
        pending["command_wall_after_ns"] = monotonic_ns()

    def timer():
        nonlocal callback_index
        pending.clear()
        pending.update(kind="wbc", callback_index=callback_index, sim_ns=node.get_clock().now().nanoseconds,
                       wall_before_ns=monotonic_ns(), source_reference_time_s=node.time,
                       q_rad=node.joint_positions.tolist(), v_rad_s=node.joint_velocities.tolist(),
                       supplied_temperature_deg_c=node.temp.tolist(),
                       modeled_temperature_cap_deg_c=float(node.wbc._control_tasks.T_max), **inputs)
        try:
            original_timer()
        except Exception as exc:
            pending.update(kind="wbc_error", error=f"{type(exc).__name__}: {exc}")
            raise
        finally:
            if "requested_effort_nm" not in pending:
                pending["kind"] = "wbc_error"
            pending["wall_after_ns"] = monotonic_ns()
            append(pending)
            callback_index += 1

    node.temperature_subscription.callback = receive_temperature
    node.joint_states_subscription.callback = receive_state
    node.get_ref = remember_reference
    node.joint_command_pub = Publication(publisher, publish)
    node.timer.callback = timer


def attach_completion_counter(node, kind):
    """Count source completions by clock second with no per-callback writes."""
    original_timer = node.timer.callback
    totals = {"kind": f"{kind}_counts", "completed": 0, "half_open_sim_second_buckets": {}}

    def timer():
        sim_ns = node.get_clock().now().nanoseconds
        original_timer()
        if totals["completed"] == 0:
            totals["first_sim_ns"] = sim_ns
        totals["last_sim_ns"] = sim_ns
        totals["completed"] += 1
        seconds = str(sim_ns // 1_000_000_000)
        counts = totals["half_open_sim_second_buckets"]
        counts[seconds] = counts.get(seconds, 0) + 1

    node.timer.callback = timer
    return totals


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kind", choices=("wbc", "temperature"), required=True)
    parser.add_argument("--journal", type=Path, required=True)
    parser.add_argument("--factory")
    parser.add_argument("--count-only", action="store_true")
    parser.add_argument("source_executable", help="Original executable argument appended by ROS launch.")
    args, ros_args = parser.parse_known_args()
    defaults = {
        "wbc": "whole_body_controller.wbc_node:WBCController",
        "temperature": "whole_body_controller.utils.temperature_node:ActuatorsTemperature",
    }
    module, name = (args.factory or defaults[args.kind]).split(":", 1)
    rclpy.init(args=[args.source_executable, *ros_args])
    node = getattr(import_module(module), name)()
    try:
        with open_journal(args.journal) as append:
            counts = None
            if args.count_only:
                counts = attach_completion_counter(node, args.kind)
            else:
                (attach_wbc if args.kind == "wbc" else attach_temperature)(node, append)
            try:
                rclpy.spin(node)
            finally:
                if counts is not None:
                    if args.kind == "wbc":
                        counts.update(last_reference_time_s=node.time, last_q_rad=node.joint_positions.tolist(),
                                      last_v_rad_s=node.joint_velocities.tolist(),
                                      last_supplied_temperature_deg_c=node.temp.tolist())
                    else:
                        counts["last_true_temperature_deg_c"] = node.temp.tolist()
                    append(counts)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
