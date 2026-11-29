"""Recompute tool error, applied-effort heating and constraints from raw 1 ms traces."""

import argparse
import gzip
from hashlib import sha256
import json
import math
from pathlib import Path
from struct import Struct
from xml.etree import ElementTree


ROW = Struct("<I24d")
LIMIT_EPSILON = 1e-10
ACQUISITION_MS = 4000
HOLD_RADIUS_M = 0.001
THERMAL_SATURATION_MARGIN_C = 0.000001
SOURCE_HEAT = (0.1, 10., 25., 40.)


class Geometry:
    def __init__(self, path):
        raw = path.read_bytes()
        self.sha256 = sha256(raw).hexdigest()
        urdf = ElementTree.fromstring(raw)
        joints = {item.attrib["name"]: item for item in urdf.findall("joint")}
        arm = [joints[name] for name in ("JOINT_1", "JOINT_2", "JOINT_3", "WRIST")]
        offsets = [tuple(map(float, j.find("origin").attrib["xyz"].split())) for j in arm]
        if (any(tuple(map(float, j.find("origin").attrib["rpy"].split())) != (0., 0., 0.) for j in arm)
                or any(j.find("axis").attrib["xyz"] != "0 -1 0" for j in arm[:3])
                or any(offset[0] != 0.0 for offset in offsets[1:])
                or arm[-1].find("child").attrib["link"] != "EE"):
            raise ValueError("The source URDF no longer supports this fixed-plane kinematic reconstruction")
        self.origin_x, _, self.origin_z = offsets[0]
        self.plane_y = sum(offset[1] for offset in offsets)
        self.lengths = tuple(-offset[2] for offset in offsets[1:])
        self.joint_bounds = [tuple(float(j.find("limit").attrib[name]) for name in ("lower", "upper"))
                             for j in arm[:3]]
        self.effort = tuple(float(j.find("limit").attrib["effort"]) for j in arm[:3])

    def forward(self, q):
        first, second, third = q
        angles = first, first + second, first + second + third
        return (self.origin_x + sum(length * math.sin(angle) for length, angle in zip(self.lengths, angles)),
                self.plane_y,
                self.origin_z - sum(length * math.cos(angle) for length, angle in zip(self.lengths, angles)))


def peak_abs(values):
    return max(map(abs, values))


def new_score():
    return {"scored_ms": 0, "squared_error": 0., "hold_squared_error": 0., "hold_samples": 0,
            "hold_outside_ms": 0, "latest_outside_tick_ms": -1, "first_entry_tick_ms": None,
            "peak_tool_error_m": 0., "largest_source_tool_difference_m": 0.,
            "largest_source_thermal_difference_c": 0., "peak_realized_temperature_c": -math.inf,
            "sum_mean_temperature_c": 0.,
            "temperature_within_0p01c_of_cap_ms": 0, "temperature_at_or_above_cap_ms": 0,
            "joint_travel_rad": [0., 0., 0.], "previous_q": None,
            "peak_speed_rad_s": 0., "peak_requested_effort_nm": 0., "peak_applied_effort_nm": 0.,
            "request_clipped_ms": 0, "thermal_saturation_active_ms": 0,
            "violations": {key: {"first_tick_ms": None, "count": 0} for key in
                             ("position", "speed", "temperature", "requested_torque", "applied_torque", "actuator")}}


def update(score, tick, data, geometry, target, temperature, previous, model, actuator_policy):
    q, v, command, applied, declared_t, declared_xyz, requested_xyz = (
        data[0:3], data[3:6], data[6:9], data[9:12], data[12:15], data[15:18], data[18:21])
    if not all(math.isfinite(x) for x in data):
        raise ValueError(f"Invalid state at tick {tick}")
    if math.dist(requested_xyz, target) > 1e-12:
        raise ValueError(f"Reference changed at tick {tick}")
    tool = geometry.forward(q)
    error = math.dist(tool, target)
    tool_residual = math.dist(tool, declared_xyz)
    heat_residual = max(abs(a - b) for a, b in zip(temperature, declared_t))
    if tool_residual > 1e-9 or heat_residual > 1e-8:
        raise ValueError(f"Raw trace disagrees with independent geometry or heat at tick {tick}")
    speed = peak_abs(v)
    cap = model["cap_c"]
    bound = geometry.effort
    if actuator_policy == "thermal-and-effort-saturation":
        thermal = [(cap - THERMAL_SATURATION_MARGIN_C - t + 0.001 * model["alpha"] * (t - model["ambient_c"]))
                   / (0.001 * model["beta"]) for t in previous]
        bound = [max(0., min(lim, heat_limit)) for lim, heat_limit in zip(bound, thermal)]
        score["thermal_saturation_active_ms"] += any(abs(tau) > lim + LIMIT_EPSILON
                                                     and lim < physical for tau, lim, physical in
                                                     zip(command, bound, geometry.effort))
    clipped = [min(lim, max(-lim, tau)) for tau, lim in zip(command, bound)]
    violations = {
        "position": any(x < lo - LIMIT_EPSILON or x > hi + LIMIT_EPSILON
                        for x, (lo, hi) in zip(q, geometry.joint_bounds)),
        "speed": speed > 2.0 + LIMIT_EPSILON,
        "temperature": max(temperature) > cap + LIMIT_EPSILON,
        "requested_torque": any(abs(x) > lim + LIMIT_EPSILON for x, lim in zip(command, geometry.effort)),
        "applied_torque": any(abs(x) > lim + LIMIT_EPSILON for x, lim in zip(applied, geometry.effort)),
        "actuator": any(abs(x - y) > LIMIT_EPSILON for x, y in zip(clipped, applied)),
    }
    for name, illegal in violations.items():
        if illegal:
            row = score["violations"][name]
            row["count"] += 1
            if row["first_tick_ms"] is None:
                row["first_tick_ms"] = tick
    if tick:
        score["scored_ms"] = tick
        score["squared_error"] += error * error
        score["sum_mean_temperature_c"] += sum(temperature) / 3
        for i, (old, current) in enumerate(zip(score["previous_q"], q)):
            score["joint_travel_rad"][i] += abs(current - old)
        score["temperature_within_0p01c_of_cap_ms"] += abs(max(temperature) - cap) <= 0.01
        score["temperature_at_or_above_cap_ms"] += max(temperature) >= cap - LIMIT_EPSILON
        if tick >= ACQUISITION_MS:
            score["hold_squared_error"] += error * error
            score["hold_samples"] += 1
            score["hold_outside_ms"] += error > HOLD_RADIUS_M + LIMIT_EPSILON
    if error > HOLD_RADIUS_M + LIMIT_EPSILON:
        score["latest_outside_tick_ms"] = tick
    elif score["first_entry_tick_ms"] is None:
        score["first_entry_tick_ms"] = tick
    score["previous_q"] = q
    score["peak_tool_error_m"] = max(score["peak_tool_error_m"], error)
    score["largest_source_tool_difference_m"] = max(score["largest_source_tool_difference_m"], tool_residual)
    score["largest_source_thermal_difference_c"] = max(score["largest_source_thermal_difference_c"], heat_residual)
    score["peak_realized_temperature_c"] = max(score["peak_realized_temperature_c"], max(temperature))
    score["peak_speed_rad_s"] = max(score["peak_speed_rad_s"], speed)
    score["peak_requested_effort_nm"] = max(score["peak_requested_effort_nm"], peak_abs(command))
    score["peak_applied_effort_nm"] = max(score["peak_applied_effort_nm"], peak_abs(applied))
    score["request_clipped_ms"] += any(abs(x - y) > LIMIT_EPSILON for x, y in zip(command, applied))
    return error


def snapshot(score, requested_ms, recent):
    import copy

    report = copy.deepcopy(score)
    report.pop("previous_q")
    report["aggregate_joint_travel_rad"] = sum(report["joint_travel_rad"])
    ticks = score["scored_ms"]
    report["requested_ms"] = requested_ms
    report["complete"] = ticks == requested_ms
    report["all_limits_and_full_duration_pass"] = (report["complete"]
                                                  and all(row["count"] == 0 for row in score["violations"].values()))
    report["meets_fixed_tip_experiment_tolerance"] = (report["all_limits_and_full_duration_pass"]
                                                    and score["hold_samples"] > 0 and score["hold_outside_ms"] == 0)
    temperature_sum = report.pop("sum_mean_temperature_c")
    report["mean_realized_temperature_c"] = temperature_sum / ticks if ticks else None
    report["tool_rmse_m"] = math.sqrt(report.pop("squared_error") / ticks) if ticks else None
    hold_error = report.pop("hold_squared_error")
    report["post_acquisition_rmse_m"] = math.sqrt(hold_error / score["hold_samples"]) if score["hold_samples"] else None
    report["first_permanent_entry_tick_ms"] = (
        score["latest_outside_tick_ms"] + 1 if score["latest_outside_tick_ms"] < ticks else None)
    report["last_recorded_second_rmse_m"] = math.sqrt(sum(recent) / len(recent)) if recent else None
    return report


def grade(path, geometry, startup, target, model, horizons, *, actuator_policy="effort-saturation", mode=None):
    from collections import deque

    score = new_score()
    temperature = startup["temperature_c"]
    alpha, beta = model["alpha"], model["beta"]
    ambient = model["ambient_c"]
    source_mode = mode in ("original", "paper-ss-epi", "fitted-ss-epi", "fitted-ss-epi-saturation")
    fitted_source = mode in ("fitted-ss-epi", "fitted-ss-epi-saturation")
    prediction = (alpha, beta, ambient, model["cap_c"]) if fitted_source else SOURCE_HEAT
    observed = temperature
    if source_mode:
        score["source_50ms_inferred_temperature"] = {
            "assumes_minimum_epigraph_slack_and_constant_requested_effort": True,
            "updates": 0, "ceiling_excess_updates": 0,
            "first_excess_command_tick_ms": None, "max_predicted_c": max(temperature),
        }
    zero = [0.] * 6
    q = startup["q_rad"]
    initial = q + startup["v_rad_s"] + zero + temperature + list(geometry.forward(q)) + target + temperature
    update(score, 0, initial, geometry, target, temperature, temperature, model, actuator_policy)
    checkpoints = {}
    horizons = sorted(horizons)
    wanted = {duration * 1000 for duration in horizons}
    recent = deque(maxlen=1000)
    finished = 0
    with gzip.open(path, "rb") as ledger:
        while data := ledger.read(ROW.size):
            if len(data) != ROW.size:
                raise ValueError(f"Truncated row after {finished} ms")
            tick, *fields = ROW.unpack(data)
            if tick != finished + 1:
                raise ValueError(f"Expected tick {finished + 1}, received {tick}")
            previous = temperature
            temperature = [t + 0.001 * (-alpha * (t - ambient) + beta * abs(tau))
                           for t, tau in zip(previous, fields[9:12])]
            if source_mode and (tick == 1 or 2 * (tick - 1) // 5 > 2 * (tick - 2) // 5):
                stat = score["source_50ms_inferred_temperature"]
                pred_alpha, pred_beta, pred_ambient, pred_cap = prediction
                sensor = previous if fitted_source else observed
                first_mpc_step = max(t + .05 * (-pred_alpha * (t - pred_ambient) + pred_beta * abs(tau))
                                     for t, tau in zip(sensor, fields[6:9]))
                stat["updates"] += 1
                stat["max_predicted_c"] = max(stat["max_predicted_c"], first_mpc_step)
                if first_mpc_step > pred_cap + 1e-8:
                    stat["ceiling_excess_updates"] += 1
                    if stat["first_excess_command_tick_ms"] is None:
                        stat["first_excess_command_tick_ms"] = tick - 1
            observed = fields[21:24]
            error = update(score, tick, fields, geometry, target, temperature, previous, model, actuator_policy)
            recent.append(error * error)
            if tick in wanted:
                checkpoints[tick // 1000] = snapshot(score, tick, recent)
            finished = tick
    if finished > max(wanted):
        raise ValueError("Trace extends past the recorded maximum horizon")
    for seconds in horizons:
        if seconds not in checkpoints:
            checkpoints[seconds] = snapshot(score, seconds * 1000, recent)
    return checkpoints


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("urdf", "case", "trace", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--source-released-cold-start", action="store_true",
                        help="Supply the known released plant initial state to an archived native course metadata file.")
    opts = parser.parse_args()
    case = json.loads(opts.case.read_bytes())
    if "requested_duration_s" in case:
        startup = case.get("startup")
        if startup is None and opts.source_released_cold_start:
            startup = {"q_rad": [-.6, .6, .6], "v_rad_s": [0.] * 3,
                       "temperature_c": [case["field_protocol"]["ambient_c"]] * 3}
        if startup is None:
            parser.error("The archived native course requires an attested initial condition")
        case = {"mode": case["policy"], "seconds": case["requested_duration_s"], "startup": startup,
                "target_m": case["requested_target_m"], "protocol": case["field_protocol"]}
    geometry = Geometry(opts.urdf)
    seconds = case["seconds"]
    horizons = [60, 300] if seconds == 300 else [seconds]
    target = case.get("target_m", [0.30, -0.16, -0.40])
    report = grade(opts.trace, geometry, case["startup"], target, case["protocol"], horizons,
                   actuator_policy=case.get("actuator_policy", "effort-saturation"), mode=case.get("mode"))
    with opts.output.open("x", encoding="utf-8") as out:
        json.dump({"case": case, "urdf_sha256": geometry.sha256, "results": report},
                  out, indent=2, allow_nan=False)
        out.write("\n")
    for horizon, row in report.items():
        print(horizon, "s", row["all_limits_and_full_duration_pass"], "scope RMSE (mm)", 1000 * row["tool_rmse_m"]
              if row["tool_rmse_m"] is not None else None, row["violations"], flush=True)


if __name__ == "__main__":
    main()
