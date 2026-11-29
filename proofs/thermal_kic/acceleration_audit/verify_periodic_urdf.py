"""Verify a frozen periodic arm trajectory independently from the released planar URDF."""

import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import xml.etree.ElementTree as XML


def xyz(origin):
    if tuple(map(float, origin.attrib["rpy"].split())) != (0.0, 0.0, 0.0):
        raise ValueError("The independent proof assumes fixed link/inertial frame rotations are identity")
    return tuple(map(float, origin.attrib["xyz"].split()))


def rotate(vector, angle):
    x, y, z = vector
    sin, cos = math.sin(angle), math.cos(angle)
    return (cos * x - sin * z, y, sin * x + cos * z)


def derivative(rotated):
    x, _, z = rotated
    return (-z, 0.0, x)


def add(*vectors):
    return tuple(map(sum, zip(*vectors, strict=True)))


def dot(left, right):
    return sum(x * y for x, y in zip(left, right, strict=True))


def scaled(weight, vector):
    return tuple(weight * coordinate for coordinate in vector)


def read_planar_robot(urdf):
    tree = XML.fromstring(urdf.read_bytes())
    joints = {row.attrib["name"]: row for row in tree.findall("joint")}
    links = {row.attrib["name"]: row for row in tree.findall("link")}
    schema = [joints[f"JOINT_{i}"] for i in (1, 2, 3)]
    if xyz(joints["JOINT_0"].find("origin")) != (0.0, 0.0, 0.0):
        raise ValueError("The source fixed base must have the world frame at the original origin")
    for joint, predecessor in zip(schema, [joints["JOINT_0"], *schema[:2]], strict=True):
        if (joint.attrib["type"] != "revolute" or joint.find("axis").attrib["xyz"] != "0 -1 0"
                or predecessor.find("child").attrib["link"] != joint.find("parent").attrib["link"]):
            raise ValueError("The release must have a serial chain of the same three negative-y revolutes")
    terminal = joints["WRIST"]
    if (terminal.attrib["type"] != "fixed" or terminal.find("parent").attrib["link"] != schema[-1].find("child").attrib["link"]
            or links[terminal.find("child").attrib["link"]].find("inertial") is not None):
        raise ValueError("The terminal tool frame must be a massless fixed frame")
    shoulder = xyz(schema[0].find("origin"))
    spans = [xyz(joint.find("origin")) for joint in (*schema[1:], terminal)]
    physical = []
    for i, joint in enumerate(schema):
        link = links[joint.find("child").attrib["link"]].find("inertial")
        center = xyz(link.find("origin"))
        physical.append(dict(mass=float(link.find("mass").attrib["value"]),
                             inertia_y=float(link.find("inertia").attrib["iyy"]), terms=[*spans[:i], center]))
    return shoulder, spans, physical


def vector_derivatives(terms, angles, speed, acceleration):
    coordinates = [rotate(vector, angle) for vector, angle in zip(terms, angles[:len(terms)], strict=True)]
    first = [derivative(vector) for vector in coordinates]
    second = [derivative(vector) for vector in first]
    velocity = add(*(scaled(speed[i], vector) for i, vector in enumerate(first)))
    force_side = add(*(add(scaled(acceleration[i], vector), scaled(speed[i]**2, second[i]))
                       for i, vector in enumerate(first)))
    return add(*coordinates), first, velocity, force_side


def compute(robot, q, v, a, gravity):
    origin, spans, bodies = robot
    phases, rates, accelerations = (list(itertools.accumulate(vector)) for vector in (q, v, a))
    position, _, end_velocity, end_acceleration = vector_derivatives(spans, phases, rates, accelerations)
    effort = [0.0] * 3
    for i, body in enumerate(bodies):
        _, derivative_vectors, _, com_acceleration = vector_derivatives(body["terms"], phases, rates, accelerations)
        force = scaled(body["mass"], add(com_acceleration, scaled(-1.0, gravity)))
        for joint in range(i + 1):
            jacobian = add(*derivative_vectors[joint:])
            effort[joint] += dot(jacobian, force) + body["inertia_y"] * accelerations[i]
    return add(origin, position), end_velocity, end_acceleration, effort


def steady_temperature_profile(efforts, *, beta=10.0, power=1):
    decay, heating = 1.0 - 0.1 * 0.001, beta * 0.001
    rise = [0.0] * 3
    for applied in efforts:
        rise = [decay * previous + heating * abs(torque)**power for previous, torque in zip(rise, applied, strict=True)]
    closure = -math.expm1(len(efforts) * math.log1p(-0.1 * 0.001))
    rise = [value / closure for value in rise]
    peak = rise.copy()
    for applied in efforts:
        rise = [decay * previous + heating * abs(torque)**power for previous, torque in zip(rise, applied, strict=True)]
        peak = [max(a, b) for a, b in zip(peak, rise, strict=True)]
    return [25.0 + value for value in peak]


def compare(urdf, witness, bundle=None):
    data = json.loads(witness.read_text(encoding="utf-8"))
    robot = read_planar_robot(urdf)
    observed_hash = hashlib.sha256(urdf.read_bytes()).hexdigest()
    provenance = data
    if bundle is not None:
        raw = bundle.read_bytes()
        if hashlib.sha256(raw).hexdigest() != data["parent_bundle_sha256"]:
            raise ValueError("The comparator's declared parent bundle has changed")
        provenance = json.loads(raw)
        standalone = {key: value for key, value in data.items() if key not in ("parent_bundle_sha256", "method")}
        if standalone not in (provenance["geometric_harmonic"], provenance["thermal_spline_sqp"]):
            raise ValueError("The exported comparator differs from both frozen parent traces")
    if observed_hash != provenance["input_sha256"]["arm.urdf"]:
        raise ValueError("The URDF differs from the frozen wave plant")
    rows = data["rows"]
    gravity = data["source_gravity_m_s2"]
    target = data["target_m"]
    state = data["periodic_initial_temperature_c"].copy()
    t_peak = state.copy()
    driving_efforts, zero_velocity_efforts = [], []
    zero_motion = (0.0,) * 3
    effort_error, peak_effort, max_pos_error, max_vel, max_acc, thermal_error = (0.0,) * 6
    for tick, row in enumerate(rows):
        if row[0] != tick or abs(row[1] - tick * 0.001) > 1e-13:
            raise ValueError("The exact 1 ms period requires every frozen phase row in order")
        q, v, a = row[3:6], row[6:9], row[9:12]
        p, end_v, end_a, torque = compute(robot, q, v, a, gravity)
        _, _, _, gravity_effort = compute(robot, q, zero_motion, zero_motion, gravity)
        driving_efforts.append(torque)
        zero_velocity_efforts.append(gravity_effort)
        max_pos_error = max(max_pos_error, math.dist(p, target))
        max_vel = max(max_vel, math.dist(end_v, (0.0,) * 3))
        max_acc = max(max_acc, math.dist(end_a, (0.0,) * 3))
        peak_effort = max(peak_effort, *(abs(x) for x in torque))
        effort_error = max(effort_error, *(abs(x - y) for x, y in zip(torque, row[12:15], strict=True)))
        state = [last + (-0.1 * 0.001 * (last - 25.0)) + 10.0 * 0.001 * abs(effort)
                 for last, effort in zip(state, torque, strict=True)]
        t_peak = [max(a, b) for a, b in zip(t_peak, state, strict=True)]
        thermal_error = max(thermal_error, *(abs(x - y) for x, y in zip(state, row[15:18], strict=True)))
    if max_pos_error > 1e-12 or effort_error > 1e-10 or thermal_error > 1e-10:
        raise ValueError("A frozen task, published inverse dynamics, or temperature row differs from the independent model")
    peak_speed = max(abs(x) for row in rows for x in row[6:9])
    if peak_speed > 2.0 or peak_effort > 2.7 or max(t_peak) > 40.0:
        raise ValueError("The independent model exceeds a frozen observed authority or thermal cap")
    model_comparison = dict(
        scope="Same legal joint positions and timing. Gravity-only replay removes Coriolis and inertial torques for diagnosis.",
        gravity_only_steady_peak_deg_c=steady_temperature_profile(zero_velocity_efforts),
        full_dynamics_steady_peak_deg_c=steady_temperature_profile(driving_efforts),
        gravity_only_per_joint_mean_absolute_torque_nm=[sum(map(abs, axis)) / len(rows)
                                                         for axis in zip(*zero_velocity_efforts, strict=True)],
        full_dynamics_per_joint_mean_absolute_torque_nm=[sum(map(abs, axis)) / len(rows)
                                                          for axis in zip(*driving_efforts, strict=True)])
    return dict(urdf_sha256=observed_hash, periodic_trace_sha256=hashlib.sha256(witness.read_bytes()).hexdigest(),
                target_m=target, evaluated_period_s=len(rows) * 0.001, compared_samples=len(rows),
                max_ee_position_error_m=max_pos_error, max_ee_velocity_mps=max_vel, max_ee_accel_mps2=max_acc,
                peak_joint_speed_radps=peak_speed, peak_effort_nm=peak_effort,
                max_effort_defect_from_frozen_nm=effort_error, max_temperature_defect_from_frozen_deg_c=thermal_error,
                independently_replayed_peak_deg_c=t_peak,
                gravity_vs_full_dynamics=model_comparison,
                temperature_periodic_closure_deg_c=[x - y for x, y in zip(state, data["periodic_initial_temperature_c"], strict=True)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--witness", type=Path, required=True)
    parser.add_argument("--bundle", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = compare(args.urdf, args.witness, args.bundle)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
