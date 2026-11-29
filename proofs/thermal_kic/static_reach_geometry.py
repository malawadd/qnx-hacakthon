"""Independently construct static holds for the released planar controller URDF."""

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


GRAVITY = 9.81
AMBIENT_C = 25.0
CAP_C = 40.0
ALPHA_PER_S = 0.1
BETA_C_PER_NM_S = 10.0
TORQUE_AT_CAP = ALPHA_PER_S * (CAP_C - AMBIENT_C) / BETA_C_PER_NM_S


def xyz(element):
    return tuple(float(value) for value in element["xyz"].split())


@dataclass
class Arm:
    base: tuple
    lengths: tuple
    end_y: float
    inertials: tuple
    limits: tuple

    @classmethod
    def read(cls, path):
        root = ET.parse(path).getroot()
        joints = {joint.attrib["name"]: joint for joint in root.findall("joint")}
        links = {link.attrib["name"]: link for link in root.findall("link")}
        revolute = [joints[f"JOINT_{i}"] for i in range(1, 4)]
        chain = [joints["JOINT_0"], *revolute, joints["WRIST"]]
        assert all(left.find("child").attrib["link"] == right.find("parent").attrib["link"]
                   for left, right in zip(chain, chain[1:]))
        assert chain[0].find("parent").attrib["link"] == "base_link"
        assert chain[-1].find("child").attrib["link"] == "EE"
        for joint in chain:
            assert set(float(n) for n in joint.find("origin").attrib["rpy"].split()) == {0.0}
        assert all(joint.attrib["type"] == "revolute" and xyz(joint.find("axis").attrib) == (0.0, -1.0, 0.0)
                   for joint in revolute)
        origins = [xyz(joint.find("origin").attrib) for joint in chain]
        assert origins[0] == (0.0, 0.0, 0.0) and all(item[0] == 0 and item[2] < 0 for item in origins[2:])
        assert links["EE"].find("inertial") is None
        lengths = tuple(-origin[2] for origin in origins[2:])
        assert lengths[0] == lengths[1]
        body_data = []
        for joint in revolute:
            body = links[joint.find("child").attrib["link"]].find("inertial")
            center = xyz(body.find("origin").attrib)
            body_data.append((float(body.find("mass").attrib["value"]), center[0], center[2]))
        limits = tuple({key: float(joint.find("limit").attrib[key]) for key in ("lower", "upper", "effort")}
                       for joint in revolute)
        return cls(origins[1], lengths, sum(origin[1] for origin in origins), tuple(body_data), limits)

    def forward_and_gravity(self, q):
        joint_x = []
        mass_x = []
        x, _, z = self.base
        angle = 0.0
        for delta, length, (mass, cx, cz) in zip(q, self.lengths, self.inertials):
            angle += delta
            sin_angle, cos_angle = math.sin(angle), math.cos(angle)
            joint_x.append(x)
            mass_x.append((mass, x + cx * cos_angle - cz * sin_angle))
            x += length * sin_angle
            z -= length * cos_angle
        gravity = [GRAVITY * sum(mass * (position - joint_x[i]) for mass, position in mass_x[i:]) for i in range(3)]
        return (x, self.end_y, z), gravity

    def reach(self, target):
        assert abs(target[1] - self.end_y) < 1e-12
        dx, down = target[0] - self.base[0], self.base[2] - target[2]
        length, _, end_length = self.lengths
        center = math.atan2(dx, down)
        radius = math.hypot(dx, down)
        edge_cos = (radius**2 + end_length**2 - (2 * length)**2) / (2 * end_length * radius)
        assert -1.0 < edge_cos < 1.0
        half_width = math.acos(edge_cos)
        return dx, down, center - half_width, center + half_width

    def posture(self, dx, down, end_angle, sign):
        residual_x = dx - self.lengths[2] * math.sin(end_angle)
        residual_down = down - self.lengths[2] * math.cos(end_angle)
        center = math.atan2(residual_x, residual_down)
        opening = math.acos(min(1.0, math.hypot(residual_x, residual_down) / (2 * self.lengths[0])))
        first, second = center + sign * opening, center - sign * opening
        return tuple(math.remainder(t, 2 * math.pi) for t in (first, second - first, end_angle - second))

    def feasible_joint_bounds(self, q):
        return all(bound["lower"] <= angle <= bound["upper"] for angle, bound in zip(q, self.limits))


def minimize(function, lo, hi):
    for _ in range(70):
        mid_left = lo + (hi - lo) / 3
        mid_right = hi - (hi - lo) / 3
        if function(mid_left) <= function(mid_right):
            hi = mid_right
        else:
            lo = mid_left
    return (lo + hi) / 2


def optimize(model, target, points=8193):
    dx, down, lo, hi = model.reach(target)
    result = []
    angles = [lo + (hi - lo) * i / (points - 1) for i in range(points)]
    for sign in (-1, 1):
        def peak(angle):
            q = model.posture(dx, down, angle, sign)
            if not model.feasible_joint_bounds(q):
                return math.inf
            _, gravity = model.forward_and_gravity(q)
            return max(abs(value) for value in gravity)

        sampled = [peak(angle) for angle in angles]
        candidates = [lo, hi]
        candidates.extend(minimize(peak, angles[i - 1], angles[i + 1]) for i in range(1, points - 1)
                          if math.isfinite(sampled[i]) and sampled[i] <= min(sampled[i - 1], sampled[i + 1]))
        best = min(candidates, key=peak)
        q = model.posture(dx, down, best, sign)
        reached, gravity = model.forward_and_gravity(q)
        temps = [AMBIENT_C + BETA_C_PER_NM_S / ALPHA_PER_S * abs(torque) for torque in gravity]
        result.append({"ik_branch": sign, "terminal_link_angle_rad": best, "grid_points": points,
                       "refined_candidates": len(candidates), "q_rad": q, "v_rad_s": [0.0, 0.0, 0.0],
                       "end_effector_m": reached, "target_residual_m": math.dist(reached, target),
                       "gravity_effort_nm": gravity, "steady_temperature_deg_c": temps,
                       "peak_abs_gravity_effort_nm": peak(best), "joint_position_limits_satisfied": model.feasible_joint_bounds(q),
                       "actuator_effort_limits_satisfied": all(abs(value) < bound["effort"]
                                                               for value, bound in zip(gravity, model.limits)),
                       "temperature_margin_deg_c": CAP_C - max(temps)})
    return {"continuous_search_parameter_interval_rad": [lo, hi], "branches": result}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("fixture", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    model = Arm.read(args.urdf)
    inputs = json.loads(args.fixture.read_text(encoding="utf-8"))["cases"]["source_point_stationary_pose"]
    target = tuple(inputs["reference_position_m"])
    archived = inputs["cold"]
    fk_replay, gravity_replay = model.forward_and_gravity(archived["initial_q_rad"])
    source_residual = math.dist(fk_replay, target)
    source_gravity_max_delta = max(abs(x - y) for x, y in zip(gravity_replay, archived["gravity_torque_nm"]))
    assert source_residual < 1e-12 and source_gravity_max_delta < 1e-12
    results = optimize(model, target)
    witness = min(results["branches"], key=lambda result: result["peak_abs_gravity_effort_nm"])
    feasible = (witness["target_residual_m"] <= 1e-12 and witness["temperature_margin_deg_c"] > 0
                and witness["joint_position_limits_satisfied"] and witness["actuator_effort_limits_satisfied"])
    report = {"source_urdf_sha256": hashlib.sha256(args.urdf.read_bytes()).hexdigest(), "target_m": target,
              "pinocchio_fixture_max_gravity_delta_nm": source_gravity_max_delta,
              "pinocchio_fixture_target_residual_m": source_residual, "steady_limit_per_joint_nm": TORQUE_AT_CAP,
              "model_has_static_witness": feasible, "reproduction": results, "best_found_witness": witness,
              "scope": "released kinematics, rigid-body gravity and modeled thermal equilibrium; contact and physics stability require execution"}
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
