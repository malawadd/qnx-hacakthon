"""Run the published-model point mission with a QNX worker or verify its recorded feedback tape."""
import argparse
from contextlib import ExitStack
import gzip
from hashlib import sha256
import json
import os
from pathlib import Path
import socket
import subprocess
import sys

import numpy as np
import pinocchio as pin

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "native"))
from orbit_client import Controller, VARIABLE_REQUEST


class Sink:
    def write(self, data):
        return len(data)

    def flush(self):
        pass


class CompareRequest:
    def __init__(self, expected):
        self.expected = expected
        self.largest = 0.
        self.bitwise = True
        self.count = 0

    def write(self, raw):
        previous = self.expected.read(len(raw))
        if len(previous) != VARIABLE_REQUEST.size or previous[:24] != raw[:24]:
            raise ValueError(f"Native request order, operation or source tick changed at {self.count}")
        if previous != raw:
            self.bitwise = False
            left = np.frombuffer(previous[24:], dtype="<f8")
            right = np.frombuffer(raw[24:], dtype="<f8")
            diff = float(np.max(np.abs(left-right)))
            self.largest = max(self.largest,diff)
            if not np.isfinite(diff) or diff > 1e-10:
                raise ValueError(f"Regenerated source observation differs by {diff} at request {self.count}")
        self.count += 1
        return len(raw)

    def flush(self):
        pass


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--urdf", type=Path, required=True)
    p.add_argument("--policy", choices=["direct-phase","adaptive-static","matched-reserve"], required=True)
    p.add_argument("--seconds", type=int, default=300)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--progress", type=Path, help="Atomically updated JSON observation for the local station")
    p.add_argument("--square-fraction",type=float,default=0.,
                   help="Fraction of equilibrium-matched squared heating in the realized plant")
    p.add_argument("--runtime",choices=("QNX","Windows"),default="QNX",help="Actual platform of the explicitly selected worker")
    link = p.add_mutually_exclusive_group(required=True)
    link.add_argument("--tapes", type=Path, help="Directory containing the original compressed requests and replies")
    link.add_argument("--socket-port", type=int, help="Loopback port forwarded to the selected native QNX worker")
    link.add_argument("--worker", nargs=argparse.REMAINDER, help="SSH command that runs the QNX binary with --local-replay")
    a = p.parse_args()
    if not 1 <= a.seconds <= 300 or (a.worker is not None and not a.worker):
        p.error("Choose a 1–300 second course and an actual worker or evidence directory")
    if not 0<=a.square_fraction<=1 or (a.tapes and (a.square_fraction or a.runtime!="QNX")):
        p.error("The public tapes use the original QNX absolute-torque model. Fresh workers can test fractions from 0 to 1.")
    if sha256(a.urdf.read_bytes()).hexdigest() != "c7536ced7ed3823c83824b428850ac8cfa8c7272583deef232961bb8209730ec":
        p.error("Arm URDF differs from the released source")
    if a.output.exists():
        p.error("Choose a fresh output filename")
    manifest = json.loads((HERE/"model/model.json").read_bytes())
    target = np.array(manifest["target_m"])
    robot = pin.buildModelFromUrdf(str(a.urdf))
    frame = robot.getFrameId("EE")
    data = robot.createData()
    q = np.array([-.6,.6,.6]); v = np.zeros(3)
    heat = np.full(3,25.); peak = heat.copy()
    total = a.seconds*1000
    square_errors = np.empty(total)
    joint_travel = np.zeros(3)
    peak_speed = peak_torque = 0.
    violations = dict(temperature_ms=0,speed_ms=0,clipping_ms=0,position_ms=0)
    sink = Sink()
    probe = None
    with ExitStack() as stack:
        if a.tapes:
            requests = stack.enter_context(gzip.open(a.tapes/"native.requests.bin.gz","rb"))
            reader = stack.enter_context(gzip.open(a.tapes/"native.replies.bin.gz","rb"))
            writer = probe = CompareRequest(requests)
        elif a.socket_port is not None:
            sock = stack.enter_context(socket.create_connection(("127.0.0.1", a.socket_port), timeout=90))
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            reader = stack.enter_context(sock.makefile("rb"))
            writer = stack.enter_context(sock.makefile("wb"))
        else:
            process = stack.enter_context(subprocess.Popen(a.worker, stdin=subprocess.PIPE, stdout=subprocess.PIPE))
            stack.callback(lambda: process.kill() if process.poll() is None else None)
            reader,writer = process.stdout,process.stdin
        ctl = Controller(reader,writer,sink,sink,sink,target.tolist())
        inspected = ctl.inspect(target.tolist())
        if a.policy in ("adaptive-static","matched-reserve"):
            park = ctl.configure_park(manifest["static_q"], finite=True)
            if park["status"]:
                raise ValueError("Adaptive parking posture refused")
        elif inspected["issues"]:
            raise ValueError("Controller refused the prescribed periodic trajectory")
        for tick in range(total):
            if tick % 5 in (0,3):
                upper = np.triu(np.asarray(pin.crba(robot,data,q)))
                mass = upper + np.triu(upper,1).T
                bias = np.asarray(pin.nonLinearEffects(robot,data,q,v)).copy()
                opening = "direct-phase" if a.policy == "direct-phase" else "finite-static"
                action = ctl.command("step" if tick else opening,tick,q,v,heat,mass,bias)
                requested = np.asarray(action["effort_nm"])
                torque = np.clip(requested,-2.7,2.7)
            load=np.abs(torque)
            if a.square_fraction:
                rating=10*.0451/1.848
                load=(1.-a.square_fraction)*load+a.square_fraction*torque**2/rating
            heat += .001*(-.0451*(heat-25.) + 1.848*load)
            accel = pin.aba(robot,data,q,v,torque).copy()
            half_v = v + .0005*accel
            half_q = pin.integrate(robot,q,.0005*v)
            midpoint = pin.aba(robot,data,half_q,half_v,torque).copy()
            next_q = pin.integrate(robot,q,.001*half_v)
            joint_travel += np.abs(next_q-q)
            q = next_q
            v = v + .001*midpoint
            pin.framesForwardKinematics(robot,data,q)
            difference = data.oMf[frame].translation-target
            square_errors[tick] = np.sum(difference**2)
            peak = np.maximum(peak,heat)
            speed = float(np.max(np.abs(v)))
            peak_speed = max(peak_speed,speed)
            peak_torque = max(peak_torque,float(np.max(np.abs(torque))))
            violations["temperature_ms"] += int(np.max(heat)>35.+1e-10)
            violations["speed_ms"] += int(speed>2.+1e-10)
            violations["clipping_ms"] += int(np.max(np.abs(requested-torque))>1e-10)
            if np.any(q<robot.lowerPositionLimit) or np.any(q>robot.upperPositionLimit):
                violations["position_ms"] += 1
                raise ValueError(f"Source joint position limit exceeded at tick {tick+1}")
            if a.progress and ((tick + 1) % 250 == 0 or tick + 1 == total):
                sample = dict(seconds=(tick+1)/1000, requested_seconds=a.seconds, q=q.tolist(),
                              error_mm=float(1000*np.sqrt(square_errors[tick])), hottest_c=float(np.max(heat)),
                              travel_rad=float(np.sum(joint_travel)), target_m=target.tolist(),
                              decisions=((tick+1)//5)*2, violations=dict(violations), policy=a.policy)
                temporary = a.progress.with_suffix(".tmp")
                temporary.write_text(json.dumps(sample,allow_nan=False),encoding="utf-8")
                os.replace(temporary,a.progress)
        if a.worker:
            writer.close()
            if process.wait(timeout=30):
                raise RuntimeError("Native worker exited with an error")
    report = dict(policy=a.policy, route="recorded QNX feedback" if probe else "live "+a.runtime+" worker",
                  realized_square_fraction=a.square_fraction,
                  pinocchio=pin.__version__, seconds=a.seconds, decisions=total*2//5,
                  rmse_mm=float(1000*np.sqrt(np.mean(square_errors))), peak_temperature_c=peak.tolist(),
                  last_second_rmse_mm=float(1000*np.sqrt(np.mean(square_errors[-1000:]))),
                  joint_travel_rad=joint_travel.tolist(), peak_speed_rad_s=peak_speed,peak_effort_nm=peak_torque,
                  violations=violations)
    if probe:
        report.update(regenerated_requests=probe.count, bit_identical_requests=probe.bitwise,
                      largest_request_value_difference=probe.largest)
    with a.output.open("x") as out:
        json.dump(report,out,indent=2,allow_nan=False)
    print(json.dumps(report,indent=2))


if __name__ == "__main__":
    main()
