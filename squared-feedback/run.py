"""Run or replay a published square-heating feedback course on the pinned source arm."""

import argparse
from contextlib import ExitStack
import gzip
from hashlib import file_digest, sha256
import json
from pathlib import Path
import socket
from struct import Struct
import subprocess
import sys

import numpy as np
import pinocchio as pin


HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "native"))
from orbit_client import Controller, VARIABLE_REQUEST


SOURCE_URDF_SHA = "c7536ced7ed3823c83824b428850ac8cfa8c7272583deef232961bb8209730ec"
PHYSICS = Struct("<I24d")


class Sink:
    def write(self, data):
        return len(data)


class Compare:
    def __init__(self, expected):
        self.expected = expected
        self.count = 0

    def write(self, actual):
        saved = self.expected.read(VARIABLE_REQUEST.size)
        if saved != actual:
            raise ValueError(f"The regenerated request differs at operation {self.count}")
        self.count += 1
        return len(actual)

    def flush(self):
        pass


def digest(path):
    with path.open("rb") as stream:
        return file_digest(stream, "sha256").hexdigest()


def plant(args, output, worker):
    m = args.model
    law = m["protocol"]
    alpha, beta, ambient, rating = (law[k] for k in ("alpha", "beta", "ambient_c", "matched_rating_nm"))
    robot = pin.buildModelFromUrdf(str(args.urdf))
    data = robot.createData()
    frame = robot.getFrameId("EE")
    q = np.array(args.start["q_rad"])
    v = np.array(args.start["v_rad_s"])
    temperature = np.array(args.start["temperature_c"])
    observer = temperature.copy()
    reference = np.array(m["grading_target_m"])
    applied = np.zeros(3)
    decisions = 0
    point_trace_digest = sha256()
    preflight = worker.inspect(m["target_m"])
    if args.case["wire_policy"] == "finite-static":
        park = worker.configure_park(m["static_q"], finite=True)
        if park["status"]:
            raise ValueError("The finite static posture was refused")
    elif preflight["issues"]:
        raise ValueError("The periodic reference was refused")

    ticks = args.seconds * 1000
    for tick in range(ticks):
        if tick % 5 in (0, 3):
            upper = np.triu(np.asarray(pin.crba(robot, data, q)))
            mass = upper + np.triu(upper, 1).T
            bias = np.asarray(pin.nonLinearEffects(robot, data, q, v)).copy()
            mode = "step" if tick else args.case["wire_policy"]
            reply = worker.command(mode, tick, q, v, temperature, mass, bias, preview_ticks=args.case["preview_ticks"])
            torque = np.asarray(reply["effort_nm"])
            if not np.isfinite(torque).all():
                raise ValueError("Nonfinite native requested torque")
            applied = np.clip(torque, -2.7, 2.7)
            decisions += 1
        commanded_load = np.square(torque) / rating
        observer = observer + (-alpha * .001 * (observer - ambient)) + beta * .001 * np.abs(commanded_load)
        temperature += .001 * (-alpha * (temperature - ambient) + beta * np.square(applied) / rating)
        acceleration = pin.aba(robot, data, q, v, applied).copy()
        half_v = v + .0005 * acceleration
        half_q = pin.integrate(robot, q, .0005 * v)
        midpoint = pin.aba(robot, data, half_q, half_v, applied).copy()
        q = pin.integrate(robot, q, .001 * half_v)
        v = v + .001 * midpoint
        pin.framesForwardKinematics(robot, data, q)
        tip = data.oMf[frame].translation.copy()
        record = PHYSICS.pack(tick + 1, *q, *v, *torque, *applied, *temperature, *tip, *reference, *observer)
        output.write(record)
        point_trace_digest.update(record)
        if not np.isfinite(q).all() or np.any(q < robot.lowerPositionLimit) or np.any(q > robot.upperPositionLimit):
            raise ValueError(f"Source joint position limit exceeded at tick {tick + 1}")
    return dict(physics_ticks=ticks, decisions=decisions, bitwise_physics_sha256=point_trace_digest.hexdigest(),
                inspected=preflight, source_pinocchio=pin.__version__, seconds=args.seconds)


def open_peer(args, stack):
    sink = Sink()
    if args.tapes:
        spec_path = args.tapes / "reference.json"
        expected = json.loads(spec_path.read_bytes())
        for name, checksum in expected["compressed_sha256"].items():
            if digest(args.tapes / name) != checksum:
                raise ValueError(f"Recorded tape checksum mismatch at {name}")
        if (expected["case"] != args.name or expected["model_sha256"] != args.model_sha256 or
                args.seconds > expected["seconds"]):
            raise ValueError("Wrong source model or horizon for the recorded evidence")
        requests = stack.enter_context(gzip.open(args.tapes / "native.requests.bin.gz", "rb"))
        replies = stack.enter_context(gzip.open(args.tapes / "native.replies.bin.gz", "rb"))
        checked = Compare(requests)
        return Controller(replies, checked, sink, sink, sink, args.model["target_m"]), (requests, replies, checked, expected)

    if args.port:
        sock = stack.enter_context(socket.create_connection(("127.0.0.1", args.port), timeout=90))
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        reader = stack.enter_context(sock.makefile("rb"))
        writer = stack.enter_context(sock.makefile("wb"))
    else:
        proc = stack.enter_context(subprocess.Popen(args.worker, stdin=subprocess.PIPE, stdout=subprocess.PIPE))
        stack.callback(lambda: proc.kill() if proc.poll() is None else None)
        args.native_process = proc
        reader, writer = proc.stdout, proc.stdin
    trace = stack.enter_context(gzip.open(args.output / "native.jsonl.gz", "xt", compresslevel=2))
    req = stack.enter_context(gzip.open(args.output / "native.requests.bin.gz", "xb", compresslevel=2))
    rep = stack.enter_context(gzip.open(args.output / "native.replies.bin.gz", "xb", compresslevel=2))
    return Controller(reader, writer, trace, req, rep, args.model["target_m"]), None


def main():
    cases = json.loads((HERE / "cases.json").read_bytes())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", required=True, choices=cases, dest="name")
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=int)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--tapes", type=Path)
    group.add_argument("--port", type=int)
    group.add_argument("--worker", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    args.case = cases[args.name]
    args.seconds = args.case["seconds"] if args.seconds is None else args.seconds
    if not 1 <= args.seconds <= args.case["seconds"]:
        parser.error("Select a prefix of the registered mission")
    if args.worker is not None and not args.worker:
        parser.error("Provide a native worker command")
    if digest(args.urdf) != SOURCE_URDF_SHA:
        parser.error("The URDF differs from the pinned arm")
    model_file = HERE / args.case["model"]
    args.model = json.loads(model_file.read_bytes())
    args.model_sha256 = digest(model_file)
    args.start = args.case["startup"]
    args.output.mkdir(parents=True, exist_ok=False)
    with ExitStack() as stack:
        checked_peer, replay = open_peer(args, stack)
        physical = stack.enter_context(gzip.open(args.output / "physics.bin.gz", "xb", compresslevel=3))
        result = plant(args, physical, checked_peer)
        if replay:
            requests, replies, checked, expected = replay
            whole = args.seconds == expected["seconds"]
            if whole and (requests.read(1) or replies.read(1) or
                          result["bitwise_physics_sha256"] != expected["physics_decompressed_sha256"]):
                raise ValueError("The complete native tape or signed physical state differs")
            result.update(regenerated_requests=checked.count, bit_identical_requests=True,
                          bit_identical_physical_tape=True if whole else None,
                          recorded_binary_sha256=expected["windows_or_qnx_binary_sha256"])
        else:
            checked_peer.writer.close()
            if hasattr(args, "native_process") and args.native_process.wait(30):
                raise RuntimeError("Native worker exited with an error")
    result.update(case=args.name, startup=args.start, native_control_target_m=args.model["target_m"],
                  grading_target_m=args.model["grading_target_m"], model_sha256=args.model_sha256,
                  settled_target_m=args.model.get("settled_orbit_target_m", args.model["target_m"]))
    with (args.output / "run.json").open("x", encoding="utf-8") as out:
        json.dump(result, out, indent=2, allow_nan=False)
        out.write("\n")
    print(json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
