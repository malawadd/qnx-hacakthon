"""Causal steady-clock Pinocchio plant with a binary effort channel on stdio."""

import argparse
from contextlib import ExitStack
from time import monotonic
from hashlib import sha256
import json
import os
from pathlib import Path
from struct import Struct
import sys
from time import perf_counter


REQUEST = Struct("<Q18d")
REPLY = Struct("<Q3d")


class LiveController:
    def __init__(self, pin, np, model, wire, messages, responses):
        self.pin, self.np, self.model = pin, np, model
        self.dynamics = model.createData()
        self.wire, self.messages, self.responses = wire, messages, responses

    def command(self, tick, q, v, heat):
        upper = self.np.triu(self.pin.crba(self.model, self.dynamics, q))
        mass = upper + self.np.triu(upper, 1).T
        bias = self.pin.nonLinearEffects(self.model, self.dynamics, q, v)
        request = REQUEST.pack(tick, *q, *v, *mass.ravel(), *bias)
        self.messages.write(request)
        self.wire.write(request)
        payload = sys.stdin.buffer.read(REPLY.size)
        if len(payload) != REPLY.size:
            raise EOFError(f"The effort channel ended at tick {tick}")
        self.responses.write(payload)
        release, *effort = REPLY.unpack(payload)
        if release != tick:
            raise ValueError(f"Effort reply tick {release} differs from request tick {tick}")
        return effort


def run(args, wire):
    from trial import Mission, append_payload, get_package_share_directory, np, pin, save, verify_source

    verify_source()
    started = perf_counter()
    raw = args.protocol.read_bytes()
    config = json.loads(raw)
    stop = monotonic() + args.wall_timeout
    witness = args.witness.read_bytes()
    expected = json.loads(witness)["positive_witnesses"]["adverse"]["pose_checks"][0]
    urdf = Path(get_package_share_directory("arm_description")) / "urdf/arm.urdf"
    if (sha256(witness).hexdigest() != config["stationary_witness_sha256"]
            or sha256(urdf.read_bytes()).hexdigest() != config["published_urdf_sha256"]
            or expected["q_rad"] != config["park_q_rad"]):
        raise ValueError("The frozen source model or registered stationary witness changed")
    model = pin.buildModelFromUrdf(str(urdf))
    ee = append_payload(model, config)
    args.output.mkdir(parents=True, exist_ok=False)
    check = model.createData()
    park = np.asarray(config["park_q_rad"])
    pin.framesForwardKinematics(model, check, park)
    park_error = float(np.linalg.norm(check.oMf[ee].translation - config["target_m"]))
    gravity = pin.computeGeneralizedGravity(model, check, park).copy()
    thermal = config["thermal_model"]
    equilibrium = thermal["ambient_c"] + thermal["beta"] * abs(gravity) / thermal["alpha"]
    if park_error > 1e-10 or not np.all(equilibrium < thermal["cap_c"]):
        raise ValueError("The loaded plant did not reproduce its certified stationary witness")
    metadata = {"protocol_sha256": sha256(raw).hexdigest(), "platform": args.platform,
                "scope": "Causal controller reply drives the next host Pinocchio plant state",
                "pinocchio_version": pin.__version__, "stationary_tcp_error_m": park_error,
                "stationary_effort_nm": gravity.tolist(), "stationary_equilibrium_c": equilibrium.tolist()}
    save(args.output / "plant.json", metadata)
    with ExitStack() as stack:
        messages = stack.enter_context((args.output / "packet-requests.bin").open("xb"))
        responses = stack.enter_context((args.output / "packet-replies.bin").open("xb"))
        control = LiveController(pin, np, model, wire, messages, responses)
        mission = Mission("stationary-entry", control, config, model, ee, args.output, stack)
        for tick in range(args.seconds * 1000):
            if monotonic() >= stop:
                mission.failure = "The local reproduction wall timeout expired"
                break
            try:
                mission.step(tick)
            except Exception as error:
                mission.failure = f"{type(error).__name__}: {error}"
                break
            if (tick + 1) % 1000 == 0:
                messages.flush()
                responses.flush()
                progress = {"ticks_elapsed": tick + 1, "wall_s": perf_counter() - started,
                            "missions": [mission.summary()]}
                save(args.output / "progress.json", progress)
                if (tick + 1) in (5_000, 15_000, 30_000, 60_000):
                    save(args.output / f"checkpoint-{(tick + 1) // 1000}s.json", progress)
    result = {**metadata, "wall_s": perf_counter() - started, "missions": [mission.summary()],
              "request_sha256": sha256((args.output / "packet-requests.bin").read_bytes()).hexdigest(),
              "reply_sha256": sha256((args.output / "packet-replies.bin").read_bytes()).hexdigest()}
    save(args.output / "result.json", result)
    print(json.dumps(result), file=sys.stderr, flush=True)
    return 0 if mission.done == args.seconds * 1000 else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("protocol", "witness", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("platform", choices=("windows", "qnx", "local"))
    parser.add_argument("--seconds", type=int, choices=(5, 15, 30, 60), default=60)
    parser.add_argument("--wall-timeout", type=int, default=240)
    args = parser.parse_args()
    with os.fdopen(os.dup(sys.stdout.fileno()), "wb", buffering=0) as wire:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        raise SystemExit(run(args, wire))
