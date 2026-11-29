"""Grade signed live plant rows and check the causal controller wire independently."""

import argparse
import gzip
from hashlib import sha256
from io import BytesIO
import json
import math
from pathlib import Path
from struct import Struct
import tarfile

from audit import grade, plant_check, verify


REQUEST, REPLY, TRACE = Struct("<Q18d"), Struct("<Q3d"), Struct("<IQ18d")
WIRE_VALUE_TOLERANCE = 1e-11
EFFORT_TOLERANCE_NM = 1e-12


def validate_wire(raw, sent, received, config, ticks):
    q = config["initial_q_rad"]
    v = config["initial_v_rad_s"]
    with gzip.GzipFile(fileobj=BytesIO(raw)) as physics:
        for index in range(ticks):
            tick, latency, *row = TRACE.unpack(physics.read(TRACE.size))
            if tick != index + 1 or bool(latency) != (index % 5 in (0, 3)):
                raise ValueError("The signed live schedule skips or repeats a release")
            if latency:
                observed = REQUEST.unpack(sent.read(REQUEST.size))
                response = REPLY.unpack(received.read(REPLY.size))
                if (observed[0] != response[0] or observed[0] != index
                        or observed[1:7] != (*q, *v) or response[1:4] != tuple(row[6:9])):
                    raise ValueError(f"Latest q/v or the received effort did not enter physical tick {index}")
                if not all(map(math.isfinite, observed[7:] + response[1:])):
                    raise ValueError(f"Nonfinite inertia, bias or effort at physical tick {index}")
            q, v = row[:3], row[3:6]
    if sent.read(1) or received.read(1):
        raise ValueError("The wire has extra frames beyond the declared horizon")


def diff(layout, expected, actual):
    if len(expected) < len(actual):
        raise ValueError("The reference tape is shorter than the observed frame count")
    greatest = 0.
    reference = layout.iter_unpack(expected[:len(actual)])
    for left, right in zip(reference, layout.iter_unpack(actual), strict=True):
        if left[0] != right[0]:
            raise ValueError("The independently recorded releases differ")
        greatest = max(greatest, *(abs(a - b) for a, b in zip(left[1:], right[1:])))
    return greatest


def audit(args):
    raw_config = args.protocol.read_bytes()
    config = json.loads(raw_config)
    with tarfile.open(args.archive, "r:gz") as tape:
        selected = "result.json" if args.longest_completed else f"checkpoint-{args.seconds}s.json"
        summary = json.load(tape.extractfile(f"result/{selected}"))
        ticks = summary["missions"][0]["ticks"] if args.longest_completed else args.seconds * 1000
        if not 0 < ticks <= 60_000:
            raise ValueError("The archived causal course has no eligible signed physics prefix")
        plant = json.load(tape.extractfile("result/plant.json"))
        physics = tape.extractfile("result/stationary-entry.bin.gz").read()
        periods, leftover = divmod(ticks, 5)
        frames = 2 * periods + (leftover >= 1) + (leftover >= 4)
        sent = tape.extractfile("result/packet-requests.bin").read(frames * REQUEST.size)
        received = tape.extractfile("result/packet-replies.bin").read(frames * REPLY.size)
    if len(sent) != frames * REQUEST.size or len(received) != frames * REPLY.size:
        raise ValueError("The complete declared wire prefix was unavailable")
    if sha256(raw_config).hexdigest() != plant["protocol_sha256"]:
        raise ValueError("The archived plant belongs to a different protocol")
    validate_wire(physics, BytesIO(sent), BytesIO(received), config, ticks)
    check = plant_check(args.urdf, config) if args.urdf else None
    score = grade(BytesIO(physics), config, ticks, check)
    verify(score, summary["missions"][0])
    with tarfile.open(args.fixture, "r:gz") as tape:
        reference = json.load(tape.extractfile("manifest.json"))
        expected_sent = tape.extractfile("packet-requests.bin").read()
        expected_received = tape.extractfile("expected-efforts.bin").read()
    if (reference["protocol_sha256"] != plant["protocol_sha256"]
            or sha256(expected_sent).hexdigest() != reference["request_sha256"]
            or sha256(expected_received).hexdigest() != reference["expected_reply_sha256"]):
        raise ValueError("The host reference fixture failed integrity verification")
    requests_difference = diff(REQUEST, expected_sent, sent)
    efforts_difference = diff(REPLY, expected_received, received)
    seconds = ticks / 1000 if args.longest_completed else args.seconds
    result = {**plant, **score, "physical_course_seconds": seconds,
              "request_sha256": sha256(sent).hexdigest(), "reply_sha256": sha256(received).hexdigest(),
              "wire_request_maximum_difference_vs_host_reference": requests_difference,
              "wire_effort_maximum_difference_vs_host_reference_nm": efforts_difference,
              "qualifies_host_reference_tolerance": (requests_difference <= WIRE_VALUE_TOLERANCE
                                                       and efforts_difference <= EFFORT_TOLERANCE_NM)}
    if args.windows:
        with tarfile.open(args.windows, "r:gz") as tape:
            windows_sent = tape.extractfile("result/packet-requests.bin").read()
            windows_received = tape.extractfile("result/packet-replies.bin").read()
        request_difference = diff(REQUEST, windows_sent, sent)
        reply_difference = diff(REPLY, windows_received, received)
        result.update({"windows_comparison_archive_sha256": sha256(args.windows.read_bytes()).hexdigest(),
                       "windows_live_request_sha256": sha256(windows_sent).hexdigest(),
                       "windows_live_reply_sha256": sha256(windows_received).hexdigest(),
                       "windows_live_request_maximum_difference": request_difference,
                       "windows_live_effort_maximum_difference_nm": reply_difference,
                       "qualifies_windows_tolerance": (request_difference <= WIRE_VALUE_TOLERANCE
                                                       and reply_difference <= EFFORT_TOLERANCE_NM)})
    with args.output.open("x", encoding="utf-8") as handle:
        json.dump(result, handle, indent=2, allow_nan=False)
        handle.write("\n")
    print(json.dumps(result), flush=True)
    return 0 if (result["qualifies_host_reference_tolerance"] and result.get("qualifies_windows_tolerance", True)) else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("archive", "protocol", "fixture", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--seconds", type=int, default=60, choices=(5, 15, 30, 60))
    parser.add_argument("--longest-completed", action="store_true")
    parser.add_argument("--urdf", type=Path)
    parser.add_argument("--windows", type=Path)
    raise SystemExit(audit(parser.parse_args()))
