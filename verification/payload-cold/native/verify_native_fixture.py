"""Check the frozen public loaded-arm tape against a local native controller build."""

import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
from struct import Struct
import subprocess
import sys
import tarfile
from time import perf_counter


REPLY = Struct("<Q3d")


def verify(fixture, binary, output, readback=None):
    with tarfile.open(fixture, "r:gz") as archive:
        manifest = json.load(archive.extractfile("manifest.json"))
        requests = archive.extractfile("packet-requests.bin").read()
        replies = archive.extractfile("expected-efforts.bin").read()
    if (sha256(requests).hexdigest() != manifest["request_sha256"]
            or sha256(replies).hexdigest() != manifest["expected_reply_sha256"]):
        raise ValueError("The replay fixture SHA-256 does not agree with its manifest")
    started = perf_counter()
    observed = subprocess.run([str(binary.resolve())], input=requests, capture_output=True, check=True,
                              timeout=180).stdout
    if len(observed) != len(replies):
        raise ValueError("The locally executed controller returned the wrong number of releases")
    residual = 0.
    for ref, got in zip(REPLY.iter_unpack(replies), REPLY.iter_unpack(observed), strict=True):
        if ref[0] != got[0] or not all(map(math.isfinite, got[1:])):
            raise ValueError("A locally executed reply is nonfinite or associated with another release")
        residual = max(residual, *(abs(r - v) for r, v in zip(ref[1:], got[1:])))
    result = {**manifest, "binary_sha256": sha256(binary.read_bytes()).hexdigest(),
              "replayed_reply_sha256": sha256(observed).hexdigest(),
              "execution_scope": f"Local controller process from {sys.platform}",
              "maximum_requested_effort_difference_nm": residual,
              "replay_wall_s": perf_counter() - started, "all_released_efforts_match_within_1e_12_nm": residual <= 1e-12}
    with output.open("x", encoding="utf-8") as file:
        json.dump(result, file, indent=2, allow_nan=False)
        file.write("\n")
    if readback is not None:
        with readback.open("xb") as stream:
            stream.write(observed)
    print(json.dumps(result), flush=True)
    return 0 if result["all_released_efforts_match_within_1e_12_nm"] else 1


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("fixture", "binary", "output"):
        parser.add_argument(name, type=Path)
    parser.add_argument("--readback", type=Path)
    args = parser.parse_args()
    raise SystemExit(verify(args.fixture, args.binary, args.output, args.readback))
