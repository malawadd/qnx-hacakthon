"""Fetch the three pinned upstream inputs used by this study."""
import argparse
from hashlib import sha256
from io import BytesIO
import json
from pathlib import Path
import tarfile
from urllib.request import urlopen

URDF = ("https://raw.githubusercontent.com/ddebenedittis/optimal_control_temperature_constraints/"
        "fc83c519defbb95b53f2a2bc159b32d7bc8a9f21/src/robot/arm_description/urdf/arm.urdf")
QUADPROG = ("https://files.pythonhosted.org/packages/0d/dc/7c435d10d5d2cfaf74b9c737b71b45be3fac74de"
            "cac38c498f981e5f24ad/quadprog-0.1.12.tar.gz")
HYPOT = ("https://raw.githubusercontent.com/indigobio/core-math-binary64/"
         "2c6f4d95cdf0bce9218a25c466d4437cc1864ad1/src/hypot/hypot.c")


def verified(url, expected):
    with urlopen(url, timeout=50) as response:
        data = response.read(4_000_001)
    if sha256(data).hexdigest() != expected:
        raise ValueError("Unexpected source bytes at " + url)
    return data


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("destination", type=Path)
    a = p.parse_args()
    dest = a.destination
    dest.mkdir(parents=True, exist_ok=True)
    robot = verified(URDF, "c7536ced7ed3823c83824b428850ac8cfa8c7272583deef232961bb8209730ec")
    qp = verified(QUADPROG, "594c18327e13c4246b06b14d9e90c43faac4ba702be6ae0aa0192e50a7795e47")
    hypot = verified(HYPOT, "71d47330651a699e1b2791d7654cd4683f55b203bcc425b5b48f2fa2a5b379d0")
    files = {"arm.urdf":robot, "original-hypot.c":hypot,
             "portable-norm.c":b'#include "original-hypot.c"\ndouble qnx_rotation_norm(double x,double y) { return cr_hypot(x,y); }\n'}
    with tarfile.open(fileobj=BytesIO(qp), mode="r:gz") as tar:
        for name in ("LICENSE", "quadprog/linear-algebra.c", "quadprog/qr-update.c", "quadprog/solve.QP.c"):
            files[name] = tar.extractfile("quadprog-0.1.12/" + name).read()
    for name, data in files.items():
        path = dest / name
        path.parent.mkdir(parents=True, exist_ok=True)
        if path.exists() and path.read_bytes() != data:
            raise ValueError("Existing local input differs: " + str(path))
        path.write_bytes(data)
    (dest / "sources.json").write_text(json.dumps(dict(urdf=URDF,quadprog=QUADPROG,hypot=HYPOT,
        sha256={k:sha256(v).hexdigest() for k,v in files.items()}), indent=2))


if __name__ == "__main__":
    main()
