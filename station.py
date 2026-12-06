"""Operator station for running the released controller against a fresh simulated arm."""
import argparse
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from mimetypes import guess_type
from pathlib import Path
import subprocess
import sys
from threading import Lock
from urllib.parse import urlsplit
from uuid import uuid4

HERE = Path(__file__).resolve().parent
EXECUTABLES = {"direct-phase": "orbit_control", "adaptive-static": "adaptive_control", "matched-reserve": "reserve_control"}


class Station:
    def __init__(self, options):
        self.options = options
        self.process = self.folder = self.log = None
        self.lock = Lock()

    def state(self):
        if self.process is None:
            return {"state": "ready"}
        exit_code = self.process.poll()
        state = {"state": "running" if exit_code is None else "complete" if exit_code == 0 else "failed",
                 "id": self.folder.name}
        progress = self.folder / "observation.json"
        if progress.exists():
            state["observation"] = json.loads(progress.read_bytes())
        if exit_code is not None:
            self.log.close()
            score = self.folder / "score.json"
            if exit_code == 0 and score.exists():
                state["score"] = json.loads(score.read_bytes())
            else:
                state["state"] = "failed"
                state["detail"] = (self.folder / "run.log").read_bytes()[-1400:].decode(errors="replace")
        return state

    def start(self, policy, seconds):
        if policy not in EXECUTABLES or type(seconds) is not int or not 1 <= seconds <= 300:
            raise ValueError("Select a released controller and a duration from 1 to 300 seconds.")
        if self.state()["state"] == "running":
            raise RuntimeError("A mission is already running.")
        stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        self.folder = self.options.output / (stamp + "-" + uuid4().hex[:8])
        self.folder.mkdir(parents=True)
        if self.options.adapter:
            command = [sys.executable, "-Bu", str(self.options.adapter), policy, str(seconds), str(self.folder)]
        else:
            command = [sys.executable, "-Bu", str(HERE / "reproduce.py"), "--urdf", str(self.options.urdf),
                       "--policy", policy, "--seconds", str(seconds), "--output", str(self.folder / "score.json"),
                       "--progress", str(self.folder / "observation.json"), "--worker", "ssh",
                       "-o", "BatchMode=yes", "-T", self.options.ssh_host,
                       "/tmp/hold-position/" + EXECUTABLES[policy], "--local-replay"]
        self.log = (self.folder / "run.log").open("xb")
        try:
            self.process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT)
        except OSError:
            self.log.close()
            self.process = None
            raise
        return self.state()


class Handler(BaseHTTPRequestHandler):
    def send_bytes(self, status, content_type, contents):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(contents)))
        self.end_headers()
        self.wfile.write(contents)

    def send_json(self, code, data):
        self.send_bytes(code, "application/json", json.dumps(data,allow_nan=False).encode())

    def do_GET(self):
        request_path = urlsplit(self.path).path
        if request_path == "/api/status":
            with self.server.station.lock:
                return self.send_json(200,self.server.station.state())
        names = {
            "/": "live.html",
            "/live.html": "live.html",
            "/replay/": "replay/index.html",
            "/replay/index.html": "replay/index.html",
            "/replay/evidence.js": "replay/evidence.js",
            "/replay/field-evidence.js": "replay/field-evidence.js",
            "/replay/sync-evidence.js": "replay/sync-evidence.js",
            "/replay/comparison.json": "replay/comparison.json",
            "/gazebo/README.md": "gazebo/README.md",
            "/gazebo/synchronous/README.md": "gazebo/synchronous/README.md",
        }
        if request_path not in names:
            return self.send_error(404)
        path = HERE / names[request_path]
        self.send_bytes(200,guess_type(str(path))[0] or "application/octet-stream",path.read_bytes())

    def do_POST(self):
        if self.path != "/api/run":
            return self.send_error(404)
        address = "127.0.0.1:" + str(self.server.server_port)
        if self.headers.get("Host") != address or self.headers.get("Origin") not in (None, "http://" + address):
            return self.send_error(403)
        if self.headers.get_content_type() != "application/json":
            return self.send_error(415)
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size < 512:
                raise ValueError("Expected a short controller and duration request.")
            params = json.loads(self.rfile.read(size))
            if not isinstance(params,dict) or set(params) != {"policy","seconds"}:
                raise ValueError("Expected policy and seconds.")
            with self.server.station.lock:
                state = self.server.station.start(**params)
            self.send_json(202,state)
        except (ValueError, TypeError) as exc:
            self.send_json(400,{"error":str(exc)})
        except RuntimeError as exc:
            self.send_json(409,{"error":str(exc)})
        except OSError as exc:
            self.send_json(500,{"error":str(exc)})


def main():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--ssh-host",help="Configured guest SSH alias on a Linux Pinocchio simulation host")
    mode.add_argument("--adapter",type=Path,help="Local integration script accepting policy, seconds, output directory")
    p.add_argument("--urdf",type=Path,default=HERE / "build/upstream/arm.urdf")
    p.add_argument("--port",type=int,default=8877)
    p.add_argument("--output",type=Path,default=HERE / "build/station")
    a = p.parse_args()
    a.output = a.output.resolve()
    if a.adapter:
        a.adapter = a.adapter.resolve(strict=True)
    else:
        a.urdf = a.urdf.resolve(strict=True)
    with ThreadingHTTPServer(("127.0.0.1",a.port),Handler) as server:
        server.station = Station(a)
        print("http://127.0.0.1:" + str(server.server_port),flush=True)
        server.serve_forever()


if __name__ == "__main__":
    main()
