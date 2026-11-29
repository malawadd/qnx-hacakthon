"""Binary readers from the campaign route fixture and parameter-transfer audit."""


from hashlib import sha256
import io
import json
import struct

import numpy as np


TAG = 0x31525054
HORIZON = 60000


def catalog(raw):
    stream=io.BytesIO(raw)
    def unpack(fmt):
        decoder=struct.Struct(fmt)
        return decoder.unpack(stream.read(decoder.size))
    marker,version,entries,total=unpack("<4I")
    if marker!=TAG or version not in (1,2,3): raise ValueError("Unknown route catalog")
    if version==3: unpack("<3d")
    rows=[]
    for i in range(entries):
        code,steps,knots,_,rmse,pos,speed=unpack("<4I3d")
        if i!=code: raise ValueError("Unordered library")
        times=unpack(f"<{knots}d")
        derivatives=[unpack("<9d") for _ in times]
        torque=stream.read((steps+1)*24)
        if len(torque)!=(steps+1)*24: raise EOFError("Truncated effort tape")
        capacity=unpack("<3d") if version>=2 else None
        rows.append(dict(times=times,derivatives=derivatives,rmse=rmse,position_violation=pos,speed=speed,capacity=capacity))
    if stream.read(): raise ValueError("Additional route data found")
    return rows


def tapes(folder):
    raw = (folder/"catalog.bin").read_bytes()
    metadata = json.loads((folder/"routes.json").read_bytes())
    if sha256(raw).hexdigest() != metadata["sha256"]:
        raise ValueError("Effort catalog fingerprint changed")
    source = io.BytesIO(raw)
    tag, version, count, horizon = struct.unpack("<4I", source.read(16))
    if (tag, version, horizon) != (0x31525054, 1, HORIZON):
        raise ValueError("Expected the original two-second effort tapes")
    routes = {}
    for row in metadata["rows"]:
        index, steps, knots, _, rmse, _, speed = struct.unpack("<4I3d", source.read(40))
        if index != row["index"] or steps != 2000:
            raise ValueError("Incompatible route entry")
        source.read(knots * 8)
        initial = np.frombuffer(source.read(knots*72), dtype="<f8").reshape(knots,3,3)[0]
        samples = np.frombuffer(source.read((steps+1)*24), dtype="<f8").reshape(steps+1, 3)
        routes[row["name"]] = (samples, dict(rmse_m=rmse, peak_speed_rad_s=speed,
                                             peak_torque_nm=float(np.abs(samples).max()),
                                             initial_position_velocity_acceleration=initial.tolist()))
    if source.read() or len(routes) != count:
        raise ValueError("Truncated or trailing route data")
    return routes, metadata["sha256"]
