"""Verify the recorded live monitor against all selected frames of the completed course."""
import argparse
import gzip
from hashlib import sha256
import json
from pathlib import Path
from struct import Struct


def verify(capture, tapes):
    session=json.loads((capture/"provenance.json").read_bytes())
    script=(capture/"native-monitor.cast").read_bytes()
    if sha256(script).hexdigest()!=session["cast_sha256"]:
        raise ValueError("Terminal recording digest changed")
    events=[json.loads(line) for line in script.splitlines()]
    records=[event[2].strip() for event in events[3:]]
    if events[0]["version"]!=2 or len(records)!=len(session["samples"]):
        raise ValueError("Unexpected terminal event sequence")
    req,rep=Struct("<4IQ24d"),Struct("<4IQ15d")
    with gzip.open(tapes/"native.requests.bin.gz","rb") as inputs, gzip.open(tapes/"native.replies.bin.gz","rb") as outputs:
        last=-1
        for line,sample in zip(records,session["samples"],strict=True):
            i=sample["sequence"]
            if i<=last:
                raise ValueError("Native packets failed monotonicity")
            inputs.seek(i*req.size)
            outputs.seek(i*rep.size)
            raw_command,raw_reply=inputs.read(req.size),outputs.read(rep.size)
            command,reply=req.unpack(raw_command),rep.unpack(raw_reply)
            if sha256(raw_command).hexdigest()!=sample["request_sha256"] or sha256(raw_reply).hexdigest()!=sample["reply_sha256"]:
                raise ValueError("Displayed data differ from completed native wire tape")
            if command[:2]!=(0x3243524f,i) or reply[:3]!=(0x3243524f,i,0):
                raise ValueError("Missing native reply")
            expected=f"{i:7d}    {command[4]/1000:7.3f} s    {reply[14]:+7.4f}  {reply[15]:+7.4f}  {reply[16]:+7.4f}       {reply[4]/1e6:7.4f}"
            if line!=expected.strip():
                raise ValueError("Terminal text differs from the original packed reply")
            last=i
    return dict(samples=len(records),first_sequence=session["samples"][0]["sequence"],last_sequence=last,
                guest=session["guest"],binary_sha256=session["binary_sha256"],all_displayed_packets_byte_identical=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("capture",type=Path)
    p.add_argument("tapes",type=Path)
    args=p.parse_args()
    print(json.dumps(verify(args.capture,args.tapes),indent=2))
