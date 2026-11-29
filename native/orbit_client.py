"""Binary control calls to native QNX, using source-observed state and rigid-body terms."""
from contextlib import contextmanager
import gzip
import json
from pathlib import Path
import socket
import struct
import time

REQUEST=struct.Struct("<4IQ21d")
VARIABLE_REQUEST=struct.Struct("<4IQ24d")
REPLY=struct.Struct("<4IQ15d")
MAGIC=0x3143524f
OPS={"fixed":1,"periodic":2,"seeded":3,"step":4,"common-static":8,"common-manifold":9,
     "moving":11,"moving-preview":12,"moving-barrier":13,"moving-predict":14,
     "moving-predict-preview":15,"moving-reserve-barrier":16,"moving-reserve-preview":17,
     "moving-exit-barrier":18,"moving-exit-preview":19,
     "moving-screen":20,"moving-screen-preview":21,
     "direct-phase":15,"geometric-entry":16,"finite-static":8}


class Controller:
    def __init__(self,reader,writer,log,requests,replies,target=None,*,moving=False):
        self.reader,self.writer,self.log=reader,writer,log
        self.requests,self.replies=requests,replies
        self.seq=0
        self.target=target
        self.moving=moving

    def exchange(self,operation,tick_ms,q,v,temp,mass,bias,preview_ticks,target):
        magic=0x3343524f if self.moving else (MAGIC if target is None else 0x3243524f)
        layout=REQUEST if target is None else VARIABLE_REQUEST
        req=layout.pack(magic,self.seq,operation,preview_ticks,tick_ms,*q,*v,*temp,*bias,
                        *(value for row in mass for value in row),*(() if target is None else target))
        self.requests.write(req)
        start=time.perf_counter_ns()
        self.writer.write(req);self.writer.flush()
        payload=self.reader.read(REPLY.size)
        elapsed=time.perf_counter_ns()-start
        if len(payload)!=REPLY.size:raise EOFError("Incomplete native orbit command")
        self.replies.write(payload)
        tag,seq,status,relaxed,compute,*values=REPLY.unpack(payload)
        if (tag,seq)!=(magic,self.seq):raise ValueError("Orbit command sequence mismatch")
        if not status:self.seq+=1
        return seq,status,relaxed,compute,elapsed,values

    def configure_park(self,q,finite=False):
        zero=(0.,0.,0.)
        seq,status,issues,ns,rtt,data=self.exchange(7,0,q,zero,zero,(zero,zero,zero),zero,2 if finite else 1,self.target)
        row=dict(sequence=seq,status=status,entry_issues=issues,compute_ns=ns,roundtrip_ns=rtt,
                 park_q_rad=data[:3],park_torque_nm=data[9:12],park_tool_m=data[12:15])
        print(json.dumps(row),file=self.log)
        return row

    def inspect(self,target,tick=None,*,entry=False):
        zero=(0.,0.,0.)
        if entry and tick is None:raise ValueError("An entry inspection requires an integer millisecond")
        operation=5 if tick is None else (10 if entry else 6)
        seq,status,issues,ns,rtt,data=self.exchange(operation,0 if tick is None else tick,
                         zero,zero,zero,(zero,zero,zero),zero,1,target)
        row=dict(sequence=seq,status=status,issues=issues,compute_ns=ns,roundtrip_ns=rtt,target_m=list(target))
        if tick is None:
            row.update(position_rad=data[:3],speed_rad_s=data[3:6],effort_nm=data[6:9],
                       peak_deg_c=data[9:12],max_tool_error_m=data[12])
        else:
            row.update(tick=tick,q_rad=data[:3],v_rad_s=data[3:6],a_rad_s2=data[6:9],effort_nm=data[9:12])
        print(json.dumps(row),file=self.log)
        return row

    def command(self,operation,tick_ms,q,v,temp,mass,bias,*,preview_ticks=3):
        seq,status,relaxed,compute,elapsed,values=self.exchange(OPS[operation],tick_ms,q,v,temp,mass,bias,
                                                                preview_ticks,self.target)
        row=dict(sequence=seq,tick_ms=tick_ms,operation=operation,status=status,relaxed_velocity=bool(relaxed&1),
                 compute_ns=compute,roundtrip_ns=elapsed,q_rad=values[:3],v_rad_s=values[3:6],
                 a_rad_s2=values[6:9],effort_nm=values[9:12],bound_nm=values[12:15])
        if self.moving:
            row.update(relaxed_workspace=bool(relaxed&2),unresolved_forecast=bool(relaxed&4),
                       forecast_corrected=bool(relaxed&8),screened_without_forecast=bool(relaxed&64))
        if operation in ("direct-phase","geometric-entry") and not status:
            row["chosen_entry"]="direct-phase" if relaxed&16 else "common-manifold"
            row["initial_phase_tick"]=relaxed>>8 if relaxed&16 else None
        print(json.dumps(row),file=self.log)
        if status:raise RuntimeError(f"Native orbit controller status {status} at {tick_ms} ms")
        return row


@contextmanager
def connect(port,ledger,target=None,*,moving=False,compact=False):
    ledger=Path(ledger)
    def output(path,text=False):
        if compact:return gzip.open(str(path)+".gz","xt" if text else "xb",compresslevel=2)
        return path.open("x" if text else "xb")
    with socket.create_connection(("127.0.0.1",port),timeout=90) as sock:
        sock.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        with sock.makefile("rb") as reader,sock.makefile("wb") as writer,output(ledger,True) as journal, \
             output(ledger.with_suffix(".requests.bin")) as req,output(ledger.with_suffix(".replies.bin")) as rep:
            yield Controller(reader,writer,journal,req,rep,target,moving=moving)
