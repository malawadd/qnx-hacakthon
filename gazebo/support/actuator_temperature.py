"""Integrate actual DART effort only through the latest causally available physics tick."""
import struct
import math
from pathlib import Path
import numpy as np
from std_msgs.msg import Float64MultiArray

ROW=struct.Struct("<Qqq4I15d")


class ElapsedTemperature:
    """Apply the released 1 ms heat recurrence for the elapsed simulated time."""
    def __init__(self,node):
        self.node=node
        self.last_ns=0
        self.held=np.zeros(3)

    def step(self):
        stamp=self.node.get_clock().now().nanoseconds
        ticks,remainder=divmod(stamp-self.last_ns,1_000_000)
        if ticks<0 or remainder:
            raise ValueError("Unexpected elapsed thermal clock")
        gain=-math.expm1(ticks*math.log1p(-.001*self.node.alpha))
        steady=self.node.temp_0+self.node.beta/self.node.alpha*np.abs(self.held)
        self.node.temp=self.node.temp+gain*(steady-self.node.temp)
        self.held=self.node.tau.copy()
        self.last_ns=stamp
        self.node.temperature_pub.publish(Float64MultiArray(data=self.node.temp.tolist()))


class AppliedTemperature:
    def __init__(self,node,path):
        self.node=node
        self.path=Path(path)
        self.stream=None
        self.waiting=None
        self.last_ns=0
        self.heat=node.temp_0.copy()
        self.alpha,self.beta=node.alpha,node.beta
        self.releases=0
        self.max_lag_ns=0

    def close(self):
        if self.stream:
            self.stream.close()

    def step(self):
        now=self.node.get_clock().now().nanoseconds
        if self.stream is None:
            if not self.path.exists():
                return
            self.stream=self.path.open("rb",buffering=65536)
            if self.stream.read(8)!=b"KICPHY01":
                self.close()
                self.stream=None
                return
        while True:
            if self.waiting is None:
                start=self.stream.tell()
                raw=self.stream.read(ROW.size)
                if len(raw)!=ROW.size:
                    self.stream.seek(start)
                    break
                self.waiting=ROW.unpack(raw)
            _,end,dt,mask,_,_,_,*data=self.waiting
            if end>now:
                break
            if dt!=1_000_000 or end!=self.last_ns+dt:
                raise ValueError("Applied-effort sample lost its 1 ms physical clock")
            if mask!=7 and end>1_000_000:
                raise ValueError("Incomplete applied-effort vector after paused activation")
            tau=np.asarray(data[:3])
            if not np.isfinite(tau).all():
                raise ValueError("Nonfinite actuator effort")
            self.heat+=.001*(-self.alpha*(self.heat-self.node.temp_0)+self.beta*np.abs(tau))
            self.node.tau=tau
            self.last_ns=end
            self.waiting=None
        self.node.temp=self.heat.copy()
        self.releases+=1
        self.max_lag_ns=max(self.max_lag_ns,now-self.last_ns)
        self.node.temperature_pub.publish(Float64MultiArray(data=self.heat.tolist()))
