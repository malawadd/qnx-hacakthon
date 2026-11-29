"""Drive the original Gazebo effort controller from a fresh native torque worker."""
import argparse
from contextlib import ExitStack
import gzip
import json
from pathlib import Path
import subprocess
import time

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from orbit_client import Controller, connect


class GazeboController(Node):
    def __init__(self,args,worker,ledger):
        super().__init__("hold_position_native_controller",
                         parameter_overrides=[Parameter("use_sim_time",value=True)])
        self.args,self.worker,self.ledger=args,worker,ledger
        self.robot=pin.buildModelFromUrdf(str(args.urdf))
        if self.robot.nq!=3 or self.robot.nv!=3:
            raise ValueError("Expected the released three-joint arm")
        self.data=self.robot.createData()
        self.q=self.v=self.heat=None
        self.origin=args.origin_ns
        self.joint_stamp=self.heat_stamp=None
        self.previous=-1
        self.done=False
        self.count=0
        self.maximum_gap=0
        self.pub=self.create_publisher(Float64MultiArray,"/effort_controller/commands",1)
        self.joint_sub=self.create_subscription(JointState,"/joint_states",self.joints,1)
        self.heat_sub=self.create_subscription(Float64MultiArray,"/joint_states/temperature",self.temperature,1)
        self.timer=self.create_timer(.0025,self.control)

    def joints(self,msg):
        order=[msg.name.index(f"JOINT_{i}") for i in (1,2,3)]
        q=np.asarray(msg.position,dtype=float)[order]
        v=np.asarray(msg.velocity,dtype=float)[order]
        if not np.all(np.isfinite(np.r_[q,v])):
            raise ValueError("Non-finite Gazebo joint state")
        self.q,self.v=q,v
        self.joint_stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec

    def temperature(self,msg):
        heat=np.asarray(msg.data,dtype=float)
        if heat.shape!=(3,) or not np.all(np.isfinite(heat)):
            raise ValueError("Invalid driver temperature message")
        self.heat=heat
        self.heat_stamp=self.get_clock().now().nanoseconds

    def control(self):
        now=self.get_clock().now().nanoseconds
        if self.q is None or self.heat is None or now<=0:
            return
        if self.origin is None:
            self.origin=now
        if now<self.origin:
            return
        elapsed=(now-self.origin)//1000000
        if elapsed<self.previous:
            raise ValueError("Simulated clock moved backwards during a mission")
        if elapsed==self.previous:
            return
        if elapsed>=self.args.seconds*1000:
            self.done=True
            return
        m=np.triu(np.asarray(pin.crba(self.robot,self.data,self.q)))
        m=m+np.triu(m,1).T
        bias=np.asarray(pin.nonLinearEffects(self.robot,self.data,self.q,self.v)).copy()
        mode="direct-phase" if self.args.policy=="direct-phase" else "finite-static"
        start=time.perf_counter_ns()
        reply=self.worker.command(mode if self.previous<0 else "step",elapsed,self.q,self.v,self.heat,m,bias)
        wall=time.perf_counter_ns()-start
        requested=np.asarray(reply["effort_nm"])
        if not np.all(np.isfinite(requested)):
            raise ValueError("Non-finite actuator command")
        applied=np.clip(requested,-2.7,2.7)
        self.pub.publish(Float64MultiArray(data=applied.tolist()))
        self.maximum_gap=max(self.maximum_gap,elapsed-self.previous if self.previous>=0 else elapsed)
        self.previous=elapsed;self.count+=1
        self.ledger.write(json.dumps(dict(sim_stamp_ns=now,elapsed_ms=elapsed,joint_stamp_ns=self.joint_stamp,
             heat_observed_sim_ns=self.heat_stamp,joint_position_rad=self.q.tolist(),joint_speed_rad_s=self.v.tolist(),
             measured_heat_c=self.heat.tolist(),requested_nm=requested.tolist(),applied_nm=applied.tolist(),
             host_roundtrip_ns=wall),separators=(",",":"),allow_nan=False)+"\n")
        if self.count%128==0:self.ledger.flush()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("urdf","model","output"):
        p.add_argument(name,type=Path)
    route=p.add_mutually_exclusive_group(required=True)
    route.add_argument("--port",type=int)
    route.add_argument("--worker-json",type=Path,help="JSON argv for a native worker with binary stdin/stdout")
    p.add_argument("--seconds",type=int,required=True)
    p.add_argument("--origin-ns",type=int,help="Shared Gazebo epoch in simulated nanoseconds, including any wait for feedback")
    p.add_argument("--policy",choices=("direct-phase","adaptive-static"),required=True)
    args=p.parse_args()
    if not 1<=args.seconds<=300:p.error("Choose a 1 to 300 s mission")
    model=json.loads(args.model.read_bytes())
    args.output.mkdir(parents=True,exist_ok=False)
    rclpy.init(args=[])
    try:
        with ExitStack() as stack:
            if args.worker_json:
                argv=json.loads(args.worker_json.read_bytes())
                if not isinstance(argv,list) or not argv or not all(isinstance(token,str) and token for token in argv):
                    raise ValueError("Expected nonempty worker arguments")
                proc=stack.enter_context(subprocess.Popen(argv,stdin=subprocess.PIPE,stdout=subprocess.PIPE))
                stack.callback(lambda: proc.kill() if proc.poll() is None else None)
                journal=stack.enter_context(gzip.open(args.output/"native.jsonl.gz","xt",compresslevel=2))
                req=stack.enter_context(gzip.open(args.output/"native.requests.bin.gz","xb",compresslevel=2))
                rep=stack.enter_context(gzip.open(args.output/"native.replies.bin.gz","xb",compresslevel=2))
                worker=Controller(proc.stdout,proc.stdin,journal,req,rep,model["target_m"])
            else:
                worker=stack.enter_context(connect(args.port,args.output/"native.jsonl",model["target_m"],compact=True))
            inspection=worker.inspect(model["target_m"])
            if args.policy=="direct-phase" and inspection["issues"]:
                raise ValueError("Native periodic preflight refused the Gazebo target: "+str(inspection))
            if args.policy=="adaptive-static":
                park=worker.configure_park(model["static_q"],finite=True)
                if park["status"]:raise ValueError("Native static preflight refused")
            ledger=stack.enter_context((args.output/"commands.jsonl").open("x",encoding="utf-8"))
            node=GazeboController(args,worker,ledger)
            stack.callback(node.destroy_node)
            while rclpy.ok() and not node.done:
                rclpy.spin_once(node,timeout_sec=.5)
            summary=dict(requested_s=args.seconds,controller_callbacks=node.count,mission_sim_origin_ns=node.origin,
                         final_command_ms=node.previous,maximum_command_gap_ms=node.maximum_gap,
                         route="ROS joint states and thermal topic through native worker to Gazebo joint-group effort command",
                         finished=node.done,policy=args.policy)
            (args.output/"completion.json").write_text(json.dumps(summary,indent=2),encoding="utf-8")
            print(json.dumps(summary),flush=True)
    finally:
        rclpy.shutdown()


if __name__=="__main__":
    main()
