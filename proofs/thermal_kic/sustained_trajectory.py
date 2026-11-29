"""Evaluate complete released Cartesian cycles with explicit planar inverse dynamics and heat."""
import argparse
import json
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET
for setting in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):
    os.environ[setting]="1"
import numpy as np
from scipy.interpolate import BPoly
from scipy.signal import lfilter
from static_reach_geometry import Arm,GRAVITY
from route_tapes import catalog, tapes

PERIOD=2*np.pi
BOUNDS=np.array([[.25,-.45],[.35,-.35]])


def raw_target(t, task):
    if task=="circle":
        return np.stack((.30+.1*np.cos(t),-.40+.1*np.sin(t)),axis=-1)
    return np.stack((.30+.1*np.sin(t),-.40+.1*np.sin(2*t)),axis=-1)


class Plant:
    def __init__(self,urdf):
        self.arm=Arm.read(urdf)
        root=ET.parse(urdf).getroot()
        bodies={x.attrib["name"]:x for x in root.findall("link")}
        inertias=[]
        for i in range(1,4):
            child=root.find(f"joint[@name='JOINT_{i}']/child").attrib["link"]
            body=bodies[child].find("inertial")
            rpy=body.find("origin").attrib.get("rpy","0 0 0")
            if any(float(v)!=0 for v in rpy.split()):
                raise ValueError("Inertial axes require rotation into the link frame")
            inertias.append(float(body.find("inertia").attrib["iyy"]))
        self.inertia=np.array(inertias)
        self.mass,self.cx,self.cz=np.asarray(self.arm.inertials).T
        self.length=np.asarray(self.arm.lengths)

    def inverse_dynamics(self,q,v,a):
        theta=np.cumsum(q,axis=1)
        omega=np.cumsum(v,axis=1)
        acc=np.cumsum(a,axis=1)
        sn,cs=np.sin(theta),np.cos(theta)
        dx,dz=self.length*sn,-self.length*cs
        cx,cz=self.cx*cs-self.cz*sn,self.cx*sn+self.cz*cs
        def upstream(x):
            return np.c_[np.zeros(len(x)),np.cumsum(x,axis=1)[:,:-1]]
        jx,jz=upstream(dx),upstream(dz)
        mx,mz=jx+cx,jz+cz
        fx=self.mass*(upstream(-dz*acc-dx*omega**2)-cz*acc-cx*omega**2)
        fz=self.mass*(GRAVITY+upstream(dx*acc-dz*omega**2)+cx*acc-cz*omega**2)
        tau=np.zeros_like(q)
        for joint in range(3):
            link=slice(joint,3)
            torque=(mx[:,link]-jx[:,joint,None])*fz[:,link]-(mz[:,link]-jz[:,joint,None])*fx[:,link]
            tau[:,joint]=np.sum(torque+self.inertia[link]*acc[:,link],axis=1)
        endpoint=np.c_[self.arm.base[0]+dx.sum(axis=1),self.arm.base[2]+dz.sum(axis=1)]
        return tau,endpoint

    def verify(self,library):
        efforts,_=tapes(library)
        profiles=catalog((library/"catalog.bin").read_bytes())
        report=[]
        for (name,(actual,_)),prof in zip(efforts.items(),profiles,strict=True):
            t=np.arange(len(actual))*.001
            spline=BPoly.from_derivatives(prof["times"],np.asarray(prof["derivatives"]).reshape(-1,3,3))
            calc,_=self.inverse_dynamics(*(spline(t,nu=i) for i in range(3)))
            err=float(np.max(np.abs(calc-actual)))
            report.append(dict(route=name,samples=len(t),max_component_error_nm=err))
            if err>1e-9: raise ValueError(f"Source Pinocchio torque disagreement on {name}: {err} Nm")
        return report


def rotate_delta(delta):
    return (delta+np.pi)%PERIOD-np.pi


class Mission:
    def __init__(self,plant,task,t,order=15):
        self.plant,self.task,self.t=plant,task,t
        self.h=1e-4
        # Positive Fejer smoothing of the pointwise box projection gives a smooth admissible path.
        grid=np.arange(4096)*PERIOD/4096
        projected=np.clip(raw_target(grid,"obs8"),*BOUNDS)
        self.spectrum=np.fft.rfft(projected,axis=0)[:order+1]/len(grid)
        self.spectrum*= (1-np.arange(order+1)/(order+1))[:,None]
        self.projected_target=self.target(t)
        self.geometry=[self.geometry_at(t+j*self.h) for j in (-1,0,1)]
        self.basis=[self.phase_basis(t+j*self.h) for j in (-1,0,1)]

    def target(self,t):
        if self.task=="circle": return raw_target(t,"circle")
        k=np.arange(1,len(self.spectrum))
        return self.spectrum[0].real+2*np.real(np.exp(1j*t[:,None]*k)@self.spectrum[1:])

    def geometry_at(self,t):
        goal=self.target(t)
        plane=(goal-np.asarray(self.plant.arm.base)[[0,2]])/[self.plant.length[0],-self.plant.length[0]]
        r=np.linalg.norm(plane,axis=1)
        center=np.arctan2(plane[:,0],plane[:,1])
        lim=np.arccos((r*r-3)/(2*r))
        return plane,r,center,lim

    @staticmethod
    def phase_basis(t):
        return np.stack((np.ones_like(t),np.sin(t),np.cos(t),np.sin(2*t),np.cos(2*t),
                         np.sin(3*t),np.cos(3*t)),axis=1)

    @staticmethod
    def joint(geo,phi):
        plane,r,center,lim=geo
        c,s=np.cos(phi),np.sin(phi)
        last_angle=center+lim*c
        last=np.stack((np.sin(last_angle),np.cos(last_angle)),axis=1)
        mid=plane-last
        norm=np.linalg.norm(mid,axis=1)
        main=np.sinc(lim*(1+c)/(2*np.pi))*np.sinc(lim*(1-c)/(2*np.pi))
        signed=lim*np.sqrt(r*main)*s
        shift=.5*(signed/norm)[:,None]*mid[:,[1,0]]*[-1,1]
        dirs=np.stack((.5*mid+shift,.5*mid-shift,last),axis=1)
        angles=np.arctan2(dirs[:,:,0],dirs[:,:,1])
        return rotate_delta(np.diff(np.c_[np.zeros(len(angles)),angles],axis=1))

    def states(self,coefficients):
        before,q,after=(self.joint(geo,basis@coefficients) for geo,basis in zip(self.geometry,self.basis))
        prev,nxt=rotate_delta(before-q),rotate_delta(after-q)
        return q,(nxt-prev)/(2*self.h),(nxt+prev)/(self.h**2)

    def assess(self,coefficients):
        q,v,a=self.states(coefficients)
        tau,actual=self.plant.inverse_dynamics(q,v,a)
        dt=PERIOD/len(q)
        decay=(1.-.0001)**(dt/.001)
        gain=100.*(1.-decay)
        travel=lfilter([gain],[1.,-decay],np.abs(tau),axis=0)
        initial=travel[-1]/(1.-decay**len(q))
        T=25.+travel+(decay**np.arange(1,len(q)+1))[:,None]*initial
        desired=raw_target(self.t,self.task)
        error=np.linalg.norm(actual-desired,axis=1)
        jump=np.abs(q-np.roll(q,1,axis=0))
        return dict(peak_deg_c=T.max(axis=0).tolist(),temperature_start_c=(25.+initial).tolist(),
            mean_abs_nm=np.mean(np.abs(tau),axis=0).tolist(),peak_abs_nm=np.max(np.abs(tau),axis=0).tolist(),
            speed_rad_s=float(np.max(np.abs(v))),effort_nm=float(np.max(np.abs(tau))),joint_jump_rad=float(jump.max()),
            position_rmse_m=float(np.sqrt(np.mean(error**2))),position_max_m=float(error.max()),
            fk_error_m=float(np.max(np.abs(actual-self.projected_target))),
            outside_joint_limits=bool(np.any((q<[j["lower"] for j in self.plant.arm.limits])|
                                             (q>[j["upper"] for j in self.plant.arm.limits]))),
            outside_box=(bool(np.any((actual<BOUNDS[0]-1e-12)|(actual>BOUNDS[1]+1e-12))) if self.task=="obs8" else False))


def scan(plant,task):
    dense=np.arange(16384)*PERIOD/16384
    raw=raw_target(dense,task)
    floor=np.linalg.norm(raw-np.clip(raw,*BOUNDS),axis=1) if task=="obs8" else np.zeros(len(raw))
    mission=Mission(plant,task,np.arange(256)*PERIOD/256)
    fixed=[]
    for theta in np.arange(64)*PERIOD/64:
        coeff=np.r_[theta,np.zeros(6)]
        fixed.append(dict(phase=float(theta),**mission.assess(coeff)))
    valid=[row for row in fixed if not row["outside_joint_limits"] and not row["outside_box"]
           and row["speed_rad_s"]<=2. and row["effort_nm"]<=2.7 and row["joint_jump_rad"]<np.pi]
    best=min(valid,key=lambda row:max(row["peak_deg_c"])) if valid else None
    return dict(phase_samples=64,valid=len(valid),best=best,all=fixed,
        fraction_raw_reference_outside_workspace=float(np.mean(floor>1e-12)),
        geometric_rmse_lower_bound_m=float(np.sqrt(np.mean(floor**2))))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("urdf","library","output"): p.add_argument(key,type=Path)
    args=p.parse_args()
    model=Plant(args.urdf)
    verified=model.verify(args.library)
    evidence={task:scan(model,task) for task in ("circle","obs8")}
    with args.output.open("x") as f: json.dump(dict(source_comparison=verified,tasks=evidence),f,indent=2,allow_nan=False)
    for k,r in evidence.items(): print(k,"admissible geometry and motion",r["valid"],"best",r["best"],"RMSE floor",r["geometric_rmse_lower_bound_m"],flush=True)
