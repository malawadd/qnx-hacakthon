"""Screen for a trajectory-independent squared-torque bound on an exact fixed-tool curve."""
import argparse
import json
from pathlib import Path
from scipy.optimize import linprog
from sustained_trajectory import Mission,Plant,PERIOD,np,rotate_delta


def path(plant,target,n):
    s=np.arange(n)*PERIOD/n
    plane=(target[[0,2]]-np.array(plant.arm.base)[[0,2]])/[plant.length[0],-plant.length[0]]
    r=np.linalg.norm(plane)
    center=np.arctan2(*plane);limit=np.arccos((r*r-3)/(2*r))
    geo=(plane[None,:],np.full(n,r),np.full(n,center),np.full(n,limit))
    q=Mission.joint(geo,s)
    h=1e-4
    m2,m1,p1,p2=(rotate_delta(Mission.joint(geo,s+k*h)-q) for k in (-2,-1,1,2))
    qs=(m2-8*m1+8*p1-p2)/(12*h)
    qss=(-m2+16*m1+16*p1-p2)/(12*h*h)
    zero=np.zeros_like(q)
    g,xyz=plant.inverse_dynamics(q,zero,zero)
    A=plant.inverse_dynamics(q,zero,qs)[0]-g
    B=plant.inverse_dynamics(q,qs,qss)[0]-g
    closure=float(np.max(abs(target[[0,2]]-xyz)))
    if closure>1e-10 or np.min(np.max(abs(qs),axis=1))<1e-3:
        raise ValueError("The complete regular level curve is required")
    return dict(s=s,A=A,B=B,g=g,cap=(2./np.max(abs(qs),axis=1))**2,closure=closure)


def basis(s,order):
    k=np.arange(1,order+1)
    sn,cs=np.sin(s[:,None]*k),np.cos(s[:,None]*k)
    return np.c_[np.ones(len(s)),cs,sn],np.c_[np.zeros(len(s)),-sn*k,cs*k]


def worst(row,F,D,weights,coeff):
    A,B,g=row["A"],row["B"],row["g"]
    curvature=(A*A)@weights
    if np.any(curvature<=0):raise ValueError("Degenerate acceleration quadratic")
    lin0=2*(A*g)@weights+F@coeff
    lin1=2*(A*B)@weights
    c0=(g*g)@weights-lin0**2/(4*curvature)
    c1=2*(g*B)@weights+D@coeff-lin0*lin1/(2*curvature)
    c2=(B*B)@weights-lin1**2/(4*curvature)
    cap=row["cap"]
    candidates=np.stack([np.zeros(len(cap)),cap,np.clip(-c1/(2*np.maximum(c2,1e-28)),0,cap)])
    values=c0+c1*candidates+c2*candidates**2
    best=values.argmin(axis=0);idx=np.arange(len(cap))
    x=candidates[best,idx]
    return values[best,idx],x,-(lin0+lin1*x)/(2*curvature)


def constraint_rows(r,F,D,idx,x,a):
    torque=r["A"][idx]*a[:,None]+r["B"][idx]*x[:,None]+r["g"][idx]
    extra=D[idx]*x[:,None]+F[idx]*a[:,None]
    return np.c_[-torque**2,-extra,np.ones(len(idx))]


def optimize_bound(training,validation,order,a):
    F,D=basis(training["s"],order)
    idx=np.arange(len(F))
    cuts=[constraint_rows(training,F,D,idx,training["cap"]*speed_fraction,np.full(len(F),accel))
          for speed_fraction in (0.,.5,1.) for accel in (-20.,0.,20.)]
    eq=np.r_[np.ones(3),np.zeros(F.shape[1]+1)][None,:]
    objective=np.zeros(eq.size);objective[-1]=-1.
    progress=[];best=None
    for iteration in range(a.iterations):
        matrix=np.concatenate(cuts)
        fit=linprog(objective,A_ub=matrix,b_ub=np.zeros(len(matrix)),A_eq=eq,b_eq=[1.],
                    bounds=[(1e-8,1.)]*3+[(-1.,1.)]*F.shape[1]+[(None,None)],method="highs",
                    options={"dual_feasibility_tolerance":1e-9,"primal_feasibility_tolerance":1e-9})
        if not fit.success:raise RuntimeError(fit.message)
        weights,coeff,upper=fit.x[:3],fit.x[3:-1],fit.x[-1]
        value,x,acc=worst(training,F,D,weights,coeff)
        gap=upper-float(value.min())
        progress.append(dict(iteration=iteration,cut_upper=float(upper),sampled_min=float(value.min()),constraints=len(matrix)))
        if best is None or value.min()>best[0]:best=(value.min(),weights.copy(),coeff.copy())
        if gap<1e-8:break
        violations=np.flatnonzero(upper-value>1e-9)
        added=violations[np.argsort(value[violations])[:min(len(violations),192)]]
        cuts.append(constraint_rows(training,F,D,added,x[added],acc[added]))
    _,weights,coeff=best
    FV,DV=basis(validation["s"],order)
    minimum,x,acc=worst(validation,FV,DV,weights,coeff)
    i=int(np.argmin(minimum))
    return dict(order=order,weights=weights.tolist(),coefficients=coeff.tolist(),iterations=progress,
                validation_sampled_min_nm2=float(minimum[i]),equivalent_rms_nm=float(np.sqrt(max(0,minimum[i]))),
                argmin=dict(phase_rad=float(validation["s"][i]),speed_squared=float(x[i]),acceleration=float(acc[i])),
                uniform_certificate=False,validation_cases=len(minimum))


def main(a):
    plant=Plant(a.urdf)
    target=np.asarray(json.loads(a.witness.read_bytes())["target_m"])
    small=path(plant,target,a.training)
    dense=path(plant,target,a.validation)
    with a.output.open("x") as out:
        for order in (4,8,12):
            result=optimize_bound(small,dense,order,a)
            result.update(target_m=target.tolist(),training_cases=a.training,max_fk_error_m=dense["closure"],
                          continuous_rating_squared_nm2=.15**2)
            print(json.dumps(result,allow_nan=False),file=out,flush=True)
            print("Fourier order",order,"sampled RMS lower candidate",result["equivalent_rms_nm"],flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("urdf","witness","output"):p.add_argument(k,type=Path)
    p.add_argument("--training",type=int,default=512)
    p.add_argument("--validation",type=int,default=16384)
    p.add_argument("--iterations",type=int,default=50)
    main(p.parse_args())
