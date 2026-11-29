"""Locate model-conditional crossings and screen dissipation bounds for mixed actuator loss."""
import argparse
from itertools import combinations,product
import json
from pathlib import Path
from scipy.optimize import linprog
from scipy.signal import lfilter
from quadratic_bound import Plant,basis,np,path

RATING=.15


def steady(tau):
    decay=1.-.1*.001
    forced=lfilter([.01],[1.,-decay],tau,axis=0)
    return 25.+forced+decay**np.arange(1,len(tau)+1)[:,None]*forced[-1]/(1.-decay**len(tau))


def crossings(a):
    out=[]
    for f in a.witnesses:
        record=json.loads(f.read_bytes())
        if record["step_s"]!=.001:raise ValueError("Field sample clock does not match")
        tau=np.array(record["rows"])[:,12:15]
        linear=steady(abs(tau))
        square=steady(tau**2/RATING)
        diff=square-linear
        crossing=np.full_like(diff,np.inf)
        np.divide(40.-linear,diff,out=crossing,where=diff>0.)
        i,j=np.unravel_index(np.argmin(crossing),crossing.shape)
        out.append(dict(source=f.name,max_linear_c=float(linear.max()),max_quadratic_c=float(square.max()),
                   first_fraction=float(crossing[i,j]),motor=int(j+1),post_sample_ms=int(i+1),
                   dwell_period_s=record["period_s"],linear_c_at_crossing=float(linear[i,j]),
                   quadratic_c_at_crossing=float(square[i,j])))
    print(json.dumps(out,indent=2),flush=True)
    a.output.write_text(json.dumps(out,indent=2,allow_nan=False))


def worst(r,F,D,lam,coeff,eta):
    # A region with a fixed sign for each motor is quadratic in acceleration w and
    # squared speed z. Its minimum is stationary in the plane, on one face, or at a
    # vertex. Evaluate the actual absolute-value objective on every candidate.
    A,B,G,cap=(r[k] for k in ("A","B","g","cap"))
    h,dh=F@coeff,D@coeff
    a,b,d=tuple(2.*eta/RATING*u for u in ((A*A)@lam,(A*B)@lam,(B*B)@lam))
    wg,zg=tuple(2.*eta/RATING*u for u in ((A*G)@lam,(B*G)@lam))
    best=np.full(len(h),np.inf);best_w=np.zeros_like(h);best_z=best_w.copy()
    def test(w,z):
        nonlocal best,best_w,best_z
        valid=np.isfinite(w)&np.isfinite(z)&(z>=-1e-9)&(z<=cap+1e-9)
        z=np.clip(z,0.,cap);w=np.where(valid,w,0.)
        tau=A*w[:,None]+B*z[:,None]+G
        val=(eta/RATING*tau**2+(1.-eta)*abs(tau))@lam+h*w+dh*z
        replace=valid&(val<best)
        best=np.where(replace,val,best);best_w=np.where(replace,w,best_w);best_z=np.where(replace,z,best_z)
    def div(x,y):
        return np.divide(x,y,out=np.full(len(h),np.nan),where=abs(y)>1e-20)
    ones=np.ones_like(h);zeros=np.zeros_like(h)
    # Face equations p*w + q*z + c = 0.
    lines=[(A[:,j],B[:,j],G[:,j]) for j in range(3)]+[(zeros,ones,zeros),(zeros,ones,-cap)]
    for (p,q,c),(u,v,k) in combinations(lines,2):
        det=p*v-u*q
        test(div(q*k-v*c,det),div(c*u-p*k,det))
    for signs in product((-1.,1.),repeat=3):
        m=lam*np.asarray(signs)*(1.-eta)
        e=wg+h+A@m;f=zg+dh+B@m
        det=a*d-b*b
        test(div(b*f-d*e,det),div(b*e-a*f,det))
        for p,q,c in lines:
            # A point and tangent (q,-p) on this face, with the exact quadratic
            # directional minimizer. Degenerate tangent cases are covered by vertices.
            norm=p*p+q*q
            w0,z0=div(-c*p,norm),div(-c*q,norm)
            curv=a*q*q-2.*b*q*p+d*p*p
            dx=div(-q*(a*w0+b*z0+e)+p*(b*w0+d*z0+f),curv)
            test(w0+q*dx,z0-p*dx)
    if not np.isfinite(best).all():raise ArithmeticError("Missing feasible minimizer")
    return best,best_z,best_w


def cuts(r,F,D,idx,z,w,eta):
    tau=r["A"][idx]*w[:,None]+r["B"][idx]*z[:,None]+r["g"][idx]
    return np.c_[-((1.-eta)*abs(tau)+eta/RATING*tau**2),-D[idx]*z[:,None]-F[idx]*w[:,None],np.ones(len(idx))]


def screen(a):
    plant=Plant(a.urdf)
    target=np.asarray(json.loads(a.witness.read_bytes())["target_m"])
    sm,large=(path(plant,target,n) for n in (a.training,a.validation))
    F,D=basis(sm["s"],a.order)
    Fv,Dv=basis(large["s"],a.order)
    idx=np.arange(a.training)
    eq=np.r_[np.ones(3),np.zeros(F.shape[1]+1)][None,:]
    objective=np.zeros(eq.size);objective[-1]=-1.
    with a.output.open("x") as file:
        for frac in a.fractions:
            if not 0.<frac<=1.:raise ValueError("Positive quadratic curvature is required")
            ct=[cuts(sm,F,D,idx,sm["cap"]*z,np.full(len(idx),w),frac)
                for z in (0.,.5,1.) for w in (-20.,0.,20.)]
            progress=[];best=None
            for k in range(a.iterations):
                M=np.concatenate(ct)
                fit=linprog(objective,A_ub=M,b_ub=np.zeros(len(M)),A_eq=eq,b_eq=[1.],
                    bounds=[(1e-8,1.)]*3+[(-2.,2.)]*F.shape[1]+[(None,None)],method="highs",
                    options={"dual_feasibility_tolerance":1e-9,"primal_feasibility_tolerance":1e-9})
                if not fit.success:raise RuntimeError(fit.message)
                lam,coeff,L=fit.x[:3],fit.x[3:-1],fit.x[-1]
                val,z,w=worst(sm,F,D,lam,coeff,frac)
                progress.append(dict(iteration=k,upper=float(L),worst=float(val.min()),cuts=len(M)))
                if best is None or val.min()>best[0]:best=(val.min(),lam.copy(),coeff.copy())
                if L-val.min()<1e-8:break
                need=np.flatnonzero(val<L-1e-9)
                keep=need[np.argsort(val[need])[:192]]
                ct.append(cuts(sm,F,D,keep,z[keep],w[keep],frac))
            _,lam,coeff=best
            v,z,w=worst(large,Fv,Dv,lam,coeff,frac)
            i=int(np.argmin(v))
            row=dict(fraction=frac,order=a.order,weights=lam.tolist(),coefficients=coeff.tolist(),
                     validation_min_nm=float(v[i]),argmin_phase_rad=float(large["s"][i]),
                     speed_squared=float(z[i]),acceleration=float(w[i]),training=a.training,
                     validation=a.validation,sampled_only=True,iterations=progress)
            print(json.dumps(row,allow_nan=False),file=file,flush=True)
            print(frac,row["validation_min_nm"],flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    sp=p.add_subparsers(dest="mode",required=True)
    cross=sp.add_parser("crossings");cross.add_argument("output",type=Path)
    cross.add_argument("witnesses",type=Path,nargs="+")
    lp=sp.add_parser("screen")
    for k in ("urdf","witness","output"):lp.add_argument(k,type=Path)
    lp.add_argument("--fractions",nargs="+",type=float,required=True)
    lp.add_argument("--training",type=int,default=512);lp.add_argument("--validation",type=int,default=16384)
    lp.add_argument("--iterations",type=int,default=65);lp.add_argument("--order",type=int,default=8)
    arg=p.parse_args()
    if arg.mode=="crossings":crossings(arg)
    else:screen(arg)
