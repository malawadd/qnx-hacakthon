#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include "harmonic_robot.hpp"

namespace harmonic_hold {
using V = std::array<double, 3>;
#ifdef FITTED_HOLD_FORMAT
constexpr unsigned samples=arm_model::cycle_samples;
constexpr double alpha=arm_model::alpha,beta=arm_model::beta,ambient=arm_model::ambient,cap=arm_model::cap;
#else
constexpr unsigned samples=1449;
constexpr double alpha=.1,beta=10.,ambient=25.,cap=40.;
#endif
constexpr double dt = .001;
constexpr double two_pi = 6.283185307179586476925286766559;

// Value and its first two time derivatives. The geometric construction stays
// differentiable as the redundant elbow changes inverse-kinematic branches.
struct Jet {
    double x, v, a;
    Jet(double x0=0., double v0=0., double a0=0.) : x(x0), v(v0), a(a0) {}
};
inline Jet operator+(Jet a, Jet b) { return {a.x+b.x,a.v+b.v,a.a+b.a}; }
inline Jet operator-(Jet a, Jet b) { return {a.x-b.x,a.v-b.v,a.a-b.a}; }
inline Jet operator*(Jet a, Jet b) {
    return {a.x*b.x,a.v*b.x+a.x*b.v,a.a*b.x+2.*a.v*b.v+a.x*b.a};
}
inline Jet chain(Jet x,double y,double dy,double ddy) {
    return {y,dy*x.v,ddy*x.v*x.v+dy*x.a};
}
inline Jet operator/(Jet a,Jet b) {
    const double y=1./b.x;
    return a*chain(b,y,-y*y,2.*y*y*y);
}
inline Jet sinj(Jet x) { return chain(x,std::sin(x.x),std::cos(x.x),-std::sin(x.x)); }
inline Jet cosj(Jet x) { return chain(x,std::cos(x.x),-std::sin(x.x),-std::cos(x.x)); }
inline Jet root(Jet x) {
    const double y=std::sqrt(x.x);
    return chain(x,y,.5/y,-.25/(x.x*y));
}
inline Jet sinc(Jet x) {
    if (std::abs(x.x)>=.05) return sinj(x)/x;
    const Jet y=x*x;
    return 1.+y*(-1./6.+y*(1./120.+y*(-1./5040.+y/362880.)));
}

struct Sample { V q{}, v{}, a{}, tau{}; };
struct Limits {
    V position{}, speed{}, effort{}, temperature{};
    double max_tool_error{};
    uint32_t issues{};
};
enum Issue : uint32_t { geometry=1, position=2, speed=4, effort=8, temperature=16, numerical=32 };

struct Target {
    double x{}, z{}, px{}, down{}, radius{}, limit{}, center{};
    bool set(double requested_x,double requested_z) {
        x=requested_x; z=requested_z;
        px=(x-arm_model::base_x)/arm_model::length;
        down=(arm_model::base_z-z)/arm_model::length;
        radius=std::hypot(px,down);
        if (!std::isfinite(radius) || !(radius>1. && radius<3.)) return false;
        limit=std::acos((radius*radius-3.)/(2.*radius));
        center=std::atan2(px,down);
        return true;
    }
};

inline Sample chart(Jet px,Jet down,Jet radius,Jet limit,Jet center,Jet phase,
                    double x,double z,double& closure_error) {
    const Jet c=cosj(phase), s=sinj(phase);
    const Jet last=center+limit*c;
    const Jet lx=sinj(last), ly=cosj(last);
    const Jet mx=px-lx, my=down-ly;
    const Jet shift=s*limit*root(radius*sinc((1.+c)*(.5*limit))*sinc((1.-c)*(.5*limit)))
                   / root(mx*mx+my*my);
    const std::array<Jet,3> dx={.5*(mx-my*shift),.5*(mx+my*shift),lx};
    const std::array<Jet,3> dy={.5*(my+mx*shift),.5*(my-mx*shift),ly};
    Sample row;
    V chain_x{},chain_z{};
    Jet tip_x(arm_model::base_x),tip_z(arm_model::base_z);
    double prev_q=0.,prev_v=0.,prev_a=0.;
    for (unsigned i=0;i<3;++i) {
        const Jet sx=dx[i],cy=dy[i];
        const double theta=std::atan2(sx.x,cy.x);
        const double angular_v=cy.x*sx.v-sx.x*cy.v;
        const double angular_a=cy.x*sx.a-sx.x*cy.a;
        row.q[i]=std::remainder(theta-prev_q,two_pi);
        row.v[i]=angular_v-prev_v;
        row.a[i]=angular_a-prev_a;
        prev_q=theta;prev_v=angular_v;prev_a=angular_a;
        chain_x[i]=tip_x.x;chain_z[i]=tip_z.x;
        const Jet com_x=tip_x+cy*arm_model::cx[i]-sx*arm_model::cz[i];
        const Jet com_z=tip_z+sx*arm_model::cx[i]+cy*arm_model::cz[i];
        const double fx=arm_model::mass[i]*com_x.a;
        const double fz=arm_model::mass[i]*(com_z.a+arm_model::gravity);
        for (unsigned j=0;j<=i;++j)
            row.tau[j]+=(com_x.x-chain_x[j])*fz-(com_z.x-chain_z[j])*fx+arm_model::iyy[i]*angular_a;
        tip_x=tip_x+arm_model::length*sx;
        tip_z=tip_z-arm_model::length*cy;
    }
    closure_error=std::hypot(tip_x.x-x,tip_z.x-z);
    return row;
}

inline Jet phase_at(unsigned tick) {
    const double omega=two_pi/(dt*samples);
    const Jet time_angle(omega*(tick%samples)*dt,omega,0.);
#ifdef FITTED_HOLD_FORMAT
    Jet phase(arm_model::phase_offset);
    for(unsigned j=0;j<arm_model::harmonics;++j) {
        const Jet theta=double(j+1)*time_angle;
        phase=phase+arm_model::phase_cos[j]*cosj(theta)+arm_model::phase_sin[j]*sinj(theta);
    }
    return phase;
#else
    return arm_model::offset+arm_model::amplitude*cosj(time_angle);
#endif
}
inline Sample evaluate(const Target& t,unsigned tick,double& closure_error) {
    const Jet phase=phase_at(tick);
    return chart(t.px,t.down,t.radius,t.limit,t.center,phase,t.x,t.z,closure_error);
}

inline Jet bearing(Jet x,Jet y) {
    const double r2=x.x*x.x+y.x*y.x;
    const double rate=(y.x*x.v-x.x*y.v)/r2;
    return {std::atan2(x.x,y.x),rate,(y.x*x.a-x.x*y.a-2.*rate*(x.x*x.v+y.x*y.v))/r2};
}

struct Park {
    V q{},tau{};
    double x{},z{},phase{};
    bool set(const V& angles,bool sustainable=true) {
        q=angles;tau={};x=arm_model::base_x;z=arm_model::base_z;
        double absolute=0.;
        V joints{};
        for(unsigned i=0;i<3;++i) {
            if(!std::isfinite(q[i]) || q[i]<arm_model::lower[i] || q[i]>arm_model::upper[i]) return false;
            absolute+=q[i];joints[i]=x;
            const double sn=std::sin(absolute),cs=std::cos(absolute);
            const double com=x+cs*arm_model::cx[i]-sn*arm_model::cz[i];
            for(unsigned j=0;j<=i;++j) tau[j]+=(com-joints[j])*arm_model::mass[i]*arm_model::gravity;
            x+=arm_model::length*sn;z-=arm_model::length*cs;
        }
        if(sustainable) for(double torque:tau) if(std::abs(torque)>alpha*(cap-ambient)/beta+1e-13) return false;
        Target t;
        if(!t.set(x,z)) return false;
        const double angle=std::acos(std::clamp(std::remainder(absolute-t.center,two_pi)/t.limit,-1.,1.));
        double best=10.;
        for(double candidate:{angle,-angle}) {
            double closure;
            const auto sample=chart(t.px,t.down,t.radius,t.limit,t.center,candidate,x,z,closure);
            double err=0.;
            for(unsigned j=0;j<3;++j)err=std::max(err,std::abs(std::remainder(sample.q[j]-q[j],two_pi)));
            if(err<best) {best=err;phase=candidate;}
        }
        return best<1e-8;
    }
};

inline Sample enter(const Park& park,const Target& goal,unsigned tick,double& closure_error) {
    constexpr double duration=2.;
    const Jet u(dt*tick/duration,1./duration,0.);
    const Jet smooth=u*u*u*(10.+u*(-15.+6.*u));
    const Jet x=park.x+smooth*(goal.x-park.x),z=park.z+smooth*(goal.z-park.z);
    const Jet px=(x-arm_model::base_x)/arm_model::length,down=(arm_model::base_z-z)/arm_model::length;
    const Jet radius=root(px*px+down*down),center=bearing(px,down);
    const Jet cos_limit=(radius*radius-3.)/(2.*radius);
    const double sine=std::sqrt(1.-cos_limit.x*cos_limit.x);
    const Jet limit=chain(cos_limit,std::acos(cos_limit.x),-1./sine,-cos_limit.x/(sine*sine*sine));
    const Jet end=phase_at(0);
    const double difference=std::remainder(end.x-park.phase,two_pi);
    const double end_v=end.v*duration,end_a=end.a*duration*duration;
    const Jet phase=park.phase+difference*smooth+u*u*u*(end_v*(-4.+u*(7.-3.*u))+.5*end_a*(1.-u)*(1.-u));
    return chart(px,down,radius,limit,center,phase,x.x,z.x,closure_error);
}

template<class Store> Limits assess(const Target& target,Store&& store) {
    Limits out;
    V forced{};
    std::array<V,samples> loads;
    constexpr double decay=1.-dt*alpha, gain=dt*beta;
    for (unsigned tick=0;tick<samples;++tick) {
        double err=0.;
        const Sample row=evaluate(target,tick,err);
        if (!std::isfinite(err)) out.issues|=numerical;
        out.max_tool_error=std::max(out.max_tool_error,err);
        store(tick,row);
        for (unsigned j=0;j<3;++j) {
            const double demand=std::abs(row.tau[j]);
            for (const double value:{row.q[j],row.v[j],row.a[j],demand})
                if (!std::isfinite(value)) out.issues|=numerical;
            constexpr double rating=(cap-ambient)*alpha/beta;
            loads[tick][j]=demand*demand/rating;
            forced[j]=decay*forced[j]+gain*loads[tick][j];
            out.position[j]=std::max(out.position[j],std::abs(row.q[j]));
            out.speed[j]=std::max(out.speed[j],std::abs(row.v[j]));
            out.effort[j]=std::max(out.effort[j],demand);
            if (row.q[j]<arm_model::lower[j] || row.q[j]>arm_model::upper[j]) out.issues|=position;
        }
    }
    const double cycle_gain=-std::expm1(samples*std::log1p(-dt*alpha));
    for (unsigned j=0;j<3;++j) {
        double excess=forced[j]/cycle_gain;
        out.temperature[j]=ambient+excess;
        for (const V& u:loads) {
            excess=decay*excess+gain*u[j];
            out.temperature[j]=std::max(out.temperature[j],ambient+excess);
        }
        if (out.speed[j]>arm_model::velocity[j]) out.issues|=speed;
        if (out.effort[j]>arm_model::effort[j]) out.issues|=effort;
        if (out.temperature[j]>cap) out.issues|=temperature;
    }
    if (out.max_tool_error>1e-9) out.issues|=numerical;
    return out;
}
}
