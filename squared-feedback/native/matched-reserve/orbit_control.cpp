#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <thread>
#include "guest_stdio.hpp"
#ifdef ORBIT_PARAMETRIC
#include <vector>
#include "harmonic_hold.hpp"
#include "square_handoff.hpp"
#elif defined(ORBIT_MOVING)
#include "moving_policy.hpp"
#ifdef ORBIT_PREDICT
#include "predicted_hold.hpp"
#endif
#else
#include "orbit_table.hpp"
#endif
#ifdef __QNXNTO__
#include <cerrno>
#include <sys/neutrino.h>
#include <sys/netmgr.h>
#endif

extern "C" int qpgen2_(double*,double*,int,double*,double*,double*,double*,double*,int,int,
                        int*,int*,int*,double*,int);
namespace {
using Vec=std::array<double,3>;
using Mat=std::array<double,9>;
#ifdef ORBIT_PARAMETRIC
constexpr uint32_t tag=0x3243524f;
constexpr unsigned orbit_length=harmonic_hold::samples,orbit_entry=0;
#elif defined(ORBIT_MOVING)
constexpr uint32_t tag=0x3343524f;
#else
constexpr uint32_t tag=0x3143524f;
#endif
constexpr unsigned transfer_ms=2000;
enum Operation:uint32_t {end,reset_fixed,reset_periodic,seeded_periodic,step,inspect_limits,
                         inspect_reference,configure_park,common_static,common_manifold,inspect_entry,
                         direct_phase=15,geometric_entry=16};
struct Request {
    uint32_t magic,seq,op,preview_ticks;uint64_t tick;Vec q,v,temp,bias;Mat mass;
#ifdef ORBIT_PARAMETRIC
    Vec target;
#endif
};
struct Reply {uint32_t magic,seq,status,relaxed;uint64_t elapsed;Vec qr,vr,ar,tau,bound;};
#ifdef ORBIT_PARAMETRIC
static_assert(sizeof(Request)==216);
#else
static_assert(sizeof(Request)==192);
#endif
static_assert(sizeof(Reply)==144);

struct State {
    uint32_t mode{},sequence{};uint64_t initial{},last{};
#ifdef ORBIT_MOVING
    bool entered_workspace=false;
#endif
    std::array<std::array<double,6>,3> transition{};
#ifdef ORBIT_PARAMETRIC
    Vec configured{};
    bool planned=false,park_valid=false;
    harmonic_hold::Limits limits{};
    harmonic_hold::Target geometry{};
    harmonic_hold::Park park{};
    std::vector<harmonic_hold::Sample> curve,entry_curve;
    uint32_t entry_issues{};
    unsigned initial_phase{};
    bool adaptive_park=false, parking=false;
    square_handoff::Entry handoff{};
    uint64_t park_start{};
    std::array<Vec,3> park_route{};
    static constexpr uint64_t park_ms=1000;
    static constexpr Vec park_end{-0.008823622393560604, -0.69896082091241307, 1.6387309559025618};
    static constexpr Vec park_trigger{34.964603400796484, 34.964591054252146, 34.994999999999997};
    static constexpr Vec static_heating_load{0.27662741709937333, 0.27662763737949547, 0.0024157948304640952};
    void maybe_park(const Request& r) {
        if(!adaptive_park || parking || mode!=common_static) return;
        const unsigned until_next=r.tick%5==0?3:2;
        for(unsigned j=0;j<3;++j) {
            const double decay=std::pow(1.-harmonic_hold::alpha*.001,until_next);
            const double equilibrium=harmonic_hold::ambient+harmonic_hold::beta/harmonic_hold::alpha*static_heating_load[j];
            if(equilibrium+decay*(r.temp[j]-equilibrium)<park_trigger[j]) continue;
            parking=true;park_start=r.tick;
            park_route={r.q,r.v,park_end};
            break;
        }
    }
    void parking_reference(uint64_t tick,Reply& out) const {
        const uint64_t elapsed=tick-park_start;
        if(elapsed>=park_ms) {out.qr=park_route[2];return;}
        constexpr double duration=park_ms*.001;
        const double u=static_cast<double>(elapsed)/park_ms;
        for(unsigned j=0;j<3;++j) {
            const double initial=park_route[0][j],scaled_speed=duration*park_route[1][j];
            const double delta=park_route[2][j]-initial;
            const double c3=10.*delta-6.*scaled_speed,c4=-15.*delta+8.*scaled_speed,c5=6.*delta-3.*scaled_speed;
            out.qr[j]=initial+u*(scaled_speed+u*u*(c3+u*(c4+u*c5)));
            out.vr[j]=(scaled_speed+u*u*(3.*c3+u*(4.*c4+u*5.*c5)))/duration;
            out.ar[j]=u*(6.*c3+u*(12.*c4+u*20.*c5))/(duration*duration);
        }
    }
    bool close_to_target(const Vec& q) const {
        double x=arm_model::base_x,z=arm_model::base_z,angle=0.;
        for(double a:q) {angle+=a;x+=arm_model::length*std::sin(angle);z-=arm_model::length*std::cos(angle);}
        return std::hypot(x-configured[0],z-configured[2])<=
               std::hypot(park.x-configured[0],park.z-configured[2]);
    }
    unsigned closest_phase(const Vec& q,const Vec& v) const {
        double best=HUGE_VAL;unsigned phase=0;
        for(unsigned i=0;i<curve.size();++i) {
            double distance=0.;
            for(unsigned j=0;j<3;++j) {
                const double dq=std::remainder(q[j]-curve[i].q[j],harmonic_hold::two_pi);
                const double dv=.1*(v[j]-curve[i].v[j]);
                distance+=dq*dq+dv*dv;
            }
            if(distance<best) {best=distance;phase=i;}
        }
        return phase;
    }
    void plan(const Vec& target) {
        if(planned && target==configured) return;
        configured=target;planned=true;mode=0;
        limits={};curve.clear();entry_curve.clear();park_valid=false;
        if(!std::isfinite(target[1]) || std::abs(target[1]-arm_model::plane_y)>1e-12 ||
           !geometry.set(target[0],target[2])) {
            limits.issues=harmonic_hold::geometry;
            return;
        }
        curve.resize(orbit_length);
        limits=harmonic_hold::assess(geometry,[&](unsigned i,const auto& row){curve[i]=row;});
    }
    bool set_park(const Vec& angles,bool sustainable=true) {
        mode=0;park_valid=false;entry_curve.clear();entry_issues=0;
        adaptive_park=!sustainable;parking=false;
        if(curve.empty() || !park.set(angles,sustainable)) return false;
        park_valid=true;
        if(!sustainable) {entry_issues=harmonic_hold::temperature;return handoff.configure(park);}
        if(limits.issues) return true;
        entry_curve.reserve(transfer_ms+1);
        for(unsigned i=0;i<=transfer_ms;++i) {
            double closure{};
            const auto sample=harmonic_hold::enter(park,geometry,i,closure);
            if(!std::isfinite(closure) || closure>1e-9) entry_issues|=harmonic_hold::numerical;
            for(unsigned j=0;j<3;++j) {
                for(double value:{sample.q[j],sample.v[j],sample.a[j],sample.tau[j]})
                    if(!std::isfinite(value)) entry_issues|=harmonic_hold::numerical;
                if(sample.q[j]<arm_model::lower[j] || sample.q[j]>arm_model::upper[j])
                    entry_issues|=harmonic_hold::position;
                if(std::abs(sample.v[j])>arm_model::velocity[j]) entry_issues|=harmonic_hold::speed;
                if(std::abs(sample.tau[j])>arm_model::effort[j]) entry_issues|=harmonic_hold::effort;
            }
            entry_curve.push_back(sample);
        }
        return true;
    }
#endif
#ifndef ORBIT_MOVING
    void orbit_at(unsigned index,Reply& out) const {
#ifdef ORBIT_PARAMETRIC
        const auto& row=curve[index];
        out.qr=row.q;out.vr=row.v;out.ar=row.a;
#else
        std::copy_n(orbit[index],3,out.qr.begin());
        std::copy_n(orbit[index]+3,3,out.vr.begin());
        std::copy_n(orbit[index]+6,3,out.ar.begin());
#endif
    }
#endif
    void reset(const Request& r) {
        mode=r.op;initial=last=r.tick;
#ifdef ORBIT_PARAMETRIC
        if(mode==geometric_entry) mode=close_to_target(r.q)?direct_phase:common_manifold;
        if(mode==direct_phase) {initial_phase=closest_phase(r.q,r.v);return;}
        if(mode==common_static || mode==common_manifold) return;
#endif
        constexpr double duration=transfer_ms*.001;
        Reply entry{};
#ifdef ORBIT_MOVING
        entered_workspace=false;
        if constexpr(moving_knots::first>0) return;
        moving_policy::reference(transfer_ms,entry.qr,entry.vr,entry.ar);
#else
#ifndef ORBIT_PARAMETRIC
        if(mode==reset_fixed) std::copy_n(fixed_q,3,entry.qr.begin());
        else
#endif
            orbit_at(orbit_entry,entry);
#endif
        for(size_t j=0;j<3;++j) {
            const double goal=entry.qr[j],gv=entry.vr[j],ga=entry.ar[j];
            const double dq=goal-r.q[j]-duration*r.v[j];
            const double dv=duration*(gv-r.v[j]),da=duration*duration*ga;
            transition[j]={r.q[j],duration*r.v[j],0.,10.*dq-4.*dv+.5*da,
                           -15.*dq+7.*dv-da,6.*dq-3.*dv+.5*da};
        }
    }
    void reference(uint64_t tick,Reply& out) const {
        const uint64_t t=tick-initial;
#ifdef ORBIT_MOVING
        if constexpr(moving_knots::first>0) {
            moving_policy::reference(t,out.qr,out.vr,out.ar);
            return;
        }
#endif
#ifdef ORBIT_PARAMETRIC
        if(mode==direct_phase) {
            orbit_at(static_cast<unsigned>((t%orbit_length+initial_phase)%orbit_length),out);
            return;
        }
        if(mode==common_static || mode==common_manifold) {
            if(mode==common_static && handoff.started) {
                const auto& row=handoff.reference(tick);
                out.qr=row.q;out.vr=row.v;out.ar=row.a;return;
            }
            if(mode==common_static && parking) {parking_reference(tick,out);return;}
            if(mode==common_static || t<transfer_ms) out.qr=park.q;
            else if(t<2*transfer_ms) {
                const auto& row=entry_curve[t-transfer_ms];
                out.qr=row.q;out.vr=row.v;out.ar=row.a;
            } else orbit_at(static_cast<unsigned>((t-2*transfer_ms)%orbit_length),out);
            return;
        }
#endif
        if(mode!=seeded_periodic && t<transfer_ms) {
            const double u=static_cast<double>(t)/transfer_ms;
            constexpr double duration=transfer_ms*.001;
            for(size_t j=0;j<3;++j) {
                const auto& c=transition[j];
                out.qr[j]=((((c[5]*u+c[4])*u+c[3])*u+c[2])*u+c[1])*u+c[0];
                out.vr[j]=((((5.*c[5]*u+4.*c[4])*u+3.*c[3])*u+2.*c[2])*u+c[1])/duration;
                out.ar[j]=(((20.*c[5]*u+12.*c[4])*u+6.*c[3])*u+2.*c[2])/(duration*duration);
            }
        }
#ifdef ORBIT_MOVING
        else moving_policy::reference(t,out.qr,out.vr,out.ar);
#else
#ifndef ORBIT_PARAMETRIC
        else if(mode==reset_fixed) {
            std::copy_n(fixed_q,3,out.qr.begin());
        }
#endif
        else {
            const auto elapsed=mode==seeded_periodic?t:t-transfer_ms;
            const unsigned index=static_cast<unsigned>((elapsed%orbit_length+orbit_entry)%orbit_length);
            orbit_at(index,out);
        }
#endif
    }
    bool command(const Request& r,Reply& out,const Vec& desired,bool speed,bool guard=false) const {
        double eye[9]={1.,0.,0.,0.,1.,0.,0.,0.,1.},linear[3]={desired[0],desired[1],desired[2]};
        double C[48]{},bounds[16]{},lambda[16]{},x[3]{},value{},work[96]{};
        int active[16]{},nactive{},iterations[2]{};
        int m=speed?12:6;
        const double seconds=.001*r.preview_ticks;
        for(int j=0;j<3;++j) {
            for(int k=0;k<3;++k) {
                C[3*(2*j)+k]=r.mass[3*j+k];
                C[3*(2*j+1)+k]=-r.mass[3*j+k];
            }
            bounds[2*j]=-out.bound[j]-r.bias[j];
            bounds[2*j+1]=r.bias[j]-out.bound[j];
            C[3*(6+2*j)+j]=1.;C[3*(7+2*j)+j]=-1.;
            bounds[6+2*j]=(-2.-r.v[j])/seconds;
            bounds[7+2*j]=(r.v[j]-2.)/seconds;
#ifdef ORBIT_GUARD_BANK
            if(mode>=moving_policy::reserve_barrier && mode<=moving_policy::exit_preview) {
                bounds[6+2*j]+=guard_reserve::speed_lower[j]/seconds;
                bounds[7+2*j]+=guard_reserve::speed_upper[j]/seconds;
            }
#endif
        }
#ifdef ORBIT_MOVING
        if(guard) {
            moving_policy::Tip(r.q,r.v).constraints(mode,C+3*m,bounds+m);
            m+=4;
        }
#else
        (void)guard;
#endif
#ifdef ORBIT_PREDICT
        std::array<double,48> base{};
        std::array<double,16> base_bounds{};
        if(moving_policy::predicts(mode)) {
            std::copy_n(C,3*m,base.begin());std::copy_n(bounds,m,base_bounds.begin());
        }
#endif
        if(qpgen2_(eye,linear,3,x,lambda,&value,C,bounds,m,0,active,&nactive,iterations,work,0)!=0) return false;
#ifdef ORBIT_PREDICT
        if(moving_policy::predicts(mode)) {
            const auto solve=[](const Vec& objective,double* rows,double* limits,int count,Vec& result) {
                double identity[9]={1.,0.,0.,0.,1.,0.,0.,0.,1.},multiplier[48]{},minimum{},scratch[256]{};
                int indices[48]{},number{},iter[2]{};
                Vec f=objective;
                return qpgen2_(identity,f.data(),3,result.data(),multiplier,&minimum,rows,limits,count,0,
                               indices,&number,iter,scratch,0)==0;
            };
            Vec corrected{x[0],x[1],x[2]};bool changed=false;
            // The published 400 Hz callback releases at 0/3 ms on a 1 ms clock.
            const unsigned held=r.tick%5==0?3:2;
            bool evaluate=true;
#ifdef ORBIT_GUARD_BANK
            if(mode>=moving_policy::screen_barrier) {
                evaluate=moving_policy::needs_forecast(r.q,r.v,corrected,held,entered_workspace);
                if(!evaluate)out.relaxed|=64;
            }
#endif
            if(evaluate) {
                if(predicted_hold::project(r.q,r.v,r.bias,r.mass,held,entered_workspace,base.data(),
                                           base_bounds.data(),m,corrected,solve,changed)) {
                    if(changed) {out.relaxed|=8;std::copy_n(corrected.begin(),3,x);}
                } else out.relaxed|=4;
            }
        }
#endif
        for(int j=0;j<3;++j) {
            double u=r.bias[j];
            for(int k=0;k<3;++k) u+=r.mass[3*j+k]*x[k];
            if(!std::isfinite(u) || std::abs(u)>out.bound[j]+1e-8) return false;
            out.tau[j]=std::clamp(u,-out.bound[j],out.bound[j]);
        }
        return true;
    }
    Reply apply(const Request& r) {
        Reply out{};out.magic=tag;out.seq=r.seq;
#ifdef ORBIT_PARAMETRIC
        if(r.seq!=sequence || r.op<reset_periodic || (r.op>inspect_entry && r.op!=direct_phase &&
                                                    r.op!=geometric_entry)) {out.status=1;return out;}
        if(r.op==step && (!mode || r.target!=configured)) {out.status=3;return out;}
        plan(r.target);
        if(r.op==inspect_limits) {
            out.relaxed=limits.issues;out.qr=limits.position;out.vr=limits.speed;
            out.ar=limits.effort;out.tau=limits.temperature;out.bound[0]=limits.max_tool_error;
            ++sequence;return out;
        }
        if(r.op==inspect_reference) {
            if(curve.empty() || r.tick>=orbit_length) {out.status=5;return out;}
            orbit_at(static_cast<unsigned>(r.tick),out);out.tau=curve[r.tick].tau;
            ++sequence;return out;
        }
        if(r.op==configure_park) {
            if((r.preview_ticks!=1 && r.preview_ticks!=2) || !set_park(r.q,r.preview_ticks==1)) {
                out.status=128;return out;
            }
            out.qr=park.q;out.tau=park.tau;out.bound={park.x,arm_model::plane_y,park.z};
            out.relaxed=entry_issues;++sequence;return out;
        }
        if(r.op==inspect_entry) {
            if(!park_valid || r.tick>=entry_curve.size()) {out.status=5;return out;}
            const auto& row=entry_curve[r.tick];
            out.qr=row.q;out.vr=row.v;out.ar=row.a;out.tau=row.tau;
            ++sequence;return out;
        }
        const uint32_t requested_mode=r.op==step?mode:r.op;
        if((requested_mode==common_static || requested_mode==common_manifold || requested_mode==geometric_entry)
                && !park_valid) {
            out.status=128;return out;
        }
        if((requested_mode==common_manifold || (requested_mode==geometric_entry && !close_to_target(r.q)))
                && entry_issues) {out.status=144+entry_issues;return out;}
        if(requested_mode!=common_static && limits.issues) {out.status=16+limits.issues;return out;}
        if(!r.preview_ticks || r.preview_ticks>1000) {out.status=1;return out;}
#elif defined(ORBIT_MOVING)
        if(r.seq!=sequence || (r.op!=step && (r.op<moving_policy::nominal || r.op>moving_policy::last_mode)) ||
                !r.preview_ticks || r.preview_ticks>1000) {out.status=1;return out;}
#ifdef ORBIT_PREDICT
        if((moving_policy::predicts(r.op) || (r.op==step && moving_policy::predicts(mode))) &&
                r.tick%5!=0 && r.tick%5!=3) {out.status=1;return out;}
#endif
#else
        if(r.seq!=sequence || r.op<reset_fixed || r.op>step || !r.preview_ticks || r.preview_ticks>1000) {out.status=1;return out;}
#endif
        for(const Vec* vec:{&r.q,&r.v,&r.temp,&r.bias})
            for(double v:*vec) if(!std::isfinite(v)) {out.status=2;return out;}
        for(double v:r.mass) if(!std::isfinite(v)) {out.status=2;return out;}
        if(r.op!=step) reset(r);
#ifdef ORBIT_PARAMETRIC
        if(r.op==geometric_entry || r.op==direct_phase)
            out.relaxed|=mode==direct_phase?(16u | (initial_phase<<8)):32u;
#endif
        if(!mode || r.tick<last) {out.status=3;return out;}
#ifdef ORBIT_PARAMETRIC
        if(mode==common_static && adaptive_park) {
            if(handoff.observe(r.tick,r.q,r.v,r.temp)) out.relaxed|=64;
            if(handoff.fallback) maybe_park(r);
        }
#endif
        reference(r.tick,out);
#ifdef ORBIT_MOVING
        constexpr double alpha=moving_knots::alpha,beta=moving_knots::beta,
                         cap=moving_knots::cap_c,ambient=moving_knots::ambient_c;
#elif defined(ORBIT_PARAMETRIC)
        constexpr double alpha=harmonic_hold::alpha,beta=harmonic_hold::beta,
                         cap=harmonic_hold::cap,ambient=harmonic_hold::ambient;
#else
        constexpr double alpha=.1,beta=10.,cap=40.,ambient=25.;
#endif
        const double gain=-std::expm1(r.preview_ticks*std::log1p(-alpha*.001));
        Vec desired{};
        for(int j=0;j<3;++j) {
            const double load=std::max(0.,(alpha/beta)*((cap-r.temp[j])/gain+r.temp[j]-ambient));
            constexpr double rating=(cap-ambient)*alpha/beta;
            out.bound[j]=std::min(2.7,std::sqrt(rating*load));
            desired[j]=out.ar[j]+100.*(out.qr[j]-r.q[j])+20.*(out.vr[j]-r.v[j]);
        }
        bool guard=false;
#ifdef ORBIT_MOVING
        entered_workspace=entered_workspace || moving_policy::Tip(r.q,r.v).inside();
        guard=entered_workspace && mode!=moving_policy::nominal;
#endif
        if(!command(r,out,desired,true,guard)) {
            if(guard) out.relaxed|=2;
            if(!guard || !command(r,out,desired,true)) {
                out.relaxed|=1;
                if(!command(r,out,desired,false)) {out.status=4;return out;}
            }
        }
        last=r.tick;++sequence;
        return out;
    }
};
Reply timed(State& state,const Request& r) {
    const auto t=std::chrono::steady_clock::now();
    Reply out=state.apply(r);
    out.elapsed=std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now()-t).count();
    return out;
}
#ifdef __QNXNTO__
void serve(int channel) {
    State state;
    for(;;) {
        Request r{};struct _msg_info info{};
        const int id=MsgReceive(channel,&r,sizeof(r),&info);
        if(id<0) return;
        if(!id) continue;
        if(info.srcmsglen!=sizeof(r) || r.magic!=tag) {MsgError(id,EINVAL);continue;}
        if(r.op==end) {MsgReply(id,0,nullptr,0);return;}
        const Reply out=timed(state,r);
        MsgReply(id,0,&out,sizeof(out));
    }
}
#endif
int relay(int co) {
    State state;
    for(;;) {
        Request r{};const auto size=std::fread(&r,1,sizeof(r),stdin);
        if(!size && std::feof(stdin)) return 0;
        if(size!=sizeof(r) || r.magic!=tag || r.op==end) return 2;
        Reply out{};
#ifdef __QNXNTO__
        if(MsgSend(co,&r,sizeof(r),&out,sizeof(out))<0) return 3;
#else
        (void)co;out=timed(state,r);
#endif
        if(std::fwrite(&out,sizeof(out),1,stdout)!=1 || std::fflush(stdout)) return 4;
    }
}
}
int main(int argc,char** argv) {
    // Local guest replay times the same MsgSend/MsgReceive decisions without
    // paying for SSH transport for each sample. Its field outcome is regraded separately.
    const bool local_trace=argc==2 && std::strcmp(argv[1],"--local-replay")==0;
    if(argc!=1 && !local_trace)return 2;
#if defined(_WIN32)
    if(int error=start_guest_stream()) return error;
#else
    if(!local_trace) {if(int error=start_guest_stream()) return error;}
#endif
#ifdef __QNXNTO__
    const int ch=ChannelCreate(0);
    if(ch<0) return 5;
    const int co=ConnectAttach(ND_LOCAL_NODE,0,ch,_NTO_SIDE_CHANNEL,0);
    if(co<0) {ChannelDestroy(ch);return 5;}
    std::thread worker(serve,ch);
    const int result=relay(co);
    Request done{};done.magic=tag;
    const int closed=MsgSend(co,&done,sizeof(done),nullptr,0);
    if(closed<0) ChannelDestroy(ch);
    worker.join();ConnectDetach(co);
    if(closed>=0) ChannelDestroy(ch);
    return result;
#else
    return relay(-1);
#endif
}
