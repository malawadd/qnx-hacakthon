#pragma once

#include "harmonic_hold.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace reserve_periodic {
using harmonic_hold::Sample;
using harmonic_hold::V;

struct Entry {
    std::vector<Sample> route;
    V trigger{}, admissible_bridge_c{}, equilibrium{};
    bool enabled=false, started=false;
    uint64_t release{};

    bool configure(const harmonic_hold::Park& park, const harmonic_hold::Target& target,
                   const std::vector<Sample>& cycle, unsigned end_phase, unsigned duration,
                   double margin_c) {
        constexpr double decay=1.-harmonic_hold::dt*harmonic_hold::alpha;
        constexpr double gain=harmonic_hold::dt*harmonic_hold::beta;
        constexpr double ambient=harmonic_hold::ambient, cap=harmonic_hold::cap;
        enabled=started=false;
        route.clear();
        route.reserve(duration);
        V forced{}, latest{cap,cap,cap};
        double weight=1.;
        const auto accrue=[&](const V& torque) {
            weight*=decay;
            for(unsigned j=0;j<3;++j) {
                forced[j]=decay*forced[j]+gain*std::abs(torque[j]);
                latest[j]=std::min(latest[j],ambient+(cap-ambient-forced[j])/weight);
            }
        };
        for(unsigned tick=0;tick<duration;++tick) {
            double closure{};
            const auto row=harmonic_hold::enter(park,target,tick,closure,end_phase,duration);
            if(!(closure<=1e-9)) return false;
            for(unsigned j=0;j<3;++j) {
                if(!(row.q[j]>=arm_model::lower[j] && row.q[j]<=arm_model::upper[j]) ||
                   !(std::abs(row.v[j])<=arm_model::velocity[j]) ||
                   !(std::abs(row.tau[j])<=arm_model::effort[j]) || !std::isfinite(row.a[j])) return false;
            }
            route.push_back(row);
            accrue(row.tau);
        }
        // Once the first traversed cycle and its periodic limit are feasible,
        // temperatures in every later cycle interpolate between those two.
        for(unsigned tick=0;tick<cycle.size();++tick) accrue(cycle[(end_phase+tick)%cycle.size()].tau);
        for(unsigned j=0;j<3;++j) {
            admissible_bridge_c[j]=latest[j];
            trigger[j]=latest[j]-margin_c;
            equilibrium[j]=ambient+harmonic_hold::beta/harmonic_hold::alpha*std::abs(park.tau[j]);
            if(!(trigger[j]>ambient)) return false;
        }
        enabled=true;
        std::fprintf(stderr,"reserve-phase %u; transition-ms %u; triggers-c %.12f %.12f %.12f\n",
                     end_phase,duration,trigger[0],trigger[1],trigger[2]);
        return true;
    }

    void observe(uint64_t tick, const V& temperature) {
        if(!enabled || started) return;
        const unsigned until_next=tick%5==0?3:2;
        const double decay=std::pow(1.-harmonic_hold::dt*harmonic_hold::alpha,until_next);
        for(unsigned j=0;j<3;++j) {
            if(equilibrium[j]+decay*(temperature[j]-equilibrium[j])<trigger[j]) continue;
            release=tick;
            started=true;
            return;
        }
    }
};

constexpr double parked_position_tolerance_rad=0.001, parked_speed_tolerance_rad_s=0.01;
constexpr double acquisition_budget_s=2.;

inline bool startup_admissible(const V& q, const V& v, const V& temperature) {
    for (unsigned j=0;j<3;++j) {
        if (q[j]<arm_model::lower[j] || q[j]>arm_model::upper[j] ||
            std::abs(v[j])>arm_model::velocity[j] || temperature[j]>harmonic_hold::cap) return false;
    }
    return true;
}

inline bool parked(const V& q, const V& v, const V& reference) {
    for (unsigned j=0;j<3;++j) {
        if (std::abs(q[j]-reference[j])>parked_position_tolerance_rad ||
            std::abs(v[j])>parked_speed_tolerance_rad_s) return false;
    }
    return true;
}

inline bool bridge_admissible(const V& temperature, const Entry& entry) {
    for (unsigned j=0;j<3;++j) if(temperature[j]>entry.admissible_bridge_c[j]) return false;
    return true;
}

inline bool acquisition_admissible(const V& temperature, const Entry& entry) {
    constexpr double alpha=harmonic_hold::alpha,beta=harmonic_hold::beta,ambient=harmonic_hold::ambient;
    const double decay=std::pow(1.-alpha*harmonic_hold::dt, acquisition_budget_s/harmonic_hold::dt);
    for (unsigned j=0;j<3;++j) {
        const double worst_equilibrium=ambient+beta/alpha*arm_model::effort[j];
        const double worst_after=worst_equilibrium+(temperature[j]-worst_equilibrium)*decay;
        if (std::max(temperature[j],worst_after)>=entry.trigger[j]) return false;
    }
    return true;
}

}  // namespace reserve_periodic
