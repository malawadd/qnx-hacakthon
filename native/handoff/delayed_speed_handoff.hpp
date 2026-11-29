#pragma once

#include "delayed_speed.hpp"

namespace delayed_speed_handoff {

constexpr unsigned slow_acquisition_ticks = 1500;
constexpr unsigned ramp_ticks = 3000;
constexpr double warm_gate_c = 32.;
constexpr double settled_rate = .985;

struct ReferenceClock {
    bool warm_start{}, ramp_started{};
    uint64_t ramp_start_tick{};

    void reset(const delayed_speed::Vector& measured_temperature) {
        *this = {};
        warm_start = *std::max_element(measured_temperature.begin(), measured_temperature.end()) >= warm_gate_c;
    }

    bool update(uint64_t tick, const delayed_speed::Vector& measured_temperature) {
        if (warm_start || ramp_started) return false;
        if (tick < slow_acquisition_ticks &&
                *std::max_element(measured_temperature.begin(), measured_temperature.end()) < warm_gate_c) return false;
        ramp_start_tick = tick;
        ramp_started = true;
        return true;
    }

    harmonic_hold::Sample reference(const harmonic_hold::Target& target, unsigned entry, uint64_t tick) const {
        using namespace harmonic_hold;
        constexpr double omega = two_pi / (dt * samples);
        constexpr double slow_rate = delayed_speed::reference_rate;
        const double time = tick + delayed_speed::nominal_arrival_ticks;
        double progress = slow_rate * time, rate = slow_rate, rate_derivative = 0.;
        if (warm_start) {
            progress = settled_rate * time;
            rate = settled_rate;
        } else if (ramp_started) {
            constexpr double change = settled_rate - slow_rate;
            const double elapsed = time - ramp_start_tick;
            const double u = std::clamp(elapsed / ramp_ticks, 0., 1.);
            progress += change * (ramp_ticks * u * u * u * (1. - .5 * u) + std::max(0., elapsed - ramp_ticks));
            rate += change * u * u * (3. - 2. * u);
            rate_derivative = change * 6. * u * (1. - u) / (dt * ramp_ticks);
        }
        const Jet time_angle(omega * std::fmod(entry + progress, samples) * dt, omega * rate, omega * rate_derivative);
        Jet phase(arm_model::phase_offset);
        for (unsigned j = 0; j < arm_model::harmonics; ++j) {
            const Jet theta = double(j + 1) * time_angle;
            phase = phase + arm_model::phase_cos[j] * cosj(theta) + arm_model::phase_sin[j] * sinj(theta);
        }
        double closure_error{};
        return chart(target.px, target.down, target.radius, target.limit, target.center, phase,
                     target.x, target.z, closure_error);
    }
};

}  // namespace delayed_speed_handoff
