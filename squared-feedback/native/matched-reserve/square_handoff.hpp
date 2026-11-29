#pragma once

#include "harmonic_hold.hpp"
#include "square_handoff_case.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace square_handoff {

using harmonic_hold::Sample;
using harmonic_hold::V;

inline Sample bridge(const harmonic_hold::Park& park, const harmonic_hold::Target& target,
                     unsigned tick, double& closure) {
    using namespace harmonic_hold;
    constexpr double duration = square_handoff_case::duration_ms * dt;
    const Jet u(dt * tick / duration, 1. / duration, 0.);
    const Jet smooth = u * u * u * (10. + u * (-15. + 6. * u));
    const Jet x = park.x + smooth * (target.x - park.x), z = park.z + smooth * (target.z - park.z);
    const Jet px = (x - arm_model::base_x) / arm_model::length;
    const Jet down = (arm_model::base_z - z) / arm_model::length;
    const Jet radius = root(px * px + down * down), center = bearing(px, down);
    const Jet cosine = (radius * radius - 3.) / (2. * radius);
    const double sine = std::sqrt(1. - cosine.x * cosine.x);
    const Jet limit = chain(cosine, std::acos(cosine.x), -1. / sine, -cosine.x / (sine * sine * sine));
    const Jet end = phase_at(square_handoff_case::end_phase_tick);
    const double difference = std::remainder(end.x - park.phase, two_pi);
    const double end_v = end.v * duration, end_a = end.a * duration * duration;
    const Jet phase = park.phase + difference * smooth +
        u * u * u * (end_v * (-4. + u * (7. - 3. * u)) + .5 * end_a * (1. - u) * (1. - u));
    return chart(px, down, radius, limit, center, phase, x.x, z.x, closure);
}

struct Entry {
    std::vector<Sample> route, cycle;
    V exact{}, limit_c{}, trigger{}, equilibrium{};
    bool started{}, fallback{};
    uint64_t release{};

    bool configure(const harmonic_hold::Park& park) {
        using namespace harmonic_hold;
        *this = {};
        exact = park.q;
        Target target;
        if (!target.set(square_handoff_case::target[0], square_handoff_case::target[2])) return false;
        cycle.resize(samples);
        const auto limits = assess(target, [&](unsigned k, const Sample& row) { cycle[k] = row; });
        if (limits.issues) return false;
        for (double speed : cycle[square_handoff_case::end_phase_tick].v) {
            if (std::abs(speed) > square_handoff_case::maximum_terminal_speed_rad_s) return false;
        }
        constexpr double rating = (cap - ambient) * alpha / beta;
        constexpr double decay = 1. - dt * alpha, gain = dt * beta;
        V forced{};
        limit_c = {cap, cap, cap};
        double weight = 1.;
        const auto accrue = [&](const Sample& row) {
            weight *= decay;
            for (unsigned j = 0; j < 3; ++j) {
                forced[j] = decay * forced[j] + gain * row.tau[j] * row.tau[j] / rating;
                limit_c[j] = std::min(limit_c[j], ambient + (cap - ambient - forced[j]) / weight);
            }
        };
        route.reserve(square_handoff_case::duration_ms);
        for (unsigned k = 0; k < square_handoff_case::duration_ms; ++k) {
            double closure{};
            const Sample row = bridge(park, target, k, closure);
            if (!(closure < 1e-9)) return false;
            for (unsigned j = 0; j < 3; ++j) {
                if (!(row.q[j] >= arm_model::lower[j] && row.q[j] <= arm_model::upper[j]) ||
                    !(std::abs(row.v[j]) <= arm_model::velocity[j]) ||
                    !(std::abs(row.tau[j]) <= arm_model::effort[j])) return false;
            }
            route.push_back(row);
            accrue(row);
        }
        const auto& endpoint = cycle[square_handoff_case::end_phase_tick];
        double closure{};
        const auto terminal = bridge(park, target, square_handoff_case::duration_ms, closure);
        if (!(closure < 1e-9)) return false;
        for (unsigned j = 0; j < 3; ++j) {
            if (std::abs(endpoint.q[j] - terminal.q[j]) > 1e-9 ||
                std::abs(endpoint.v[j] - terminal.v[j]) > 1e-9 ||
                std::abs(endpoint.a[j] - terminal.a[j]) > 1e-8) return false;
        }
        for (unsigned k = 0; k < samples; ++k) accrue(cycle[(square_handoff_case::end_phase_tick + k) % samples]);
        for (unsigned j = 0; j < 3; ++j) {
            trigger[j] = limit_c[j] - square_handoff_case::margin_c;
            equilibrium[j] = ambient + beta / alpha * park.tau[j] * park.tau[j] / rating;
            if (std::abs(trigger[j] - square_handoff_case::reference_trigger[j]) > 1e-5) return false;
        }
        std::fprintf(stderr, "square-reserve phase %u trigger-c %.12f %.12f %.12f\n", square_handoff_case::end_phase_tick,
                     trigger[0], trigger[1], trigger[2]);
        return true;
    }

    bool observe(uint64_t tick, const V& position, const V& velocity, const V& temperature) {
        using namespace harmonic_hold;
        if (started || fallback || route.empty()) return false;
        const double held = std::pow(1. - dt * alpha, tick % 5 == 0 ? 3 : 2);
        bool ready = false;
        for (unsigned j = 0; j < 3; ++j) {
            if (equilibrium[j] + held * (temperature[j] - equilibrium[j]) >= trigger[j]) ready = true;
        }
        if (!ready) return false;
        for (unsigned j = 0; j < 3; ++j) {
            if (temperature[j] > limit_c[j] || std::abs(position[j] - exact[j]) > .001 || std::abs(velocity[j]) > .01) {
                fallback = true;
                std::fprintf(stderr, "square-reserve adaptive fallback at tick %llu\n", static_cast<unsigned long long>(tick));
                return false;
            }
        }
        release = tick;
        started = true;
        std::fprintf(stderr, "square-reserve release %llu phase %u temperature-c %.12f %.12f %.12f\n",
                     static_cast<unsigned long long>(tick), square_handoff_case::end_phase_tick,
                     temperature[0], temperature[1], temperature[2]);
        return true;
    }

    const Sample& reference(uint64_t tick) const {
        const auto elapsed = tick - release;
        if (elapsed < route.size()) return route[elapsed];
        return cycle[(square_handoff_case::end_phase_tick + elapsed - route.size()) % cycle.size()];
    }
};

}  // namespace square_handoff
