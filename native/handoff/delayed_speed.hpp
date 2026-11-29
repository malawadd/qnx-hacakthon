#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace delayed_speed {

using Vector = std::array<double, 3>;
constexpr unsigned minimum_arrival_ticks = 3;
constexpr unsigned nominal_arrival_ticks = 6;
constexpr unsigned maximum_arrival_ticks = 17;
constexpr unsigned maximum_hold_ticks = 17;
constexpr unsigned sample_to_last_hold_ticks = 24;
constexpr double interior_speed = 1.945;
constexpr double reference_rate = 0.925;

inline harmonic_hold::Sample reference(const harmonic_hold::Target& target, unsigned entry, uint64_t tick) {
    using namespace harmonic_hold;
    constexpr double omega = two_pi / (dt * samples);
    const double clock = entry + reference_rate * (tick + nominal_arrival_ticks);
    const Jet time_angle(omega * std::fmod(clock, samples) * dt, omega * reference_rate);
    Jet phase(arm_model::phase_offset);
    for (unsigned j = 0; j < arm_model::harmonics; ++j) {
        const Jet theta = double(j + 1) * time_angle;
        phase = phase + arm_model::phase_cos[j] * cosj(theta) + arm_model::phase_sin[j] * sinj(theta);
    }
    double closure_error{};
    return chart(target.px, target.down, target.radius, target.limit, target.center, phase,
                 target.x, target.z, closure_error);
}

inline bool acceleration(const std::array<double, 9>& mass, const Vector& force, Vector& answer) {
    if (!(mass[0] > 0.)) return false;
    const double l10 = mass[3] / mass[0], l20 = mass[6] / mass[0];
    const double d1 = mass[4] - mass[3] * l10;
    if (!(d1 > 0.)) return false;
    const double l21 = (mass[7] - mass[6] * l10) / d1;
    const double d2 = mass[8] - mass[6] * l20 - d1 * l21 * l21;
    if (!(d2 > 0.)) return false;
    const double forward1 = force[1] - l10 * force[0];
    const double forward2 = force[2] - l20 * force[0] - l21 * forward1;
    answer[2] = forward2 / d2;
    answer[1] = forward1 / d1 - l21 * answer[2];
    answer[0] = force[0] / mass[0] - l10 * answer[1] - l20 * answer[2];
    return std::all_of(answer.begin(), answer.end(), [](double x) { return std::isfinite(x); });
}

struct Guard {
    std::array<Vector, 5> prior{};
    Vector lower{}, upper{}, observed_velocity{};
    unsigned issued{};

    void reset() { *this = {}; }

    template<class Request>
    bool predict(Request& estimated, double alpha, double beta, double ambient) {
        observed_velocity = estimated.v;
        Vector min_accel{}, max_accel{}, nominal{};
        const unsigned history = std::min(issued + 1, static_cast<unsigned>(prior.size()));
        for (unsigned sample = 0; sample < history; ++sample) {
            Vector force{}, current{};
            for (unsigned j = 0; j < 3; ++j) force[j] = prior[sample][j] - estimated.bias[j];
            if (!acceleration(estimated.mass, force, current)) return false;
            if (sample == 0) nominal = min_accel = max_accel = current;
            for (unsigned j = 0; j < 3; ++j) {
                min_accel[j] = std::min(min_accel[j], current[j]);
                max_accel[j] = std::max(max_accel[j], current[j]);
            }
        }
        constexpr double time = .001 * nominal_arrival_ticks;
        for (unsigned j = 0; j < 3; ++j) {
            lower[j] = -std::numeric_limits<double>::infinity();
            upper[j] = std::numeric_limits<double>::infinity();
            for (unsigned arrival : {minimum_arrival_ticks, sample_to_last_hold_ticks - maximum_hold_ticks,
                                     maximum_arrival_ticks}) {
                const double delay = .001 * arrival;
                const double hold = .001 * std::min(maximum_hold_ticks, sample_to_last_hold_ticks - arrival);
                const double earliest = observed_velocity[j] + delay * min_accel[j];
                const double latest = observed_velocity[j] + delay * max_accel[j];
                lower[j] = std::max(lower[j], (-interior_speed - earliest) / hold);
                upper[j] = std::min(upper[j], (interior_speed - latest) / hold);
            }
            estimated.q[j] += time * (estimated.v[j] + .5 * std::clamp(time * nominal[j], -.5, .5));
            estimated.v[j] += std::clamp(time * nominal[j], -.5, .5);
            estimated.temp[j] += time * (-alpha * (estimated.temp[j] - ambient) + beta * std::abs(prior[0][j]));
        }
        return true;
    }

    void remember(const Vector& command) {
        std::move_backward(prior.begin(), prior.end() - 1, prior.end());
        prior.front() = command;
        issued = std::min(issued + 1, static_cast<unsigned>(prior.size()));
    }
};

}  // namespace delayed_speed
