#include "native_parameters.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>

#if defined(_WIN32)
#include <fcntl.h>
#include <io.h>
#endif

using Triple = std::array<double, 3>;

struct Observation {
    std::uint64_t tick_ms;
    Triple q;
    Triple v;
    std::array<Triple, 3> inertia;
    Triple bias;
};
static_assert(sizeof(Observation) == 152);

struct Decision {
    std::uint64_t tick_ms;
    Triple requested;
};
static_assert(sizeof(Decision) == 32);

static Decision decide(const Observation &observed)
{
    const auto s = std::min(1.0, observed.tick_ms * 0.001 / loaded_park::entry_duration_s);
    const auto t = loaded_park::entry_duration_s;
    const auto phase = ((s * s) * s) * (10.0 + s * (-15.0 + 6.0 * s));
    const auto velocity = (30.0 * (s * s)) * ((1.0 - s) * (1.0 - s)) / t;
    const auto acceleration = ((60.0 * s) * (1.0 - s)) * (1.0 - 2.0 * s) / (t * t);
    Triple desired{};
    for (std::size_t i = 0; i < desired.size(); ++i) {
        const auto delta = loaded_park::terminal[i] - loaded_park::initial[i];
        desired[i] = delta * acceleration + loaded_park::kd * (delta * velocity - observed.v[i])
                   + loaded_park::kp * (loaded_park::initial[i] + delta * phase - observed.q[i]);
    }
    Decision result{observed.tick_ms, observed.bias};
    for (std::size_t i = 0; i < result.requested.size(); ++i)
        for (std::size_t j = 0; j < desired.size(); ++j)
            result.requested[i] += observed.inertia[i][j] * desired[j];
    return result;
}

int main()
{
#if defined(_WIN32)
    if (_setmode(_fileno(stdin), _O_BINARY) < 0 || _setmode(_fileno(stdout), _O_BINARY) < 0)
        return 2;
#endif
    std::uint64_t expected = 0;
    Observation observation{};
    for (;;) {
        const auto bytes = std::fread(&observation, 1, sizeof(observation), stdin);
        if (bytes == 0 && std::feof(stdin))
            return 0;
        if (bytes != sizeof(observation) || observation.tick_ms != expected)
            return 3;
        const auto decision = decide(observation);
        if (!std::all_of(decision.requested.begin(), decision.requested.end(),
                         [](double u) { return std::isfinite(u); }))
            return 4;
        if (std::fwrite(&decision, 1, sizeof(decision), stdout) != sizeof(decision) || std::fflush(stdout) != 0)
            return 5;
        expected += expected % 5 == 0 ? 3 : 2;
    }
}
