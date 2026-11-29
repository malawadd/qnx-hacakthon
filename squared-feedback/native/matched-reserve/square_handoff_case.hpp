#pragma once
#include <array>
namespace square_handoff_case {
constexpr std::array<double, 3> target{0.2168523811512037, -0.16, -0.44756263910633176};
constexpr std::array<double, 3> reference_trigger{34.99250280040572, 34.60252647674433, 34.995};
constexpr unsigned duration_ms = 2000;
constexpr unsigned end_phase_tick = 441;
constexpr double margin_c = 0.005;
constexpr double maximum_terminal_speed_rad_s = 0.04;
}
