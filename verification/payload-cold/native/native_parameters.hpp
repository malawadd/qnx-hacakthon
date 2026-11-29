#pragma once

#include <array>

namespace loaded_park {
inline constexpr std::array<double, 3> initial{-0.6, 0.6, 0.6};
inline constexpr std::array<double, 3> terminal{-0.007924673128019422, -0.7487452032388417, 1.679962358577554};
inline constexpr double entry_duration_s = 4.0;
inline constexpr double kp = 64.0;
inline constexpr double kd = 16.0;
inline constexpr char protocol_sha256[] = "8966fdf1bdf7694496e789950c49e80235cc9d689c10a0d30ef8097b02847f42";
}
