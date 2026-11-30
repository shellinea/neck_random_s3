#pragma once
#include <cstdint>

namespace neck {
inline constexpr int yaw_center = 1500, pitch_center = 1800;
inline constexpr int pitch_middle = 1880, pitch_top = 1960;
inline constexpr int wide = 160, raised = 55, taper_top = 1900;
inline constexpr int update_ms = 20;
using Micros = std::int64_t;

struct Pose {
    int yaw = yaw_center;
    int pitch = pitch_center;
};
constexpr bool operator==(Pose a, Pose b) { return a.yaw == b.yaw && a.pitch == b.pitch; }
int yaw_room(int pitch);
Pose constrain(Pose pose);
} // namespace neck
