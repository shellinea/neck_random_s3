#include "geometry.hpp"
#include <algorithm>

namespace neck {
int yaw_room(int pitch) {
    constexpr int height = taper_top - pitch_center;
    const int remaining = std::clamp(taper_top - pitch, 0, height);
    return std::max(raised, wide * remaining / height);
}

Pose constrain(Pose pose) {
    pose.pitch = std::clamp(pose.pitch, pitch_center, pitch_top);
    const int room = yaw_room(pose.pitch);
    pose.yaw = std::clamp(pose.yaw, yaw_center - room, yaw_center + room);
    return pose;
}
} // namespace neck
