#include <cstdio>

// First file: no driver headers, no existing C functions.
struct Pose { int yaw; int pitch; };

int main() {
    Pose current{1500, 1800};
    const Pose requested{current.yaw + 4, current.pitch};
    std::printf("00 current=%d,%d requested=%d,%d\n", current.yaw, current.pitch, requested.yaw, requested.pitch);
    return requested.yaw == 1504 && requested.pitch == 1800 ? 0 : 1;
}
