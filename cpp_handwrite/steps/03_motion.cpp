#include "motion.hpp"
#include <cstdio>

#define REQUIRE(expr) do { if (!(expr)) { std::fprintf(stderr, "FAIL: %s\n", #expr); return 1; } } while (0)
int main() {
    using namespace neck;
    const auto home = recenter({1555, 1960});
    REQUIRE(home.count == 3);
    REQUIRE((home.legs[0].target == Pose{1555,1880}));
    REQUIRE((home.legs[1].target == Pose{1555,1800}));
    REQUIRE(home.legs[2].target == Pose{});
    REQUIRE(home.legs[0].duration_ms == 2143 && home.legs[1].duration_ms == 2143 && home.legs[2].duration_ms == 590);
    const auto sweep = manual_sweep({}, Motif::Full, Tempo::Mid, 0);
    REQUIRE(sweep.count == 2 && sweep.legs[0].duration_ms == 1364 && sweep.legs[1].duration_ms == 2728);
    const auto elevated = scan_plan({1500,1880}, Motif::Full, Tempo::Fast, false);
    REQUIRE(elevated.legs[1].duration_ms == 885 && elevated.legs[1].target.pitch == 1880);
    const auto stages = lift_stages(true, true);
    REQUIRE(stages.count == 4 && stages.pitch[0] == 1880 && stages.pitch[3] == 1800);
    ScanRhythm rhythm;
    for (int i = 0; i < 16; ++i) REQUIRE(rhythm.draw(0) == (i >= 10 ? Motif::Full : i % 2 ? Motif::Right : Motif::Left));
    auto copy = rhythm;
    const auto from_copy = copy.draw(0); // Reject this provisional selection, then sample original.
    REQUIRE(rhythm.draw(0) == from_copy);
    REQUIRE(switch_layer(9) && !switch_layer(10) && switch_layer(109) && !switch_layer(110));
    std::puts("03 recenter=2143/2143/590 ms; scan quota=5/5/6 PASS");
}
