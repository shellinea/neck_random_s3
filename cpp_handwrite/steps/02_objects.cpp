#include "input.hpp"
#include <cstdio>

#define REQUIRE(expr) do { if (!(expr)) { std::fprintf(stderr, "FAIL: %s\n", #expr); return 1; } } while (0)
int main() {
    using namespace neck;
    Monitor a, b;
    REQUIRE(!a.feed('a') && a.pending() == Command::None);
    REQUIRE(!a.feed('0') && a.pending() == Command::Center && !a.hold_idle());
    REQUIRE(a.take_control() == Command::Center && a.hold_idle());
    a.feed('l');
    REQUIRE(a.feed('5') && a.pending() == Command::Left && b.sweep_select() == 0);
    REQUIRE(a.take() == Command::Left && a.hold_idle());
    b.feed('0'); b.feed('a');
    REQUIRE(b.take_control() == Command::Resume && !b.hold_idle());

    Pose pose;
    Jog jog;
    REQUIRE(jog.receive(pose, Command::JogRight, 1000) && pose.yaw == 1504);
    REQUIRE(!jog.tick(pose, 21000));
    REQUIRE(!jog.receive(pose, Command::JogRight, 21000));
    REQUIRE(jog.tick(pose, 21000) && pose.yaw == 1506);
    REQUIRE(!jog.tick(pose, 40999));
    REQUIRE(jog.tick(pose, 41000) && pose.yaw == 1508 && !jog.tick(pose, 131000));

    PowerKey key;
    REQUIRE(!key.stop_requested(false, 0));
    REQUIRE(!key.stop_requested(false, 29999) && !key.armed());
    REQUIRE(!key.stop_requested(false, 30000) && key.armed());
    REQUIRE(!key.stop_requested(true, 40000));
    REQUIRE(!key.stop_requested(true, 5039999) && key.stop_requested(true, 5040000));
    std::printf("02 Monitor instances isolated; jog=%d,%d; power thresholds PASS\n", pose.yaw, pose.pitch);
}
