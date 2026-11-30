#include "runner.hpp"
#include <cstdio>

class Recorder final : public neck::Output {
public:
    void write(neck::Pose pose, bool report) override { last = pose; reported = report; ++writes; }
    neck::Pose last;
    int writes = 0;
    bool reported = false;
};

static neck::Result simulate(neck::Output& sink, bool replace) {
    using namespace neck;
    SegmentRun run({}, {{1510,1800}, 400}, 0);
    for (Micros t = 0;; t += 20000) {
        const auto tick = run.tick(t, replace && t >= 100000);
        sink.write(tick.pose, tick.report);
        if (tick.done) return tick.result;
    }
}

int main() {
    using namespace neck;
    Recorder original, interrupted;
    if (simulate(original, false) != Result::Finished || original.last.yaw != 1510 ||
        original.writes != 21 || !original.reported) return 1;
    if (simulate(interrupted, true) != Result::Replaced || interrupted.last.yaw != 1504 ||
        interrupted.writes != 14 || interrupted.reported) return 2;
    std::puts("04 virtual Output: 400ms finishes at 1510; 260ms replacement stops at 1504 PASS");
}
