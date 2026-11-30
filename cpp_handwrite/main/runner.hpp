#pragma once
#include "motion.hpp"

namespace neck {
enum class Result { Finished, Replaced, Shutdown };

class Output {
public:
    virtual ~Output() = default;
    virtual void write(Pose pose, bool report) = 0;
};

// Sampler for one timed segment. Caller owns the task, clock and actuator.
class SegmentRun {
public:
    SegmentRun(Pose from, Segment leg, Micros start) : from_(from), leg_(leg), start_(start) {}
    struct Tick { Pose pose; bool report; bool done; Result result; };
    Tick tick(Micros now, bool pending) {
        if (pending && brake_ < 0) brake_ = now;
        float elapsed = (now - start_) / 1000.0f;
        if (brake_ >= 0) elapsed = (brake_ - start_) / 1000.0f + brake_elapsed((now - brake_) / 1000.0f);
        const float phase = elapsed / leg_.duration_ms;
        const bool endpoint = phase >= 1.0f;
        const bool stopped = brake_ >= 0 && now - brake_ >= 160000;
        return {constrain(sample(from_, leg_, phase)), endpoint, endpoint || stopped,
                pending || (!endpoint && stopped) ? Result::Replaced : Result::Finished};
    }
private:
    Pose from_;
    Segment leg_;
    Micros start_;
    Micros brake_ = -1;
};
} // namespace neck
