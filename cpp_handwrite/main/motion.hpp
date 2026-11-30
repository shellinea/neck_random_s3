#pragma once
#include "input.hpp"
#include <array>
#include <cstddef>

namespace neck {
struct Segment { Pose target; int duration_ms; };
struct Action {
    std::array<Segment, 9> legs{};
    std::size_t count = 0;
    std::size_t pause_after = 0;
    unsigned raised_mask = 0;
    const char* name = "none";
};
enum class Motif { Left, Right, Full };
Segment plan_segment(Pose from, Pose target, int yaw_speed);
Action recenter(Pose from);
Action recover_level(Pose from);
Action prepare_lift(Pose from, bool right, Tempo tempo);
Action manual_sweep(Pose from, Motif shape, Tempo tempo, unsigned selected);
Action scan_plan(Pose from, Motif shape, Tempo tempo, bool wide_high);
Pose sample(Pose from, Segment s, float t);
float brake_elapsed(float ms);

struct LiftStages {
    std::array<int, 4> pitch{};
    std::size_t count = 0;
};
LiftStages lift_stages(bool layered, bool park);

class GradeBag {
public:
    Tempo draw(std::uint32_t ticket);
private:
    unsigned slots_ = 0;
};

class RouteBag {
public:
    bool draw_layered(std::uint32_t ticket);
private:
    unsigned slots_ = 0;
};

class ScanRhythm {
public:
    Motif draw(std::uint32_t ticket);
    Tempo draw_grade(std::uint32_t ticket) { return grades_.draw(ticket); }
    void face_nearest(Pose pose, bool entry);
    void completed(Motif shape) { if (shape == Motif::Full) high_ = !high_; }
    bool starts_high() const { return high_; }
private:
    std::array<unsigned, 3> left_{};
    int last_ = -1;
    bool high_ = false;
    GradeBag grades_;
};
constexpr bool switch_layer(std::uint32_t t) { return t % 100U < 10U; }
} // namespace neck
