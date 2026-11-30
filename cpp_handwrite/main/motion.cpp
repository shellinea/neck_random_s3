#include "motion.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace neck {
namespace {
constexpr int min_ms = 400, yaw_mid = 175, yaw_fast = 220, pitch_mid = 70;
const char* motif_name(Motif m) {
    switch (m) {
    case Motif::Left: return "small_left_home";
    case Motif::Right: return "small_right_home";
    default: return "continuous_level_sweep";
    }
}
int speed(Tempo t) { return t == Tempo::Slow ? 125 : t == Tempo::Fast ? yaw_fast : yaw_mid; }
int ceil_time(int delta, int limit) { return (std::abs(delta) * 1875 + limit - 1) / limit; }

class PlanBuilder {
public:
    PlanBuilder(Pose from, const char* name) : cursor(constrain(from)) { action.name = name; }
    void add(Pose target, int ys) {
        target = constrain(target);
        if (target == cursor) return;
        if (action.count == action.legs.size()) std::abort();
        action.legs[action.count++] = plan_segment(cursor, target, ys);
        cursor = target;
    }
    void drop(int ys, bool sweep_middle) {
        if (cursor.pitch > pitch_middle) {
            add({cursor.yaw, pitch_middle}, ys);
            if (sweep_middle) {
                const int offset = cursor.yaw < yaw_center ? -raised : raised;
                add({yaw_center + offset, cursor.pitch}, yaw_mid);
                action.raised_mask |= 1U << action.count;
                add({yaw_center - offset, cursor.pitch}, yaw_mid);
            }
        }
        add({cursor.yaw, pitch_center}, ys);
    }
    Pose cursor;
    Action action;
};

Action flat(Pose from, Motif m, Tempo t, bool wide_high) {
    PlanBuilder plan(from, motif_name(m));
    const int ys = m == Motif::Full ? yaw_fast : speed(t);
    plan.drop(ys, true);
    if (m == Motif::Full) {
        const int offset = wide_high ? wide : -wide;
        plan.add({yaw_center + offset, pitch_center}, ys);
        plan.add({yaw_center - offset, pitch_center}, ys);
    } else {
        const int side = m == Motif::Left ? -1 : 1;
        if ((plan.cursor.yaw - yaw_center) * side < raised) {
            plan.add({yaw_center + side * raised, pitch_center}, ys);
            plan.action.pause_after = plan.action.count;
        }
        plan.add({yaw_center, pitch_center}, ys);
    }
    return plan.action;
}

void scale_grade(Action& a, Pose from, Motif m, Tempo grade) {
    for (std::size_t i = 0; i < a.count; ++i) {
        Segment& leg = a.legs[i];
        const bool horizontal = from.pitch == leg.target.pitch && from.yaw != leg.target.yaw;
        const bool raised_sweep = (a.raised_mask & (1U << i)) != 0;
        const bool flat_sweep = from.pitch == pitch_center && (m != Motif::Full || i + 1 == a.count);
        if (horizontal && (raised_sweep || flat_sweep)) {
            int ms = leg.duration_ms;
            if (grade == Tempo::Slow) ms = (ms * 130 + 99) / 100;
            if (grade == Tempo::Fast && (m != Motif::Full || raised_sweep)) ms = (ms * 75 + 99) / 100;
            leg.duration_ms = std::max(min_ms, ms);
        }
        from = leg.target;
    }
}
} // namespace

Segment plan_segment(Pose from, Pose target, int yaw_speed) {
    target = constrain(target);
    return {target, std::max({min_ms, ceil_time(target.yaw - from.yaw, yaw_speed),
                            ceil_time(target.pitch - from.pitch, pitch_mid)})};
}

Action recenter(Pose from) {
    PlanBuilder b(from, "manual_center");
    b.drop(yaw_mid, false);
    b.add({}, yaw_mid);
    return b.action;
}

Action recover_level(Pose from) {
    PlanBuilder b(from, "recover_auto_level");
    b.drop(yaw_mid, false);
    return b.action;
}

Action prepare_lift(Pose from, bool right, Tempo tempo) {
    PlanBuilder b(from, "lift_setup");
    const int ys = tempo == Tempo::Fast ? yaw_fast : yaw_mid;
    b.drop(ys, false);
    b.add({yaw_center + (right ? raised : -raised), pitch_center}, ys);
    return b.action;
}

Action manual_sweep(Pose from, Motif m, Tempo tempo, unsigned selected) {
    Action a = flat(from, m, selected && m != Motif::Full ? Tempo::Mid : tempo, from.yaw > yaw_center);
    if (selected) scale_grade(a, from, m, static_cast<Tempo>(selected - 1));
    return a;
}

Action scan_plan(Pose from, Motif m, Tempo tempo, bool wide_high) {
    if (from.pitch == pitch_center) {
        Action a = flat(from, m, Tempo::Mid, wide_high);
        scale_grade(a, from, m, tempo);
        return a;
    }
    PlanBuilder b(from, motif_name(m));
    const int pitch = b.cursor.pitch;
    if (m == Motif::Full) {
        const int offset = wide_high ? raised : -raised;
        b.add({yaw_center + offset, pitch}, yaw_mid);
        b.action.raised_mask |= 1U << b.action.count;
        b.add({yaw_center - offset, pitch}, yaw_mid);
    } else {
        constexpr int shoulder = 35, raised_speed = 110;
        const int side = m == Motif::Left ? -1 : 1;
        if ((b.cursor.yaw - yaw_center) * side < shoulder) {
            b.add({yaw_center + side * shoulder, pitch}, raised_speed);
            b.action.pause_after = b.action.count;
        }
        b.add({yaw_center, pitch}, raised_speed);
        b.action.raised_mask = (1U << b.action.count) - 1U;
    }
    scale_grade(b.action, constrain(from), m, tempo);
    return b.action;
}

Pose sample(Pose from, Segment s, float t) {
    if (t >= 1.0f) return s.target;
    t = std::clamp(t, 0.0f, 1.0f);
    const float e = t*t*t*(10.0f+t*(-15.0f+6.0f*t));
    return {from.yaw + static_cast<int>(std::lround((s.target.yaw - from.yaw) * e)),
            from.pitch + static_cast<int>(std::lround((s.target.pitch - from.pitch) * e))};
}

float brake_elapsed(float ms) {
    const float u = std::clamp(ms / 160.0f, 0.0f, 1.0f);
    return 160.0f * (u-u*u*u+0.5f*u*u*u*u);
}

LiftStages lift_stages(bool layered, bool park) {
    LiftStages s;
    if (layered) s.pitch[s.count++] = pitch_middle;
    s.pitch[s.count++] = pitch_top;
    if (park) {
        s.pitch[s.count++] = pitch_middle;
        s.pitch[s.count++] = pitch_center;
    }
    return s;
}

Tempo GradeBag::draw(std::uint32_t ticket) {
    if (!slots_) slots_ = 0xFU;
    constexpr Tempo grades[] = {Tempo::Slow, Tempo::Mid, Tempo::Mid, Tempo::Fast};
    unsigned available = 0;
    for (unsigned i = 0; i < 4; ++i) if (slots_ & (1U << i)) ++available;
    unsigned nth = ticket % available;
    for (unsigned i = 0; i < 4; ++i) {
        if (!(slots_ & (1U << i))) continue;
        if (nth-- == 0) {
            slots_ &= ~(1U << i);
            return grades[i];
        }
    }
    std::abort();
}

bool RouteBag::draw_layered(std::uint32_t ticket) {
    if (!slots_) slots_ = 3;
    const bool layered = slots_ == 2 || (slots_ == 3 && (ticket & 1));
    slots_ &= ~(layered ? 2U : 1U);
    return layered;
}

Motif ScanRhythm::draw(std::uint32_t ticket) {
    unsigned total = left_[0] + left_[1] + left_[2];
    if (!total) { left_ = {5, 5, 6}; total = 16; }
    const int skip = last_ >= 0 && total > left_[last_] ? last_ : -1;
    unsigned nth = ticket % (total - (skip >= 0 ? left_[skip] : 0));
    for (int i = 0; i < 3; ++i) {
        if (i == skip) continue;
        if (nth < left_[i]) {
            --left_[i];
            last_ = i;
            return static_cast<Motif>(i);
        }
        nth -= left_[i];
    }
    std::abort();
}

void ScanRhythm::face_nearest(Pose pose, bool entry) {
    if ((last_ < 0 || entry) && pose.yaw != yaw_center) high_ = pose.yaw > yaw_center;
}
} // namespace neck
