#include "input.hpp"
#include <algorithm>
#include <cstdlib>
#include <utility>

namespace neck {
namespace {
constexpr Micros repeat_us = 150000, lease_us = 110000;
bool horizontal(Command c) { return c == Command::JogLeft || c == Command::JogRight; }

Pose step_pose(Pose from, Command c, int step) {
    Pose to = from;
    const int room = yaw_room(from.pitch);
    switch (c) {
    case Command::JogLeft:
        if (from.yaw > yaw_center - room) to.yaw = std::max(from.yaw - step, yaw_center - room);
        break;
    case Command::JogRight:
        if (from.yaw < yaw_center + room) to.yaw = std::min(from.yaw + step, yaw_center + room);
        break;
    case Command::JogUp: {
        const int offset = std::abs(from.yaw - yaw_center);
        const int limit = offset <= raised ? pitch_top :
            taper_top - (offset * (taper_top - pitch_center) + wide - 1) / wide;
        if (from.pitch < limit) to.pitch = std::min(from.pitch + step, limit);
        break;
    }
    case Command::JogDown:
        to.pitch = std::clamp(from.pitch - step, pitch_center, pitch_top);
        if (from.pitch > pitch_middle && to.pitch < pitch_middle) to.pitch = pitch_middle;
        break;
    default: break;
    }
    return constrain(to);
}
} // namespace

const char* tempo_name(Tempo t) {
    switch (t) {
    case Tempo::Slow: return "SLOW";
    case Tempo::Fast: return "FAST";
    default: return "MID";
    }
}

bool is_jog(Command c) { return c >= Command::JogLeft && c <= Command::JogDown; }

void Monitor::request_manual(Command command) {
    holding_ = true;
    pending_ = command;
}

bool Monitor::feed(unsigned char c) {
    if (c >= 'A' && c <= 'Z') c = static_cast<unsigned char>(c + ('a' - 'A'));
    switch (c) {
    case '0': pending_ = Command::Center; break;
    case 'a': if (holding_ || pending_ == Command::Center) pending_ = Command::Resume; break;
    case '1': request_manual(Command::JogLeft); break;
    case '2': request_manual(Command::JogRight); break;
    case '3': request_manual(Command::JogUp); break;
    case '4': request_manual(Command::JogDown); break;
    case '5': case '6': case '7': sweep_select_ = c - '5' + 1; return true;
    case 'p': request_manual(Command::Pose); break;
    case 'l': request_manual(Command::Left); break;
    case 'r': request_manual(Command::Right); break;
    case 'b': request_manual(Command::Wide); break;
    case 'u': request_manual(Command::LeftUp); break;
    case 'i': request_manual(Command::RightUp); break;
    case 's': tempo_ = Tempo::Slow; return true;
    case 'm': tempo_ = Tempo::Mid; return true;
    case 'f': tempo_ = Tempo::Fast; return true;
    case 'q': case 'w': hold_ms_ = 200; return true;
    case 'e': hold_ms_ = 850; return true;
    default: break;
    }
    return false;
}

Command Monitor::take() { return std::exchange(pending_, Command::None); }

Command Monitor::take_control() {
    if (pending_ != Command::Center && pending_ != Command::Resume) return Command::None;
    holding_ = pending_ == Command::Center;
    return take();
}

bool Jog::apply(Pose& pose, Command direction, int step) {
    const Pose next = step_pose(pose, direction, step);
    if (next == pose) return false;
    pose = next;
    dirty_ = true;
    return true;
}

bool Jog::receive(Pose& pose, Command direction, Micros now) {
    const bool repeated = direction_ == direction && now - last_key_ <= repeat_us;
    direction_ = direction;
    last_key_ = now;
    if (repeated) {
        lease_until_ = now + lease_us;
        return false;
    }
    lease_until_ = 0;
    next_step_ = now + update_ms * 1000;
    return apply(pose, direction, horizontal(direction) ? 4 : 3);
}

bool Jog::tick(Pose& pose, Micros now) {
    if (direction_ == Command::None || now >= lease_until_ || now < next_step_) return false;
    next_step_ = now + update_ms * 1000;
    return apply(pose, direction_, horizontal(direction_) ? 2 : 1 + (phase_++ & 1U));
}

bool Jog::take_hold_report(Micros now) {
    if (!dirty_ || now - last_key_ < repeat_us) return false;
    dirty_ = false;
    return true;
}

bool PowerKey::stop_requested(bool pressed, Micros now) {
    if (!armed_) {
        if (pressed) released_since_ = -1;
        else {
            if (released_since_ < 0) released_since_ = now;
            if (now - released_since_ >= 30000) armed_ = true;
        }
        return false;
    }
    if (!pressed) {
        pressed_since_ = -1;
        return false;
    }
    if (pressed_since_ < 0) pressed_since_ = now;
    return now - pressed_since_ >= 5000000;
}
} // namespace neck
