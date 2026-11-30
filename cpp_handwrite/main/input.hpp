#pragma once
#include "geometry.hpp"

namespace neck {
enum class Tempo { Slow, Mid, Fast };
const char* tempo_name(Tempo tempo);

enum class Command {
    None, Left, Right, Wide, LeftUp, RightUp, Center, Resume,
    JogLeft, JogRight, JogUp, JogDown, Pose
};
bool is_jog(Command command);

class Monitor {
public:
    bool feed(unsigned char byte);
    Command take_control();
    Command take();
    Command pending() const { return pending_; }
    bool hold_idle() const { return holding_ && pending_ == Command::None; }
    Tempo tempo() const { return tempo_; }
    unsigned hold_ms() const { return hold_ms_; }
    unsigned sweep_select() const { return sweep_select_; }
private:
    void request_manual(Command command);
    Command pending_ = Command::None;
    Tempo tempo_ = Tempo::Mid;
    unsigned hold_ms_ = 200, sweep_select_ = 0;
    bool holding_ = false;
};

class Jog {
public:
    bool receive(Pose& pose, Command direction, Micros now);
    bool tick(Pose& pose, Micros now);
    bool take_hold_report(Micros now);
private:
    bool apply(Pose& pose, Command direction, int step);
    Command direction_ = Command::None;
    Micros last_key_ = 0, lease_until_ = 0, next_step_ = 0;
    unsigned phase_ = 0;
    bool dirty_ = false;
};

class PowerKey {
public:
    bool stop_requested(bool pressed, Micros now);
    bool armed() const { return armed_; }
private:
    bool armed_ = false;
    Micros released_since_ = -1, pressed_since_ = -1;
};
} // namespace neck
