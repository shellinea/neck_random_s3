#include "board_io.h"
#include "runner.hpp"
#include "serial_input.hpp"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace neck {
namespace {
constexpr auto tag = "NECK_MOTIFS";
Micros now() { return esp_timer_get_time(); }
void pause_ms(unsigned ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

class BoardOutput final : public Output {
public:
    void write(Pose pose, bool report) override {
        pose = constrain(pose);
        board_write_us(pose.yaw, pose.pitch, report);
    }
};

struct Session {
    Pose pose;
    Monitor monitor;
    Jog jog;
    ScanRhythm flat;
    std::array<ScanRhythm, 2> upper;
    RouteBag ascent;
    bool next_right = false;
};

class NeckApp {
public:
    NeckApp(Output& out, SerialInput& serial) : out_(out), serial_(serial) {}
    [[noreturn]] void run();
private:
    void poll(Monitor* monitor);
    bool stop();
    void wait_for_wake();
    bool boot_settle();
    void park(Pose pose);
    Result move(Pose& pose, Segment leg, Monitor* monitor);
    Result dwell(unsigned ms, Monitor& monitor);
    Result play(Pose& pose, const Action& action, Monitor& monitor);
    Result scan(Pose& pose, ScanRhythm& rhythm, Monitor& monitor, unsigned grade, bool entry);
    Result lift(Pose& pose, bool right, Tempo tempo, bool layered, bool park,
                std::array<ScanRhythm, 2>& rhythms, Monitor& monitor, unsigned grade);
    Result auto_step(Session& s);
    Result step(Session& s);
    Output& out_;
    SerialInput& serial_;
    PowerKey power_;
};

void NeckApp::poll(Monitor* monitor) {
    unsigned char data[32];
    const auto count = serial_.read(data, sizeof data);
    if (!monitor) return;
    bool changed = false;
    for (std::size_t i = 0; i < count; ++i) if (monitor->feed(data[i])) changed = true;
    if (changed) {
        const unsigned selected = monitor->sweep_select();
        ESP_LOGI(tag, "manual speed=%s hold_ms=%u sweep=%s", tempo_name(monitor->tempo()), monitor->hold_ms(),
                 selected ? tempo_name(static_cast<Tempo>(selected - 1)) : "legacy");
    }
}

bool NeckApp::stop() {
    const Micros t = now();
    const bool was_armed = power_.armed();
    const bool stop_now = power_.stop_requested(board_key_pressed(), t);
    if (!was_armed && power_.armed()) ESP_LOGI(tag, "KEY release confirmed; hold5s shutdown armed");
    return stop_now;
}

void NeckApp::wait_for_wake() {
    ESP_LOGI(tag, "STANDBY: GPIO11=0 PWM OFF; GPIO21 held HIGH; hold GPIO12 for3s");
    Micros started = -1, next_log = 0;
    int last = -1;
    for (;;) {
        poll(nullptr);
        const Micros t = now();
        const bool pressed = board_key_pressed();
        if (!pressed) started = -1;
        else if (started < 0) started = t;
        if (pressed != last || t >= next_log) {
            ESP_LOGI(tag, "KEY standby GPIO12=%d held_ms=%lld", static_cast<int>(pressed),
                     static_cast<long long>(started < 0 ? 0 : (t - started) / 1000));
            last = pressed;
            next_log = t + 1000000;
        }
        if (pressed && t - started >= 3000000) {
            power_ = {};
            ESP_LOGI(tag, "KEY hold3s accepted; starting PWM (no release gate)");
            return;
        }
        pause_ms(10);
    }
}

bool NeckApp::boot_settle() {
    const Micros deadline = now() + 600000;
    for (;;) {
        if (stop()) return false;
        poll(nullptr);
        if (now() >= deadline) return true;
        pause_ms(10);
    }
}

Result NeckApp::move(Pose& pose, Segment leg, Monitor* monitor) {
    SegmentRun run(pose, leg, now());
    auto wake = xTaskGetTickCount();
    for (;;) {
        if (monitor && stop()) return Result::Shutdown;
        poll(monitor);
        const auto tick = run.tick(now(), monitor && monitor->pending() != Command::None);
        pose = tick.pose;
        out_.write(pose, tick.report);
        if (tick.done) return tick.result;
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(update_ms));
    }
}

Result NeckApp::dwell(unsigned ms, Monitor& monitor) {
    const Micros deadline = now() + ms * 1000;
    while (now() < deadline) {
        if (stop()) return Result::Shutdown;
        poll(&monitor);
        if (monitor.pending() != Command::None) return Result::Replaced;
        pause_ms(10);
    }
    return Result::Finished;
}

Result NeckApp::play(Pose& pose, const Action& action, Monitor& monitor) {
    for (std::size_t i = 0; i < action.count; ++i) {
        const auto leg = action.legs[i];
        ESP_LOGI(tag, "segment=%u target=%d,%d duration_ms=%d", static_cast<unsigned>(i + 1),
                 leg.target.yaw, leg.target.pitch, leg.duration_ms);
        auto result = move(pose, leg, &monitor);
        if (result != Result::Finished) return result;
        if (i + 1 == action.pause_after) {
            result = dwell(150, monitor);
            if (result != Result::Finished) return result;
        }
    }
    return Result::Finished;
}

Result NeckApp::scan(Pose& pose, ScanRhythm& rhythm, Monitor& monitor, unsigned grade, bool entry) {
    auto preview = rhythm;
    preview.face_nearest(pose, entry);
    const Motif motif = entry ? Motif::Full : preview.draw(esp_random());
    const auto tempo = grade ? static_cast<Tempo>(grade - 1) : preview.draw_grade(esp_random());
    const auto plan = scan_plan(pose, motif, tempo, preview.starts_high());
    ESP_LOGI(tag, "SCAN pitch=%d motif=%s grade=%s", pose.pitch, plan.name, tempo_name(tempo));
    const auto result = play(pose, plan, monitor);
    if (result == Result::Finished) {
        preview.completed(motif);
        rhythm = preview;
    }
    return result;
}

Result NeckApp::lift(Pose& pose, bool right, Tempo tempo, bool layered, bool should_park,
                     std::array<ScanRhythm, 2>& rhythms, Monitor& monitor, unsigned grade) {
    auto result = play(pose, prepare_lift(pose, right, tempo), monitor);
    if (result != Result::Finished) return result;
    const auto stages = lift_stages(layered, should_park);
    for (std::size_t i = 0; i < stages.count; ++i) {
        const int pitch = stages.pitch[i];
        ESP_LOGI(tag, "TIER pitch=%d", pitch);
        result = move(pose, plan_segment(pose, {pose.yaw, pitch}, tempo == Tempo::Fast ? 220 : 175), &monitor);
        if (result != Result::Finished) return result;
        if (pitch == pitch_center) continue;
        bool entry = true;
        do {
            result = scan(pose, rhythms[pitch == pitch_top ? 1 : 0], monitor, grade, entry);
            if (result != Result::Finished) return result;
            entry = false;
        } while (!switch_layer(esp_random()));
    }
    return Result::Finished;
}

Result NeckApp::auto_step(Session& s) {
    auto result = scan(s.pose, s.flat, s.monitor, 0, false);
    if (result != Result::Finished || !switch_layer(esp_random())) return result;
    auto route = s.ascent;
    const bool layered = route.draw_layered(esp_random());
    auto rhythms = s.upper;
    const auto tempo = esp_random() & 1U ? Tempo::Fast : Tempo::Mid;
    ESP_LOGI(tag, "AUTO LIFT side=%u layered=%d", s.next_right ? 5U : 4U, static_cast<int>(layered));
    result = lift(s.pose, s.next_right, tempo, layered, true, rhythms, s.monitor, 0);
    if (result == Result::Finished) {
        s.ascent = route;
        s.upper = rhythms;
        s.next_right = !s.next_right;
    }
    return result;
}

Result NeckApp::step(Session& s) {
    if (stop()) return Result::Shutdown;
    poll(&s.monitor);
    const auto control = s.monitor.take_control();
    if (control == Command::Resume) {
        s.jog = {};
        ESP_LOGI(tag, "AUTO RESUMED");
        return Result::Finished;
    }
    const auto t = now();
    const auto pending = s.monitor.pending();
    if (pending == Command::Pose) {
        s.monitor.take();
        s.jog = {};
        ESP_LOGI(tag, "POSE yaw=%d pitch=%d us", s.pose.yaw, s.pose.pitch);
        return Result::Finished;
    }
    if (is_jog(pending) && s.jog.receive(s.pose, s.monitor.take(), t)) out_.write(s.pose, false);
    const bool center = control == Command::Center;
    if (!center && s.monitor.hold_idle()) {
        if (s.jog.tick(s.pose, t)) out_.write(s.pose, false);
        if (s.jog.take_hold_report(t)) ESP_LOGI(tag, "JOG HOLD yaw=%d pitch=%d us", s.pose.yaw, s.pose.pitch);
        pause_ms(10);
        return Result::Finished;
    }
    s.jog = {};
    const auto command = s.monitor.take();
    if (center || (command == Command::None && s.pose.pitch > pitch_center)) {
        const auto result = play(s.pose, center ? recenter(s.pose) : recover_level(s.pose), s.monitor);
        if (center && result == Result::Finished)
            ESP_LOGI(tag, "TEST READY: centered at %d,%d", s.pose.yaw, s.pose.pitch);
        return result;
    }
    if (command == Command::None) return auto_step(s);
    if (command == Command::LeftUp || command == Command::RightUp) {
        std::array<ScanRhythm, 2> rhythms{};
        return lift(s.pose, command == Command::RightUp, s.monitor.tempo(), true, false,
                    rhythms, s.monitor, s.monitor.sweep_select());
    }
    const auto motif = command == Command::Left ? Motif::Left : command == Command::Right ? Motif::Right : Motif::Full;
    return play(s.pose, manual_sweep(s.pose, motif, s.monitor.tempo(), s.monitor.sweep_select()), s.monitor);
}

void NeckApp::park(Pose pose) {
    const auto action = recenter(pose);
    for (std::size_t i = 0; i < action.count; ++i) move(pose, action.legs[i], nullptr);
    ESP_LOGW(tag, "KEY hold5s: action mode stopped; center command=%d,%d; settle_ms=1500", pose.yaw, pose.pitch);
    pause_ms(1500);
    board_stop_pwm();
    Micros released = -1;
    for (;;) {
        const auto t = now();
        if (board_key_pressed()) released = -1;
        else {
            if (released < 0) released = t;
            if (t - released >= 30000) return;
        }
        pause_ms(10);
    }
}

[[noreturn]] void NeckApp::run() {
    bool first = true;
    for (;;) {
        if (!first) wait_for_wake();
        first = false;
        board_start_pwm(yaw_center, pitch_center);
        Session s{};
        out_.write(s.pose, true);
        const bool running = boot_settle();
        s.next_right = (esp_random() & 1U) == 0;
        if (running) ESP_LOGI(tag, "AUTO READY: 0 center | hold 1/2/3/4 jog | p pose | l/r/b/u/i actions | 5/6/7 sweep grade | a auto");
        if (running) for (;;) {
            const auto result = step(s);
            if (result == Result::Shutdown) break;
            if (result == Result::Replaced) ESP_LOGI(tag, "motion interrupted at %d,%d", s.pose.yaw, s.pose.pitch);
        }
        park(s.pose);
    }
}
} // namespace
} // namespace neck

extern "C" void app_main() {
    ESP_LOGW("NECK_MOTIFS", "KEY_MODE3s/5s reset_reason=%d yaw=1340..1660 pitch=1800..1960 center=1500,1800",
             static_cast<int>(esp_reset_reason()));
    board_init();
    static neck::SerialInput serial;
    serial.start();
    neck::BoardOutput output;
    neck::NeckApp(output, serial).run();
}
