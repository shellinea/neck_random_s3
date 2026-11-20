"""Compile the calibrated planner and hardware-facing paths as native, stubbed C."""

import argparse
import ast
from collections import Counter
import ctypes as c
from pathlib import Path
import random
import re
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
YAW_CENTER, YAW_MIN, YAW_MAX = 1500, 970, 1730
PITCH_CENTER, PITCH_MIN, PITCH_MAX = 1800, 1600, 2080
SPEED_CAPS = ((125, 45), (175, 65), (220, 90))
HOLD_TIERS = (150, 650, 1500)


class Pose(c.Structure):
    _fields_ = [('yaw', c.c_int), ('pitch', c.c_int)]

    def values(self):
        return self.yaw, self.pitch


class Segment(c.Structure):
    _fields_ = [('to', Pose), ('path', c.c_int), ('bow_us', c.c_int), ('duration_ms', c.c_int)]


def stub_source():
    parsed = ast.parse((HERE / 'check_action_keys.py').read_text(encoding='utf-8'))
    prelude = next(ast.literal_eval(node.value) for node in parsed.body if isinstance(node, ast.Assign)
                   and isinstance(node.targets[0], ast.Name) and node.targets[0].id == 'prelude')
    prelude = prelude.replace('static int key_level;', 'static int key_level;\nstatic int64_t key_change_at=-1;')
    prelude = prelude.replace('return key_level;', 'return key_change_at>=0 && fake_now>=key_change_at ? !key_level : key_level;')
    prelude = prelude.replace('#define ledc_set_duty(...) 0', '')
    return prelude + r'''
#define ESP_LOGW(...) ((void)0)
#define LEDC_TIMER_14_BIT 14
#define LEDC_AUTO_CLK 1
#define GPIO_MODE_INPUT 0
#define GPIO_MODE_OUTPUT 1
#define GPIO_PULLUP_DISABLE 0
#define GPIO_PULLDOWN_DISABLE 0
#define GPIO_INTR_DISABLE 0
typedef struct { int speed_mode,duty_resolution,timer_num,freq_hz,clk_cfg; } ledc_timer_config_t;
typedef struct { int gpio_num,speed_mode,channel,timer_sel; uint32_t duty; } ledc_channel_config_t;
typedef struct { unsigned long long pin_bit_mask; int mode,pull_up_en,pull_down_en,intr_type; } gpio_config_t;
static uint32_t issued_duty[2];
static int gpio_level[32], pwm_stopped[2], timer_hz;
static int ledc_timer_config(ledc_timer_config_t *n) { timer_hz=n->freq_hz; return 0; }
static int ledc_channel_config(ledc_channel_config_t *n) { issued_duty[n->channel]=n->duty; pwm_stopped[n->channel]=0; return 0; }
static int ledc_set_duty(int mode,int ch,uint32_t duty) { issued_duty[ch]=duty; return 0; }
static int ledc_stop(int mode,int ch,int idle) { pwm_stopped[ch]=1; return 0; }
static int gpio_set_level(int n,int v) { gpio_level[n]=v; return 0; }
#define gpio_config(...) 0
#define gpio_set_direction(...) 0
#define gpio_hold_dis(...) 0
#define gpio_hold_en(...) 0
static int esp_reset_reason(void) { return 0; }
static uint32_t esp_random(void) { return 42; }
'''


WRAPPERS = r'''
__declspec(dllexport) void get_action(unsigned key,int yaw,int pitch,unsigned tempo,action_t *out) {
    *out=plan_action(key,(position_t){yaw,pitch},(tempo_t)tempo);
}
__declspec(dllexport) void get_point(int yaw,int pitch,const segment_t *s,float t,position_t *raw,position_t *sent) {
    *raw=sample_segment((position_t){yaw,pitch},*s,t);
    *sent=constrain(*raw);
}
__declspec(dllexport) int config_value(unsigned id) {
    const int values[]={YAW_MIN_US,YAW_CENTER_US,YAW_MAX_US,PITCH_MIN_US,PITCH_CENTER_US,PITCH_MAX_US,ACTION_COUNT};
    return values[id];
}
__declspec(dllexport) void clamp_pose(int yaw,int pitch,position_t *out) { *out=constrain((position_t){yaw,pitch}); }
__declspec(dllexport) unsigned choose_action(int yaw,int pitch,unsigned last,unsigned last_wide,unsigned since_pitch,uint32_t ticket) {
    return pick_auto_action((position_t){yaw,pitch},last,last_wide!=0,since_pitch,ticket);
}
__declspec(dllexport) unsigned choose_tempo(unsigned id,unsigned wide,uint32_t ticket) {
    return pick_auto_tempo(id,wide!=0,ticket);
}
__declspec(dllexport) unsigned choose_hold(unsigned id,uint32_t ticket) { return pick_hold_ms(id,ticket); }
__declspec(dllexport) unsigned planned_wide(int yaw,int pitch,const action_t *a) {
    return action_yaw_span((position_t){yaw,pitch},*a)>=350;
}
__declspec(dllexport) unsigned plan_has_pitch(unsigned id,int yaw,int pitch,const action_t *a) {
    return pitch_feature(id,(position_t){yaw,pitch},*a);
}
__declspec(dllexport) int center_pwm_test(void) {
    fake_now=0; key_level=1; key_change_at=-1;
    open_monitor();
    tx[0]='1'; tx[1]='8'; /* Commands typed while off must not execute after startup. */
    wait_for_start();
    if(fake_now!=3000000LL || shutdown_armed || tx[0] || tx[1]) return 1;
    start_pwm();
    if(!gpio_level[BOARD_POWER_PWM_PIN] || timer_hz!=50 || issued_duty[0]!=1229 || issued_duty[1]!=1475) return 2;
    key_level=0;
    if(!run_wait(600) || fake_now!=3600000LL || !shutdown_armed) return 3;
    key_level=1;
    if(stop_requested()) return 4;
    fake_now+=4999999LL;
    if(stop_requested()) return 5;
    fake_now++;
    if(!stop_requested()) return 6;
    output((position_t){1250,1900},0);
    if(issued_duty[0]==1229 || issued_duty[1]==1475) return 7;
    int64_t began=fake_now;
    key_change_at=began+2000000LL;
    home_and_standby();
    if(gpio_level[BOARD_POWER_PWM_PIN] || !pwm_stopped[0] || !pwm_stopped[1]) return 8;
    if(issued_duty[0]!=1229 || issued_duty[1]!=1475 || fake_now!=began+2030000LL) return 9;
    return 0;
}
__declspec(dllexport) int monitor_test(void) {
    monitor_t m={0};
    open_monitor();
    for(int i=1;i<=ACTION_COUNT;i++) {
        tx[i%2]='0'+i;
        poll_monitor(&m);
        if(m.pending!=i) return i;
    }
    m.pending=0;
    for(int i=0;i<3;i++) {
        static const char speeds[]={'s','m','f'}, holds[]={'q','w','e'};
        static const unsigned ms[]={150,650,1500};
        tx[0]=speeds[i]; tx[1]=holds[i]; poll_monitor(&m);
        if(m.pending || m.tempo!=i || m.hold_ms!=ms[i]) return 12+i;
    }
    key_level=0; key_change_at=-1; fake_now=0;
    position_t cur={1100,1800};
    segment_t wide=plan_action(1,cur,TEMPO_MID).seg[0];
    injection_at=1000000; injected='3';
    motion_result_t result=move_segment(&cur,wide,&m);
    if(result!=REPLACED || m.pending!=3 || fake_now!=1160000 || cur.yaw==1100 || cur.yaw==wide.to.yaw) return 9;
    segment_t next=plan_action(m.pending,cur,TEMPO_FAST).seg[0];
    position_t begin=sample_segment(cur,next,0);
    if(begin.yaw!=cur.yaw || begin.pitch!=cur.pitch) return 10;
    m.pending=0;
    if(move_segment(&cur,next,&m)!=FINISHED || !inside(cur)) return 11;
    return 0;
}
'''


def diamond_load(pos):
    y, p = pos.values()
    y_span = YAW_CENTER - YAW_MIN if y < YAW_CENTER else YAW_MAX - YAW_CENTER
    p_span = PITCH_CENTER - PITCH_MIN if p < PITCH_CENTER else PITCH_MAX - PITCH_CENTER
    return abs(y - YAW_CENTER) / y_span + abs(p - PITCH_CENTER) / p_span


def load_harness(source):
    capacity = int(re.search(r'segment_t seg\[(\d+)\]', source)[1])

    class Action(c.Structure):
        _fields_ = [('seg', Segment * capacity), ('count', c.c_uint), ('hold_ms', c.c_uint), ('name', c.c_char_p)]

    with tempfile.TemporaryDirectory(dir=HERE) as td:
        src, dll = Path(td) / 'calibration_host.c', Path(td) / 'calibration_host.dll'
        src.write_text(stub_source() + re.sub(r'^#include .*$', '', source, flags=re.M) + WRAPPERS, encoding='utf-8')
        clang = 'D:/Espressif/tools/esp-clang/16.0.1-fe4f10a809/esp-clang/bin/clang.exe'
        command = [clang, '--target=x86_64-pc-windows-msvc', '-O2', '-fno-builtin', '-nostdlib',
                   '-fuse-ld=lld', '-shared', '-Wl,/noentry', str(src), '-o', str(dll)]
        proc = subprocess.run(command, capture_output=True, text=True)
        if proc.returncode:
            print(f'host_clang_command={command!r} exit={proc.returncode} stdout={proc.stdout!r} stderr={proc.stderr!r}', flush=True)
        proc.check_returncode()
        lib = c.CDLL(str(dll))
        try:
            yield lib, Action
        finally:
            c.windll.kernel32.FreeLibrary(c.c_void_p(lib._handle))


def verify(lib, action_type, args):
    lib.get_action.argtypes = [c.c_uint, c.c_int, c.c_int, c.c_uint, c.POINTER(action_type)]
    lib.get_action.restype = None
    lib.get_point.argtypes = [c.c_int, c.c_int, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)]
    lib.get_point.restype = None
    lib.clamp_pose.argtypes = [c.c_int, c.c_int, c.POINTER(Pose)]
    lib.clamp_pose.restype = None
    lib.planned_wide.argtypes = [c.c_int, c.c_int, c.POINTER(action_type)]
    lib.plan_has_pitch.argtypes = [c.c_uint, c.c_int, c.c_int, c.POINTER(action_type)]
    assert tuple(lib.config_value(i) for i in range(7)) == (970, 1500, 1730, 1600, 1800, 2080, 8)
    assert (rc := lib.center_pwm_test()) == 0, f'power/center check {rc}'
    assert (rc := lib.monitor_test()) == 0, f'monitor/preemption check {rc}'
    sent, raw, plan = Pose(), Pose(), action_type()
    for test in ((950, 1800, 970, 1800), (1750, 1800, 1730, 1800),
                 (1500, 1580, 1500, 1600), (1500, 2100, 1500, 2080)):
        lib.clamp_pose(test[0], test[1], c.byref(sent))
        assert sent.values() == test[2:]
    rng = random.Random(args.seed)
    stats = Counter()
    worst = 0.0

    def check_plan(key, at, grade):
        nonlocal worst
        lib.get_action(key, *at.values(), grade, c.byref(plan))
        assert 1 <= plan.count <= len(plan.seg) and plan.name, (key, at.values(), plan.count)
        assert plan.count == (2 if key in (4, 8) else 1), (key, plan.count)
        yaws, pitches = [at.yaw], [at.pitch]
        for seg in plan.seg[:plan.count]:
            assert seg.duration_ms > 0
            previous = at.values()
            for i in range(25):
                lib.get_point(*at.values(), c.byref(seg), i / 24, c.byref(raw), c.byref(sent))
                actual = sent.values()
                worst = max(worst, diamond_load(sent))
                assert diamond_load(sent) <= 1.000001, (key, at.values(), i, actual)
                assert all(abs(x-y) <= 1 for x, y in zip(raw.values(), actual)), (key, at.values(), i, raw.values(), actual)
                for axis, (x, y) in enumerate(zip(previous, actual)):
                    rounded_cap = SPEED_CAPS[grade][axis] * seg.duration_ms / 24000 + 1.02
                    assert abs(x-y) <= rounded_cap, (key, grade, at.values(), i, actual, rounded_cap)
                previous = actual
                yaws.append(sent.yaw)
                pitches.append(sent.pitch)
            assert sent.values() == seg.to.values()
            at = Pose(*sent.values())
        return at, max(yaws) - min(yaws), max(pitches) - min(pitches)

    for grade in range(3):
        for key in range(1, 9):
            for at in (Pose(1500, 1800), Pose(1075, 1800), Pose(1690, 1800),
                       Pose(1420, 1700), Pose(1560, 1930)):
                check_plan(key, at, grade)

    # Verify the class-defining nod independently of the automatic selector.
    for grade in range(3):
        end, dy, dp = check_plan(4, Pose(1500, 1800), grade)
        assert dy == 0 and dp >= 65 and end.values() == (1500, 1800), (grade, dy, dp, end.values())
    scan_times = []
    for grade, (yaw_cap, _) in enumerate(SPEED_CAPS):
        lib.get_action(1, 1050, 1800, grade, c.byref(plan))
        wide = plan.seg[0]
        assert wide.to.pitch == 1800 and wide.to.yaw > YAW_CENTER
        assert wide.duration_ms == (1875 * abs(wide.to.yaw - 1050) + yaw_cap - 1) // yaw_cap
        scan_times.append(wide.duration_ms)
    assert scan_times[0] > scan_times[1] > scan_times[2]

    at = Pose(1500, 1800)
    last, last_wide, since_pitch = 0, False, 0
    for _ in range(args.moves):
        key = lib.choose_action(*at.values(), last, int(last_wide), since_pitch, rng.randrange(100))
        assert 1 <= key <= 8 and key != last, (key, last, at.values())
        lib.get_action(key, *at.values(), 1, c.byref(plan))
        wide = bool(lib.planned_wide(*at.values(), c.byref(plan)))
        feature = bool(lib.plan_has_pitch(key, *at.values(), c.byref(plan)))
        assert not (last_wide and wide), (at.values(), last, key)
        if not feature and (last_wide or since_pitch >= 2):
            eligible = []
            for alternate in (4, 5, 6, 7):
                if alternate != last:
                    lib.get_action(alternate, *at.values(), 1, c.byref(plan))
                    if lib.plan_has_pitch(alternate, *at.values(), c.byref(plan)):
                        eligible.append(alternate)
            assert not eligible, (at.values(), last, key, eligible)
        grade = lib.choose_tempo(key, int(wide), rng.randrange(100))
        hold = lib.choose_hold(key, rng.randrange(100))
        assert 0 <= grade <= 2 and (not (wide or key in (1, 3, 8)) or grade != 0), (key, grade, wide)
        assert hold in HOLD_TIERS, (key, hold)
        end, dy, dp = check_plan(key, at, grade)
        assert wide == (dy >= 350), (key, at.values(), dy, wide)
        at = end
        last, last_wide, since_pitch = key, wide, 0 if feature else min(since_pitch + 1, 10)
        stats[('key', key)] += 1
        stats[('speed', grade)] += 1
        stats[('hold', hold)] += 1
        stats['wide'] += dy >= 350
        stats['strong_pitch'] += dp >= 65
        stats['pitch_led'] += dp >= 65 and dy <= 225
        stats['pitch_feature'] += feature
        stats['explicit_center_end'] += key != 4 and at.values() == (YAW_CENTER, PITCH_CENTER)

    assert all(stats['key', key] for key in range(1, 9))
    assert all(stats['speed', speed] for speed in range(3))
    assert all(stats['hold', hold] for hold in HOLD_TIERS)
    assert stats['wide'] < args.moves / 2 and not stats['explicit_center_end']

    print(f'HOST C: {args.moves} calibrated plans; seed={args.seed:#x}; maximum sampled diamond load={worst:.3f}; all 8 actions x 3 speed caps PASS')
    print('HOST C: operational yaw=[970,1500,1730], pitch=[1600,1800,2080]; startup/return-center PWM, 3s power-on, 5s power-off, Monitor override and manual speed/hold keys PASS (stubs, no hardware)')
    print(f'HOST C: wide(>=350us yaw)={stats["wide"]}; strong pitch(>=65us)={stats["strong_pitch"]}; pitch-led={stats["pitch_led"]}; pitch features={stats["pitch_feature"]}; no consecutive wide / no forced center endpoints')
    print(f'HOST C: action counts={[stats["key", key] for key in range(1, 9)]}; '
          f'tempo counts={[stats["speed", speed] for speed in range(3)]}; '
          f'hold counts={[stats["hold", hold] for hold in HOLD_TIERS]} for {HOLD_TIERS} ms')
    print(f'HOST C: identical horizontal manual sweep duration slow/mid/fast={scan_times} ms')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--seed', type=lambda value: int(value, 0), required=True)
    parser.add_argument('--moves', type=int, required=True)
    args = parser.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if 'NECK_CALIBRATED' not in source:
        subprocess.run([sys.executable, str(HERE / 'check_auto_demo.py'), str(args.source),
                        '--seed', hex(args.seed), '--moves', str(args.moves)], check=True)
        return
    for lib, action_type in load_harness(source):
        verify(lib, action_type, args)


if __name__ == '__main__':
    main()
