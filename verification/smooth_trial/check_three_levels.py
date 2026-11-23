"""Host-compile the neck firmware and validate the three pitch levels and auto routing."""

import argparse
from collections import Counter
import ctypes as c
from pathlib import Path
import random
import re
import runpy
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
CENTER = (1500, 1800)
SHOULDERS = (1445, 1555)
MIDDLE, TOP = 1900, 2000
QUOTA = (5, 5, 2, 4, 4)


WRAPPERS = r'''
__declspec(dllexport) int neck_limit(unsigned which) {
    const int limits[]={YAW_MIN_US,YAW_CENTER_US,YAW_MAX_US,PITCH_MIN_US,PITCH_CENTER_US,PITCH_MIDDLE_US,PITCH_MAX_US,ACTION_COUNT};
    return limits[which];
}
__declspec(dllexport) int room_for(int pitch) { return yaw_room_for_pitch(pitch); }
__declspec(dllexport) void bounded(int yaw,int pitch,position_t *out) { *out=constrain((position_t){yaw,pitch}); }
__declspec(dllexport) void sample(position_t from,const segment_t *seg,float t,position_t *raw,position_t *clamped) {
    *raw=sample_segment(from,*seg,t);
    *clamped=constrain(*raw);
}
__declspec(dllexport) void neck_plan(unsigned id,position_t from,unsigned tempo,unsigned layered,action_t *out) {
    *out=plan_action_kind(id,from,(tempo_t)tempo,layered!=0);
}
__declspec(dllexport) void neck_wide(position_t from,unsigned high,action_t *out) { *out=plan_wide(from,high!=0); }
__declspec(dllexport) void neck_manual(unsigned id,position_t from,unsigned tempo,action_t *out) {
    *out=plan_action(id,from,(tempo_t)tempo);
}
__declspec(dllexport) void neck_center(position_t from,action_t *out) { *out=plan_recenter(from); }
__declspec(dllexport) void neck_grade(action_t *a,unsigned id,position_t from,unsigned grade) { apply_sweep_grade(a,id,from,grade); }
static schedule_t schedule,schedule_saved;
static ascent_route_t route,route_saved;
static sweep_grade_t grade,grade_saved;
__declspec(dllexport) void neck_reset(void) { schedule=(schedule_t){0}; route=(ascent_route_t){0}; grade=(sweep_grade_t){0}; }
__declspec(dllexport) void neck_reserve(void) { schedule_saved=schedule; route_saved=route; grade_saved=grade; }
__declspec(dllexport) void neck_restore(void) { schedule=schedule_saved; route=route_saved; grade=grade_saved; }
__declspec(dllexport) unsigned neck_pick(position_t from,unsigned last,uint32_t ticket) { return next_motif(&schedule,from,last,ticket); }
__declspec(dllexport) unsigned neck_route(uint32_t ticket) { return draw_ascent_route(&route,ticket); }
__declspec(dllexport) unsigned neck_grade_draw(uint32_t ticket) { return draw_sweep_grade(&grade,ticket); }
__declspec(dllexport) unsigned neck_auto_tempo(unsigned id,uint32_t ticket) { return pick_auto_tempo(id,ticket); }
__declspec(dllexport) unsigned neck_auto_hold(unsigned id,uint32_t ticket) { return pick_hold_ms(id,ticket); }

__declspec(dllexport) unsigned native_controls(void) {
    monitor_t m={0};
    open_monitor();
    const char keys[]={'l','r','b','u','i'};
    for(unsigned i=0;i<5;i++) {
        monitor_byte(&m,keys[i]);
        if(m.pending!=i+1 || !m.hold_mode) return 1;
        m.pending=0;
    }
    for(unsigned i=0;i<3;i++) {
        if(!monitor_byte(&m,'5'+i) || m.sweep_select!=i+1 || m.pending) return 2;
    }
    monitor_byte(&m,'p'); if(m.pending!=MONITOR_POSE || !m.hold_mode) return 3;
    monitor_byte(&m,'0'); if(take_monitor_control(&m)!=MONITOR_CENTER || !monitor_hold_idle(&m)) return 4;
    monitor_byte(&m,'a'); if(take_monitor_control(&m)!=MONITOR_RESUME || monitor_hold_idle(&m)) return 5;
    position_t edge={1555,1901},to;
    to=jog_step(edge,MONITOR_JOG_DOWN,3);
    if(to.yaw!=1555 || to.pitch!=1900) return 6;
    to=jog_step(to,MONITOR_JOG_DOWN,3);
    if(to.yaw!=1555 || to.pitch!=1897) return 7;
    to=jog_step((position_t){1555,2000},MONITOR_JOG_DOWN,500);
    if(to.yaw!=1555 || to.pitch!=1900) return 8;
    to=jog_step(to,MONITOR_JOG_DOWN,500);
    if(to.yaw!=1555 || to.pitch!=1800) return 9;
    to=jog_step(to,MONITOR_JOG_DOWN,500);
    if(to.yaw!=1555 || to.pitch!=1800) return 10;
    return 0;
}
__declspec(dllexport) unsigned native_parking(void) {
    fake_now=0; key_level=1; key_change_at=-1;
    open_monitor(); wait_for_start();
    if(fake_now!=3000000LL || shutdown_armed) return 1;
    start_pwm();
    if(!gpio_level[BOARD_POWER_PWM_PIN] || timer_hz!=50 || issued_duty[0]!=1229 || issued_duty[1]!=1475) return 2;
    key_level=0;
    if(!run_wait(600) || !shutdown_armed) return 3;
    key_level=1; stop_requested(); fake_now+=5000000LL;
    if(!stop_requested()) return 4;
    position_t here={1555,2000}; output(here,0);
    watch_start_yaw=issued_duty[0];
    watch_enabled=1;
    key_change_at=fake_now+1000;
    home_and_standby(here);
    watch_enabled=0;
    if(issued_duty[0]!=1229 || issued_duty[1]!=1475 || gpio_level[BOARD_POWER_PWM_PIN] || !pwm_stopped[0] || !pwm_stopped[1]) return 5;
    if(!watch_middle || watch_early_yaw || watch_outside) return 6;
    return 0;
}
'''


def native_lib(source):
    helpers = runpy.run_path(str(HERE / 'check_recalibration.py'))
    Pose, Segment = helpers['Pose'], helpers['Segment']
    count = int(re.search(r'segment_t\s+seg\[(\d+)\]', source)[1])

    class Action(c.Structure):
        _fields_ = [('seg', Segment * count), ('count', c.c_uint), ('hold_ms', c.c_uint), ('raised_sweep_mask', c.c_uint),
                    ('name', c.c_char_p), ('pause_after_segment', c.c_uint)]

    stubs = helpers['stub_source']() + r'''
typedef unsigned char uint8_t;
/* The no-CRT host link still emits a memcpy for large C action structs. */
void *memcpy(void *dst,const void *src,unsigned long long n) {
    volatile unsigned char *out=dst;
    const volatile unsigned char *in=src;
    for(unsigned long long i=0;i<n;i++) out[i]=in[i];
    return dst;
}
'''
    stubs = stubs.replace('static uint32_t issued_duty[2];', 'static uint32_t issued_duty[2];\n'
                          'static unsigned watch_enabled, watch_start_yaw, watch_middle, watch_early_yaw, watch_outside;')
    stubs = stubs.replace('issued_duty[ch]=duty; return 0;', '''issued_duty[ch]=duty;
        if(watch_enabled && ch==1) {
            if(duty==1556) watch_middle++;
            if(duty>1475 && issued_duty[0]!=watch_start_yaw) watch_early_yaw++;
            if(duty<1475 || duty>1638) watch_outside++;
        }
        return 0;''')
    with tempfile.TemporaryDirectory(dir=HERE) as temp:
        path, dll = Path(temp) / 'three_levels.c', Path(temp) / 'three_levels.dll'
        path.write_text(stubs + re.sub(r'^#include .*$', '', source, flags=re.M) + WRAPPERS, encoding='utf-8')
        clang = 'D:/Espressif/tools/esp-clang/16.0.1-fe4f10a809/esp-clang/bin/clang.exe'
        cmd = [clang, '--target=x86_64-pc-windows-msvc', '-O2', '-fno-builtin', '-nostdlib',
               '-fuse-ld=lld', '-shared', '-Wl,/noentry', str(path), '-o', str(dll)]
        result = subprocess.run(cmd, capture_output=True, text=True)
        if result.returncode:
            print(f'host_clang_command={cmd!r} exit={result.returncode} stdout={result.stdout!r} stderr={result.stderr!r}', flush=True)
        result.check_returncode()
        lib = c.CDLL(str(dll))
        try:
            yield lib, Action, Pose, Segment
        finally:
            c.windll.kernel32.FreeLibrary(c.c_void_p(lib._handle))


def verify(lib, Action, Pose, Segment, args, source):
    lib.bounded.argtypes = [c.c_int, c.c_int, c.POINTER(Pose)]
    lib.sample.argtypes = [Pose, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)]
    lib.neck_plan.argtypes = [c.c_uint, Pose, c.c_uint, c.c_uint, c.POINTER(Action)]
    lib.neck_wide.argtypes = [Pose, c.c_uint, c.POINTER(Action)]
    lib.neck_manual.argtypes = [c.c_uint, Pose, c.c_uint, c.POINTER(Action)]
    lib.neck_center.argtypes = [Pose, c.POINTER(Action)]
    lib.neck_grade.argtypes = [c.POINTER(Action), c.c_uint, Pose, c.c_uint]
    lib.neck_pick.argtypes = [Pose, c.c_uint, c.c_uint32]
    lib.neck_route.argtypes = [c.c_uint32]
    lib.neck_grade_draw.argtypes = [c.c_uint32]
    for name in ('bounded', 'sample', 'neck_plan', 'neck_wide', 'neck_manual', 'neck_center', 'neck_grade'):
        getattr(lib, name).restype = None
    assert tuple(lib.neck_limit(i) for i in range(8)) == (1340, 1500, 1660, 1800, 1800, 1900, 2000, 5)
    assert [lib.room_for(p) for p in (1800, 1850, 1860, 1900, 2000)] == [160, 80, 64, 55, 55]
    assert (rc := lib.native_controls()) == 0, f'manual control {rc}'
    assert (rc := lib.native_parking()) == 0, f'latched shutdown PWM trajectory {rc}'
    raw, sent = Pose(), Pose()
    for pitch, left, right in ((0, 1340, 1660), (1799, 1340, 1660), (1800, 1340, 1660),
                               (1900, 1445, 1555), (2000, 1445, 1555), (2100, 1445, 1555)):
        for yaw, expected in ((1000, left), (2000, right)):
            lib.bounded(yaw, pitch, c.byref(sent))
            assert sent.values() == (expected, min(TOP, max(pitch, CENTER[1]))), (yaw, pitch, sent.values())

    def plan(id_, origin, layered=0, manual=False, high_at_center=None):
        out = Action()
        if manual:
            lib.neck_manual(id_, Pose(*origin), 1, c.byref(out))
        elif id_ == 3 and high_at_center is not None:
            lib.neck_wide(Pose(*origin), high_at_center, c.byref(out))
        else:
            lib.neck_plan(id_, Pose(*origin), 1, layered, c.byref(out))
        return out

    def waypoints(action):
        return [leg.to.values() for leg in action.seg[:action.count]]

    def sweep_levels(origin, action):
        levels = []
        for i, leg in enumerate(action.seg[:action.count]):
            end = leg.to.values()
            if action.raised_sweep_mask & (1 << i):
                assert origin[1] == end[1] and origin[1] in (MIDDLE, TOP)
                assert {origin[0], end[0]} == set(SHOULDERS)
                levels.append(origin[1])
            origin = end
        return levels

    def check_path(origin, action):
        assert action.count <= len(action.seg) and action.name
        assert not action.raised_sweep_mask >> action.count, (origin, action.raised_sweep_mask, action.count)
        for i, leg in enumerate(action.seg[:action.count]):
            end = leg.to.values()
            assert leg.duration_ms >= 400 and (origin[0] == end[0] or origin[1] == end[1]), (origin, end)
            for t in (0, 0.05, 0.15, 0.35, 0.49, 0.5, 0.51, 0.65, 0.85, 0.95, 1):
                lib.sample(Pose(*origin), c.byref(leg), t, c.byref(raw), c.byref(sent))
                assert raw.values() == sent.values(), (origin, end, t, raw.values(), sent.values())
                y, p = sent.values()
                assert 1800 <= p <= TOP and abs(y-1500) <= max(55, max(0, 1900-p)*160//100), (origin, end, y, p)
                if origin[1] == end[1]:
                    assert p == origin[1], (origin, end, p)
                else:
                    assert y == origin[0], (origin, end, y)
                if action.raised_sweep_mask & (1 << i) and t in (0.49, 0.51):
                    assert y != 1500, (origin, end, t, y)
            origin = end
        return origin

    for id_, left, right in ((4, 1445, 1555), (5, 1555, 1445)):
        direct = plan(id_, CENTER)
        layered = plan(id_, CENTER, 1)
        dim = [(left, 1800), (left, TOP), (right, TOP)]
        tiers = [(left, 1800), (left, MIDDLE), (right, MIDDLE), (right, TOP), (left, TOP)]
        assert waypoints(direct) == dim and waypoints(layered) == tiers
        assert waypoints(plan(id_, CENTER, manual=True)) == tiers
        for routed, levels, spec in ((direct, [TOP], dim), (layered, [MIDDLE, TOP], tiers)):
            assert not routed.pause_after_segment and not routed.hold_ms
            assert sweep_levels(CENTER, routed) == levels
            check_path(CENTER, routed)
            for grade, duration in enumerate((1533, 1179, 885)):
                fresh = plan(id_, CENTER, routed.count == 5)
                before_ms = [leg.duration_ms for leg in fresh.seg[:fresh.count]]
                lib.neck_grade(c.byref(fresh), id_, Pose(*CENTER), grade)
                assert waypoints(fresh) == spec
                for i, leg in enumerate(fresh.seg[:fresh.count]):
                    assert leg.duration_ms == (duration if fresh.raised_sweep_mask & (1 << i) else before_ms[i])
                check_path(CENTER, fresh)
    for start, end in ((1555, 1445), (1445, 1555)):
        origin = (start, TOP)
        for id_ in range(1, 6):
            descent = plan(id_, origin, 1)
            assert waypoints(descent)[:3] == [(start, MIDDLE), (end, MIDDLE), (end, 1800)]
            assert sweep_levels(origin, descent)[0] == MIDDLE
            check_path(origin, descent)
        parked = Action()
        lib.neck_center(Pose(*origin), c.byref(parked))
        assert waypoints(parked) == [(start, MIDDLE), (start, 1800), CENTER]
        assert not parked.raised_sweep_mask and not parked.pause_after_segment
        check_path(origin, parked)

    rng = random.Random(args.seed)
    last, wide_high, at = 0, 0, CENTER
    completed, ascent, speeds, holds = [], [], [], Counter()
    reservations = 0
    lib.neck_reset()
    for i in range(args.moves):
        tickets = [rng.getrandbits(32) for _ in range(5)]

        def pick():
            chosen = lib.neck_pick(Pose(*at), last, tickets[0])
            layered = lib.neck_route(tickets[1]) if chosen >= 4 else 0
            return chosen, layered, lib.neck_grade_draw(tickets[2])

        if i % 127 == 7:
            lib.neck_reserve()
            retry = pick()
            lib.neck_restore()
            reservations += 1
        id_, layered, grade = pick()
        if i % 127 == 7:
            assert (id_, layered, grade) == retry
        assert 1 <= id_ <= 5 and 0 <= grade <= 2
        tempo = lib.neck_auto_tempo(id_, tickets[3])
        action = Action()
        if id_ == 3:
            lib.neck_wide(Pose(*at), wide_high, c.byref(action))
        else:
            lib.neck_plan(id_, Pose(*at), tempo, layered, c.byref(action))
        lib.neck_grade(c.byref(action), id_, Pose(*at), grade)
        runtime_hold = lib.neck_auto_hold(id_, tickets[4])
        if id_ >= 4:
            ascent.append(layered)
            assert runtime_hold in (200, 850)
            assert sweep_levels(at, action) == ([MIDDLE] if at[1] > MIDDLE else []) + ([MIDDLE, TOP] if layered else [TOP])
        else:
            assert runtime_hold == 0
        at = check_path(at, action)
        assert at[1] == (TOP if id_ >= 4 else 1800)
        if id_ == 3:
            wide_high = int(at[0] > CENTER[0])
        completed.append(id_)
        speeds.append(grade)
        holds[runtime_hold] += 1
        last = id_
    assert all(tuple(completed[i:i+20].count(j) for j in range(1, 6)) == QUOTA for i in range(0, len(completed)-19, 20))
    assert all(ascent[i]+ascent[i+1] == 1 for i in range(0, len(ascent)-1, 2))
    assert all(sorted(speeds[i:i+4]) == [0, 1, 1, 2] for i in range(0, len(speeds)-3, 4))
    assert 'ascent_routes=route_reserved;' in source
    print('HOST C: pitch 1800/1900/2000; upper yaw lane 1445..1555; fixed-height sweep/no midpoint stop, no downward clipping or yaw-induced pitch change PASS')
    print('HOST C: direct 1800->2000, layered 1800->1900->2000, both upper sweeps keep grades 1533/1179/885ms; staged descent swept in regular motifs, 0 parks at fixed yaw through 1900/1800 before yaw center PASS')
    print(f'HOST C: {args.moves} seeded autos, quotas {[completed.count(j) for j in range(1,6)]}; direct/layered={ascent.count(0)}/{ascent.count(1)}, each completed pair one each; grade={list(map(speeds.count, range(3)))}; holds={[holds[t] for t in (0,200,850)]}; {reservations} restored reservations PASS')
    print('HOST C: native mocked PWM startup/shutdown staging, Monitor 0/a and 5/6/7, down jog exact 1900 crossing and 1800 floor PASS (stubs; no hardware)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--seed', type=lambda value: int(value, 0), required=True)
    parser.add_argument('--moves', type=int, required=True)
    args = parser.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if 'plan_action_kind(' not in source:
        subprocess.run([sys.executable, str(HERE / 'check_motifs.py'), str(args.source), '--seed', hex(args.seed),
                        '--moves', str(args.moves)], check=True)
        return
    assert args.moves >= 20
    for lib, action, pose, segment in native_lib(source):
        verify(lib, action, pose, segment, args, source)


if __name__ == '__main__':
    main()
