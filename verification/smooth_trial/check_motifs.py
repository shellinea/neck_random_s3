"""Compile and exercise the motif scheduler and emitted PWM with native C stubs."""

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
BASELINE_HARNESS = HERE / 'check_balanced.py'
SUPPORT_HARNESS = HERE / 'check_recalibration.py'
QUOTA = (5, 5, 2, 4, 4)


WRAPPERS = r'''
__declspec(dllexport) int motif_limit(unsigned which) {
    const int limits[]={YAW_MIN_US,YAW_CENTER_US,YAW_MAX_US,PITCH_MIN_US,PITCH_CENTER_US,PITCH_MAX_US,ACTION_COUNT};
    return limits[which];
}
__declspec(dllexport) void motif_get_point(int yaw,int pitch,const segment_t *s,float t,position_t *raw,position_t *bounded) {
    *raw=sample_segment((position_t){yaw,pitch},*s,t);
    *bounded=constrain(*raw);
}
__declspec(dllexport) void motif_clamp(int yaw,int pitch,position_t *bounded) {
    *bounded=constrain((position_t){yaw,pitch});
}
__declspec(dllexport) unsigned motif_pitch_output(int yaw,int pitch) {
    output((position_t){yaw,pitch},0);
    return issued_duty[1];
}
__declspec(dllexport) unsigned motif_fast_yaw(void) { return YAW_FAST_US_S; }
__declspec(dllexport) void motif_plan(unsigned id,int yaw,int pitch,unsigned tempo,action_t *out) {
    *out=plan_action(id,(position_t){yaw,pitch},(tempo_t)tempo);
}
__declspec(dllexport) void motif_auto_wide(int yaw,int pitch,unsigned high,action_t *out) {
    *out=plan_wide((position_t){yaw,pitch},high!=0);
}
static schedule_t motif_schedule,motif_saved_schedule;
__declspec(dllexport) void motif_schedule_reset(void) { motif_schedule=(schedule_t){0}; }
__declspec(dllexport) void motif_schedule_save(void) { motif_saved_schedule=motif_schedule; }
__declspec(dllexport) void motif_schedule_restore(void) { motif_schedule=motif_saved_schedule; }
__declspec(dllexport) unsigned motif_pick(int yaw,int pitch,unsigned last,uint32_t ticket) {
    return next_motif(&motif_schedule,(position_t){yaw,pitch},last,ticket);
}
__declspec(dllexport) unsigned motif_tempo(unsigned id,uint32_t ticket) { return pick_auto_tempo(id,ticket); }
__declspec(dllexport) unsigned motif_hold(unsigned id,uint32_t ticket) { return pick_hold_ms(id,ticket); }
__declspec(dllexport) unsigned motif_pause(void) { return SMALL_OUT_HOLD_MS; }
__declspec(dllexport) int motif_monitor(void) {
    monitor_t m={.hold_mode=true};
    if(!monitor_hold_idle(&m)) return 1;
    open_monitor();
    static const char motif_keys[]={'l','r','b','u','i'};
    for(unsigned id=1;id<=5;id++) {
        tx[id%2]=motif_keys[id-1];
        poll_monitor(&m);
        if(m.pending!=id || !m.hold_mode) return 2;
        m.pending=0;
    }
#ifdef HOST_MANUAL_SWEEP_SELECT
    for(unsigned k=0;k<3;k++) {
        if(!monitor_byte(&m,'5'+k) || m.sweep_select!=k+1 || m.pending) return 16;
    }
#else
    monitor_byte(&m,'5'); monitor_byte(&m,'6'); monitor_byte(&m,'7');
#endif
    monitor_byte(&m,'8');
    if(m.pending) return 3;
    monitor_byte(&m,'a');
    if(take_monitor_control(&m)!=MONITOR_RESUME || monitor_hold_idle(&m) || m.pending) return 4;
    key_level=0; key_change_at=-1; fake_now=0;
    min_test_pitch=~0U;
    position_t here={YAW_CENTER_US-SIDE_UP_YAW_US,SIDE_UP_PITCH_US};
    action_t raised=plan_action(5,here,TEMPO_MID);
    injection_at=1000000; injected='0';
    if(move_segment(&here,raised.seg[0],&m)!=REPLACED || m.pending!=MONITOR_CENTER || fake_now!=1160000) return 5;
    if(take_monitor_control(&m)!=MONITOR_CENTER || !monitor_hold_idle(&m)) return 6;
    action_t home=plan_recenter(here);
    for(unsigned i=0;i<home.count;i++) if(move_segment(&here,home.seg[i],&m)!=FINISHED) return 7;
    if(!monitor_hold_idle(&m) || here.yaw!=YAW_CENTER_US || here.pitch!=PITCH_CENTER_US) return 8;
    if(min_test_pitch!=1475U) return 9; /* The compiled PWM writes traversed the floor, but never passed it. */
    return 0;
}
__declspec(dllexport) int motif_jog_test(void) {
    monitor_t m={0};
    const unsigned commands[]={MONITOR_JOG_LEFT,MONITOR_JOG_RIGHT,MONITOR_JOG_UP,MONITOR_JOG_DOWN};
    for(unsigned i=0;i<4;i++) {
        monitor_byte(&m,'1'+i);
        if(m.pending!=commands[i] || take_monitor_control(&m)!=0 || !m.hold_mode) return 1;
        m.pending=0;  /* The real command loop consumes these separately from 0/a. */
    }
    monitor_byte(&m,'p');
    if(m.pending!=MONITOR_POSE || take_monitor_control(&m)!=0 || !m.hold_mode) return 2;
    jog_t j={0};
    int64_t t=1000000;
    position_t here={YAW_CENTER_US,PITCH_CENTER_US};
    if(!jog_receive(&j,&here,MONITOR_JOG_LEFT,t) || here.yaw!=YAW_CENTER_US-4 || here.pitch!=PITCH_CENTER_US) return 3;
    if(jog_tick(&j,&here,t+20000) || here.yaw!=YAW_CENTER_US-4) return 4;
    int64_t repeat=t+100000;
    jog_receive(&j,&here,MONITOR_JOG_LEFT,repeat);
    if(j.lease_until!=repeat+110000) return 5;
    int began=here.yaw;
    if(!jog_tick(&j,&here,repeat+20000) || here.yaw!=began-2 || here.pitch!=PITCH_CENTER_US) return 6;
    began=here.yaw;
    if(jog_tick(&j,&here,repeat+111000) || here.yaw!=began) return 7;

    j=(jog_t){0}; here=(position_t){YAW_CENTER_US,PITCH_CENTER_US};
    if(!jog_receive(&j,&here,MONITOR_JOG_UP,2000000) || here.yaw!=YAW_CENTER_US || here.pitch!=PITCH_CENTER_US+3) return 8;
    if(!jog_receive(&j,&here,MONITOR_JOG_DOWN,2100000) || here.yaw!=YAW_CENTER_US || here.pitch!=PITCH_CENTER_US) return 9;
    if(jog_receive(&j,&here,MONITOR_JOG_DOWN,3000000) || here.pitch!=PITCH_CENTER_US) return 10;
    position_t left=jog_step((position_t){YAW_CENTER_US,PITCH_CENTER_US},MONITOR_JOG_LEFT,1000);
    position_t right=jog_step((position_t){YAW_CENTER_US,PITCH_CENTER_US},MONITOR_JOG_RIGHT,1000);
    position_t up=jog_step((position_t){YAW_CENTER_US,PITCH_CENTER_US},MONITOR_JOG_UP,1000);
    position_t down=jog_step((position_t){YAW_CENTER_US,SIDE_UP_PITCH_US},MONITOR_JOG_DOWN,1000);
    const int jog_left=YAW_CENTER_US-WIDE_DEMO_YAW_US,jog_right=YAW_CENTER_US+WIDE_DEMO_YAW_US;
    if(left.yaw!=jog_left || right.yaw!=jog_right || left.pitch!=1800 || right.pitch!=1800) return 11;
    if(up.yaw!=YAW_CENTER_US || up.pitch!=PITCH_MAX_US || down.yaw!=YAW_CENTER_US || down.pitch!=1800) return 12;
    position_t upper_right=jog_step((position_t){YAW_CENTER_US,PITCH_MAX_US-50},MONITOR_JOG_RIGHT,1000);
    position_t right_up=jog_step((position_t){jog_right,PITCH_CENTER_US},MONITOR_JOG_UP,1000);
    position_t ur_bounded=constrain(upper_right),ru_bounded=constrain(right_up);
    if(upper_right.yaw!=ur_bounded.yaw || right_up.pitch!=ru_bounded.pitch || upper_right.pitch!=PITCH_MAX_US-50 || right_up.yaw!=jog_right) return 13;
    if(upper_right.yaw<=YAW_CENTER_US || upper_right.yaw>=jog_right || right_up.pitch<PITCH_CENTER_US || right_up.pitch>=PITCH_MAX_US) return 14;
    return 0;
}
'''


def load_harness(source):
    support = runpy.run_path(str(SUPPORT_HARNESS))
    Pose, Segment = support['Pose'], support['Segment']
    cap = int(re.search(r'segment_t seg\[(\d+)\]', source)[1])

    class Action(c.Structure):
        _fields_ = [('seg', Segment * cap), ('count', c.c_uint), ('hold_ms', c.c_uint), ('name', c.c_char_p),
                    ('pause_after_segment', c.c_uint)]

    native = support['stub_source']()
    if 'sweep_select' in source: native += '\n#define HOST_MANUAL_SWEEP_SELECT 1\n'
    native += '\ntypedef unsigned char uint8_t;\n'
    native = native.replace('static uint32_t issued_duty[2];',
                            'static uint32_t issued_duty[2];\nstatic uint32_t min_test_pitch=~0U;')
    native = native.replace('issued_duty[ch]=duty; return 0;',
                            'issued_duty[ch]=duty; if(ch==1 && duty<min_test_pitch) min_test_pitch=duty; return 0;')
    prior_wrappers = support['WRAPPERS']
    center_pwm = prior_wrappers[prior_wrappers.index('__declspec(dllexport) int center_pwm_test'):].split(
        '__declspec(dllexport) int monitor_test', 1)[0]
    center_pwm = center_pwm.replace('1229', '((YAW_CENTER_US*16384U+10000U)/20000U)')
    center_pwm = center_pwm.replace('(position_t){1250,1900}', '(position_t){YAW_CENTER_US-40,PITCH_CENTER_US+100}')
    grades = r"""
__declspec(dllexport) int tempo_grades_test(void) {
    sweep_grade_t b={0};
    for(unsigned k=0;k<5000;k++) {
        unsigned totals[3]={0};
        for(unsigned i=0;i<4;i++) totals[draw_sweep_grade(&b,k*271U+i*73U)]++;
        if(totals[0]!=1 || totals[1]!=2 || totals[2]!=1) return 1;
    }
    position_t c={YAW_CENTER_US,PITCH_CENTER_US};
    const int small[]={679,590,531}, raised[]={1356,1179,1062}, wide[]={3138,2728,2728};
    for(unsigned g=0;g<3;g++) {
        action_t a=plan_action(1,c,TEMPO_MID);
        apply_sweep_grade(&a,1,c,g);
        if(a.seg[0].duration_ms!=small[g] || a.seg[1].duration_ms!=small[g]) return 2;
        a=plan_wide(c,false);
        int prep=a.seg[0].duration_ms; apply_sweep_grade(&a,3,c,g);
        if(a.seg[0].duration_ms!=prep || a.seg[1].duration_ms!=wide[g]) return 3;
        a=plan_action(4,c,TEMPO_FAST);
        prep=a.seg[0].duration_ms; apply_sweep_grade(&a,4,c,g);
        if(a.seg[0].duration_ms!=prep || a.seg[1].duration_ms!=1608 || a.seg[2].duration_ms!=raised[g]) return 4;
        a=plan_action(5,(position_t){1445,1860},TEMPO_FAST);
        apply_sweep_grade(&a,5,(position_t){1445,1860},g);
        if(a.seg[0].duration_ms!=1608) return 5;
    }
    return 0;
}
""" if 'draw_sweep_grade(' in source else ''
    if 'ms*130+99' in source: grades = grades.replace('{679,590,531}', '{767,590,443}').replace('{1356,1179,1062}', '{1533,1179,885}').replace('{3138,2728,2728}', '{3547,2728,2728}')
    with tempfile.TemporaryDirectory(dir=HERE) as tmp:
        src, dll = Path(tmp) / 'motif_host.c', Path(tmp) / 'motif_host.dll'
        src.write_text(native + re.sub(r'^#include .*$', '', source, flags=re.M) + center_pwm + WRAPPERS + grades,
                       encoding='utf-8')
        clang = 'D:/Espressif/tools/esp-clang/16.0.1-fe4f10a809/esp-clang/bin/clang.exe'
        cmd = [clang, '--target=x86_64-pc-windows-msvc', '-O2', '-fno-builtin', '-nostdlib',
               '-fuse-ld=lld', '-shared', '-Wl,/noentry', str(src), '-o', str(dll)]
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
    lib.motif_get_point.argtypes = [c.c_int, c.c_int, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)]
    lib.motif_get_point.restype = None
    lib.motif_clamp.argtypes = [c.c_int, c.c_int, c.POINTER(Pose)]
    lib.motif_clamp.restype = None
    lib.motif_plan.argtypes = [c.c_uint, c.c_int, c.c_int, c.c_uint, c.POINTER(Action)]
    lib.motif_plan.restype = None
    lib.motif_auto_wide.argtypes = [c.c_int, c.c_int, c.c_uint, c.POINTER(Action)]
    lib.motif_auto_wide.restype = None
    lib.motif_pick.argtypes = [c.c_int, c.c_int, c.c_uint, c.c_uint32]
    lib.motif_tempo.argtypes = [c.c_uint, c.c_uint32]
    lib.motif_hold.argtypes = [c.c_uint, c.c_uint32]
    ymin, yc, ymax, pmin, pc, pmax, count = (lib.motif_limit(i) for i in range(7))
    assert yc in (1310, 1500), yc
    measured = pmax == 1900
    span, top, wide, small, side, lift = (160,1900,160,55,55,1860) if measured else (530,2080,360,140,160,1920)
    assert (ymin, ymax, pmin, pc, pmax, count) == (yc-span, yc+span, 1800, 1800, top, 5)
    center = (yc, pc)
    sweep_left, sweep_right = yc-wide, yc+wide
    upper_left, upper_right = yc-side, yc+side
    assert (rc := lib.center_pwm_test()) == 0, f'power/center check {rc}'
    assert (rc := lib.motif_monitor()) == 0, f'manual/interrupt/PWM test {rc}'
    assert (rc := lib.motif_jog_test()) == 0, f'manual jog/lease/snapshot test {rc}'
    assert lib.motif_pause() == 150
    autostart = 'bool first_boot=true;' in source
    if autostart:
        assert 'if(!first_boot) wait_for_start();' in source and 'first_boot=false;' in source
        assert '.hold_ms=HOLD_SHORT_MS,.hold_mode=false' in source and 'run_wait(600)' in source
    else:
        assert '.hold_ms=HOLD_SHORT_MS,.hold_mode=true' in source
    print('STARTUP: ' + ('cold boot centers then enters auto; soft standby retains key wake' if autostart else 'key wake then Monitor hold; a required for auto'))

    plan, sent, raw = Action(), Pose(), Pose()
    pitch_duty_floor = (1800*16384+10000)//20000
    for yaw in (ymin, yc, ymax):
        for pitch in (0, 1580, 1600, 1799, 1800):
            lib.motif_clamp(yaw, pitch, c.byref(sent))
            assert sent.values() == (yaw, 1800), (yaw, pitch, sent.values())
            assert lib.motif_pitch_output(yaw, pitch) == pitch_duty_floor

    print('HOST C: Monitor 5/6/7 selects sweep grade without dispatch PASS' if 'sweep_select' in source else 'HOST C: Monitor 5/6/7 ignored')
    max_load = 0.0

    def check_path(origin, seg):
        nonlocal max_load
        assert seg.duration_ms > 0
        bounded_samples = []
        for i in range(25):
            lib.motif_get_point(*origin, c.byref(seg), i/24, c.byref(raw), c.byref(sent))
            yaw, pitch = sent.values()
            load = abs(yaw-yc)/(ymax-yc) + (pitch-pc)/(pmax-pc)
            assert ymin <= yaw <= ymax and pmin <= pitch <= pmax and load <= 1.000001, (origin, yaw, pitch, load)
            assert raw.pitch >= 1800, (origin, i, raw.values())
            assert abs(raw.yaw-yaw) <= 1 and abs(raw.pitch-pitch) <= 1, (origin, i, raw.values(), sent.values())
            max_load = max(max_load, load)
            bounded_samples.append(sent.values())
        assert bounded_samples[-1] == seg.to.values()
        destination = seg.to.values()
        for axis in (0, 1):
            if origin[axis] == destination[axis]:
                assert all(point[axis] == origin[axis] for point in bounded_samples), (origin, destination, axis)
        return bounded_samples

    def planned(id_, at, tempo=1, high_at_center=None):
        if id_ == 3 and high_at_center is not None:
            lib.motif_auto_wide(*at, high_at_center, c.byref(plan))
        else:
            lib.motif_plan(id_, *at, tempo, c.byref(plan))
        assert 1 <= plan.count <= len(plan.seg) and plan.name, (id_, at, plan.count)
        waypoints = []
        for leg in plan.seg[:plan.count]:
            path = check_path(at, leg)
            assert path[0] == at, (id_, at, path[0])
            at = leg.to.values()
            waypoints.append(at)
        return waypoints

    upper_sweep = len(plan.seg) == 4
    for tempo in range(3):
        for id_, target in ((1, yc-small), (2, yc+small)):
            assert planned(id_, center, tempo) == [(target, pc), center]
            assert plan.pause_after_segment == 1
        assert planned(1, (sweep_left, pc), tempo) == [center]
        assert planned(2, (sweep_right, pc), tempo) == [center]
        for id_, target in ((4, upper_left), (5, upper_right)):
            opposite = upper_right if id_ == 4 else upper_left
            tail = [(opposite, lift)] if upper_sweep else []
            assert planned(id_, center, tempo) == [(target, pc), (target, lift)] + tail
            if upper_sweep: assert plan.seg[plan.count-1].duration_ms == 1179
            assert plan.pause_after_segment == 0
            opposite = upper_right if id_ == 4 else upper_left
            assert planned(id_, (opposite, lift), tempo) == [(opposite, pc), (target, pc), (target, lift)] + tail
            assert plan.pause_after_segment == 0
    assert planned(3, center) == [(sweep_left, pc), (sweep_right, pc)], 'Centered wide must choose the default direction'
    assert plan.pause_after_segment == 0, 'No deliberate pause in the wide motif'
    assert planned(3, center, high_at_center=1) == [(sweep_right, pc), (sweep_left, pc)], 'Auto must allow reverse initial sweep'
    assert planned(3, (upper_right, lift)) == [(upper_right, pc), (sweep_right, pc), (sweep_left, pc)], 'Raised wide must lower in place and approach nearest side'
    fast = lib.motif_fast_yaw()
    for start, stop in ((sweep_left, sweep_right), (sweep_right, sweep_left)):
        assert planned(3, (start, pc)) == [(stop, pc)]
        leg = plan.seg[0]
        assert leg.duration_ms == ((2*wide)*1875+fast-1)//fast
        yaws = [p[0] for p in check_path((start, pc), leg)]
        assert yaws == sorted(yaws, reverse=stop<start)
        assert yaws[12] == yc and yaws[11] != yaws[12] != yaws[13], 'Wide sweep paused at center'
        assert all(y != yc for y in (start, stop)) and plan.pause_after_segment == 0
    for id_ in range(1, 6):
        holds = {lib.motif_hold(id_, ticket) for ticket in range(100)}
        assert holds == ({200, 850} if id_ in (4, 5) else {0}), (id_, holds)

    rng = random.Random(args.seed)
    stats = Counter()
    seq = []
    block_used = Counter()
    at = center
    last = 0
    high_at_center = 0
    lib.motif_schedule_reset()
    for i in range(args.moves):
        if i % 20 == 0:
            block_used.clear()
        if i % 127 == 7:
            lib.motif_schedule_save()
            ticket = rng.getrandbits(32)
            trial = lib.motif_pick(*at, last, ticket)
            lib.motif_schedule_restore()
            assert lib.motif_pick(*at, last, ticket) == trial, 'Aborted reservation did not restore deterministic quota'
            lib.motif_schedule_restore()
            stats['reservation'] += 1
        selected = lib.motif_pick(*at, last, rng.getrandbits(32))
        assert 1 <= selected <= 5, (i, selected)
        if last == 3:
            same_side = 4 if at[0] < yc else 5
            if block_used[same_side] < QUOTA[same_side-1]:
                assert selected == same_side, (i, at, last, selected, same_side, block_used)
                stats['same_after_wide'] += 1
        if last in (1, 2) and selected in (1, 2):
            assert not any(block_used[k] < QUOTA[k-1] for k in (3, 4, 5)), (i, last, selected, block_used)
        if last == 3 and selected == 3:
            assert not any(block_used[k] < QUOTA[k-1] for k in (1, 2, 4, 5)), (i, last, selected, block_used)
        block_used[selected] += 1
        seq.append(selected)
        chosen_speed = lib.motif_tempo(selected, rng.getrandbits(32))
        chosen_hold = lib.motif_hold(selected, rng.getrandbits(32))
        assert 0 <= chosen_speed <= 2
        at = planned(selected, at, chosen_speed, high_at_center)[-1]
        if selected == 3:
            if measured: assert (at[0] < yc) == bool(high_at_center)
            high_at_center = int(at[0] > yc)
        stats['id', selected] += 1
        stats['hold', chosen_hold] += 1
        last = selected
    for i in range(0, len(seq)-19, 20):
        block = Counter(seq[i:i+20])
        assert tuple(block[k] for k in range(1, 6)) == QUOTA, (i, block)
    assert stats['same_after_wide'] > 0
    print("HOST C: upper sweep 1445 <-> 1555 at fixed pitch 1860, no midpoint stop PASS" if upper_sweep else "HOST C: upper peek stops after lift; no upper sweep")
    if 'draw_sweep_grade(' in source:
        assert (rc := lib.tempo_grades_test()) == 0, f'tempo grades failure {rc}'
        print('HOST C: sweep multipliers ' + ('130/100/75' if 'ms*130+99' in source else '115/100/90') + '; wide capped')
        print('HOST C: 5000 shuffled grade bags 25/50/25; pitch up/down 1608 ms; named sweep times and wide cap PASS')
    else:
        print('HOST C: original sweep timings; no grade bag and variable pitch cap')
    print(f'HOST C: software yaw {ymin}/{yc}/{ymax}, pitch floor/neutral/cap {pmin}/{pc}/{pmax}; below-floor requests clipped to mocked PWM duty {pitch_duty_floor}; sampled max envelope load={max_load:.3f} PASS')
    print(f'HOST C: 1/2 small side-and-return pause 150ms; 3 uninterrupted {sweep_left}<->{sweep_right} FAST; 4/5 yaw {upper_left}/{upper_right} then pitch {lift}, with prior in-place lowering when raised PASS')
    print(f'HOST C: {args.moves} auto motifs; seed={args.seed:#x}; exact quotas {list(QUOTA)} per 20, total counts={[stats["id", k] for k in range(1, 6)]}; same-side post-wide tendencies={stats["same_after_wide"]}; restored reservations={stats["reservation"]} PASS')
    print(f'HOST C: auto terminal holds 0/200/850ms totals={[stats["hold", ms] for ms in (0, 200, 850)]}; manual 0 brake/center/hold, l/r/b/u/i motifs and a resume, zero emitted PWM below floor PASS (stubs; no hardware)')
    print(f'HOST C: manual 1/2/3/4 jog keys, immediate small single taps, sustained repeat and lease expiry, p snapshot hold, yaw {sweep_left}..{sweep_right} and fixed-axis envelope, pitch floor 1800 PASS')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path)
    p.add_argument('--seed', type=lambda value: int(value, 0), required=True)
    p.add_argument('--moves', type=int, required=True)
    args = p.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if 'NECK_MOTIFS' not in source:
        subprocess.run([sys.executable, str(BASELINE_HARNESS), str(args.source), '--seed', hex(args.seed),
                        '--moves', str(args.moves)], check=True)
        return
    assert args.moves >= 20
    for lib, action, pose, segment in load_harness(source):
        verify(lib, action, pose, segment, args, source)


if __name__ == '__main__':
    main()
