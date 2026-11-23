"""Check native C direction scheduling, trajectories, and physical-facing PWM stubs."""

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
PRIOR = HERE / 'check_recalibration.py'
DIR_TARGETS = [(1310, 1800), (1690, 1800), (1500, 1990), (1390, 1920),
               (1610, 1920), (1500, 1710), (1400, 1725), (1600, 1725)]
QUOTAS = (25, 25, 24, 8, 8, 4, 3, 3)
LOWER = {6, 7, 8}
UPPER = {3, 4, 5}
WIDE_US = 350


WRAPPERS = r'''
static schedule_t current_schedule,saved_schedule;
__declspec(dllexport) void reset_schedule(void) { current_schedule=(schedule_t){0}; }
__declspec(dllexport) unsigned schedule_draw(uint32_t ticket) { return next_direction(&current_schedule,ticket); }
__declspec(dllexport) unsigned scheduled_draw(int yaw,int pitch,int wide,uint32_t ticket) {
    return choose_scheduled_direction(&current_schedule,(position_t){yaw,pitch},wide!=0,ticket);
}
__declspec(dllexport) void save_schedule(void) { saved_schedule=current_schedule; }
__declspec(dllexport) void restore_schedule(void) { current_schedule=saved_schedule; }
__declspec(dllexport) unsigned choose_tempo(unsigned id,uint32_t ticket) { return pick_auto_tempo(id,ticket); }
__declspec(dllexport) unsigned tuned_tempo(unsigned id,unsigned grade,int yaw_span_us) {
#ifdef HOST_HAS_YAW_TEMPO
    return tune_auto_tempo(id,(tempo_t)grade,yaw_span_us);
#else
    return grade;
#endif
}
__declspec(dllexport) unsigned choose_hold(unsigned id,uint32_t ticket) { return pick_hold_ms(id,ticket); }
__declspec(dllexport) unsigned planned_span(int yaw,int pitch,const action_t *a) {
    return action_yaw_span((position_t){yaw,pitch},*a);
}
__declspec(dllexport) void get_scheduled_action(unsigned id,int yaw,int pitch,unsigned tempo,int last_wide,action_t *out) {
    *out=plan_scheduled_action(id,(position_t){yaw,pitch},(tempo_t)tempo,last_wide!=0);
}
__declspec(dllexport) void get_recenter(int yaw,int pitch,segment_t *out) {
    *out=plan_recenter((position_t){yaw,pitch});
}
__declspec(dllexport) unsigned center_due(unsigned complete) { return recenter_due(complete); }
__declspec(dllexport) unsigned center_hold(void) { return CENTER_HOLD_MS; }
__declspec(dllexport) unsigned center_every(void) { return CENTER_EVERY; }
__declspec(dllexport) int compiled_yaw_span(int offset) { return yaw_span(offset); }
__declspec(dllexport) unsigned issued_yaw_duty(int pulse) {
    output((position_t){pulse,PITCH_CENTER_US},0);
    return issued_duty[0];
}
__declspec(dllexport) unsigned cap(unsigned speed,unsigned axis) {
    const unsigned caps[3][2]={{YAW_SLOW_US_S,PITCH_SLOW_US_S},{YAW_MID_US_S,PITCH_MID_US_S},{YAW_FAST_US_S,PITCH_FAST_US_S}};
    return caps[speed][axis];
}
__declspec(dllexport) int balanced_monitor_test(void) {
    monitor_t m={0};
    open_monitor();
    for(int i=1;i<=ACTION_COUNT;i++) {
        tx[i%2]='0'+i; poll_monitor(&m); if(m.pending!=i) return i;
    }
    m.pending=0;
    for(int i=0;i<3;i++) {
        static const char speeds[]={'s','m','f'};
        static const char holds[]={'q','w','e'};
        static const unsigned holds_ms[]={200,650,850};
        tx[0]=speeds[i]; tx[1]=holds[i]; poll_monitor(&m);
        if(m.pending || m.tempo!=i || m.hold_ms!=holds_ms[i]) return 12+i;
    }
    key_level=0; key_change_at=-1; fake_now=0;
    const int start_yaw=YAW_CENTER_US-190;
    position_t cur={start_yaw,PITCH_CENTER_US};
    segment_t wide=plan_action(2,cur,TEMPO_MID).seg[0];
    injection_at=1000000; injected='3';
    motion_result_t result=move_segment(&cur,wide,&m);
    if(result!=REPLACED || m.pending!=3 || fake_now!=1160000 || cur.yaw==start_yaw || cur.yaw==wide.to.yaw) return 9;
    segment_t next=plan_action(m.pending,cur,TEMPO_FAST).seg[0];
    position_t begin=sample_segment(cur,next,0);
    if(begin.yaw!=cur.yaw || begin.pitch!=cur.pitch) return 10;
    m.pending=0;
    if(move_segment(&cur,next,&m)!=FINISHED || !inside(cur)) return 11;
    return 0;
}
__declspec(dllexport) int center_key_test(void) {
    monitor_t m={0};
#ifdef HOST_HAS_CENTER_KEY
    key_level=0; key_change_at=-1; fake_now=0;
    const int start_yaw=YAW_CENTER_US-190;
    position_t here={start_yaw,PITCH_CENTER_US};
    segment_t wide=plan_action(2,here,TEMPO_MID).seg[0];
    injection_at=1000000; injected='0';
    if(move_segment(&here,wide,&m)!=REPLACED || fake_now!=1160000 || here.yaw==start_yaw || here.yaw==wide.to.yaw) return 1;
    if(take_monitor_control(&m)!=MONITOR_CENTER || !monitor_hold_idle(&m)) return 2;
    if(move_segment(&here,plan_recenter(here),&m)!=FINISHED || here.yaw!=YAW_CENTER_US || here.pitch!=PITCH_CENTER_US) return 3;
    if(!monitor_hold_idle(&m)) return 4;
    static const unsigned keys[]={1,2,4,5};
    for(unsigned i=0;i<4;i++) {
        unsigned id=keys[i];
        monitor_byte(&m,'0'+id);
        if(take_monitor_control(&m)!=0 || m.pending!=id || monitor_hold_idle(&m)) return 5;
        m.pending=0;
        if(!monitor_hold_idle(&m)) return 6;
    }
    monitor_byte(&m,'a');
    if(take_monitor_control(&m)!=MONITOR_RESUME || monitor_hold_idle(&m) || m.pending) return 7;
    monitor_byte(&m,'a');
    if(m.pending) return 8;
#else
    monitor_byte(&m,'0');
    if(m.pending) return 9;
#endif
    return 0;
}
__declspec(dllexport) int upper_calibration_test(void) {
#ifdef HOST_HAS_UPPER_FACE_CAL
    monitor_t m={0};
    position_t here={YAW_CENTER_US-190,PITCH_CENTER_US};
    key_level=0; key_change_at=-1; fake_now=0;
    if(upper_face_calibrated || upper_face_center_us!=YAW_CENTER_US) return 1;
#ifdef HOST_HAS_UPPER_AUTO_MIRROR
    if(upper_face_right_sign!=1 || UPPER_AUTO_MIRROR_US!=165 || UPPER_AUTO_NEAR_MIRROR_US!=128) return 28;
    if(upper_diagonal_yaw(4,false)!=YAW_CENTER_US+165 || upper_diagonal_yaw(5,false)!=YAW_CENTER_US-165 ||
       upper_diagonal_yaw(4,true)!=YAW_CENTER_US+128 || upper_diagonal_yaw(5,true)!=YAW_CENTER_US-128) return 2;
#else
    if(upper_diagonal_yaw(4,false)!=YAW_CENTER_US-110 || upper_diagonal_yaw(5,false)!=YAW_CENTER_US+110) return 2;
#endif
    monitor_byte(&m,'j'); monitor_byte(&m,'k'); monitor_byte(&m,'c'); monitor_byte(&m,'v');
    if(m.pending || m.upper_tuning) return 3;

    segment_t wide=plan_action(2,here,TEMPO_MID).seg[0];
    injection_at=1000000; injected='u';
    if(move_segment(&here,wide,&m)!=REPLACED || m.pending!=MONITOR_UPPER_AIM || fake_now!=1160000) return 4;
    if(take_monitor_control(&m)!=MONITOR_UPPER_AIM || !monitor_hold_idle(&m) || !m.upper_tuning || m.upper_settled) return 5;
    if(m.upper_trial_us!=YAW_CENTER_US) return 6;
    monitor_byte(&m,'c');
    if(m.pending || apply_upper_alignment(&m,MONITOR_UPPER_APPLY_POS) || upper_face_calibrated) return 7;
    monitor_byte(&m,'k');
    if(m.upper_trial_us!=YAW_CENTER_US+10 || take_monitor_control(&m)!=MONITOR_UPPER_AIM) return 8;
    monitor_byte(&m,'j');
    if(m.upper_trial_us!=YAW_CENTER_US || take_monitor_control(&m)!=MONITOR_UPPER_AIM) return 9;
    for(unsigned i=0;i<20;i++) monitor_byte(&m,'k');
    if(m.upper_trial_us!=YAW_CENTER_US+150 || m.upper_settled) return 10;
    if(take_monitor_control(&m)!=MONITOR_UPPER_AIM) return 11;
    segment_t aim=plan_upper_alignment(here,m.upper_trial_us);
    if(aim.to.yaw!=YAW_CENTER_US+150 || aim.to.pitch!=1920) return 12;
    if(move_segment(&here,aim,&m)!=FINISHED || here.yaw!=aim.to.yaw || here.pitch!=1920 || !inside(here)) return 13;
    m.upper_settled=true;  /* The real command loop marks this only on FINISHED. */
    monitor_byte(&m,'c');
    if(take_monitor_control(&m)!=MONITOR_UPPER_APPLY_POS || !apply_upper_alignment(&m,MONITOR_UPPER_APPLY_POS)) return 14;
    if(!upper_face_calibrated || m.upper_tuning || !monitor_hold_idle(&m) || upper_face_right_sign!=1 || upper_face_center_us!=here.yaw) return 15;

    position_t neutral={YAW_CENTER_US,PITCH_CENTER_US};
    position_t r=plan_action(4,neutral,TEMPO_MID).seg[0].to;
    position_t l=plan_action(5,neutral,TEMPO_MID).seg[0].to;
    position_t r_near=plan_action(4,r,TEMPO_MID).seg[0].to;
    position_t l_near=plan_action(5,l,TEMPO_MID).seg[0].to;
    if(r.yaw!=here.yaw+110 || l.yaw!=here.yaw-110 || r.pitch!=1920 || l.pitch!=1920) return 16;
    if(r_near.yaw!=here.yaw+85 || l_near.yaw!=here.yaw-85 || r_near.pitch!=1950 || l_near.pitch!=1950) return 17;

    monitor_byte(&m,'u');
    if(take_monitor_control(&m)!=MONITOR_UPPER_AIM || m.upper_trial_us!=YAW_CENTER_US+150) return 18;
    for(unsigned i=0;i<40;i++) monitor_byte(&m,'j');
    if(m.upper_trial_us!=YAW_CENTER_US-150 || m.upper_settled) return 19;
    if(take_monitor_control(&m)!=MONITOR_UPPER_AIM) return 20;
    aim=plan_upper_alignment(here,m.upper_trial_us);
    if(move_segment(&here,aim,&m)!=FINISHED || here.yaw!=YAW_CENTER_US-150 || here.pitch!=1920 || !inside(here)) return 21;
    m.upper_settled=true;
    monitor_byte(&m,'v');
    if(take_monitor_control(&m)!=MONITOR_UPPER_APPLY_NEG || !apply_upper_alignment(&m,MONITOR_UPPER_APPLY_NEG)) return 22;
    if(upper_face_center_us!=here.yaw || upper_face_right_sign!=-1 || !upper_face_calibrated) return 23;
    r=plan_action(4,neutral,TEMPO_MID).seg[0].to;
    l=plan_action(5,neutral,TEMPO_MID).seg[0].to;
    if(r.yaw!=here.yaw-110 || l.yaw!=here.yaw+110 || r.pitch!=1920 || l.pitch!=1920) return 24;
    monitor_byte(&m,'0');
    if(take_monitor_control(&m)!=MONITOR_CENTER || !monitor_hold_idle(&m)) return 25;
    if(move_segment(&here,plan_recenter(here),&m)!=FINISHED || here.yaw!=YAW_CENTER_US || here.pitch!=PITCH_CENTER_US) return 26;
    monitor_byte(&m,'a');
    if(take_monitor_control(&m)!=MONITOR_RESUME || monitor_hold_idle(&m) || upper_face_center_us!=YAW_CENTER_US-150) return 27;
#else
    monitor_t m={0};
    const char keys[]={'u','j','k','c','v'};
    for(unsigned i=0;i<sizeof(keys);i++) {
        monitor_byte(&m,keys[i]);
        if(m.pending) return i+1;
    }
#endif
    return 0;
}
'''


def load_harness(source):
    prior = runpy.run_path(str(PRIOR))
    Pose, Segment = prior['Pose'], prior['Segment']
    common = prior['WRAPPERS']
    common = (common.split('__declspec(dllexport) unsigned choose_action', 1)[0] +
              common[common.index('__declspec(dllexport) int center_pwm_test'):].split(
                  '__declspec(dllexport) int monitor_test', 1)[0])
    # The prior stub fixture has the 1500-us duty literal and stays untouched on disk.
    common = common.replace('1229', '((YAW_CENTER_US*16384U+10000U)/20000U)')
    common = common.replace('(position_t){1250,1900}', '(position_t){YAW_CENTER_US-200,PITCH_CENTER_US+100}')
    capacity = int(re.search(r'segment_t seg\[(\d+)\]', source)[1])

    class Action(c.Structure):
        _fields_ = [('seg', Segment * capacity), ('count', c.c_uint), ('hold_ms', c.c_uint), ('name', c.c_char_p)]

    with tempfile.TemporaryDirectory(dir=HERE) as temp:
        src, dll = Path(temp) / 'balanced_host.c', Path(temp) / 'balanced_host.dll'
        src.write_text(prior['stub_source']() + '\ntypedef unsigned char uint8_t;\n' +
                       ('#define HOST_HAS_CENTER_KEY 1\n' if 'take_monitor_control(' in source else '') +
                       ('#define HOST_HAS_YAW_TEMPO 1\n' if 'tune_auto_tempo(' in source else '') +
                       ('#define HOST_HAS_UPPER_FACE_CAL 1\n' if 'upper_face_calibrated' in source else '') +
                       ('#define HOST_HAS_UPPER_AUTO_MIRROR 1\n' if '#define UPPER_AUTO_MIRROR_US' in source else '') +
                       re.sub(r'^#include .*$', '', source, flags=re.M) + common + WRAPPERS,
                       encoding='utf-8')
        clang = 'D:/Espressif/tools/esp-clang/16.0.1-fe4f10a809/esp-clang/bin/clang.exe'
        command = [clang, '--target=x86_64-pc-windows-msvc', '-O2', '-fno-builtin', '-nostdlib',
                   '-fuse-ld=lld', '-shared', '-Wl,/noentry', str(src), '-o', str(dll)]
        proc = subprocess.run(command, capture_output=True, text=True)
        if proc.returncode:
            print(f'host_clang_command={command!r} exit={proc.returncode} stdout={proc.stdout!r} stderr={proc.stderr!r}', flush=True)
        proc.check_returncode()
        lib = c.CDLL(str(dll))
        try:
            yield lib, Action, Pose, Segment
        finally:
            c.windll.kernel32.FreeLibrary(c.c_void_p(lib._handle))


def verify(lib, Action, Pose, Segment, args, extended_right=False, center_key=False, upper_calibration=False,
           upper_auto_mirror=False):
    lib.get_action.argtypes = [c.c_uint, c.c_int, c.c_int, c.c_uint, c.POINTER(Action)]
    lib.get_action.restype = None
    lib.get_scheduled_action.argtypes = [c.c_uint, c.c_int, c.c_int, c.c_uint, c.c_int, c.POINTER(Action)]
    lib.get_scheduled_action.restype = None
    lib.get_point.argtypes = [c.c_int, c.c_int, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)]
    lib.get_point.restype = None
    lib.clamp_pose.argtypes = [c.c_int, c.c_int, c.POINTER(Pose)]
    lib.clamp_pose.restype = None
    lib.get_recenter.argtypes = [c.c_int, c.c_int, c.POINTER(Segment)]
    lib.get_recenter.restype = None
    lib.planned_span.argtypes = [c.c_int, c.c_int, c.POINTER(Action)]
    lib.schedule_draw.argtypes = [c.c_uint32]
    lib.scheduled_draw.argtypes = [c.c_int, c.c_int, c.c_int, c.c_uint32]
    lib.choose_tempo.argtypes = [c.c_uint, c.c_uint32]
    lib.tuned_tempo.argtypes = [c.c_uint, c.c_uint, c.c_int]
    lib.choose_hold.argtypes = [c.c_uint, c.c_uint32]
    lib.compiled_yaw_span.argtypes = [c.c_int]
    lib.issued_yaw_duty.argtypes = [c.c_int]

    ymin, yc, ymax, pmin, pc, pmax, action_count = (lib.config_value(i) for i in range(7))
    assert (pmin, pc, pmax, action_count) == (1600, 1800, 2080, 8)
    assert (ymin, yc, ymax) in ((970, 1500, 1730), (970, 1500, 2030), (1270, 1800, 2330),
                              (780, 1310, 1840)), (ymin, yc, ymax)
    center = (yc, pc)
    reanchored = yc in (1310, 1800)
    yaw_offset = yc-1500
    targets = [(yaw+yaw_offset, pitch) for yaw, pitch in DIR_TARGETS]
    if reanchored:
        targets[0] = (ymin, pc)
    if extended_right or reanchored:
        targets[1] = (ymax, pc)
    if upper_auto_mirror:
        targets[3:5] = [(yc+165, 1920), (yc-165, 1920)]
    lower_span, upper_span = lib.compiled_yaw_span(-1), lib.compiled_yaw_span(1)
    assert (lower_span, upper_span) == (yc-ymin, ymax-yc)
    effective_2030 = min(2030, ymax)
    expected_duty_2030 = (effective_2030*16384+10000)//20000
    expected_center_duty = (yc*16384+10000)//20000
    expected_min_duty = (ymin*16384+10000)//20000
    expected_max_duty = (ymax*16384+10000)//20000
    assert lib.issued_yaw_duty(2030) == expected_duty_2030
    assert lib.issued_yaw_duty(yc) == expected_center_duty
    assert lib.issued_yaw_duty(ymin-20) == expected_min_duty
    assert lib.issued_yaw_duty(ymax+20) == expected_max_duty
    assert (rc := lib.center_pwm_test()) == 0, f'power/center check {rc}'
    assert (rc := lib.balanced_monitor_test()) == 0, f'monitor/preemption check {rc}'
    assert (rc := lib.center_key_test()) == 0, f'Monitor center/hold/resume check {rc}'
    assert lib.center_every() == 5 and lib.center_hold() == 300
    assert not any(lib.center_due(i) for i in range(5)) and all(lib.center_due(i) for i in range(5, 11))
    caps = tuple(tuple(lib.cap(grade, axis) for axis in range(2)) for grade in range(3))
    assert tuple(cap[1] for cap in caps[1:]) == (70, 90)
    for id_ in UPPER:
        assert {lib.choose_tempo(id_, x) for x in range(100)} == {1, 2}, id_
        assert {lib.choose_hold(id_, x) for x in range(100)} == {200, 850}, id_
    if reanchored:
        assert lib.tuned_tempo(1, 1, 799) == 1 and lib.tuned_tempo(1, 1, 800) == 2
        assert lib.tuned_tempo(2, 1, 800) == 2 and lib.tuned_tempo(2, 2, 800) == 2
        assert all(lib.tuned_tempo(id_, 1, 800) == 1 for id_ in range(3, 9))

    rng = random.Random(args.seed)
    plan, sent, raw, recenter = Action(), Pose(), Pose(), Segment()
    worst_load = 0.0

    def diamond_load(pose):
        y, p = pose.values()
        return abs(y-yc)/(lower_span if y<yc else upper_span) + abs(p-pc)/((pc-pmin) if p<pc else (pmax-pc))

    def check_path(from_, seg, cap=None):
        nonlocal worst_load
        assert seg.duration_ms > 0
        previous = from_.values()
        yaws = [from_.yaw]
        for i in range(25):
            lib.get_point(*from_.values(), c.byref(seg), i / 24, c.byref(raw), c.byref(sent))
            actual = sent.values()
            load = diamond_load(sent)
            worst_load = max(worst_load, load)
            assert load <= 1.000001 and ymin <= actual[0] <= ymax and pmin <= actual[1] <= pmax, (from_.values(), actual)
            assert all(abs(x-y) <= 1 for x, y in zip(raw.values(), actual)), (from_.values(), i, raw.values(), actual)
            if cap:
                for axis, (x, y) in enumerate(zip(previous, actual)):
                    assert abs(x-y) <= cap[axis] * seg.duration_ms / 24000 + 1.02, (from_.values(), i, actual, cap)
            previous = actual
            yaws.append(sent.yaw)
        assert sent.values() == seg.to.values()
        return Pose(*sent.values()), max(yaws) - min(yaws)

    left_right_ms = []
    upper_from_center_ms = []
    for grade, cap in enumerate(caps):
        durations = []
        upper_durations = []
        for id_, endpoint in enumerate(targets, start=1):
            lib.get_action(id_, *center, grade, c.byref(plan))
            assert plan.count == 1 and plan.seg[0].to.values() == endpoint, (grade, id_, plan.count, plan.seg[0].to.values())
            check_path(Pose(*center), plan.seg[0], caps[1] if id_ in UPPER and grade == 0 else cap)
            if id_ in (1, 2):
                durations.append(plan.seg[0].duration_ms)
            if id_ in (4, 5):
                upper_durations.append(plan.seg[0].duration_ms)
                if upper_calibration:
                    side = (1 if id_ == 4 else -1) * (1 if upper_auto_mirror else -1)
                    near_yaw = yc + side * (128 if upper_auto_mirror else 85)
                    lib.get_action(id_, *endpoint, grade, c.byref(plan))
                    assert plan.seg[0].to.values() == (near_yaw, 1950), (grade, id_, plan.seg[0].to.values())
                    check_path(Pose(*endpoint), plan.seg[0], caps[max(1, grade)])
        left_right_ms.append(durations)
        upper_from_center_ms.append(upper_durations)
        effective_pitch_speed = caps[max(1, grade)][1]
        expected_upper = ((1920 - pc) * 1875 + effective_pitch_speed - 1) // effective_pitch_speed
        assert upper_durations == [expected_upper, expected_upper], (grade, upper_durations, expected_upper)
        if reanchored:
            expected = (lower_span*1875 + cap[0]-1)//cap[0]
            assert durations == [expected, expected], (grade, durations, expected)
    for axis in ((ymin-20, pc, ymin, pc), (2030, pc, effective_2030, pc), (ymax+20, pc, ymax, pc),
                 (yc, pmin-20, yc, pmin), (yc, pmax+20, yc, pmax),
                 (ymax, pmax, yc+upper_span//2, pc+(pmax-pc)//2)):
        lib.clamp_pose(*axis[:2], c.byref(sent))
        assert sent.values() == axis[2:]
    lib.get_scheduled_action(3, yc-50, pc, 1, 0, c.byref(plan))
    assert plan.seg[0].to.values() == (yc-50, 1990), 'Up should hold current safe yaw rather than moving it'
    lib.get_scheduled_action(2, yc-190, pc, 1, 1, c.byref(plan))
    assert 0 < lib.planned_span(yc-190, pc, c.byref(plan)) < WIDE_US, 'Successive full sweeps must be moderated'
    if reanchored:
        for id_, start, target in ((1, ymax, yc-120), (2, ymin, yc+120)):
            lib.get_scheduled_action(id_, start, pc, 1, 1, c.byref(plan))
            assert plan.seg[0].to.values() == (target, pc)
            assert lib.planned_span(start, pc, c.byref(plan)) == 650, 'Second level move must not span opposite full endpoint'

    # An interrupted auto pick must be reproducible from its snapshotted state.
    lib.reset_schedule()
    for _ in range(7):
        lib.schedule_draw(rng.getrandbits(32))
    tickets = [rng.getrandbits(32) for _ in range(125)]
    lib.save_schedule()
    uninterrupted = [lib.schedule_draw(ticket) for ticket in tickets]
    lib.restore_schedule()
    assert [lib.schedule_draw(ticket) for ticket in tickets] == uninterrupted
    lib.reset_schedule()

    counts = Counter()
    sequence = []
    last_wide = False
    at = Pose(*center)
    for i in range(args.moves):
        id_ = lib.scheduled_draw(*at.values(), int(last_wide), rng.getrandbits(32))
        assert 1 <= id_ <= 8, (i, id_)
        assert not (sequence and sequence[-1] in LOWER and id_ in LOWER), (i, sequence[-1], id_)
        sequence.append(id_)
        grade = lib.choose_tempo(id_, rng.getrandbits(32))
        hold = lib.choose_hold(id_, rng.getrandbits(32))
        assert 0 <= grade <= 2 and hold in (200, 650, 850), (id_, grade, hold)
        if id_ in UPPER:
            assert grade in (1, 2) and hold in (200, 850), (id_, grade, hold)
            counts['upper_speed', grade] += 1
            counts['upper_hold', hold] += 1
        lib.get_scheduled_action(id_, *at.values(), grade, int(last_wide), c.byref(plan))
        assert plan.count == 1 and plan.name, (id_, at.values(), plan.count)
        planned = lib.planned_span(*at.values(), c.byref(plan))
        tuned = lib.tuned_tempo(id_, grade, planned)
        if reanchored and id_ in (1, 2) and planned >= 800:
            assert tuned == 2, (id_, grade, planned, tuned)
            counts['long_yaw_fast'] += 1
        if tuned != grade:
            grade = tuned
            lib.get_scheduled_action(id_, *at.values(), grade, int(last_wide), c.byref(plan))
        before_yaw = at.yaw
        at, dy = check_path(at, plan.seg[0], caps[grade])
        assert abs(planned-dy) <= 1, (id_, planned, dy)
        wide = dy >= WIDE_US
        if wide and last_wide:
            # Extending the endpoint can create large returns or trips to the new right region.
            # The original shortened horizontal follow-up is tested separately above.
            assert (extended_right or reanchored) and max(abs(before_yaw-yc), abs(at.yaw-yc)) > 190, (i, id_, before_yaw, at.yaw, dy)
            if reanchored and id_ in (1, 2):
                assert dy <= 650, (i, id_, before_yaw, at.yaw, dy)
            counts['extended_wide_pair'] += 1
        last_wide = wide
        counts['wide'] += wide
        if lib.center_due(i % 5 + 1):
            lib.get_recenter(*at.values(), c.byref(recenter))
            assert recenter.to.values() == center
            at, _ = check_path(at, recenter)
            counts['recenters'] += 1
            last_wide = False  # The real loop resets this only after a completed center move.
    for i in range(0, len(sequence) - 99, 100):
        observed = Counter(sequence[i:i+100])
        assert tuple(observed[k] for k in range(1, 9)) == QUOTAS, (i, observed)
    previous_horizontal = None
    for i in range(0, len(sequence) - 9, 10):
        block = sequence[i:i+10]
        lower_slots = [j+1 for j, action in enumerate(block) if action in LOWER]
        horizontal = (block.count(1), block.count(2))
        assert len(lower_slots) == 1 and lower_slots[0] in range(3, 9), (i, block, lower_slots)
        assert horizontal in ((3, 2), (2, 3)) and horizontal != previous_horizontal, (i, horizontal, previous_horizontal)
        previous_horizontal = horizontal
    assert counts['recenters'] == args.moves // 5 and counts['wide'] > 0
    assert all(counts['upper_speed', grade] for grade in (1, 2))
    assert all(counts['upper_hold', hold] for hold in (200, 850))
    assert (rc := lib.upper_calibration_test()) == 0, f'Monitor upper calibration check {rc}'
    print(f'HOST C: YAW_MAX_US={ymax}; yaw min/center/max={ymin}/{yc}/{ymax}us; spans -{lower_span}/+{upper_span}us; request 2030us -> {effective_2030}us, mocked PWM duty={expected_duty_2030} PASS')
    print(f'HOST C: mocked yaw PWM duty at min/center/max={expected_min_duty}/{expected_center_duty}/{expected_max_duty} PASS')
    print(f'HOST C: balanced {args.moves} auto directions; seed={args.seed:#x}; total directions={[sequence.count(k) for k in range(1,9)]}; exact quota {list(QUOTAS)} every 100 PASS')
    print('HOST C: fixed 10-action blocks each one lower in slots 3..8; no successive lowers; alternating horizontal quotas PASS')
    print(f'HOST C: all 8 manual endpoints x 3 grades; left/right from center={targets[0][0]}/{targets[1][0]}us; wide={counts["wide"]}; successive wide pairs={counts["extended_wide_pair"]}; max sampled load={worst_load:.3f}; envelope PASS')
    if upper_calibration:
        print(f'HOST C: default 4/5 yaw={targets[3][0]}/{targets[4][0]}us at pitch 1920us; near yaw span={128 if upper_auto_mirror else 85}us; 4/5 center-start durations={upper_from_center_ms}ms PASS')
    if reanchored:
        print(f'HOST C: symmetric manual left/right duration per grade={left_right_ms}ms; successive level sweeps limited to 650us; auto level moves >=800us forced FAST={counts["long_yaw_fast"]} PASS')
    print(f'HOST C: upper pitch caps 70/90us/s and end holds 200/850ms; observed upper speed={[counts["upper_speed", x] for x in (1,2)]}; holds={[counts["upper_hold", x] for x in (200,850)]} PASS')
    print(f'HOST C: exact center={center}; after every 5 completed auto directions; center holds=300ms, {counts["recenters"]} simulated; snapshot/restore, PWM startup/shutdown and Monitor preemption PASS (stubs, no hardware)')
    print('HOST C: Monitor 0 brakes, centers and holds; 1/2/4/5 keep test mode; a resumes PASS' if center_key else 'HOST C: baseline Monitor 0 ignored; direction keys only')
    print('HOST C: Monitor u brakes/aims at pitch 1920; j/k +/-10us and +/-150us bounded; c/v reject unsettled and apply mirrored 4/5; 0/a unchanged PASS'
          if upper_calibration else 'HOST C: baseline u/j/k/c/v ignored; uncalibrated diagonal poses remain active')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--seed', type=lambda value: int(value, 0), required=True)
    parser.add_argument('--moves', type=int, required=True)
    args = parser.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if 'NECK_BALANCED' not in source:
        subprocess.run([sys.executable, str(PRIOR), str(args.source), '--seed', hex(args.seed), '--moves', str(args.moves)], check=True)
        return
    assert args.moves >= 100
    for lib, action, pose, segment in load_harness(source):
        verify(lib, action, pose, segment, args, 'abs(from.yaw-YAW_MAX_US)<35' in source,
               'take_monitor_control(' in source, 'upper_face_calibrated' in source, '#define UPPER_AUTO_MIRROR_US' in source)


if __name__ == '__main__':
    main()
