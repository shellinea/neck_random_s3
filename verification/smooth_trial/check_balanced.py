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
CENTER = (1500, 1800)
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
    position_t cur={1310,1800};
    segment_t wide=plan_action(2,cur,TEMPO_MID).seg[0];
    injection_at=1000000; injected='3';
    motion_result_t result=move_segment(&cur,wide,&m);
    if(result!=REPLACED || m.pending!=3 || fake_now!=1160000 || cur.yaw==1310 || cur.yaw==wide.to.yaw) return 9;
    segment_t next=plan_action(m.pending,cur,TEMPO_FAST).seg[0];
    position_t begin=sample_segment(cur,next,0);
    if(begin.yaw!=cur.yaw || begin.pitch!=cur.pitch) return 10;
    m.pending=0;
    if(move_segment(&cur,next,&m)!=FINISHED || !inside(cur)) return 11;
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
    capacity = int(re.search(r'segment_t seg\[(\d+)\]', source)[1])

    class Action(c.Structure):
        _fields_ = [('seg', Segment * capacity), ('count', c.c_uint), ('hold_ms', c.c_uint), ('name', c.c_char_p)]

    with tempfile.TemporaryDirectory(dir=HERE) as temp:
        src, dll = Path(temp) / 'balanced_host.c', Path(temp) / 'balanced_host.dll'
        src.write_text(prior['stub_source']() + '\ntypedef unsigned char uint8_t;\n' +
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


def verify(lib, Action, Pose, Segment, args, extended_right=False):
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
    lib.choose_hold.argtypes = [c.c_uint, c.c_uint32]
    lib.compiled_yaw_span.argtypes = [c.c_int]
    lib.issued_yaw_duty.argtypes = [c.c_int]

    ymin, yc, ymax, pmin, pc, pmax, action_count = (lib.config_value(i) for i in range(7))
    assert (ymin, yc, pmin, pc, pmax, action_count) == (970, 1500, 1600, 1800, 2080, 8)
    assert ymax in (1730, 2030), ymax
    lower_span, upper_span = lib.compiled_yaw_span(-1), lib.compiled_yaw_span(1)
    assert (lower_span, upper_span) == (yc-ymin, ymax-yc)
    effective_2030 = min(2030, ymax)
    expected_duty = (effective_2030*16384+10000)//20000
    assert lib.issued_yaw_duty(2030) == expected_duty
    assert lib.issued_yaw_duty(ymax+20) == expected_duty
    assert (rc := lib.center_pwm_test()) == 0, f'power/center check {rc}'
    assert (rc := lib.balanced_monitor_test()) == 0, f'monitor/preemption check {rc}'
    assert lib.center_every() == 5 and lib.center_hold() == 300
    assert not any(lib.center_due(i) for i in range(5)) and all(lib.center_due(i) for i in range(5, 11))
    caps = tuple(tuple(lib.cap(grade, axis) for axis in range(2)) for grade in range(3))
    assert tuple(cap[1] for cap in caps[1:]) == (70, 90)
    for id_ in UPPER:
        assert {lib.choose_tempo(id_, x) for x in range(100)} == {1, 2}, id_
        assert {lib.choose_hold(id_, x) for x in range(100)} == {200, 850}, id_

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

    for grade, cap in enumerate(caps):
        for id_, endpoint in enumerate(DIR_TARGETS, start=1):
            if extended_right and id_ == 2:
                endpoint = (2030, 1800)
            lib.get_action(id_, *CENTER, grade, c.byref(plan))
            assert plan.count == 1 and plan.seg[0].to.values() == endpoint, (grade, id_, plan.count, plan.seg[0].to.values())
            check_path(Pose(*CENTER), plan.seg[0], caps[1] if id_ in UPPER and grade == 0 else cap)
    for axis in ((950, 1800, 970, 1800), (2030, 1800, effective_2030, 1800), (ymax+20, 1800, ymax, 1800),
                 (1500, 1580, 1500, 1600), (1500, 2100, 1500, 2080),
                 (ymax, pmax, yc+upper_span//2, pc+(pmax-pc)//2)):
        lib.clamp_pose(*axis[:2], c.byref(sent))
        assert sent.values() == axis[2:]
    lib.get_scheduled_action(3, 1450, 1800, 1, 0, c.byref(plan))
    assert plan.seg[0].to.values() == (1450, 1990), 'Up should hold current safe yaw rather than moving it'
    lib.get_scheduled_action(2, 1310, 1800, 1, 1, c.byref(plan))
    assert 0 < lib.planned_span(1310, 1800, c.byref(plan)) < WIDE_US, 'Successive full sweeps must be moderated'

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
    at = Pose(*CENTER)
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
        before_yaw = at.yaw
        at, dy = check_path(at, plan.seg[0], caps[grade])
        assert abs(planned-dy) <= 1, (id_, planned, dy)
        wide = dy >= WIDE_US
        if wide and last_wide:
            # Extending the endpoint can create large returns or trips to the new right region.
            # The original shortened horizontal follow-up is tested separately above.
            assert extended_right and max(before_yaw, at.yaw) > 1690, (i, id_, before_yaw, at.yaw, dy)
            counts['extended_wide_pair'] += 1
        last_wide = wide
        counts['wide'] += wide
        if lib.center_due(i % 5 + 1):
            lib.get_recenter(*at.values(), c.byref(recenter))
            assert recenter.to.values() == CENTER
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
    print(f'HOST C: YAW_MAX_US={ymax}; yaw min/center/max={ymin}/{yc}/{ymax}us; spans -{lower_span}/+{upper_span}us; request 2030us -> {effective_2030}us, mocked PWM duty={expected_duty} PASS')
    print(f'HOST C: balanced {args.moves} auto directions; seed={args.seed:#x}; total directions={[sequence.count(k) for k in range(1,9)]}; exact quota {list(QUOTAS)} every 100 PASS')
    print('HOST C: fixed 10-action blocks each one lower in slots 3..8; no successive lowers; alternating horizontal quotas PASS')
    print(f'HOST C: all 8 manual endpoints x 3 grades; right from center={2030 if extended_right else 1690}us; wide={counts["wide"]}; successive wide pairs={counts["extended_wide_pair"]}; max sampled load={worst_load:.3f}; envelope PASS')
    print(f'HOST C: upper pitch caps 70/90us/s and end holds 200/850ms; observed upper speed={[counts["upper_speed", x] for x in (1,2)]}; holds={[counts["upper_hold", x] for x in (200,850)]} PASS')
    print(f'HOST C: exact center={CENTER}; after every 5 completed auto directions; center holds=300ms, {counts["recenters"]} simulated; snapshot/restore, PWM startup/shutdown and Monitor preemption PASS (stubs, no hardware)')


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
        verify(lib, action, pose, segment, args, 'abs(from.yaw-YAW_MAX_US)<35' in source)


if __name__ == '__main__':
    main()
