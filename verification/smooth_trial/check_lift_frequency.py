"""Host-check 20% pitch-changing completed auto actions, not just action IDs."""

import argparse
from collections import Counter
import ctypes as c
from pathlib import Path
import random
import runpy
import subprocess
import sys


HERE = Path(__file__).resolve().parent
PRIOR = HERE / 'check_three_levels.py'
CENTER = (1500, 1800)
MIDDLE, TOP = 1880, 1960
SHOULDERS = (1445, 1555)
QUOTA = (5, 5, 6, 2, 2)


WRAPPERS = r'''
__declspec(dllexport) void neck_auto(unsigned id,position_t from,unsigned tempo,unsigned layered,unsigned high,action_t *out) {
    *out=plan_auto_action(id,from,(tempo_t)tempo,layered!=0,high!=0);
}
__declspec(dllexport) void neck_recover(position_t from,action_t *out) {
    *out=plan_auto_recovery(from);
}
__declspec(dllexport) int current_controls(void) {
    monitor_t m={0};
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
    position_t here=jog_step((position_t){1555,1881},MONITOR_JOG_DOWN,3);
    if(here.yaw!=1555 || here.pitch!=1880) return 6;
    here=jog_step(here,MONITOR_JOG_DOWN,3);
    if(here.yaw!=1555 || here.pitch!=1877) return 7;
    here=jog_step(here,MONITOR_JOG_DOWN,500);
    if(here.yaw!=1555 || here.pitch!=1800) return 8;
    here=jog_step(here,MONITOR_JOG_DOWN,500);
    if(here.yaw!=1555 || here.pitch!=1800) return 9;
    return 0;
}
'''


def verify(lib, Action, Pose, Segment, args):
    signatures = {
        'bounded': [c.c_int, c.c_int, c.POINTER(Pose)],
        'sample': [Pose, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)],
        'neck_auto': [c.c_uint, Pose, c.c_uint, c.c_uint, c.c_uint, c.POINTER(Action)],
        'neck_manual': [c.c_uint, Pose, c.c_uint, c.POINTER(Action)],
        'neck_center': [Pose, c.POINTER(Action)],
        'neck_recover': [Pose, c.POINTER(Action)],
        'neck_grade': [c.POINTER(Action), c.c_uint, Pose, c.c_uint],
        'neck_pick': [Pose, c.c_uint, c.c_uint32],
        'neck_route': [c.c_uint32],
        'neck_grade_draw': [c.c_uint32],
        'neck_auto_hold': [c.c_uint, c.c_uint32],
        'neck_auto_tempo': [c.c_uint, c.c_uint32],
    }
    for method, signature in signatures.items():
        method_fn = getattr(lib, method)
        method_fn.argtypes = signature
        if method in ('bounded', 'sample', 'neck_auto', 'neck_manual', 'neck_center', 'neck_recover', 'neck_grade'):
            method_fn.restype = None
    assert tuple(lib.neck_limit(i) for i in range(8)) == (1340, 1500, 1660, 1800, 1800, 1880, 1960, 5)
    assert [lib.room_for(p) for p in (1800, 1840, 1880, 1960)] == [160, 96, 55, 55]
    assert (rc := lib.current_controls()) == 0, f'Monitor or down jog check {rc}'
    raw, sent = Pose(), Pose()
    for yaw, pitch, expected in ((1000, 1799, (1340, 1800)), (2000, 1999, (1555, 1960)),
                                 (1000, 1880, (1445, 1880)), (2000, 1880, (1555, 1880))):
        lib.bounded(yaw, pitch, c.byref(sent))
        assert sent.values() == expected

    def plan(id_, origin, tempo=1, layered=0, high=0):
        out = Action()
        lib.neck_auto(id_, Pose(*origin), tempo, layered, high, c.byref(out))
        return out

    def point_list(action):
        return [leg.to.values() for leg in action.seg[:action.count]]

    def check_path(origin, action):
        assert 0 <= action.count <= len(action.seg) and action.name
        assert not action.raised_sweep_mask >> action.count
        changes, marked_levels, vertical_durations = 0, [], []
        for leg_i, leg in enumerate(action.seg[:action.count]):
            end = leg.to.values()
            assert origin != end and (origin[0] == end[0] or origin[1] == end[1]) and leg.duration_ms >= 400
            dy, dp = abs(end[0]-origin[0]), abs(end[1]-origin[1])
            if dp:
                changes += 1
                vertical_durations.append((origin[1], end[1], leg.duration_ms))
            if action.raised_sweep_mask & (1 << leg_i):
                assert dy == 110 and {origin[0], end[0]} == set(SHOULDERS) and not dp and origin[1] in (MIDDLE, TOP)
                marked_levels.append(origin[1])
            for t in (0, .15, .35, .49, .5, .51, .65, .85, 1):
                lib.sample(Pose(*origin), c.byref(leg), t, c.byref(raw), c.byref(sent))
                y, p = sent.values()
                assert raw.values() == (y, p), (origin, end, t, raw.values(), sent.values())
                assert 1800 <= p <= TOP and abs(y-1500) <= max(55, (max(0, 1900-p)*160)//100)
                assert (y == origin[0]) if dp else (p == origin[1])
                if (action.raised_sweep_mask & (1 << leg_i)) and t in (.49, .51):
                    assert y != 1500, (origin, end, t, y)
            origin = end
        return origin, changes, marked_levels, vertical_durations

    for id_, left, right in ((4, 1445, 1555), (5, 1555, 1445)):
        for layered in (0, 1):
            for grade, sweep_ms in enumerate((1533, 1179, 885)):
                plan_ = plan(id_, CENTER, layered=layered)
                expected = ([(left, 1800), (left, TOP), (right, TOP), (right, MIDDLE), (left, MIDDLE), (left, 1800)]
                            if not layered else
                            [(left, 1800), (left, MIDDLE), (right, MIDDLE), (right, TOP), (left, TOP),
                             (left, MIDDLE), (right, MIDDLE), (right, 1800)])
                assert point_list(plan_) == expected, (id_, layered, point_list(plan_))
                assert plan_.pause_after_segment == (5 if layered else 3)
                assert plan_.raised_sweep_mask & (1 << (plan_.pause_after_segment-1))
                before_ms = [leg.duration_ms for leg in plan_.seg[:plan_.count]]
                lib.neck_grade(c.byref(plan_), id_, Pose(*CENTER), grade)
                for i, leg in enumerate(plan_.seg[:plan_.count]):
                    assert leg.duration_ms == (sweep_ms if plan_.raised_sweep_mask & (1 << i) else before_ms[i])
                end, changes, marks, vertical = check_path(CENTER, plan_)
                assert end[1] == 1800 and changes == (4 if layered else 3)
                assert marks == ([MIDDLE, TOP, MIDDLE] if layered else [TOP, MIDDLE])
                assert [ms for _, _, ms in vertical] == ([2143]*4 if layered else [4286, 2143, 2143])

    for yaw in SHOULDERS:
        recovered = Action()
        start = (yaw, TOP)
        lib.neck_recover(Pose(*start), c.byref(recovered))
        assert point_list(recovered) == [(yaw, MIDDLE), (yaw, 1800)]
        assert not recovered.pause_after_segment and not recovered.raised_sweep_mask
        check_path(start, recovered)
        lib.neck_center(Pose(*start), c.byref(recovered))
        assert point_list(recovered) == [(yaw, MIDDLE), (yaw, 1800), CENTER]
        check_path(start, recovered)
    manual = Action()
    lib.neck_manual(4, Pose(*CENTER), 1, c.byref(manual))
    assert check_path(CENTER, manual)[:3] == ((1445, TOP), 2, [MIDDLE, TOP])

    rng = random.Random(args.seed)
    at, last, high = CENTER, 0, 0
    flags, ascents, grades, ids = [], [], [], []
    holds = Counter()
    reservations = 0
    lib.neck_reset()
    for i in range(args.moves):
        tickets = [rng.getrandbits(32) for _ in range(5)]

        def pick():
            id_ = lib.neck_pick(Pose(*at), last, tickets[0])
            route = lib.neck_route(tickets[1]) if id_ >= 4 else 0
            return id_, route, lib.neck_grade_draw(tickets[2])

        if i % 127 == 7:
            lib.neck_reserve()
            canceled = pick()
            lib.neck_restore()
            reservations += 1
        id_, layered, grade = pick()
        if i % 127 == 7:
            assert (id_, layered, grade) == canceled
        assert 1 <= id_ <= 5 and 0 <= grade <= 2
        tempo = lib.neck_auto_tempo(id_, tickets[3])
        action = plan(id_, at, tempo, layered, high)
        lib.neck_grade(c.byref(action), id_, Pose(*at), grade)
        hold = lib.neck_auto_hold(id_, tickets[4])
        assert at[1] == 1800
        at, changes, marks, vertical = check_path(at, action)
        assert at[1] == 1800
        if changes:
            assert id_ in (4, 5) and hold in (200, 850)
            points = point_list(action)
            assert max(p for _, p in points) == TOP and points[action.pause_after_segment-1][1] == TOP
            assert marks == ([MIDDLE, TOP, MIDDLE] if layered else [TOP, MIDDLE])
            assert [ms for _, _, ms in vertical] == ([2143]*4 if layered else [4286, 2143, 2143])
            ascents.append(layered)
        else:
            assert id_ in (1, 2, 3) and hold == 0 and not marks
            assert all(p == 1800 for _, p in point_list(action))
        flags.append(bool(changes))
        holds[hold] += 1
        if id_ == 3:
            high = int(at[0] > CENTER[0])
        last = id_
        ids.append(id_)
        grades.append(grade)
    for i in range(0, len(ids)-19, 20):
        assert tuple(ids[i:i+20].count(k) for k in range(1, 6)) == QUOTA
        assert sum(flags[i:i+20]) == 4
    assert all(ascents[i]+ascents[i+1] == 1 for i in range(0, len(ascents)-1, 2))
    assert all(sorted(grades[i:i+4]) == [0, 1, 1, 2] for i in range(0, len(grades)-3, 4))
    print('HOST C: pitch tiers 1800/1880/1960; direct vertical rise 4286ms, layered 2143+2143ms, 1445<->1555 fixed-height sweep grades 1533/1179/885ms PASS')
    print(f'HOST C: {args.moves} seeded completed autos; true pitch-changing={sum(flags)} and level-only={len(flags)-sum(flags)}; per full 20-action bag 4/16, motif quotas {[ids.count(j) for j in range(1,6)]}, held top 200/850 then staged lower within each of the same lift actions PASS')
    print(f'HOST C: direct/layered={ascents.count(0)}/{ascents.count(1)}; holds={[holds[t] for t in (0,200,850)]}; sweep grades={[grades.count(g) for g in range(3)]}; canceled schedule/route/grade reservations={reservations} PASS')
    print('HOST C: separate fixed-yaw recovery has no schedule draw or scan; Monitor 0/a, 5/6/7, and down jog exact 1880 crossing/1800 floor PASS (stubs; no hardware)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('--seed', type=lambda v: int(v, 0), required=True)
    parser.add_argument('--moves', type=int, required=True)
    args = parser.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if 'plan_auto_action(' not in source:
        subprocess.run([sys.executable, str(PRIOR), str(args.source), '--seed', hex(args.seed),
                        '--moves', str(args.moves)], check=True)
        return
    assert args.moves >= 20
    native = runpy.run_path(str(PRIOR))['native_lib']
    native.__globals__['WRAPPERS'] += WRAPPERS
    for lib, action, pose, segment in native(source):
        verify(lib, action, pose, segment, args)


if __name__ == '__main__':
    main()
