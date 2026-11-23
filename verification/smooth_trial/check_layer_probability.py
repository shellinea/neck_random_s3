"""Host-check scan-triggered stochastic tier changes and immediate raised sweeps."""

import argparse
import ctypes as c
from pathlib import Path
import random
import re
import runpy
import subprocess
import sys
import tempfile


HERE = Path(__file__).resolve().parent
PRIOR = HERE / 'check_tier_residency.py'
FLAT, MID, TOP = 1800, 1880, 1960


WRAPPERS = r'''
__declspec(dllexport) unsigned switch_ticket(uint32_t ticket) { return should_switch_layer(ticket); }
__declspec(dllexport) void scan_plan(position_t from,unsigned id,unsigned grade,unsigned high,action_t *result) {
    *result=plan_scan_motif(from,id,grade,high!=0);
}
__declspec(dllexport) void scan_sample(position_t from,const segment_t *leg,float t,position_t *raw,position_t *emitted) {
    *raw=sample_segment(from,*leg,t);
    *emitted=constrain(*raw);
}
__declspec(dllexport) unsigned planned_stages(unsigned layered,unsigned park,int out[4]) {
    return lift_stages(out,layered!=0,park!=0);
}
__declspec(dllexport) unsigned pick_shape(uint32_t ticket) {
    static scan_rhythm_t rhythm={0}; return draw_scan_motif(&rhythm,ticket);
}
__declspec(dllexport) unsigned pick_grade(uint32_t ticket) {
    static sweep_grade_t grade={0}; return draw_sweep_grade(&grade,ticket);
}
__declspec(dllexport) int mock_lift(unsigned layered,unsigned park,unsigned mode) {
    scan_rhythm_t upper[2]={0};
    position_t current={1445,1800};
    monitor_t m={0};
    fake_now=0; key_level=0; key_change_at=-1;
    shutdown_armed=false; released_since=-1; off_pressed_since=-1;
    open_monitor();
    random_reads=0; random_mode=mode==2?1:0;
    injected=mode==1?'0':0; injection_at=2500000;
    seen_edges[0]=seen_edges[1]=0;
    previous_tier=-1; previous_at=0; idle_gap=0; watching=1;
    motion_result_t result=run_lift(&current,4,TEMPO_MID,layered!=0,park!=0,upper,&m,2);
    watching=0;
    if(mode==1) {
        if(result!=REPLACED || fake_now>2680000 || m.pending!=MONITOR_CENTER || random_reads) return 1;
        if(take_monitor_control(&m)!=MONITOR_CENTER) return 2;
        action_t home=plan_recenter(current);
        if(run_action(&current,&home,&m)!=FINISHED || current.pitch!=1800 || current.yaw!=1500) return 3;
    } else {
        if(result!=FINISHED || current.pitch!=(park?1800:1960)) return 4;
        if(seen_edges[1]!=3 || ((layered || park) && seen_edges[0]!=3)) return 5;
        if(idle_gap>180000) return 6;
        if(random_reads!=1+layered+park+(mode==2?2:0)) return 7;
        if(mode==2 && !upper[layered?0:1].last) return 8;
    }
    return 0;
}
__declspec(dllexport) int canceled_scan(void) {
    scan_rhythm_t rhythm={0}; monitor_t m={0};
    position_t current={1445,1880};
    key_level=0; key_change_at=-1; fake_now=0;
    random_reads=0; random_mode=0;
    injected='0'; injection_at=300000;
    motion_result_t result=run_scan(&current,&rhythm,&m,2,false);
    if(result!=REPLACED || m.pending!=MONITOR_CENTER || rhythm.last || rhythm.left[0] || rhythm.left[1] || rhythm.left[2]) return 1;
    return 0;
}
__declspec(dllexport) int arrival_direction(void) {
    monitor_t m={0};
    key_level=0; key_change_at=-1; fake_now=0;
    injected=0; random_reads=0; random_mode=0;
    for(unsigned high=0;high<2;high++) {
        scan_rhythm_t rhythm={.wide_start_high=high!=0};
        position_t current={1500,1880};
        motion_result_t result=run_scan(&current,&rhythm,&m,2,true);
        if(result!=FINISHED || current.yaw!=(high?1445:1555) || current.pitch!=1880) return 1;
        if(rhythm.last || rhythm.left[0] || rhythm.left[1] || rhythm.left[2] || random_reads) return 2;
    }
    scan_rhythm_t rhythm={.wide_start_high=true};
    position_t from_left={1445,1960};
    if(run_scan(&from_left,&rhythm,&m,2,true)!=FINISHED || from_left.yaw!=1555 || from_left.pitch!=1960 || random_reads) return 3;
    return 0;
}
__declspec(dllexport) int monitor_check(void) {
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
    monitor_byte(&m,'a'); if(take_monitor_control(&m)!=MONITOR_RESUME || monitor_hold_idle(&m)) return 4;
    position_t here=jog_step((position_t){1555,1881},MONITOR_JOG_DOWN,3);
    if(here.yaw!=1555 || here.pitch!=1880) return 5;
    here=jog_step(here,MONITOR_JOG_DOWN,500);
    if(here.yaw!=1555 || here.pitch!=1800) return 6;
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
void *memcpy(void *dst,const void *src,unsigned long long n) {
    volatile unsigned char *out=dst;
    const volatile unsigned char *in=src;
    for(unsigned long long i=0;i<n;i++) out[i]=in[i];
    return dst;
}
'''
    stubs = stubs.replace('static uint32_t issued_duty[2];', '''static uint32_t issued_duty[2];
    static unsigned random_mode,random_reads,watching,seen_edges[2];
    static int previous_tier=-1;
    static int64_t previous_at,idle_gap;
''')
    stubs = stubs.replace('static uint32_t esp_random(void) { return 42; }', '''static uint32_t esp_random(void) {
    unsigned call=random_reads++;
    return random_mode && call==0 ? 99 : 0;
}''')
    stubs = stubs.replace('issued_duty[ch]=duty; return 0;', '''issued_duty[ch]=duty;
        if(watching && ch==1) {
            int tier=duty==1540?0:duty==1606?1:-1;
            if(tier>=0) {
                if(issued_duty[0]==1184) seen_edges[tier]|=1;
                if(issued_duty[0]==1274) seen_edges[tier]|=2;
                if(tier==previous_tier && fake_now-previous_at>idle_gap) idle_gap=fake_now-previous_at;
            }
            previous_tier=tier; previous_at=fake_now;
        }
        return 0;''')
    with tempfile.TemporaryDirectory(dir=HERE, ignore_cleanup_errors=True) as temp:
        path, dll = Path(temp) / 'layer_probability.c', Path(temp) / 'layer_probability.dll'
        path.write_text(stubs + re.sub(r'^#include .*$', '', source, flags=re.M) + WRAPPERS, encoding='utf-8')
        clang = 'D:/Espressif/tools/esp-clang/16.0.1-fe4f10a809/esp-clang/bin/clang.exe'
        cmd = [clang, '--target=x86_64-pc-windows-msvc', '-O2', '-fno-builtin', '-nostdlib',
               '-fuse-ld=lld', '-shared', '-Wl,/noentry', str(path), '-o', str(dll)]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode:
            print(f'host_clang_command={cmd!r} exit={proc.returncode} stdout={proc.stdout!r} stderr={proc.stderr!r}', flush=True)
        proc.check_returncode()
        lib = c.CDLL(str(dll))
        try:
            yield lib, Action, Pose, Segment
        finally:
            c.windll.kernel32.FreeLibrary(c.c_void_p(lib._handle))


def verify(lib, Action, Pose, Segment, source, args):
    lib.switch_ticket.argtypes = [c.c_uint32]
    lib.scan_plan.argtypes = [Pose, c.c_uint, c.c_uint, c.c_uint, c.POINTER(Action)]
    lib.scan_plan.restype = None
    lib.scan_sample.argtypes = [Pose, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)]
    lib.scan_sample.restype = None
    lib.planned_stages.argtypes = [c.c_uint, c.c_uint, c.POINTER(c.c_int)]
    for method in (lib.pick_shape, lib.pick_grade):
        method.argtypes = [c.c_uint32]
    assert [lib.switch_ticket(i) for i in range(100)] == [1]*10+[0]*90
    assert lib.switch_ticket(109) and not lib.switch_ticket(110)
    assert not lib.switch_ticket(0xFFFFFFFF)
    for layered in (0, 1):
        for park in (0, 1):
            stage = (c.c_int*4)()
            n = lib.planned_stages(layered, park, stage)
            assert list(stage[:n]) == ([MID] if layered else [])+[TOP]+([MID, FLAT] if park else [])
            assert (error := lib.mock_lift(layered, park, 0)) == 0, (layered, park, error)
    assert (error := lib.mock_lift(1, 1, 1)) == 0, ('Monitor interrupt', error)
    assert (error := lib.mock_lift(1, 1, 2)) == 0, ('raised miss then switch', error)
    assert (error := lib.canceled_scan()) == 0, ('canceled scan mutated bag', error)
    assert (error := lib.arrival_direction()) == 0, ('arrival sweep nearest/persisted direction', error)
    assert (error := lib.monitor_check()) == 0, ('Monitor / jog', error)

    raw, sent = Pose(), Pose()
    endpoints = ((FLAT, 1340, 1660), (MID, 1445, 1555), (TOP, 1445, 1555))
    for pitch, left, right in endpoints:
        for grade in range(3):
            for id_ in (1, 2, 3):
                for high in (0, 1):
                    for yaw in (left, 1500, right):
                        a = Action()
                        lib.scan_plan(Pose(yaw, pitch), id_, grade, high, c.byref(a))
                        assert 0 < a.count <= 2 and a.name and not a.hold_ms
                        origin = (yaw, pitch)
                        for leg in a.seg[:a.count]:
                            endpoint = leg.to.values()
                            assert endpoint[1] == pitch and left <= endpoint[0] <= right and leg.duration_ms >= 400
                            for t in (0, .15, .49, .5, .51, .85, 1):
                                lib.scan_sample(Pose(*origin), c.byref(leg), t, c.byref(raw), c.byref(sent))
                                assert raw.values() == sent.values() and sent.pitch == pitch and left <= sent.yaw <= right
                            origin = endpoint
                        if yaw == 1500 and id_ < 3:
                            span = 55 if pitch == FLAT else 35
                            duration = (767, 590, 443)[grade] if pitch == FLAT else (777, 597, 448)[grade]
                            assert a.count == 2 and a.pause_after_segment == 1
                            assert [leg.to.yaw for leg in a.seg[:2]] == [1500+(-span if id_ == 1 else span), 1500]
                            assert [leg.duration_ms for leg in a.seg[:2]] == [duration]*2
                        if id_ == 3:
                            duration = (3547, 2728, 2728)[grade] if pitch == FLAT else (1533, 1179, 885)[grade]
                            assert not a.pause_after_segment and a.seg[a.count-1].to.yaw == (left if high else right)
                            cross_origin = right if high else left
                            assert a.seg[a.count-1].duration_ms == duration
                            for t in (.49, .51):
                                lib.scan_sample(Pose(cross_origin, pitch), c.byref(a.seg[a.count-1]), t, c.byref(raw), c.byref(sent))
                                assert sent.yaw != 1500 and sent.pitch == pitch

    rng = random.Random(args.seed)
    switches = sum(lib.switch_ticket(rng.getrandbits(32)) for _ in range(args.moves))
    rounds = args.moves//16
    for _ in range(rounds):
        shape, grade = ([method(rng.getrandbits(32)) for _ in range(16)] for method in (lib.pick_shape, lib.pick_grade))
        assert [shape.count(i) for i in (1, 2, 3)] == [5, 5, 6]
        assert [grade.count(i) for i in (0, 1, 2)] == [4, 8, 4]
    compact = ''.join(source.split())
    assert 'result==FINISHED&&should_switch_layer(esp_random())' in compact
    assert '}while(!should_switch_layer(esp_random()));' in compact
    print(f'HOST C: exact switch residues 0..9 / 100; {switches}/{args.moves} seeded switch tickets, distribution not quota; firmware guards random draw after completed flat/raised scans PASS')
    print('HOST C: raised half +/-35us holds pitch, 777/597/448ms; raised full 1445<->1555 at fixed pitch, 1533/1179/885ms, no midpoint stop; flat durations unchanged PASS')
    print(f'HOST C: {rounds} 16-sweep shape/grade bags remain 5/5/6 and 4/8/4; direct/layered and staged descent with entry-wide sweep, no extra idle gap; seeded miss repeats at same tier; canceled scan spends no transition PASS')
    print('HOST C: native mocked Monitor 0 interrupted motion and parked; 5/6/7 live controls and down jog floor kept PASS (stubs; no hardware)')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path)
    p.add_argument('--seed', type=lambda v: int(v, 0), required=True)
    p.add_argument('--moves', type=int, required=True)
    args = p.parse_args()
    source = args.source.read_text(encoding='utf-8')
    if 'should_switch_layer(' not in source:
        subprocess.run([sys.executable, str(PRIOR), str(args.source), '--seed', hex(args.seed),
                        '--moves', str(args.moves)], check=True)
        return
    assert args.moves >= 16
    for lib, action, pose, segment in native_lib(source):
        verify(lib, action, pose, segment, source, args)


if __name__ == '__main__':
    main()
