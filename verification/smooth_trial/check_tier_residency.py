"""Host-check the shared sweep planner, tier residence and live cancellation."""
import argparse
import ctypes as c
from pathlib import Path
import random
import runpy
import subprocess
import sys

HERE=Path(__file__).resolve().parent
C=r'''
__declspec(dllexport) void scan_plan(position_t from,unsigned shape,unsigned grade,unsigned high,action_t *out) {
    *out=plan_scan_motif(from,shape,grade,high!=0);
}
__declspec(dllexport) unsigned stages(unsigned layered,unsigned park,unsigned hold,lift_stage_t out[4]) {
    return lift_stages(out,layered!=0,park!=0,hold);
}
__declspec(dllexport) unsigned limits(unsigned i) {
    const unsigned vals[]={PITCH_CENTER_US,PITCH_MIDDLE_US,PITCH_MAX_US,SWEEPS_PER_ROUND,FLAT_ROUNDS_BEFORE_LIFT,SMALL_OUT_HOLD_MS};
    return vals[i];
}
__declspec(dllexport) unsigned choose(uint32_t ticket) {
    static scan_rhythm_t bag={0}; return draw_scan_motif(&bag,ticket);
}
__declspec(dllexport) unsigned grade_pick(uint32_t ticket) {
    static sweep_grade_t bag={0}; return draw_sweep_grade(&bag,ticket);
}
__declspec(dllexport) int mock_lift(unsigned layered,unsigned park,unsigned abort) {
    scan_rhythm_t upper[2]={0};
    position_t current={1445,1800}; monitor_t m={0};
    fake_now=0; key_level=0; key_change_at=-1;
    open_monitor();
    injection_at=3000000; injected=abort?'0':0;
    motion_result_t result=run_lift(&current,4,TEMPO_MID,layered!=0,park!=0,upper,200,&m,0);
    if(abort) {
        if(result!=REPLACED || m.pending!=MONITOR_CENTER || fake_now>3180000) return 1;
        if(take_monitor_control(&m)!=MONITOR_CENTER) return 2;
        action_t home=plan_recenter(current);
        if(run_action(&current,&home,&m)!=FINISHED || current.pitch!=1800 || current.yaw!=1500) return 3;
    } else {
        if(result!=FINISHED || current.pitch!=(park?1800:1960)) return 4;
        if(!upper[1].last || ((layered || park) && !upper[0].last)) return 5;
        if(fake_now<25000000) return 6;
    }
    return 0;
}
'''


class Stage(c.Structure):
    _fields_=[('pitch',c.c_int),('scans',c.c_uint),('hold_ms',c.c_uint)]
    def values(self): return self.pitch,self.scans,self.hold_ms


def verify(lib,Action,Pose,args):
    lib.scan_plan.argtypes=[Pose,c.c_uint,c.c_uint,c.c_uint,c.POINTER(Action)]
    lib.scan_plan.restype=None
    lib.stages.argtypes=[c.c_uint,c.c_uint,c.c_uint,c.POINTER(Stage)]
    for method in (lib.choose,lib.grade_pick): method.argtypes=[c.c_uint32]
    assert [lib.limits(i) for i in range(6)]==[1800,1880,1960,16,2,150]
    held=(Stage*4)()
    for layered in (0,1):
        for park in (0,1):
            n=lib.stages(layered,park,850,held)
            expected=([(1880,16,0)] if layered else [])+[(1960,16,850 if park else 0)]
            if park: expected.extend([(1880,16,0),(1800,0,0)])
            assert [s.values() for s in held[:n]]==expected
            assert (rc:=lib.mock_lift(layered,park,0))==0,rc
    assert (rc:=lib.mock_lift(1,1,1))==0,rc
    assert lib.current_controls()==0
    for p in (1880,1960):
        for shape in (1,2,3):
            for grade in (0,1,2):
                for high in (0,1):
                    for y1,y2 in ((1340,1445),(1500,1500),(1660,1555)):
                        a,b=Action(),Action()
                        lib.scan_plan(Pose(y1,1800),shape,grade,high,c.byref(a))
                        lib.scan_plan(Pose(y2,p),shape,grade,high,c.byref(b))
                        assert 0<a.count==b.count<=2 and a.pause_after_segment==b.pause_after_segment
                        for flat,upper in zip(a.seg[:a.count],b.seg[:b.count]):
                            d=flat.to.yaw-1500
                            y=1500+(1 if d>=0 else -1)*((abs(d)*55+80)//160)
                            assert upper.to.values()==(y,p) and upper.duration_ms==flat.duration_ms
    rng=random.Random(args.seed)
    n=args.moves//16
    for _ in range(n):
        draw=[lib.choose(rng.getrandbits(32)) for _ in range(16)]
        assert [draw.count(i) for i in (1,2,3)]==[5,5,6]
        speeds=[lib.grade_pick(rng.getrandbits(32)) for _ in range(16)]
        assert [speeds.count(i) for i in (0,1,2)]==[4,8,4]
    print(f'HOST C: {n} shared 16-sweep rounds; 5/5/6 left/right/full, speed grades 4/8/4, matching yaw durations and 150ms half-sweep pause on all three tiers PASS')
    print('HOST C: 32 flat sweeps before next lift; route plans 16 sweeps per raised visit, staged descent 1960->1880->1800; complete direct/layered auto and manual runs exercised with stub PWM PASS')
    print('HOST C: Monitor 0 interrupts the raised sequence and parks; 5/6/7 and jog retained PASS (no hardware)')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('source',type=Path)
    p.add_argument('--seed',type=lambda v:int(v,0),required=True);p.add_argument('--moves',type=int,required=True)
    args=p.parse_args();s=args.source.read_text(encoding='utf-8'); prior=HERE/'check_upper_rhythm.py'
    if 'FLAT_ROUNDS_BEFORE_LIFT' not in s:
        subprocess.run([sys.executable,str(prior),str(args.source),'--seed',hex(args.seed),'--moves',str(args.moves)],check=True);return
    native=runpy.run_path(str(HERE/'check_three_levels.py'))['native_lib']
    controls=runpy.run_path(str(HERE/'check_lift_frequency.py'))['WRAPPERS'].split('__declspec(dllexport) int current_controls',1)[1]
    native.__globals__['WRAPPERS']=C+'__declspec(dllexport) int current_controls'+controls
    for lib,act,pose,_ in native(s): verify(lib,act,pose,args)


if __name__=='__main__':main()
