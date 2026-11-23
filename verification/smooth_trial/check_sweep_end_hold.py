import argparse
from collections import Counter
from pathlib import Path
import random,runpy,subprocess,sys

HERE=Path(__file__).resolve().parent
C=r'''
__declspec(dllexport) unsigned hold_pick(uint32_t draw) { return sweep_end_hold_ms(draw); }
__declspec(dllexport) int mock_sweep_hold(unsigned id) {
    position_t start={id==3?1340:1500,1800}, here=start;
    monitor_t m={0};
    key_level=0; key_change_at=-1; open_monitor(); fake_now=0; injected=0;
    action_t a=id==3?plan_wide(here,false):plan_action(id,here,TEMPO_MID);
    if(run_action(&here,&a,&m)!=FINISHED) return 1;
    int64_t baseline=fake_now; position_t end=here;
    scan_rhythm_t r={0}; r.left[id-1]=1;
    fake_now=0; here=start;
    if(run_scan(&here,&r,&m)!=FINISHED || fake_now-baseline!=2000000) return 2;
    if(here.yaw!=end.yaw || here.pitch!=end.pitch) return 3;
    fake_now=0; here=start; r=(scan_rhythm_t){0}; r.left[id-1]=1;
    injection_at=baseline+100000; injected='0';
    if(run_scan(&here,&r,&m)!=REPLACED || m.pending!=MONITOR_CENTER) return 4;
    if(fake_now!=injection_at || here.yaw!=end.yaw || here.pitch!=end.pitch) return 5;
    return 0;
}
__declspec(dllexport) unsigned unchanged(void) {
    int stages[4]; unsigned n=lift_stages(stages,false,true);
    return n==3 && stages[0]==1960 && stages[1]==1880 && stages[2]==1800 &&
        LAYER_SWITCH_PERCENT==15 && SMALL_OUT_HOLD_MS==150 && HOLD_SHORT_MS==200;
}
'''
def main():
    p=argparse.ArgumentParser();p.add_argument('source',type=Path);p.add_argument('--seed',type=lambda v:int(v,0));p.add_argument('--moves',type=int);a=p.parse_args()
    src=a.source.read_text(encoding='utf-8')
    if 'sweep_end_hold_ms(' not in src:
        subprocess.run([sys.executable,str(HERE/'check_vertical_only.py'),str(a.source),'--seed',hex(a.seed),'--moves',str(a.moves)],check=True)
        print('HOST C: baseline auto sweeps complete without any additional endpoint dwell')
        return
    native=runpy.run_path(str(HERE/'check_three_levels.py'))['native_lib']; native.__globals__['WRAPPERS']=C
    for lib,*_ in native(src):
        assert [lib.hold_pick(i) for i in range(4)]==[0,0,2000,3000]
        rng=random.Random(a.seed); counts=Counter(lib.hold_pick(rng.getrandbits(32)) for _ in range(a.moves))
        assert all(abs(counts[ms]/a.moves-target)<.02 for ms,target in [(0,.5),(2000,.25),(3000,.25)])
        for side in (1,2,3): assert (rc:=lib.mock_sweep_hold(side))==0,(side,rc)
        assert lib.unchanged()
        print(f'HOST C: endpoint hold choices 0/2000/3000ms = 50/25/25; seeded draws {[counts[i] for i in (0,2000,3000)]}/{a.moves} PASS')
        print('HOST C: mocked half and full sweep end before the new delay; Monitor 0 interrupts delay; internal 150ms, lift dwell 200ms, 15% trigger and staged return preserved PASS')
if __name__=='__main__': main()
