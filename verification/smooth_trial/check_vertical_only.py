import argparse
from pathlib import Path
import ctypes as c
import runpy,random,subprocess,sys

HERE=Path(__file__).resolve().parent
C=r'''
__declspec(dllexport) unsigned route(int layered,int park,int *arr) { return lift_stages(arr,layered,park); }
__declspec(dllexport) int enter_yaw(int yaw) { return lift_entry_yaw(yaw); }
__declspec(dllexport) int gate(uint32_t ticket) { return should_switch_layer(ticket); }
__declspec(dllexport) int choose_route(uint32_t ticket) { static ascent_route_t bag={0}; return draw_ascent_route(&bag,ticket); }
__declspec(dllexport) int jog_yaw(int yaw,int pitch,int right) {
    return jog_step((position_t){yaw,pitch},right?MONITOR_JOG_RIGHT:MONITOR_JOG_LEFT,3).yaw;
}
__declspec(dllexport) int mock_vertical(int yaw,int layered,int park) {
    monitor_t m={0}; position_t from={yaw,1800};
    fake_now=0; key_level=0; key_change_at=-1; injected=0; open_monitor();
    int expected=lift_entry_yaw(yaw);
    output(from,0); watch_start_yaw=duty_for(expected); watch_enabled=1; watch_early_yaw=0;
    motion_result_t r=run_lift(&from,yaw,TEMPO_MID,layered,park,&m);
    watch_enabled=0;
    if(r!=FINISHED || watch_early_yaw) return -1;
    if(from.yaw!=expected || from.pitch!=(park?1800:1960)) return -2;
    return fake_now/1000;
}
'''

def verify(lib,args):
    for f in (lib.gate,lib.choose_route): f.argtypes=[c.c_uint32]
    lib.route.argtypes=[c.c_int,c.c_int,c.POINTER(c.c_int)]
    got=(c.c_int*4)()
    for l in range(2):
        for park in range(2):
            n=lib.route(l,park,got)
            assert list(got)[:n]==([1880] if l else [])+[1960]+([1880,1800] if park else [])
    assert [i for i in range(100) if lib.gate(i)]==list(range(15))
    rng=random.Random(args.seed)
    choices=[lib.choose_route(rng.getrandbits(32)) for _ in range(args.moves)]
    assert all(sum(choices[i:i+2])==1 for i in range(0,args.moves-1,2))
    fired=sum(lib.gate(rng.getrandbits(32)) for i in range(args.moves))
    assert abs(fired/args.moves-.15)<.02
    for yaw,expected in ((1340,1445),(1445,1445),(1480,1480),(1500,1500),(1540,1540),(1555,1555),(1660,1555)):
        assert lib.enter_yaw(yaw)==expected
        for p in (1801,1880,1960):
            for right in (0,1): assert lib.jog_yaw(expected,p,right)==expected
        for l in (0,1):
            for park in (0,1):
                d=lib.mock_vertical(yaw,l,park)
                assert (8500 <= d <= 10100 if park else 4200 <= d <= 5500), (yaw,l,park,d)
    assert lib.jog_yaw(1500,1800,0)==1497 and lib.jog_yaw(1500,1800,1)==1503
    print(f'HOST C: switch gate 15/100; seeded={fired}/{args.moves}; paired direct/layered={choices.count(0)}/{choices.count(1)} PASS')
    print('HOST C: mocked PWM fixed yaw above 1800 (including jog lock); keep current yaw or nearest safe edge; direct/staged lift and descending 1960->1880->1800 PASS')

def main():
    parser=argparse.ArgumentParser(); parser.add_argument('source',type=Path); parser.add_argument('--seed',type=lambda v:int(v,0)); parser.add_argument('--moves',type=int); args=parser.parse_args()
    s=args.source.read_text(encoding='utf-8')
    if 'lift_entry_yaw(' not in s:
        subprocess.run([sys.executable,str(HERE/'check_layer_probability.py'),str(args.source),'--seed',hex(args.seed),'--moves',str(args.moves)],check=True);return
    native=runpy.run_path(str(HERE/'check_three_levels.py'))['native_lib']
    native.__globals__['WRAPPERS']=C
    for lib,*_ in native(s): verify(lib,args)

if __name__=='__main__':main()
