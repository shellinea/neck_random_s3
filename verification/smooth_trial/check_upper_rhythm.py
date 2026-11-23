"""Compare three-level sweep rhythm on the same seeded inputs in native firmware C."""
import argparse
import ctypes as c
from pathlib import Path
import random
import runpy
import subprocess
import sys

HERE=Path(__file__).resolve().parent
WRAPPERS=r'''
void *memset(void *dst,int value,unsigned long long size) {
    volatile unsigned char *p=dst;
    for(unsigned long long i=0;i<size;i++) p[i]=(unsigned char)value;
    return dst;
}
static upper_rhythm_t upper_state[2];
__declspec(dllexport) void rhythm_plan(unsigned id,position_t from,unsigned layered,unsigned high,
    unsigned automatic,unsigned tempo,uint32_t seed,unsigned forced,unsigned grade,action_t *out) {
    upper_rhythm_t local[2]={0};
    if(id>=4) *out=plan_rhythmic_lift(id,from,(tempo_t)tempo,layered!=0,automatic!=0,
        automatic?upper_state:local,seed,forced);
    else {
        *out=id==3?plan_wide(from,high!=0):plan_action_kind(id,from,TEMPO_MID,false);
        if(automatic) apply_sweep_grade(out,id,from,grade);
    }
}
__declspec(dllexport) void upper_one(unsigned id,position_t start,unsigned grade,unsigned high,action_t *out) {
    *out=(action_t){0}; add_upper_motif(out,&start,id,grade,high!=0);
}
__declspec(dllexport) void flat_one(unsigned id,position_t start,unsigned grade,unsigned high,action_t *out) {
    *out=id==3?plan_wide(start,high!=0):plan_action_kind(id,start,TEMPO_MID,false);
    apply_sweep_grade(out,id,start,grade);
}
__declspec(dllexport) unsigned upper_pick(uint32_t ticket) {
    static upper_rhythm_t r={0}; return draw_upper_motif(&r,ticket);
}
__declspec(dllexport) unsigned rhythm_holds(unsigned index) { return index?SMALL_OUT_HOLD_MS:SWEEPS_PER_RAISED_VISIT; }
'''


def verify(lib, OldAction, Pose, Segment, args):
    class Action(c.Structure):
        _fields_=OldAction._fields_+[('upper_short_hold_mask',c.c_uint)]
    for name, signature in {
        'rhythm_plan':[c.c_uint,Pose,*([c.c_uint]*7),c.POINTER(Action)],
        'flat_one':[c.c_uint,Pose,c.c_uint,c.c_uint,c.POINTER(Action)],
        'upper_one':[c.c_uint,Pose,c.c_uint,c.c_uint,c.POINTER(Action)],
        'neck_pick':[Pose,c.c_uint,c.c_uint32], 'neck_route':[c.c_uint32],
        'neck_grade_draw':[c.c_uint32], 'neck_center':[Pose,c.POINTER(Action)],
        'upper_pick':[c.c_uint32], 'sample':[Pose,c.POINTER(Segment),c.c_float,c.POINTER(Pose),c.POINTER(Pose)],
    }.items():
        fn=getattr(lib,name); fn.argtypes=signature
        if name in ('rhythm_plan','flat_one','upper_one','neck_center','sample'): fn.restype=None

    assert lib.current_controls()==0
    assert [lib.rhythm_holds(i) for i in (0,1)]==[2,150]
    assert [lib.room_for(p) for p in (1800,1840,1880,1960)]==[160,96,55,55]
    assert [lib.neck_limit(i) for i in range(8)]==[1340,1500,1660,1800,1800,1880,1960,5]
    out,flat,upper=Action(),Action(),Action()
    raw,bounded=Pose(),Pose()
    # Compare all grade/direction/shape combinations on both raised levels against the flat render.
    for p in (1880,1960):
        for grade in range(3):
            for shape in (1,2,3):
                for yf,yu in ((1340,1445),(1500,1500),(1660,1555)):
                    for high in (0,1):
                        lib.flat_one(shape,Pose(yf,1800),grade,high,c.byref(flat))
                        lib.upper_one(shape,Pose(yu,p),grade,high,c.byref(upper))
                        assert upper.count==flat.count>0
                        assert upper.upper_short_hold_mask==(1<<(flat.pause_after_segment-1) if flat.pause_after_segment else 0)
                        for f,u in zip(flat.seg[:flat.count],upper.seg[:upper.count]):
                            d=f.to.yaw-1500
                            assert u.to.values()==(1500+(1 if d>=0 else -1)*((abs(d)*55+80)//160),p)
                            assert u.duration_ms==f.duration_ms

    rng=random.Random(args.seed)
    for _ in range(50):
        bag=[lib.upper_pick(rng.getrandbits(32)) for _ in range(16)]
        assert [bag.count(i) for i in (1,2,3)]==[5,5,6]
    origin=(1500,1800); last=0; high=0; ids=[]; changes=0; visits={1880:0,1960:0}; max_legs=0
    for _ in range(args.moves):
        id_=lib.neck_pick(Pose(*origin),last,rng.getrandbits(32))
        layered=lib.neck_route(rng.getrandbits(32)) if id_>=4 else 0
        grade=lib.neck_grade_draw(rng.getrandbits(32))
        lib.rhythm_plan(id_,Pose(*origin),layered,high,1,1,rng.getrandbits(32),0,grade,c.byref(out))
        max_legs=max(max_legs,out.count)
        assert 0<out.count<=len(out.seg) and not out.upper_short_hold_mask>>out.count
        path=[leg.to.values() for leg in out.seg[:out.count]]
        vertical=[]; horizontal_in_visit=[]; n=None; pitch=origin[1]
        for idx,leg in enumerate(out.seg[:out.count]):
            end=leg.to.values()
            assert origin!=end and (origin[1]==end[1] or origin[0]==end[0])
            if end[1]!=pitch:
                if n is not None: horizontal_in_visit.append(n)
                vertical.append(end[1]); pitch=end[1]
                n=0 if pitch>1800 else None
            elif n is not None:
                n+=1
                assert 1445<=end[0]<=1555
            if out.upper_short_hold_mask&(1<<idx):
                assert pitch in visits and end[0] in (1481,1519)
            for t in (0.25,0.5,0.75):
                lib.sample(Pose(*origin),c.byref(leg),t,c.byref(raw),c.byref(bounded))
                assert raw.values()==bounded.values()
            origin=end
        assert origin[1]==1800
        if id_>=4:
            changes+=1
            assert vertical==([1880,1960,1880,1800] if layered else [1960,1880,1800])
            assert all(2<=n<=4 for n in horizontal_in_visit)
            for p in vertical[:-1]: visits[p]+=1
            top=out.pause_after_segment-1
            assert path[top][1]==1960 and path[top+1][1]==1880
        else:
            assert not vertical and not out.upper_short_hold_mask
        ids.append(id_); last=id_
        if id_==3: high=int(origin[0]>1500)
    for i in range(0,args.moves-19,20):
        assert [ids[i:i+20].count(k) for k in (1,2,3,4,5)]==[5,5,6,2,2]
    for id_ in (4,5):
        lib.rhythm_plan(id_,Pose(1500,1800),1,0,0,1,0x1234,2,1,c.byref(out))
        assert out.seg[out.count-1].to.pitch==1960 and not out.pause_after_segment
    lib.neck_center(Pose(1555,1960),c.byref(out))
    assert [leg.to.values() for leg in out.seg[:out.count]]==[(1555,1880),(1555,1800),(1500,1800)]
    print('HOST C: 1880/1960 reproduce flat half/full yaw leg durations and pauses across grades; 150ms half-edge pause; independent 5:5:6 upper shape quotas PASS')
    print(f'HOST C: {args.moves} completed autos, {changes} pitch-changing / {args.moves-changes} flat-only; two horizontal motifs per raised visit, visits={visits}, max_legs={max_legs}; top hold before staged fall; bounds PASS')
    print('HOST C: Monitor keys preserved; u/i demonstrate both levels and hold top; 0 stages 1960->1880->1800 without sweeps PASS (no hardware)')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('--seed',type=lambda v:int(v,0),required=True)
    parser.add_argument('--moves',type=int,required=True)
    args=parser.parse_args()
    s=args.source.read_text(encoding='utf-8')
    prior=HERE/'check_lift_frequency.py'
    if 'plan_rhythmic_lift(' not in s:
        subprocess.run([sys.executable,str(prior),str(args.source),'--seed',hex(args.seed),'--moves',str(args.moves)],check=True)
        return
    native=runpy.run_path(str(HERE/'check_three_levels.py'))['native_lib']
    control=runpy.run_path(str(prior))['WRAPPERS'].split('__declspec(dllexport) int current_controls',1)[1]
    native.__globals__['WRAPPERS']+=WRAPPERS+'__declspec(dllexport) int current_controls'+control
    for lib,action,pose,segment in native(s): verify(lib,action,pose,segment,args)


if __name__=='__main__': main()
