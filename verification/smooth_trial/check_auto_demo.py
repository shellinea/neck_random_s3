"""Execute firmware planner, selector and monitor functions in a native host harness."""
import argparse
import ast
from collections import Counter
import ctypes as c
from pathlib import Path
import random
import re
import subprocess
import tempfile


class Pose(c.Structure):
    _fields_ = [('yaw', c.c_int), ('pitch', c.c_int)]

    def values(self):
        return self.yaw, self.pitch


class Segment(c.Structure):
    _fields_ = [('to', Pose), ('path', c.c_int), ('bow_us', c.c_int), ('duration_ms', c.c_int)]


def load(pos):
    return abs(pos.yaw - 1350) / 380 + abs(pos.pitch - 1650) / (180 if pos.pitch < 1650 else 80)


def integer_define(source, name):
    return int(re.search(rf'^#define {name}\s+(\d+)\s*$', source, re.M)[1])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('source', type=Path)
    parser.add_argument('--seed', type=lambda v: int(v, 0), required=True)
    parser.add_argument('--moves', type=int, required=True)
    args = parser.parse_args()
    assert args.moves >= 1000
    source = args.source.read_text(encoding='utf-8')
    here = Path(__file__).resolve().parent
    autoplay = 'NECK_AUTO_DEMO' in source
    if not autoplay:
        assert 'NECK_ACTION_KEYS' in source and 'no autoplay' in source and 'pick_auto_action(' not in source

    # Reuse the prior input, timing, and hardware stubs without importing its CLI.
    old_harness = ast.parse((here / 'check_action_keys.py').read_text(encoding='utf-8'))
    shared = {statement.targets[0].id: ast.literal_eval(statement.value)
              for statement in old_harness.body
              if isinstance(statement, ast.Assign) and isinstance(statement.targets[0], ast.Name)
              and statement.targets[0].id in ('prelude', 'wrappers')}
    prelude = shared['prelude'] + '\nstatic uint32_t esp_random(void) { return 0; }\n'
    wrappers = shared['wrappers']
    if autoplay:
        wrappers += '''
__declspec(dllexport) unsigned select_action(int yaw,int pitch,unsigned last,unsigned broad_run,uint32_t ticket) {
    return pick_auto_action((position_t){yaw,pitch},last,broad_run,ticket);
}
__declspec(dllexport) unsigned broad(unsigned action) { return broad_action(action); }
__declspec(dllexport) unsigned select_fast(unsigned last_fast,uint32_t ticket) {
    return pick_auto_fast(last_fast!=0,ticket);
}
__declspec(dllexport) int test_extra_keys(void) {
    monitor_t m={0};
    for(int i=6;i<=8;i++) { monitor_byte(&m,'0'+i); if(m.pending!=i) return i; }
    return 0;
}
'''

    capacity = int(re.search(r'segment_t seg\[(\d+)\]', source)[1])

    class Action(c.Structure):
        _fields_ = [('seg', Segment * capacity), ('count', c.c_uint),
                    ('hold_ms', c.c_uint), ('name', c.c_char_p)]

    clang = Path('D:/Espressif/tools/esp-clang/16.0.1-fe4f10a809/esp-clang/bin/clang.exe')
    with tempfile.TemporaryDirectory(dir=here) as td:
        src, dll = Path(td) / 'firmware_host.c', Path(td) / 'firmware_host.dll'
        prefix = source.split('static void start_pwm(', 1)[0]
        src.write_text(prelude + re.sub(r'^#include .*$', '', prefix, flags=re.M) + wrappers, encoding='utf-8')
        flags = ['--target=x86_64-pc-windows-msvc', '-O2', '-fno-builtin', '-nostdlib',
                 '-fuse-ld=lld', '-shared', '-Wl,/noentry']
        cmd = [str(clang), *flags, str(src), '-o', str(dll)]
        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode:
            print(f'compile command={cmd!r} exit={proc.returncode} stdout={proc.stdout!r} stderr={proc.stderr!r}', flush=True)
        proc.check_returncode()
        lib = c.CDLL(str(dll))
        try:
            verify(lib, Action, source, args, autoplay)
        finally:
            c.windll.kernel32.FreeLibrary(c.c_void_p(lib._handle))


def verify(lib, action_type, source, args, autoplay):
    lib.get_action.argtypes = [c.c_uint, c.c_int, c.c_int, c.c_int, c.POINTER(action_type)]
    lib.get_action.restype = None
    lib.get_point.argtypes = [c.c_int, c.c_int, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)]
    lib.get_point.restype = None
    if autoplay:
        lib.select_action.argtypes = [c.c_int, c.c_int, c.c_uint, c.c_uint, c.c_uint]
        lib.select_action.restype = c.c_uint
        lib.broad.argtypes = [c.c_uint]
        lib.broad.restype = c.c_uint
        lib.select_fast.argtypes = [c.c_uint, c.c_uint]
        lib.select_fast.restype = c.c_uint
        assert (rc := lib.test_extra_keys()) == 0, f'new digit {rc} control failure'
        assert {key for key in range(1, 9) if lib.broad(key)} == {1, 3, 6, 8}
        assert [sum(lib.select_fast(previous, ticket) for ticket in range(100))
                for previous in (0, 1)] == [62, 35]
    assert (rc := lib.test_control()) == 0, f'monitor control failure {rc}'

    caps = [tuple(integer_define(source, f'{axis}_{speed}_US_S') for axis in ('YAW', 'PITCH'))
            for speed in ('SLOW', 'FAST')]
    max_id = 8 if autoplay else 5
    stat = Counter()
    worst_load = 0.0
    rng = random.Random(args.seed)
    raw, sent, plan = Pose(), Pose(), action_type()

    def action(key, at, fast):
        nonlocal worst_load
        lib.get_action(key, *at.values(), fast, c.byref(plan))
        assert 1 <= plan.count <= len(plan.seg) and plan.name, (key, at.values(), plan.count)
        assert plan.count == (2 if key in (4, 8) else 1)
        initial = at.values()
        yaws = [at.yaw]
        for seg in plan.seg[:plan.count]:
            assert seg.duration_ms > 0
            previous = at.values()
            for i in range(25):
                lib.get_point(*at.values(), c.byref(seg), i / 24, c.byref(raw), c.byref(sent))
                actual = sent.values()
                worst_load = max(worst_load, load(sent))
                assert load(sent) <= 1.000001, (key, at.values(), i, actual)
                assert all(abs(x - y) <= 1 for x, y in zip(raw.values(), actual)), (key, at.values(), i, raw.values(), actual)
                for axis, (x, y) in enumerate(zip(previous, actual)):
                    # A full 1us allowance for two pulse quantization errors, plus a tiny FP margin.
                    maximum_delta = caps[fast][axis] * seg.duration_ms / 24000 + 1.02
                    assert abs(x - y) <= maximum_delta, (key, at.values(), i, actual, caps[fast])
                previous = actual
                yaws.append(sent.yaw)
            assert sent.values() == seg.to.values()
            at = Pose(*sent.values())
        if key == 4:
            assert at.values() == initial, (key, initial, at.values())
        return at, max(yaws) - min(yaws)

    # Explicitly cover every action and tempo from representative wide/central postures.
    for key in range(1, max_id + 1):
        for fast in (0, 1):
            for at in (Pose(1350, 1650), Pose(1010, 1650), Pose(1690, 1650), Pose(1580, 1660), Pose(1120, 1640)):
                action(key, at, fast)

    at = Pose(1350, 1650)
    last = 0
    broad_run = 0
    last_fast = 0
    for _ in range(args.moves):
        if autoplay:
            key = lib.select_action(*at.values(), last, broad_run, rng.randrange(100))
            assert 1 <= key <= max_id and key != last, (key, last, at.values())
            is_broad = lib.broad(key)
            if last == 0:
                assert is_broad
            if last in (1, 8):
                assert key not in (1, 8)
            if broad_run == 2:
                assert not is_broad
            broad_run = broad_run + 1 if is_broad else 0
            stat['broad'] += is_broad
            fast = lib.select_fast(last_fast, rng.randrange(100))
        else:
            key = rng.randrange(1, max_id + 1)
            fast = rng.randrange(2)
        at, span = action(key, at, fast)
        stat[key] += 1
        stat['fast'] += fast
        stat['wide'] += span >= 350
        stat['returns_center'] += at.values() == (1350, 1650) and key != 4
        last = key
        last_fast = fast

    mode = 'automatic selector' if autoplay else 'manual input sequence; no autoplay'
    print(f'HOST C: {mode}; {args.moves} actions seed={args.seed:#x}; '
          f'planned counts={[stat[key] for key in range(1, max_id+1)]}; large yaw strokes (>=350us)={stat["wide"]}; '
          f'center endpoints (excluding nod return)={stat["returns_center"]}')
    print(f'HOST C: all {max_id} actions x 2 speeds, envelopes and sampled speed limits PASS; maximum load={worst_load:.3f}')
    print('HOST C: simulated Monitor and power key PASS; no serial device or board connected')
    if autoplay:
        assert all(stat[key] for key in range(1, max_id + 1))
        assert stat['broad'] > args.moves / 2 and 0 < stat['fast'] < args.moves
        assert not stat['returns_center']
        print(f'HOST C: broad-template actions={stat["broad"]}/{args.moves}; randomized fast={stat["fast"]}/{args.moves}; '
              'no exact repeats, no successive edge sweeps, at most two broad actions in a row')


if __name__ == '__main__':
    main()
