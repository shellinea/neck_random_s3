"""Compare deterministic pure logic; run from an x64 Native Tools shell."""
from pathlib import Path
import hashlib
import os
import subprocess

LAB = Path(__file__).resolve().parents[1]
REFERENCE = LAB.parent / 'main' / 'neck_random.c'
WORK = LAB / 'build' / 'comparison'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def pure_c(path):
    source = path.read_text(encoding='utf-8-sig')

    def section(start, end):
        first = source.index(start)
        return source[first:source.index(end, first + 1)]

    headers = '#include <stdint.h>\n#include <stdbool.h>\n#include <stdlib.h>\n#include <math.h>\n#include <stdio.h>\n'
    return headers + section('#define BOARD_POWER_WAKEUP_PIN', 'static const char *TAG') + \
        section('typedef struct { int yaw;', 'static uint32_t duty_for') + \
        section('static int min_duration', '#define STR_INNER') + r'''
typedef position_t Pair;
static Pair pose(int y, int p) { return constrain((position_t){y,p}); }
static void home(int y, int p) {
    action_t a=plan_recenter((position_t){y,p});
    printf("home %d,%d:", y,p);
    for(unsigned i=0;i<a.count;i++) printf(" %d/%d/%d",a.seg[i].to.yaw,a.seg[i].to.pitch,a.seg[i].duration_ms);
    puts("");
}
static void brakes(void) {
    for(int ms=0;ms<=200;ms+=40) printf("brake %d %.2f\n",ms,brake_elapsed((float)ms));
}
'''


CPP = r'''
#include "motion.hpp"
#include <cstdio>
using Pair=neck::Pose;
static Pair pose(int y, int p) { return neck::constrain({y,p}); }
static void home(int y, int p) {
    const auto a=neck::recenter({y,p});
    printf("home %d,%d:", y,p);
    for(std::size_t i=0;i<a.count;i++) printf(" %d/%d/%d",a.legs[i].target.yaw,a.legs[i].target.pitch,a.legs[i].duration_ms);
    puts("");
}
static void brakes() {
    for(int ms=0;ms<=200;ms+=40) printf("brake %d %.2f\n",ms,neck::brake_elapsed((float)ms));
}
'''

CASES = r'''
int main(void) {
    static const int points[][2]={{1700,1800},{1700,1850},{1300,2000},{1555,1960},{1500,1800}};
    for(unsigned i=0;i<sizeof(points)/sizeof(points[0]);i++) {
        int y=points[i][0], p=points[i][1];
        Pair q=pose(y,p);
        printf("limit %d,%d: %d,%d\n",y,p,q.yaw,q.pitch);
        home(q.yaw,q.pitch);
    }
    brakes();
    return 0;
}
'''


def run(label, body, mode, extra=()):
    source = WORK / (label + ('.c' if mode == 'C' else '.cpp'))
    source.write_text(body + CASES, encoding='utf-8')
    exe = WORK / (label + '.exe')
    flags = ['/TC', '/std:c11'] if mode == 'C' else ['/TP', '/std:c++17', '/EHsc']
    cmd = ['cl', '/nologo', *flags, '/I' + str(LAB / 'main'), str(source), *map(str, extra), '/Fe:' + str(exe)]
    build = subprocess.run(cmd, cwd=WORK, capture_output=True)
    (WORK / (label + '.compile.stdout')).write_bytes(build.stdout)
    (WORK / (label + '.compile.stderr')).write_bytes(build.stderr)
    build.check_returncode()
    result = subprocess.run([str(exe)], cwd=WORK, capture_output=True)
    (WORK / (label + '.stdout')).write_bytes(result.stdout)
    (WORK / (label + '.stderr')).write_bytes(result.stderr)
    result.check_returncode()
    return result.stdout, result.stderr, result.returncode


def main():
    WORK.mkdir(parents=True, exist_ok=True)
    baseline = run('BASELINE', pure_c(REFERENCE), 'C')
    modified = run('MODIFIED', CPP, 'C++', (LAB/'main'/'geometry.cpp', LAB/'main'/'motion.cpp'))
    if baseline != modified:
        raise SystemExit('BASELINE != MODIFIED; read build/comparison stdout files')
    print('BASELINE == MODIFIED: exact stdout/stderr/exit for limit, recenter, brake')
    print(baseline[0].decode(), end='')
    restored = WORK / 'rollback-copy.c'
    if restored.is_file():
        if digest(restored) != digest(REFERENCE) or run('ROLLBACK', pure_c(restored), 'C') != baseline:
            raise SystemExit('ROLLBACK differs from BASELINE')
        print('ROLLBACK == BASELINE: original source SHA256 and execution')


if __name__ == '__main__':
    main()
