"""Run the action/planner and non-blocking reader C functions with host stubs."""
import argparse
import ctypes as c
from pathlib import Path
import random
import re
import subprocess
import sys
import tempfile

p = argparse.ArgumentParser()
p.add_argument('source', type=Path)
p.add_argument('--seed', type=lambda v: int(v, 0), required=True)
p.add_argument('--moves', type=int, required=True)
a = p.parse_args()
source = a.source.read_text(encoding='utf-8')
here = Path(__file__).resolve().parent
if 'NECK_ACTION_KEYS' not in source:
    assert 'random_target(current,&hold_ms)' in source and 'poll_monitor(' not in source
    subprocess.run([sys.executable, str(here / 'check_motion.py'), str(a.source),
                    '--seed', hex(a.seed), '--moves', str(a.moves)], check=True)
    print('BASE C SOURCE: automatic strokes; no 1..5 serial input')
    sys.exit(0)

prelude = r'''
typedef _Bool bool;
#define true 1
#define false 0
#define NULL ((void*)0)
typedef unsigned int uint32_t;
typedef long long int64_t;
typedef long long ssize_t;
typedef int gpio_num_t;
typedef int ledc_channel_t;
typedef unsigned int TickType_t;
int _fltused;
#define LEDC_CHANNEL_0 0
#define LEDC_CHANNEL_1 1
#define LEDC_LOW_SPEED_MODE 0
#define LEDC_TIMER_0 0
#define ESP_LOGI(...) ((void)0)
#define ESP_ERROR_CHECK(e) ((void)(e))
#define ledc_set_duty(...) 0
#define ledc_update_duty(...) 0
#define pdMS_TO_TICKS(ms) (ms)
#define CONFIG_ESP_CONSOLE_UART 1
#define CONFIG_ESP_CONSOLE_UART_NUM 0
#define CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG 1
#define O_RDONLY 0
#define O_NONBLOCK 1
static int abs(int x) { return x<0?-x:x; }
static long lroundf(float x) { return x>=0?(long)(x+0.5f):(long)(x-0.5f); }
static int64_t fake_now, injection_at;
static int key_level;
static int tx[2];
static unsigned char injected;
static int gpio_get_level(int ignored) { return key_level; }
static int64_t esp_timer_get_time(void) { return fake_now; }
static TickType_t xTaskGetTickCount(void) { return (TickType_t)(fake_now/1000); }
static void vTaskDelay(TickType_t ms) { fake_now+=ms*1000; }
static void vTaskDelayUntil(TickType_t *wake,TickType_t ms) { *wake+=ms; fake_now=*wake*1000LL; }
static int open(const char *path,int flags) { return path[5]=='u'?3:4; }
static ssize_t read(int fd,void *buf,unsigned long long n) {
    unsigned char ch=(unsigned char)tx[fd-3]; tx[fd-3]=0;
    if(!ch && fd==4 && injected && fake_now>=injection_at) { ch=injected; injected=0; }
    if(!ch) return -1;
    *(unsigned char*)buf=ch;
    return 1;
}
'''
wrappers = r'''
__declspec(dllexport) void get_action(unsigned key,int yaw,int pitch,int fast,action_t *out) {
    *out=plan_action(key,(position_t){yaw,pitch},fast!=0);
}
__declspec(dllexport) void get_point(int yaw,int pitch,const segment_t *s,float t,position_t *raw,position_t *sent) {
    *raw=sample_segment((position_t){yaw,pitch},*s,t);
    *sent=constrain(*raw);
}
__declspec(dllexport) int test_control(void) {
    monitor_t m={0};
    open_monitor();
    tx[0]='1'; tx[1]='5'; poll_monitor(0);
    poll_monitor(&m); if(m.pending || m.fast) return 1;
    for(int i=1;i<=5;i++) { tx[i%2]='0'+i; poll_monitor(&m); if(m.pending!=i) return 2; }
    m.pending=0;
    tx[0]='f'; tx[1]='\r'; poll_monitor(&m); if(m.pending || !m.fast) return 3;
    tx[1]='s'; poll_monitor(&m); if(m.pending || m.fast) return 4;
    position_t cur={1010,1650};
    segment_t wide=plan_action(1,cur,0).seg[0];
    fake_now=0; injection_at=2000000; injected='3';
    motion_result_t result=move_segment(&cur,wide,&m);
    if(result!=REPLACED || m.pending!=3 || fake_now!=2160000 || cur.yaw<=1010 || cur.yaw>=1690) return 5;
    segment_t next=plan_action(m.pending,cur,m.fast).seg[0];
    if(sample_segment(cur,next,0).yaw!=cur.yaw || sample_segment(cur,next,0).pitch!=cur.pitch) return 6;
    m.pending=0;
    if(move_segment(&cur,next,&m)!=FINISHED || !inside(cur)) return 7;
    key_level=1; shutdown_armed=1; off_pressed_since=fake_now-5000000LL;
    if(move_segment(&cur,next,&m)!=SHUTDOWN) return 8;
    return 0;
}
'''

class Pose(c.Structure):
    _fields_ = [('yaw', c.c_int), ('pitch', c.c_int)]

    def values(self):
        return self.yaw, self.pitch


class Segment(c.Structure):
    _fields_ = [('to', Pose), ('path', c.c_int), ('bow_us', c.c_int), ('duration_ms', c.c_int)]


class Action(c.Structure):
    _fields_ = [('seg', Segment * 2), ('count', c.c_uint), ('hold_ms', c.c_uint), ('name', c.c_char_p)]


def load(pos):
    return abs(pos.yaw-1350)/380 + abs(pos.pitch-1650)/(180 if pos.pitch < 1650 else 80)


clang = Path('D:/Espressif/tools/esp-clang/16.0.1-fe4f10a809/esp-clang/bin/clang.exe')
with tempfile.TemporaryDirectory(dir=here) as td:
    src, dll = Path(td)/'actions_host.c', Path(td)/'actions_host.dll'
    prefix = source.split('static void start_pwm(', 1)[0]
    src.write_text(prelude + re.sub(r'^#include .*$', '', prefix, flags=re.M) + wrappers, encoding='utf-8')
    command = [str(clang), '--target=x86_64-pc-windows-msvc', '-O2', '-fno-builtin',
               '-nostdlib', '-fuse-ld=lld', '-shared', '-Wl,/noentry', str(src), '-o', str(dll)]
    proc = subprocess.run(command, capture_output=True, text=True)
    print(f'host_clang_command={command!r} exit={proc.returncode} stdout={proc.stdout!r} stderr={proc.stderr!r}')
    proc.check_returncode()
    lib = c.CDLL(str(dll))
    try:
        lib.get_point.argtypes = [c.c_int, c.c_int, c.POINTER(Segment), c.c_float, c.POINTER(Pose), c.POINTER(Pose)]
        assert (rc := lib.test_control()) == 0, f'control case {rc}'
        rng = random.Random(a.seed)
        at, raw, sent = Pose(1350, 1650), Pose(), Pose()
        seen = set()
        max_load = 0.0
        for _ in range(a.moves):
            key, fast = rng.randrange(1, 6), rng.randrange(2)
            plan = Action()
            lib.get_action(key, *at.values(), fast, c.byref(plan))
            seen.add((key, fast))
            start = at.values()
            assert plan.count == (2 if key == 4 else 1)
            for seg in plan.seg[:plan.count]:
                for t in (0, 0.1, 0.3, 0.5, 0.7, 0.9, 1):
                    lib.get_point(*at.values(), c.byref(seg), t, c.byref(raw), c.byref(sent))
                    assert (r := load(sent)) <= 1.000001
                    # At most a microsecond of correction for endpoint quantization.
                    assert abs(raw.yaw-sent.yaw) <= 1 and abs(raw.pitch-sent.pitch) <= 1
                    max_load = max(max_load, r)
                assert sent.values() == seg.to.values()
                yat, pat = at.values()
                yh = (160, 220)[fast]
                ph = (65, 90)[fast]
                assert abs(seg.to.yaw-yat)*1875 <= yh*seg.duration_ms
                pd = abs(seg.to.pitch-pat)
                if seg.path == 1: pd += 4*seg.bow_us
                if seg.path == 2: pd = (10*pd+6)//7
                assert pd*1875 <= ph*seg.duration_ms
                # Occasionally replan from a motion sample as if superseded mid-stroke.
                if key != 4 and rng.randrange(8) == 0:
                    lib.get_point(*at.values(), c.byref(seg), rng.random(), c.byref(raw), c.byref(sent))
                at = Pose(*sent.values())
            if key == 4:
                assert at.values() == start
        assert len(seen) == 10
        print(f'HOST C: {a.moves} actions, all 5 keys x 2 speeds, max sampled load={max_load:.3f}, speed bounds PASS')
        print('HOST C: UART/USB read stubs, no queued standby command, ignored Enter, s/f, 160ms brake and restart from current pose, physical shutdown priority PASS')
    finally:
        c.windll.kernel32.FreeLibrary(c.c_void_p(lib._handle))
