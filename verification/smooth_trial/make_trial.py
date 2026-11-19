"""Create and verify a standalone experiment without editing the live project."""
import difflib
import hashlib
import json
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

folder = Path(__file__).resolve().parent
root = folder.parents[1]
original = root / 'main' / 'neck_random.c'
baseline = folder / 'baseline.c'
modified = folder / 'neck_random.c'
diff = folder / 'DIFF.patch'
rollback = folder / 'ROLLBACK.sh'
report = folder / 'VERIFICATION.txt'
check = folder / 'check_motion.py'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def note(value):
    with report.open('a', encoding='utf-8') as file:
        file.write(value + '\n')


def run(label, command, cwd=root):
    proc = subprocess.run(command, cwd=cwd, capture_output=True, text=True,
                          encoding='utf-8', errors='backslashreplace')
    note(f'\n{label}\ncwd={str(cwd)!r}\ncommand={command!r}\n'
         f'stdout={proc.stdout!r}\nstderr={proc.stderr!r}\nexit={proc.returncode}')
    print(f'{label}: exit={proc.returncode}', flush=True)
    if proc.stdout:
        print(proc.stdout, end='', flush=True)
    if proc.stderr:
        print(proc.stderr, end='', flush=True)
    proc.check_returncode()
    return proc.stdout


def verify(label, path):
    return run(label, [sys.executable, str(check), str(path), '--seed', '0x5eed1234', '--moves', '20000'])


original_bytes = original.read_bytes()
if (folder / 'before_action_keys.c').exists():
    raise SystemExit('This historical trial is superseded; do not regenerate the current four-role set.')
if sha(original_bytes) != '652b6d5cafc33e852ac160bb57994116a55e9910b47ab24050ee37b5ccb74597':
    raise SystemExit('Trial generator requires the original V8 source; refusing to overwrite rollback baseline.')
if not report.exists():
    report.write_text('Neck motion isolated candidate; no board flashing or hardware measurement.\n', encoding='utf-8')
else:
    note('\nRETRY: previous command output above. If the failure was in the MODIFIED model, '
         'the dwell-probability parser has been corrected. If MSYS bash could not start, '
         'rerun with locally approved sandbox escalation.')
note(f'original={original}\noriginal_sha256={sha(original_bytes)}')
base_output = verify('BASELINE', original)
baseline.write_bytes(original_bytes)

crlf = b'\r\n' in original_bytes
src = original_bytes.decode('utf-8').replace('\r\n', '\n')


def replace(old, new):
    global src
    assert src.count(old) == 1, old
    src = src.replace(old, new, 1)


def replace_func(start, next_text, new):
    a = src.index(start)
    b = src.index(next_text, a)
    replace(src[a:b], new)


replace('static const char *TAG="NECK_RANDOM_V8";', '''/* Action amplitudes are per-side permille of the existing safe envelope. */
#define STROKE_AMP_MIN 550
#define STROKE_AMP_MAX 780
#define ACCENT_MIN 0
#define ACCENT_MAX 120
#define LONG_HOLD_AMP 700
#define TEMPO_MIN_PCT 80
#define TEMPO_MAX_PCT 100
#define MOVE_MIN_MS 1100
_Static_assert(STROKE_AMP_MAX+ACCENT_MAX<=900,"stroke headroom");
static const char *TAG="NECK_SMOOTH_TRIAL";''')
replace_func('static position_t random_target(', '/* All motion writes', '''static position_t random_target(position_t current,unsigned *hold_ms) {
    /* Give each stroke one intent and a small answering motion on the other axis. */
    const bool yaw_leads=random_range(0,3)!=0;
    const int offset=yaw_leads?current.yaw-YAW_CENTER_US:current.pitch-PITCH_CENTER_US;
    const int span=yaw_leads?yaw_span(offset):pitch_span(offset);
    /* From a reached extreme of the leading axis, sweep through center to the other side. */
    const int sign=abs(offset)*2>=span?(offset<0?1:-1):(random_range(0,1)?1:-1);
    const int amp=random_range(STROKE_AMP_MIN,STROKE_AMP_MAX);
    const int accent_sign=random_range(0,1)?1:-1;
    const int accent=random_range(ACCENT_MIN,ACCENT_MAX);
    position_t p={YAW_CENTER_US,PITCH_CENTER_US};
    if(yaw_leads) {
        p.yaw+=sign*yaw_span(sign)*amp/1000;
        p.pitch+=accent_sign*pitch_span(accent_sign)*accent/1000;
    } else {
        p.pitch+=sign*pitch_span(sign)*amp/1000;
        p.yaw+=accent_sign*yaw_span(accent_sign)*accent/1000;
    }
    /* Long dwell is a rare accent, not a rule tied to the mechanical end stop. */
    if(amp>=LONG_HOLD_AMP && random_range(0,3)==0) *hold_ms=random_range(450,900);
    else *hold_ms=random_range(0,1)?random_range(80,180):0;
    return constrain(p);
}
''')
replace_func('static int move_duration(', 'static bool move_to(', '''static int move_duration(position_t from,position_t to) {
    /* Quintic peak derivative=1.875. Pick one speed scale, never change it mid-stroke. */
    const int tempo=random_range(TEMPO_MIN_PCT,TEMPO_MAX_PCT);
    const int yaw_cap_pct=YAW_SPEED_US_S*tempo;
    const int pitch_cap_pct=PITCH_SPEED_US_S*tempo;
    const int y=(abs(to.yaw-from.yaw)*187500+yaw_cap_pct-1)/yaw_cap_pct;
    const int p=(abs(to.pitch-from.pitch)*187500+pitch_cap_pct-1)/pitch_cap_pct;
    int duration=MOVE_MIN_MS;
    if(duration<y) duration=y;
    if(duration<p) duration=p;
    return duration;
}
''')
replace('''            position_t target=random_target(current);
            int duration=move_duration(current,target);
            ESP_LOGI(TAG,"move from=%d,%d target=%d,%d duration_ms=%d",
                current.yaw,current.pitch,target.yaw,target.pitch,duration);''', '''            unsigned hold_ms;
            position_t target=random_target(current,&hold_ms);
            int duration=move_duration(current,target);
            ESP_LOGI(TAG,"stroke from=%d,%d target=%d,%d duration_ms=%d hold_ms=%u",
                current.yaw,current.pitch,target.yaw,target.pitch,duration,hold_ms);''')
replace('running=run_wait(random_range(400,1400));', 'running=run_wait(hold_ms);')

candidate = (src.replace('\n', '\r\n') if crlf else src).encode('utf-8')
assert candidate != original_bytes
modified.write_bytes(candidate)
diff.write_bytes(b''.join(difflib.diff_bytes(difflib.unified_diff,
    original_bytes.splitlines(keepends=True), candidate.splitlines(keepends=True),
    fromfile=b'a/neck_random.c', tofile=b'b/neck_random.c')))
rollback.write_bytes(b'''#!/bin/sh
set -eu
[ "$#" -eq 1 ] || { printf '%s\\n' 'Usage: ROLLBACK.sh TARGET_COPY' >&2; exit 2; }
here=$(CDPATH= cd "$(dirname "$0")" && pwd)
case "$1" in -*) target="./$1";; *) target="$1";; esac
[ -f "$target" ] || { printf '%s\\n' 'Target must be an existing copy.' >&2; exit 2; }
cp "$here/baseline.c" "$target"
''')
rollback.chmod(0o755)
note(f'candidate_sha256={sha(modified.read_bytes())}\n'
     'changed=random_target() destination/dwell, move_duration() tempo, app_main() endpoint hold branch; '
     'move_to(), limits/clamp, pins, PWM, key sequence untouched')
verify('MODIFIED', modified)

git = shutil.which('git')
assert git
bash = Path(git).resolve().parent.parent / 'bin' / 'bash.exe' if sys.platform == 'win32' else Path(shutil.which('bash'))
assert bash.is_file()
with tempfile.TemporaryDirectory(prefix='check_', dir=folder) as temp:
    scratch = Path(temp)
    restored = scratch / 'neck_random.c'
    restored.write_bytes(candidate)
    run('ROLLBACK SCRIPT', [str(bash), str(rollback), restored.name], scratch)
    restored_bytes = restored.read_bytes()
    note(f'rollback_sha256={sha(restored_bytes)}')
    assert restored_bytes == original_bytes
    assert verify('ROLLBACK', restored) == base_output
    run('PATCH REAPPLY', [git, '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', str(diff)], scratch)
    assert restored.read_bytes() == candidate
    modified.write_bytes(restored.read_bytes())
    assert modified.read_bytes() == candidate

    entry = next(e for e in json.loads((root / 'build' / 'compile_commands.json').read_text(encoding='utf-8'))
                 if Path(e['file']).name == original.name)
    output = scratch / 'neck_random.obj'
    command = entry['command'].rsplit(' -o ', 1)[0] + f' -o "{output}" -c "{modified}"'
    run('ESP32-S3 CROSS-COMPILE C SOURCE', command, Path(entry['directory']))
    note(f'cross_compile_object_bytes={output.stat().st_size}')

assert original.read_bytes() == original_bytes
note('PASS patch reconstruction, standalone rollback, same restored model output, original source unchanged; '
     'compiled translation unit only, not linked firmware.')
for path in (modified, diff, report, rollback):
    data = path.read_bytes()
    assert data
    print(f'{path} sha256={sha(data)} bytes={len(data)}')
