"""Verify and activate the motif-based motion planner; optionally build, never flash."""

import argparse
import difflib
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile


ROLE_DIR = Path(__file__).resolve().parent
ROOT = ROLE_DIR.parents[1]
ACTIVE = ROOT / 'main' / 'neck_random.c'
BASELINE = ROLE_DIR / 'before_motifs.c'
CANDIDATE = ROLE_DIR / 'neck_random.c'
PATCH = ROLE_DIR / 'DIFF.patch'
REPORT = ROLE_DIR / 'VERIFICATION.txt'
ROLLBACK = ROLE_DIR / 'ROLLBACK.sh'
BASELINE_SHA = '0e7708c8c49b1ca53e62cd58e148e22d1deda98aed23f2c2f0fdf5416f674828'
TAG = b'NECK_MOTIFS'
TEST_ARGS = ['--seed', '0x5eed1234', '--moves', '20000']


def sha(data):
    return hashlib.sha256(data).hexdigest()


def note(text):
    with REPORT.open('a', encoding='utf-8') as report:
        report.write(text + '\n')


def run(label, command, *, cwd=ROOT, env=None, log=None):
    argv = [str(item) for item in command]
    p = subprocess.run(argv, cwd=cwd, env=env, capture_output=True,
                       encoding='utf-8', errors='backslashreplace')
    note(f'\n{label}\ncwd={str(cwd)!r}\ncommand={argv!r}\nstdout={p.stdout!r}\n'
         f'stderr={p.stderr!r}\nexit={p.returncode}')
    print(f'{label}: {p.returncode}\n{p.stdout}{p.stderr}', end='', flush=True)
    if log is not None:
        log.write_text(f'STDOUT\n{p.stdout}\nSTDERR\n{p.stderr}\nBUILD_EXIT={p.returncode}\n', encoding='utf-8')
    p.check_returncode()
    return p.stdout


def check(label, source):
    return run(label, [sys.executable, ROLE_DIR / 'check_motifs.py', source, *TEST_ARGS])


def behavior(stdout):
    return tuple(line for line in stdout.splitlines() if not line.startswith('host_clang_command='))


def assert_motifs_scope(old, new):
    assert old != new and TAG in new, 'Candidate is not the motif-based firmware'
    before = old.replace(b'\r\n', b'\n')
    after = new.replace(b'\r\n', b'\n')
    fixed_defines = (
        b'BOARD_POWER_WAKEUP_PIN', b'POWER_ON_HOLD_MS', b'POWER_OFF_HOLD_MS',
        b'KEY_RELEASE_MS', b'HOME_SETTLE_MS', b'SERVO_COUNT', b'BOARD_POWER_EN_PIN',
        b'BOARD_POWER_PWM_PIN', b'YAW_CENTER_US', b'YAW_SWEEP_US', b'PITCH_CENTER_US',
        b'PITCH_MEASURED_MIN_US', b'PITCH_MEASURED_MAX_US', b'LIMIT_MARGIN_US',
        b'YAW_MIN_US', b'YAW_MAX_US', b'PITCH_MAX_US', b'YAW_SLOW_US_S', b'YAW_MID_US_S',
        b'YAW_FAST_US_S', b'PITCH_SLOW_US_S', b'PITCH_MID_US_S', b'PITCH_FAST_US_S',
        b'HOLD_SHORT_MS', b'HOLD_MID_MS', b'HOLD_LONG_MS',
        b'UPDATE_MS', b'PWM_HZ', b'PWM_BITS', b'MOVE_MIN_MS', b'BRAKE_MS',
    )

    def declaration(source, name):
        return re.findall(rb'(?m)^#define[ \t]+' + name + rb'[ \t]+[^\n]+$', source)

    for name in fixed_defines:
        base = declaration(before, name)
        assert len(base) == 1 and declaration(after, name) == base, (name, 'Changed a fixed definition')
    floor = declaration(after, b'PITCH_MIN_US')
    assert len(floor) == 1 and floor[0].split(maxsplit=2)[2].strip() in (
        b'PITCH_CENTER_US', b'(PITCH_CENTER_US)',
    ), 'Minimum pitch must be the calibrated centre'

    def find_function(source, name, optional=False):
        pattern = (rb'(?ms)^static [^\n;{}]+\b' + name +
                   rb'\([^\n;{}]*\)[ \t]*\{(?:[^\n]*\}\n|.+?^\}\n)')
        matches = re.findall(pattern, source)
        if not matches and optional:
            return b''
        assert len(matches) == 1, (name, 'Expected one matching function')
        return matches[0]

    # Keep the electrical interface, PWM mapping, and physical long-press behavior intact.
    for name in (b'clamp', b'yaw_span', b'duty_for', b'output', b'stop_requested', b'wait_for_start',
                 b'run_wait', b'start_pwm', b'home_and_standby'):
        assert find_function(after, name) == find_function(before, name), (name, 'Changed fixed geometry or hardware')
    for symbol in (b'servo_pins', b'servo_channels'):
        pattern = rb'(?m)^static const [^\n;]+\b' + symbol + rb'\[[^\n;]+;$'
        base = re.findall(pattern, before)
        assert len(base) == 1 and re.findall(pattern, after) == base, (symbol, 'Changed servo mapping')

    def gpio_setup(source):
        app = source.split(b'void app_main(void) {', 1)[1]
        return app.split(b'    gpio_config_t key=', 1)[1].split(b'    open_monitor();', 1)[0]

    assert gpio_setup(after) == gpio_setup(before), 'GPIO and hardware-hold setup changed'

    span = find_function(after, b'pitch_span', optional=True)
    if span:
        body = span.split(b'{', 1)[1].rsplit(b'}', 1)[0]
        assert re.sub(rb'\s+', b'', body) == b'returnPITCH_MAX_US-PITCH_CENTER_US;', body

    constrain = find_function(before, b'constrain')
    pitch_term = b'(float)abs(t)/pitch_span(t)'
    assert constrain.count(pitch_term) == 1
    allowed = (
        b'(float)t/(PITCH_MAX_US-PITCH_CENTER_US)', b'(float)abs(t)/(PITCH_MAX_US-PITCH_CENTER_US)',
        b'(float)t/pitch_span()', b'(float)t/pitch_span(t)',
    )
    after_geometry = find_function(after, b'constrain')
    assert any(after_geometry == constrain.replace(pitch_term, term, 1) for term in allowed), (
        'Combined geometry changed beyond the approved upward-only pitch span'
    )


def replace(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.motifs-', delete=False) as f:
        temp = Path(f.name)
        f.write(data)
    try:
        assert temp.read_bytes() == data
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def build(expect_changed):
    tools = Path('D:/Espressif/tools')
    ninja = tools / 'ninja/1.12.1/ninja.exe'
    env = os.environ.copy()
    env.update({
        'IDF_PATH': 'D:/Espressif/frameworks/esp-idf-v5.3.2',
        'IDF_PYTHON_ENV_PATH': 'D:/Espressif/python_env/idf5.3_py3.11_env',
        'ESP_ROM_ELF_DIR': 'D:/Espressif/tools/esp-rom-elfs/20240305',
        'GIT_CONFIG_COUNT': '1',
        'GIT_CONFIG_KEY_0': 'safe.directory',
        'GIT_CONFIG_VALUE_0': ROOT.as_posix(),
        'CCACHE_DISABLE': '1',
    })
    env['PATH'] = os.pathsep.join([
        str(tools / 'ccache/4.10.2/ccache-4.10.2-windows-x86_64'),
        str(ninja.parent),
        str(tools / 'cmake/3.30.2/bin'),
        str(tools / 'xtensa-esp-elf/esp-13.2.0_20240530/xtensa-esp-elf/bin'),
        str(Path(env['IDF_PYTHON_ENV_PATH']) / 'Scripts'),
        env.get('PATH', ''),
    ])
    log = ROLE_DIR / 'build_motifs.log'
    firmware = ROOT / 'build' / 'neck_random_s3.bin'
    old_image_sha = sha(firmware.read_bytes()) if firmware.exists() else None
    run('MOTIFS ESP-IDF BUILD', [ninja, '-C', 'build', '-j', '2'], env=env, log=log)
    image = firmware.read_bytes()
    assert image.startswith(b'\xe9') and TAG in image, 'Unexpected firmware image or runtime tag'
    if expect_changed:
        assert sha(image) != old_image_sha, 'First activation did not update the existing firmware image'
    note(f'firmware={firmware}\nbytes={len(image)}\nsha256={sha(image)}\n'
         f'build_log={log}\nNo serial access or flashing attempted.')
    print(f'{firmware} bytes={len(image)} sha256={sha(image)}')


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--build', action='store_true', help='build after successful activation, without flashing')
    args = p.parse_args()

    old = BASELINE.read_bytes()
    assert sha(old) == BASELINE_SHA, 'Unrecognized upper-mirror baseline; not modifying active source'
    new = CANDIDATE.read_bytes()
    assert_motifs_scope(old, new)
    assert TAG in new, 'Motifs runtime tag unexpectedly missing'
    before = ACTIVE.read_bytes()
    assert before in (old, new), 'Unexpected edits to active source; not overwriting them'
    note(f'\nMOTIFS TRANSACTION active={ACTIVE}\n'
         'changed=motif trajectory planner, automatic selection, Monitor motion controls and pitch floor\n'
         f'baseline_sha256={sha(old)}\ncandidate_sha256={sha(new)}')
    base = check('MOTIFS BASELINE', ACTIVE if before == old else BASELINE)

    patch = b''.join(difflib.diff_bytes(
        difflib.unified_diff, old.splitlines(keepends=True), new.splitlines(keepends=True),
        fromfile=b'a/neck_random.c', tofile=b'b/neck_random.c',
    ))
    git = shutil.which('git')
    if not git:
        raise FileNotFoundError('Git required to reapply the patch')
    bash = Path(git).parent.parent / 'bin' / 'bash.exe' if sys.platform == 'win32' else shutil.which('bash')
    if not bash:
        raise FileNotFoundError('Bash required to test rollback')
    ROLLBACK.chmod(0o755)
    with tempfile.TemporaryDirectory(dir=ROLE_DIR, prefix='motifs_check_') as td:
        scratch = Path(td)
        staged = scratch / 'neck_random.c'
        staged.write_bytes(new)
        check('MOTIFS MODIFIED CANDIDATE', staged)
        run('MOTIFS ROLLBACK SCRIPT', [bash, ROLLBACK, staged.name], cwd=scratch)
        restored = staged.read_bytes()
        assert restored == old, 'Rollback did not recover the exact upper-mirror baseline bytes'
        note(f'rollback_sha256={sha(restored)}')
        rolled = check('MOTIFS ROLLBACK', staged)
        assert behavior(rolled) == behavior(base), 'Rollback behavior differs from the baseline'
        diff = scratch / 'DIFF.patch'
        diff.write_bytes(patch)
        run('MOTIFS PATCH REAPPLY',
            [git, '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', diff], cwd=scratch)
        assert staged.read_bytes() == new, 'Patch reconstruction differs from the candidate'
        assert ACTIVE.read_bytes() == before, 'Active source changed during verification'
        replace(PATCH, diff.read_bytes())
        replace(CANDIDATE, staged.read_bytes())
        if before != new:
            replace(ACTIVE, CANDIDATE.read_bytes())

    assert ACTIVE.read_bytes() == CANDIDATE.read_bytes() == new
    assert BASELINE.read_bytes() == old
    note(f'MOTIFS ACTIVE sha256={sha(ACTIVE.read_bytes())}; upper-mirror baseline archived.')
    if args.build:
        build(expect_changed=(before != new))
        assert ACTIVE.read_bytes() == new
    for role in (CANDIDATE, PATCH, REPORT, ROLLBACK):
        data = role.read_bytes()
        assert data
        print(f'{role} bytes={len(data)} sha256={sha(data)}')


if __name__ == '__main__':
    main()
