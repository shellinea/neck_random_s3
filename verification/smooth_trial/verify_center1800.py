"""Verify and activate the 1800 us yaw-center recalibration; optionally build, never flash."""

import argparse
import difflib
import hashlib
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROLE_DIR = Path(__file__).resolve().parent
ROOT = ROLE_DIR.parents[1]
ACTIVE = ROOT / 'main' / 'neck_random.c'
BASELINE = ROLE_DIR / 'before_center1800.c'
CANDIDATE = ROLE_DIR / 'neck_random.c'
PATCH = ROLE_DIR / 'DIFF.patch'
REPORT = ROLE_DIR / 'VERIFICATION.txt'
ROLLBACK = ROLE_DIR / 'ROLLBACK.sh'
BASELINE_SHA = '2b8e1344ada82554508c9ae80a646e026b466e7c4e75d1881ee866ad5903780a'
TAG = b'NECK_BALANCED'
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
    return run(label, [sys.executable, ROLE_DIR / 'check_balanced.py', source, *TEST_ARGS])


def behavior(stdout):
    return tuple(line for line in stdout.splitlines() if not line.startswith('host_clang_command='))


def assert_center_scope(old, new):
    new_text = new.replace(b'\r\n', b'\n')
    for name, value in {
        b'YAW_CENTER_US': b'1800',
        b'YAW_SWEEP_US': b'530',
        b'YAW_MIN_US': b'(YAW_CENTER_US - YAW_SWEEP_US)',
        b'YAW_MAX_US': b'(YAW_CENTER_US + YAW_SWEEP_US)',
    }.items():
        rows = re.findall(rb'^#define ' + name + rb'[ \t]+([^\n]+)$', new_text, re.M)
        assert len(rows) == 1 and re.sub(rb'[ \t]+', b'', rows[0]) == value.replace(b' ', b''), name
    assert b'YAW_MEASURED_MIN_US' not in new_text and b'YAW_MEASURED_MAX_US' not in new_text

    def strip_tuning(source, candidate):
        marker = rb'(?ms)^static tempo_t tune_auto_tempo\([^\n]*\)[ \t]*\{.+?^\}\n'
        if candidate:
            def check_tune_helper(match):
                body = match[0].split(b'{', 1)[1].rsplit(b'}', 1)[0]
                body = re.sub(rb'/\*.*?\*/', b'', body, flags=re.S)
                assert re.sub(rb'\s+', b'', body) == b'returnid<=2&&yaw_span_us>=800?TEMPO_FAST:tempo;'
                return b''
            source, count = re.subn(marker, check_tune_helper, source)
            assert count == 1, 'Expected one auto tempo helper'
        else:
            assert not re.search(marker, source)
        begin = b'            int span=action_yaw_span(current,action);\n'
        end = b'            action.hold_ms=manual?monitor.hold_ms:pick_hold_ms(id,esp_random());'
        assert source.count(begin) == 1 and source.count(end) == 1
        left, right = source.split(begin, 1)
        tune, right = right.split(end, 1)
        if candidate:
            assert b'tune_auto_tempo(' in tune and b'plan_scheduled_action(' in tune
            declared = re.findall(rb'\btempo_t[ \t]+(\w+)[ \t]*=', tune)
            assignments = re.findall(rb'\b(\w+)[ \t]*=(?!=)', tune)
            assert set(assignments) <= {b'tempo', b'action', b'span', *declared}, tune
            calls = re.findall(rb'\b(\w+)[ \t]*\(', tune)
            assert set(calls) <= {b'if', b'tune_auto_tempo', b'plan_scheduled_action', b'action_yaw_span'}, tune
        else:
            assert not tune, 'Expected no tempo adjustment in baseline'
        return left + begin + end + right

    def fingerprint(data, candidate):
        source = data.replace(b'\r\n', b'\n')
        # Allow only the calibration description, keeping the documented power sequence exact.
        source, count = re.subn(rb'/\*[^\n]+\n(?:(?! \* Key GPIO12)[^\n]+\n)*(?= \* Key GPIO12)',
                                b'/* calibration description\n', source, count=1)
        assert count == 1
        source = re.sub(rb'^#define YAW_(?:CENTER_US|MEASURED_MIN_US|MEASURED_MAX_US|SWEEP_US|MIN_US|MAX_US) [^\n]*\n',
                        b'', source, flags=re.M)

        def pose_yaw(match):
            yaw, pitch = match[2].rsplit(b',', 1)
            assert yaw.strip()
            return match[1] + b'@yaw@,' + pitch + b'}'

        start = b'static action_t plan_action('
        stop = b'static int action_yaw_span('
        left, remainder = source.split(start, 1)
        planner, right = remainder.split(stop, 1)
        sections = re.split(rb'(?m)(^    case [1-8]:\n)', planner)
        assert len(sections) == 17
        for k in range(1, 9):
            arm = sections[2*k]
            if k in (1, 2):
                arm, count = re.subn(rb'(^[ \t]*to\.yaw=)[^;\n]+;', rb'\1@yaw@;', arm, flags=re.M)
                assert count == 1
            if k in (4, 5, 7, 8):
                arm, count = re.subn(rb'(to=\(position_t\)\{)([^\n}]+)\}', pose_yaw, arm)
                assert count == 2
            sections[2*k] = arm
        source = left + start + b''.join(sections) + stop + right

        followup = (
            b'position_t to={YAW_CENTER_US+(id==1?-120:120),PITCH_CENTER_US};' if candidate else
            b'position_t to={id==1?1380:1620,PITCH_CENTER_US};'
        )
        assert source.count(followup) == 1
        source = source.replace(followup, b'position_t to={@yaw@,PITCH_CENTER_US};', 1)
        source, count = re.subn(
            rb'if\(manual_center\)[ \t\n]*ESP_LOGI\(TAG,\s*"TEST READY: centered at [^"\n]+; holds until next key"(?:,[^;]+)?\);',
            b'if(manual_center) @test_center_log@;', source)
        assert count == 1
        return strip_tuning(source, candidate)

    before, after = fingerprint(old, False), fingerprint(new, True)
    if before != after:
        difference = b''.join(difflib.diff_bytes(difflib.unified_diff,
                             before.splitlines(keepends=True), after.splitlines(keepends=True)))
        raise AssertionError(f'Unexpected changes outside yaw recalibration scope:\n{difference.decode("utf-8", "replace")}')


def replace(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.center1800-', delete=False) as f:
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
    log = ROLE_DIR / 'build_center1800.log'
    firmware = ROOT / 'build' / 'neck_random_s3.bin'
    old_image_sha = sha(firmware.read_bytes()) if firmware.exists() else None
    run('CENTER1800 ESP-IDF BUILD', [ninja, '-C', 'build', '-j', '2'], env=env, log=log)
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
    assert sha(old) == BASELINE_SHA, 'Unrecognized center/hold baseline; not modifying active source'
    new = CANDIDATE.read_bytes().replace(b'\r\n', b'\n')
    if b'\r\n' in old:
        new = new.replace(b'\n', b'\r\n')
    assert new != old and b'TEST READY:' in new
    assert_center_scope(old, new)
    assert TAG in new, 'Balanced runtime tag unexpectedly missing'
    before = ACTIVE.read_bytes()
    assert before in (old, new), 'Unexpected edits to active source; not overwriting them'
    note(f'\nCENTER1800 TRANSACTION active={ACTIVE}\n'
         'changed=YAW center/bounds, mirrored horizontal/diagonal targets, scheduled horizontal follow-up, '
         'auto tempo tuning and test-center log\n'
         f'baseline_sha256={sha(old)}\ncandidate_sha256={sha(new)}')
    base = check('CENTER1800 BASELINE', ACTIVE if before == old else BASELINE)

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
    with tempfile.TemporaryDirectory(dir=ROLE_DIR, prefix='center1800_check_') as td:
        scratch = Path(td)
        staged = scratch / 'neck_random.c'
        staged.write_bytes(new)
        check('CENTER1800 MODIFIED CANDIDATE', staged)
        run('CENTER1800 ROLLBACK SCRIPT', [bash, ROLLBACK, staged.name], cwd=scratch)
        restored = staged.read_bytes()
        assert restored == old, 'Rollback did not recover the exact center/hold baseline bytes'
        note(f'rollback_sha256={sha(restored)}')
        rolled = check('CENTER1800 ROLLBACK', staged)
        assert behavior(rolled) == behavior(base), 'Rollback behavior differs from the baseline'
        diff = scratch / 'DIFF.patch'
        diff.write_bytes(patch)
        run('CENTER1800 PATCH REAPPLY',
            [git, '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', diff], cwd=scratch)
        assert staged.read_bytes() == new, 'Patch reconstruction differs from the candidate'
        assert ACTIVE.read_bytes() == before, 'Active source changed during verification'
        replace(PATCH, diff.read_bytes())
        replace(CANDIDATE, staged.read_bytes())
        if before != new:
            replace(ACTIVE, CANDIDATE.read_bytes())

    assert ACTIVE.read_bytes() == CANDIDATE.read_bytes() == new
    assert BASELINE.read_bytes() == old
    note(f'CENTER1800 ACTIVE sha256={sha(ACTIVE.read_bytes())}; center/hold baseline archived.')
    if args.build:
        build(expect_changed=(before != new))
        assert ACTIVE.read_bytes() == new
    for role in (CANDIDATE, PATCH, REPORT, ROLLBACK):
        data = role.read_bytes()
        assert data
        print(f'{role} bytes={len(data)} sha256={sha(data)}')


if __name__ == '__main__':
    main()
