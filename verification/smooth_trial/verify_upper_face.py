"""Verify and activate the upper-facing action-planner and Monitor calibration adjustment; optionally build, never flash."""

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
BASELINE = ROLE_DIR / 'before_upper_face.c'
CANDIDATE = ROLE_DIR / 'neck_random.c'
PATCH = ROLE_DIR / 'DIFF.patch'
REPORT = ROLE_DIR / 'VERIFICATION.txt'
ROLLBACK = ROLE_DIR / 'ROLLBACK.sh'
BASELINE_SHA = '64c5d3c8643af406b55045695bc8fb5009b9dd96a37305da29c540b7c6dc3598'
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


def assert_upper_scope(old, new):
    expected_defines = {
        b'UPPER_ALIGN_PITCH_US': b'1920',
        b'UPPER_ALIGN_YAW_LIMIT_US': b'150',
        b'UPPER_ALIGN_STEP_US': b'10',
    }

    def fingerprint(source, candidate):
        source = source.replace(b'\r\n', b'\n')
        if candidate:
            for name, value in expected_defines.items():
                line = rb'(?m)^#define ' + name + rb'[ \t]+' + value + rb'\n'
                source, count = re.subn(line, b'', source)
                assert count == 1, f'Missing or repeated upper-alignment definition: {name!r}'

            for name in (b'upper_face_center_us', b'upper_face_right_sign', b'upper_face_calibrated'):
                source, count = re.subn(rb'(?m)^static (?:int|bool) ' + name + rb'[^\n;]*;\n', b'', source)
                assert count == 1, f'Missing or repeated upper-alignment state: {name!r}'

            names = rb'upper_diagonal_yaw|plan_upper_alignment|request_upper_alignment|apply_upper_alignment'
            for name in names.split(b'|'):
                definition = (rb'(?ms)^static [^\n{;]+\b' + name +
                              rb'\([^\n]*\)[ \t]*\{(?:[^\n]*\}\n|.+?^\}\n)')
                source, count = re.subn(definition, b'', source)
                assert count == 1, f'Missing or repeated upper-alignment function: {name!r}'

        # Preserve all non-upper case arms and general segment planning byte-for-byte.
        head, planner = source.split(b'static action_t plan_action(', 1)
        planner, tail = planner.split(b'static int action_yaw_span(', 1)
        arms = re.split(rb'(?m)(^    case [1-8]:\n)', planner)
        assert len(arms) == 17

        def pose_yaw(match):
            yaw, pitch = match[2].rsplit(b',', 1)
            assert yaw.strip()
            if candidate:
                assert b'upper_diagonal_yaw(' in yaw, yaw
                if pitch == b'UPPER_ALIGN_PITCH_US':
                    pitch = b'1920'  # Its exact definition is asserted above.
            return match[1] + b'@yaw@,' + pitch + b'}'

        for index in (8, 10):  # Fourth and fifth case body.
            arms[index], count = re.subn(rb'(to=\(position_t\)\{)([^\n}]+)\}', pose_yaw, arms[index])
            assert count == 2
        source = head + b'static action_t plan_action(' + b''.join(arms) + b'static int action_yaw_span(' + tail

        source, count = re.subn(rb'(unsigned same=)[^;\n]+;(?:\n[ \t]*if\(upper_face_calibrated && '
                                rb'upper_face_right_sign>0\) same=same==4\?5U:4U;)?', rb'\1@upper_side@;', source)
        assert count == 1

        # Command parsing may add calibration state; all other scheduler data and control are locked.
        items = [
            (rb'(?m)^enum \{ MONITOR_CENTER=ACTION_COUNT\+1,[^}]+\};\n', b'@monitor_commands@\n'),
            (rb'(?ms)^typedef struct \{\s+unsigned pending;[^}]+\} monitor_t;\n', b'@monitor_state@\n'),
            (rb'(?ms)(^static bool monitor_byte\([^\n]+\)[ \t]*\{).+?^\}\n', rb'\1@monitor_byte@}\n'),
            (rb'(?ms)(^static unsigned take_monitor_control\([^\n]+\)[ \t]*\{).+?^\}\n', rb'\1@monitor_control@}\n'),
            (rb'(if\(running\) ESP_LOGI\(TAG,)"AUTO READY:[^"\n]+"', rb'\1"@ready@"'),
        ]
        for pattern, substitute in items:
            source, count = re.subn(pattern, substitute, source)
            assert count == 1, pattern
        first = (b'            if(control==MONITOR_RESUME) {\n'
                 b'                hold_until=0;\n'
                 b'                ESP_LOGI(TAG,"AUTO RESUMED");\n'
                 b'                continue;\n'
                 b'            }\n')
        last = b'            bool manual_center=control==MONITOR_CENTER;'
        a, source = source.split(first, 1)
        branch, b = source.split(last, 1)
        if candidate:
            assert b'plan_upper_alignment(' in branch and b'apply_upper_alignment(' in branch, branch
        else:
            assert not branch
        return a + first + last + b

    before, after = fingerprint(old, False), fingerprint(new, True)
    if before != after:
        difference = b''.join(difflib.diff_bytes(difflib.unified_diff,
                             before.splitlines(keepends=True), after.splitlines(keepends=True)))
        raise AssertionError(f'Unexpected changes outside upper-facing scope:\n{difference.decode("utf-8", "replace")}')


def replace(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.upper-face-', delete=False) as f:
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
    log = ROLE_DIR / 'build_upper_face.log'
    firmware = ROOT / 'build' / 'neck_random_s3.bin'
    old_image_sha = sha(firmware.read_bytes()) if firmware.exists() else None
    run('UPPER FACE ESP-IDF BUILD', [ninja, '-C', 'build', '-j', '2'], env=env, log=log)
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
    assert sha(old) == BASELINE_SHA, 'Unrecognized center1310 baseline; not modifying active source'
    new = CANDIDATE.read_bytes()
    assert_upper_scope(old, new)
    assert TAG in new, 'Balanced runtime tag unexpectedly missing'
    before = ACTIVE.read_bytes()
    assert before in (old, new), 'Unexpected edits to active source; not overwriting them'
    note(f'\nUPPER FACE TRANSACTION active={ACTIVE}\n'
         'changed=upper-facing trajectory planning, upper-choice selection, Monitor calibration; yaw/pitch limits and quota data unchanged\n'
         f'baseline_sha256={sha(old)}\ncandidate_sha256={sha(new)}')
    base = check('UPPER FACE BASELINE', ACTIVE if before == old else BASELINE)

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
    with tempfile.TemporaryDirectory(dir=ROLE_DIR, prefix='upper_face_check_') as td:
        scratch = Path(td)
        staged = scratch / 'neck_random.c'
        staged.write_bytes(new)
        check('UPPER FACE MODIFIED CANDIDATE', staged)
        run('UPPER FACE ROLLBACK SCRIPT', [bash, ROLLBACK, staged.name], cwd=scratch)
        restored = staged.read_bytes()
        assert restored == old, 'Rollback did not recover the exact center1310 baseline bytes'
        note(f'rollback_sha256={sha(restored)}')
        rolled = check('UPPER FACE ROLLBACK', staged)
        assert behavior(rolled) == behavior(base), 'Rollback behavior differs from the baseline'
        diff = scratch / 'DIFF.patch'
        diff.write_bytes(patch)
        run('UPPER FACE PATCH REAPPLY',
            [git, '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', diff], cwd=scratch)
        assert staged.read_bytes() == new, 'Patch reconstruction differs from the candidate'
        assert ACTIVE.read_bytes() == before, 'Active source changed during verification'
        replace(PATCH, diff.read_bytes())
        replace(CANDIDATE, staged.read_bytes())
        if before != new:
            replace(ACTIVE, CANDIDATE.read_bytes())

    assert ACTIVE.read_bytes() == CANDIDATE.read_bytes() == new
    assert BASELINE.read_bytes() == old
    note(f'UPPER FACE ACTIVE sha256={sha(ACTIVE.read_bytes())}; center1310 baseline archived.')
    if args.build:
        build(expect_changed=(before != new))
        assert ACTIVE.read_bytes() == new
    for role in (CANDIDATE, PATCH, REPORT, ROLLBACK):
        data = role.read_bytes()
        assert data
        print(f'{role} bytes={len(data)} sha256={sha(data)}')


if __name__ == '__main__':
    main()
