"""Check and activate the automatic demo; optionally build its ESP32-S3 firmware."""

import argparse
import difflib
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


ROLE_DIR = Path(__file__).resolve().parent
ROOT = ROLE_DIR.parents[1]
ACTIVE = ROOT / 'main' / 'neck_random.c'
BASELINE = ROLE_DIR / 'before_auto_demo.c'
CANDIDATE = ROLE_DIR / 'neck_random.c'
PATCH = ROLE_DIR / 'DIFF.patch'
REPORT = ROLE_DIR / 'VERIFICATION.txt'
ROLLBACK = ROLE_DIR / 'ROLLBACK.sh'
BASELINE_SHA = 'f28180d99134af92fbd5f11b692da25a7377228df49faf245ab9c2b56d2cadb1'
CHECK_ARGS = ['--seed', '0x5eed1234', '--moves', '20000']


def sha(data):
    return hashlib.sha256(data).hexdigest()


def note(text):
    with REPORT.open('a', encoding='utf-8') as report:
        report.write(text + '\n')


def run(label, command, *, cwd=ROOT, env=None, log=None):
    args = [str(part) for part in command]
    result = subprocess.run(args, cwd=cwd, env=env, capture_output=True,
                            encoding='utf-8', errors='backslashreplace')
    note(f'\n{label}\ncwd={str(cwd)!r}\ncommand={args!r}\nstdout={result.stdout!r}\n'
         f'stderr={result.stderr!r}\nexit={result.returncode}')
    if log is not None:
        log.write_text(f'STDOUT\n{result.stdout}\nSTDERR\n{result.stderr}\n'
                       f'BUILD_EXIT={result.returncode}\n', encoding='utf-8')
    print(f'{label}: {result.returncode}\n{result.stdout}{result.stderr}', end='', flush=True)
    result.check_returncode()
    return result.stdout


def check(label, source):
    return run(label, [sys.executable, ROLE_DIR / 'check_auto_demo.py', source, *CHECK_ARGS])


def same_behavior(output):
    # The C harness may log randomized build-directory paths; those are not behavior.
    return tuple(line for line in output.splitlines() if not line.startswith('host_clang_command='))


def replace_active(data):
    with tempfile.NamedTemporaryFile(dir=ACTIVE.parent, prefix='.autodemo-', delete=False) as file:
        tmp = Path(file.name)
        file.write(data)
    try:
        os.replace(tmp, ACTIVE)
    finally:
        tmp.unlink(missing_ok=True)


def build():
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
    log = ROLE_DIR / 'build_auto_demo.log'
    run('AUTO DEMO ESP-IDF BUILD', [ninja, '-C', 'build', '-j', '2'], env=env, log=log)
    firmware = ROOT / 'build' / 'neck_random_s3.bin'
    blob = firmware.read_bytes()
    assert blob.startswith(b'\xe9') and b'NECK_AUTO_DEMO' in blob, 'Unexpected firmware image or tag'
    note(f'firmware={firmware}\nbytes={len(blob)}\nsha256={sha(blob)}\n'
         f'build transcript={log}\nNo serial access or flashing attempted.')
    print(f'{firmware} bytes={len(blob)} sha256={sha(blob)}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--build', action='store_true', help='also build the activated project; never flash')
    args = parser.parse_args()

    old = BASELINE.read_bytes()
    assert sha(old) == BASELINE_SHA, 'Wrong five-key baseline; refusing to overwrite active source'
    new = CANDIDATE.read_bytes().replace(b'\r\n', b'\n')
    if b'\r\n' in old:
        new = new.replace(b'\n', b'\r\n')
    assert new != old and b'NECK_AUTO_DEMO' in new, 'Candidate automatic firmware is not ready'
    before = ACTIVE.read_bytes()
    assert before in (old, new), 'Unexpected local edits; refusing to overwrite active source'
    note(f'\nAUTO DEMO TRANSACTION active={ACTIVE}\n'
         'changed=plan_action(), pick_auto_action(), app_main() auto-dispatch; existing servo bounds retained\n'
         f'baseline_sha256={sha(old)}\ncandidate_sha256={sha(new)}')
    base = check('AUTO DEMO BASELINE', ACTIVE if before == old else BASELINE)
    CANDIDATE.write_bytes(new)
    PATCH.write_bytes(b''.join(difflib.diff_bytes(
        difflib.unified_diff, old.splitlines(keepends=True), new.splitlines(keepends=True),
        fromfile=b'a/neck_random.c', tofile=b'b/neck_random.c',
    )))
    check('AUTO DEMO MODIFIED CANDIDATE', CANDIDATE)

    git_exe = shutil.which('git')
    if git_exe is None:
        raise FileNotFoundError('Git not found')
    git = Path(git_exe)
    bash = git.parent.parent / 'bin' / 'bash.exe' if sys.platform == 'win32' else Path(shutil.which('bash'))
    ROLLBACK.chmod(0o755)
    with tempfile.TemporaryDirectory(dir=ROLE_DIR, prefix='auto_demo_check_') as td:
        scratch = Path(td)
        restored = scratch / 'neck_random.c'
        restored.write_bytes(new)
        run('AUTO DEMO ROLLBACK SCRIPT', [bash, ROLLBACK, restored.name], cwd=scratch)
        restored_bytes = restored.read_bytes()
        assert restored_bytes == old, 'Rollback did not restore the exact five-key bytes'
        note(f'rollback_sha256={sha(restored_bytes)}')
        rolled = check('AUTO DEMO ROLLBACK', restored)
        assert same_behavior(base) == same_behavior(rolled), 'Rollback behavior differs from baseline'
        run('AUTO DEMO PATCH REAPPLY', [git, '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', PATCH],
            cwd=scratch)
        assert restored.read_bytes() == new, 'Patch did not reconstruct the exact candidate bytes'
        CANDIDATE.write_bytes(restored.read_bytes())

    assert ACTIVE.read_bytes() == before, 'Active source changed during verification'
    if before != new:
        replace_active(CANDIDATE.read_bytes())
    assert ACTIVE.read_bytes() == CANDIDATE.read_bytes() == new
    assert BASELINE.read_bytes() == old
    note(f'AUTO DEMO ACTIVE sha256={sha(ACTIVE.read_bytes())}; five-key baseline archived.')
    if args.build:
        build()
    for path in (CANDIDATE, PATCH, REPORT, ROLLBACK):
        data = path.read_bytes()
        assert data
        print(f'{path} bytes={len(data)} sha256={sha(data)}')


if __name__ == '__main__':
    main()
