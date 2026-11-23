"""Verify and activate the updated automatic lift frequency without changing manual controls; optionally build, never flash."""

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
BASELINE = ROLE_DIR / 'before_lift_frequency.c'
PARENT_PATCH = ROLE_DIR / 'DIFF_before_lift_frequency.patch'
CANDIDATE = ROLE_DIR / 'neck_random.c'
PATCH = ROLE_DIR / 'DIFF.patch'
REPORT = ROLE_DIR / 'VERIFICATION.txt'
ROLLBACK = ROLE_DIR / 'ROLLBACK.sh'
BASELINE_SHA = '30196d1636da69333986d8f44b54d69513f99ebce5c0ae4b8eb8074aba28e4b8'
TAG = b'NECK_MOTIFS'
CANDIDATE_SHA = '1695a6c0a49175f007dcf03210378a8abfe3dd3114aa902b6289f824fc44c749'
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
    return run(label, [sys.executable, ROLE_DIR / 'check_lift_frequency.py', source, *TEST_ARGS])


def behavior(stdout):
    return tuple(line for line in stdout.splitlines() if not line.startswith('host_clang_command='))


def assert_lift_frequency_scope(old, new):
    assert sha(old) == BASELINE_SHA, 'Scope requires the exact three-level baseline'
    assert new != old and sha(new) == CANDIDATE_SHA, 'Scope requires the exact reviewed lift-frequency source'


def replace(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix='.lift-frequency-', delete=False) as f:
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
    log = ROLE_DIR / 'build_lift_frequency.log'
    firmware = ROOT / 'build' / 'neck_random_s3.bin'
    old_image_sha = sha(firmware.read_bytes()) if firmware.exists() else None
    run('LIFT FREQUENCY ESP-IDF BUILD', [ninja, '-C', 'build', '-j', '2'], env=env, log=log)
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
    assert sha(old) == BASELINE_SHA, 'Unrecognized three-level baseline; not modifying active source'
    new = CANDIDATE.read_bytes()
    assert_lift_frequency_scope(old, new)
    assert TAG in new, 'Motifs runtime tag unexpectedly missing'
    before = ACTIVE.read_bytes()
    assert before in (old, new), 'Unexpected edits to active source; not overwriting them'
    parent_patch = PARENT_PATCH.read_bytes()
    assert parent_patch, 'Expected archived parent patch before replacing the active patch role'
    note(f'\nLIFT FREQUENCY TRANSACTION active={ACTIVE}\n'
         'changed=next_motif quota {5,5,6,2,2}; plan_auto_action keeps lift, dwell and descent in one clip; '
         'raised-pose recovery does not consume an automatic action slot; pitch tiers 1800/1880/1960 us '
         '(+80 us each; 4286 ms direct or staged pitch-only ascent); independent 1900 us yaw taper, '
         'other action timing, '
         'and manual controls unchanged\n'
         f'baseline_sha256={sha(old)}\ncandidate_sha256={sha(new)}\n'
         f'archived_parent_patch={PARENT_PATCH}\narchived_parent_patch_sha256={sha(parent_patch)}')
    base = check('LIFT FREQUENCY BASELINE', ACTIVE if before == old else BASELINE)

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
    with tempfile.TemporaryDirectory(dir=ROLE_DIR, prefix='lift_frequency_check_') as td:
        scratch = Path(td)
        staged = scratch / 'neck_random.c'
        staged.write_bytes(new)
        check('LIFT FREQUENCY MODIFIED CANDIDATE', staged)
        run('LIFT FREQUENCY ROLLBACK SCRIPT', [bash, ROLLBACK, staged.name], cwd=scratch)
        restored = staged.read_bytes()
        assert restored == old, 'Rollback did not recover the exact three-level baseline bytes'
        note(f'rollback_sha256={sha(restored)}')
        rolled = check('LIFT FREQUENCY ROLLBACK', staged)
        assert behavior(rolled) == behavior(base), 'Rollback behavior differs from the baseline'
        diff = scratch / 'DIFF.patch'
        diff.write_bytes(patch)
        run('LIFT FREQUENCY PATCH REAPPLY',
            [git, '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', diff], cwd=scratch)
        assert staged.read_bytes() == new, 'Patch reconstruction differs from the candidate'
        assert ACTIVE.read_bytes() == before, 'Active source changed during verification'
        replace(PATCH, diff.read_bytes())
        replace(CANDIDATE, staged.read_bytes())
        if before != new:
            replace(ACTIVE, CANDIDATE.read_bytes())

    assert ACTIVE.read_bytes() == CANDIDATE.read_bytes() == new
    assert BASELINE.read_bytes() == old
    note(f'LIFT FREQUENCY ACTIVE sha256={sha(ACTIVE.read_bytes())}; three-level baseline archived.')
    if args.build:
        build(expect_changed=(before != new))
        assert ACTIVE.read_bytes() == new
    for role in (CANDIDATE, PATCH, REPORT, ROLLBACK):
        data = role.read_bytes()
        assert data
        print(f'{role} bytes={len(data)} sha256={sha(data)}')


if __name__ == '__main__':
    main()


