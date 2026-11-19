"""Activate the previously verified copy, and verify active source and separate rollback."""
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

roles = Path(__file__).resolve().parent
root = roles.parents[1]
active = root / 'main' / 'neck_random.c'
candidate = roles / 'neck_random.c'
diff = roles / 'DIFF.patch'
rollback = roles / 'ROLLBACK.sh'
report = roles / 'VERIFICATION.txt'
baseline = roles / 'baseline.c'
expected_baseline = '652b6d5cafc33e852ac160bb57994116a55e9910b47ab24050ee37b5ccb74597'
expected_candidate = 'f5e3cd1ff8920a0356a20d6471d8c01a66331136b9e9dd1ae84048cdd577d266'
if (roles / 'before_action_keys.c').exists():
    raise SystemExit('This historical activation is superseded; use the current rollback script if needed.')


def sha(data):
    return hashlib.sha256(data).hexdigest()


def note(message):
    with report.open('a', encoding='utf-8') as handle:
        handle.write(message + '\n')


def run(label, command, cwd=root):
    p = subprocess.run(command, cwd=cwd, capture_output=True, encoding='utf-8', errors='backslashreplace')
    note(f'\n{label}\ncwd={str(cwd)!r}\ncommand={command!r}\n'
         f'stdout={p.stdout!r}\nstderr={p.stderr!r}\nexit={p.returncode}')
    print(f'{label}: exit={p.returncode}\n{p.stdout}{p.stderr}', end='', flush=True)
    p.check_returncode()
    return p.stdout


def verify(label, path):
    return run(label, [sys.executable, str(roles / 'check_motion.py'), str(path),
                       '--seed', '0x5eed1234', '--moves', '20000'])


pristine = baseline.read_bytes()
prepared = candidate.read_bytes()
assert sha(pristine) == expected_baseline and sha(prepared) == expected_candidate
assert diff.read_bytes() and rollback.read_bytes() and report.read_bytes()
before = active.read_bytes()
assert before in (pristine, prepared), 'The active source has unrelated edits; do not overwrite it.'

note(f'\nACTIVATION active={active} sha_before={sha(before)}')
base = verify('ACTIVATION BASELINE', active if before == pristine else baseline)
if before == pristine:
    # Write the approved C source to a temporary copy, then activate that exact copy.
    with tempfile.NamedTemporaryFile(dir=active.parent, prefix='.smooth-', delete=False) as file:
        temp = Path(file.name)
        file.write(prepared)
    try:
        assert temp.read_bytes() == prepared
        os.replace(temp, active)
    finally:
        temp.unlink(missing_ok=True)
assert active.read_bytes() == prepared and baseline.read_bytes() == pristine
note(f'ACTIVE sha_after={sha(active.read_bytes())}; ORIGINAL BACKUP sha={sha(pristine)}')
verify('ACTIVATION MODIFIED', active)
if '--verify-rollback' in sys.argv:
    git = Path(shutil.which('git'))
    bash = git.parent.parent / 'bin' / 'bash.exe' if sys.platform == 'win32' else Path(shutil.which('bash'))
    with tempfile.TemporaryDirectory(prefix='activate_check_', dir=roles) as temp:
        scratch = Path(temp)
        restored = scratch / 'neck_random.c'
        restored.write_bytes(prepared)
        run('ACTIVATION ROLLBACK SCRIPT', [str(bash), str(rollback), restored.name], scratch)
        note(f'RESTORED sha={sha(restored.read_bytes())}')
        assert restored.read_bytes() == pristine
        assert verify('ACTIVATION ROLLBACK', restored) == base
        run('ACTIVATION PATCH REAPPLY', [str(git), '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', str(diff)], scratch)
        assert restored.read_bytes() == candidate.read_bytes() == active.read_bytes()

for path in (candidate, diff, report, rollback):
    data = path.read_bytes()
    print(f'{path} sha256={sha(data)} bytes={len(data)}')
