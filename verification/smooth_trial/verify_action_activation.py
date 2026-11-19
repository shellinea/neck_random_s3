"""Verify and activate the Monitor action version using the existing artifact set."""
import difflib
import hashlib
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

roles = Path(__file__).resolve().parent
root = roles.parents[1]
active = root/'main'/'neck_random.c'
baseline = roles/'before_action_keys.c'
candidate = roles/'neck_random.c'
patch = roles/'DIFF.patch'
report = roles/'VERIFICATION.txt'
rollback = roles/'ROLLBACK.sh'


def sha(data):
    return hashlib.sha256(data).hexdigest()


def note(line):
    with report.open('a', encoding='utf-8') as file:
        file.write(line+'\n')


def run(label, command, cwd=root):
    p = subprocess.run(command, cwd=cwd, capture_output=True, encoding='utf-8', errors='backslashreplace')
    note(f'\n{label}\ncwd={str(cwd)!r}\ncommand={command!r}\nstdout={p.stdout!r}\nstderr={p.stderr!r}\nexit={p.returncode}')
    print(f'{label}: {p.returncode}\n{p.stdout}{p.stderr}', end='', flush=True)
    p.check_returncode()
    return p.stdout


def check(label, path):
    return run(label, [sys.executable, str(roles/'check_action_keys.py'), str(path), '--seed', '0x5eed1234', '--moves', '20000'])


old = baseline.read_bytes()
assert sha(old) == 'f5e3cd1ff8920a0356a20d6471d8c01a66331136b9e9dd1ae84048cdd577d266'
new = candidate.read_bytes().replace(b'\r\n', b'\n')
if b'\r\n' in old:
    new = new.replace(b'\n', b'\r\n')
assert b'NECK_ACTION_KEYS' in new and b'NECK_SMOOTH_TRIAL' not in new
before = active.read_bytes()
assert before in (old, new), 'Unexpected local edits; refusing to overwrite the active file.'
note(f'\nMONITOR ACTIONS | plan_action(1..5), monitor_byte(), move_segment(), app_main(); active={active}\n'
     f'baseline_sha256={sha(old)}\nmodified_sha256={sha(new)}')
base_stdout = check('MONITOR BASELINE', active if before == old else baseline)
candidate.write_bytes(new)
patch.write_bytes(b''.join(difflib.diff_bytes(difflib.unified_diff, old.splitlines(keepends=True),
                  new.splitlines(keepends=True), fromfile=b'a/neck_random.c', tofile=b'b/neck_random.c')))
check('MONITOR MODIFIED CANDIDATE', candidate)

git = Path(shutil.which('git'))
bash = git.parent.parent/'bin'/'bash.exe' if sys.platform == 'win32' else Path(shutil.which('bash'))
rollback.chmod(0o755)
with tempfile.TemporaryDirectory(dir=roles, prefix='monitor_check_') as path:
    work = Path(path)
    restored = work/'neck_random.c'
    restored.write_bytes(new)
    run('MONITOR ROLLBACK SCRIPT', [str(bash), str(rollback), restored.name], work)
    assert restored.read_bytes() == old
    note(f'rollback_sha256={sha(restored.read_bytes())}')
    assert check('MONITOR ROLLBACK', restored) == base_stdout
    run('MONITOR PATCH REAPPLY', [str(git), '-c', 'core.whitespace=cr-at-eol', 'apply', '--no-index', str(patch)], work)
    assert restored.read_bytes() == new
    candidate.write_bytes(restored.read_bytes())

if before != new:
    with tempfile.NamedTemporaryFile(dir=active.parent, prefix='.action-', delete=False) as file:
        file.write(candidate.read_bytes())
        temp = Path(file.name)
    try:
        os.replace(temp, active)
    finally:
        temp.unlink(missing_ok=True)
assert active.read_bytes() == candidate.read_bytes() == new
assert baseline.read_bytes() == old
note(f'MONITOR ACTIVE sha256={sha(active.read_bytes())}; no random autoplay configured.')
for path in (candidate, patch, report, rollback):
    data = path.read_bytes()
    assert data
    print(f'{path} bytes={len(data)} sha256={sha(data)}')
