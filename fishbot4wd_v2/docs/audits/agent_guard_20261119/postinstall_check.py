"""Unprivileged fixed post-install checks; no container or robot mutation."""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


package = Path('/home/kiki/agent_guard_20261119_v1')
manifest = json.loads((package / 'MANIFEST.json').read_bytes())['sha256']
require(os.getuid() == 1000 and os.geteuid() == 1000, 'Ordinary kiki required')
report = {'observed_at': datetime.now(timezone.utc).isoformat(), 'uid': os.getuid(),
          'files': {}, 'privileged_paths_not_writable': True, 'sudo_checks': []}
targets = [
    ('evidence.py', '/usr/local/libexec/fishbot-agent-evidence.py', 0, 0o644),
    ('launcher.py', '/usr/local/libexec/fishbot-agent-launcher.py', 0, 0o644),
    ('fishbot-agent-evidence', '/usr/local/sbin/fishbot-agent-evidence', 0, 0o755),
    ('start_agent.sh', '/home/kiki/start_agent.sh', 1000, 0o755),
]
for name, target, uid, mode in targets:
    path = Path(target)
    info = path.lstat()
    checksum = hashlib.sha256(path.read_bytes()).hexdigest()
    require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_uid == uid
            and info.st_gid == uid and stat.S_IMODE(info.st_mode) == mode,
            'Installed metadata mismatch')
    require(checksum == manifest[name], 'Installed SHA mismatch')
    report['files'][target] = {'sha256': checksum, 'uid': info.st_uid,
                              'gid': info.st_gid, 'mode': oct(mode), 'nlink': info.st_nlink}
    if uid == 0:
        for item in (path,) + tuple(path.parents):
            meta = item.lstat()
            require(meta.st_uid == 0 and not meta.st_mode & 0o022
                    and not stat.S_ISLNK(meta.st_mode) and not os.access(item, os.W_OK),
                    'Privileged path is not root controlled')

rule = Path('/etc/sudoers.d/fishbot-agent-evidence')
info = rule.lstat()
require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_uid == 0
        and info.st_gid == 0 and stat.S_IMODE(info.st_mode) == 0o440,
        'Sudoers metadata mismatch')
for item in (rule,) + tuple(rule.parents):
    meta = item.lstat()
    require(meta.st_uid == 0 and not meta.st_mode & 0o022
            and not stat.S_ISLNK(meta.st_mode) and not os.access(item, os.W_OK),
            'Sudoers path is writable or untrusted')
report['files'][str(rule)] = {'uid': info.st_uid, 'gid': info.st_gid,
                            'mode': '0o440', 'nlink': info.st_nlink,
                            'content_read': False}

backup = Path('/home/kiki/start_agent.sh.stage1b-a1.bak')
info = backup.lstat()
checksum = hashlib.sha256(backup.read_bytes()).hexdigest()
require(checksum == 'afd61fba44997b075aaf2f068508d629763f6e526723035f2171397feb5fc86d'
        and stat.S_ISREG(info.st_mode) and info.st_uid == 1000 and info.st_gid == 1000
        and info.st_nlink == 1 and stat.S_IMODE(info.st_mode) == 0o755,
        'Original backup changed')
report['original_backup_sha256'] = checksum
state = Path('/var/lib/fishbot-agent-guard')
info = state.lstat()
require(stat.S_ISDIR(info.st_mode) and info.st_uid == 0 and info.st_gid == 0
        and stat.S_IMODE(info.st_mode) == 0o700 and not os.access(state, os.W_OK | os.X_OK),
        'Installation state is not private to root')
report['root_state_parent'] = {'path': str(state), 'mode': '0o700', 'uid': 0, 'gid': 0,
                               'contents_read': False}

helper = '/usr/local/sbin/fishbot-agent-evidence'
env = {'PATH': '/usr/bin:/bin', 'LANG': 'C', 'LC_ALL': 'C'}
for args in ([], ['8888'], ['--pid', '1']):
    result = subprocess.run(['/usr/bin/sudo', '-n', '-k', '--', helper] + args,
                            stdin=subprocess.DEVNULL, capture_output=True,
                            timeout=35, check=False, close_fds=True, env=env)
    report['sudo_checks'].append({'args': args, 'cache_ignored': True,
                                 'exit': result.returncode,
                                 'stdout_empty': not result.stdout})
    if not args:
        require(result.returncode == 0, 'No-argument sudo rule did not authorize helper')
        data = json.loads(result.stdout)
        require(data.get('result') == 'READY_LOCAL' and data.get('code') == 0,
                'Helper did not return verified local evidence')
        report['current_evidence'] = data
    else:
        # A wrapper invocation would exit 64 and emit JSON; neither is accepted.
        require(result.returncode == 1 and not result.stdout,
                'Sudo policy did not reject arguments before executing helper')
direct = subprocess.run([helper, '8888'], stdin=subprocess.DEVNULL,
                        capture_output=True, timeout=5, check=False, close_fds=True, env=env)
require(direct.returncode == 64 and json.loads(direct.stdout).get('reason') == 'NO_ARGUMENTS_ALLOWED',
        'Helper wrapper does not independently reject arguments')
report['direct_wrapper_argument_exit'] = direct.returncode
report['result'] = 'POSTINSTALL_CHECKS_PASSED'
print(json.dumps(report, indent=2))
