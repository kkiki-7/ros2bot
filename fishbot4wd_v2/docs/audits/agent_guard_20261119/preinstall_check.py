"""Unprivileged, fixed-path pre-install evidence. No Docker or robot commands."""
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess

paths = [Path('/home/kiki/start_agent.sh'), Path('/home/kiki/start_agent.sh.stage1b-a1.bak')]
evidence = {'uid': os.getuid(), 'files': {}, 'new_targets': {}}
for path in paths:
    info = path.lstat()
    evidence['files'][str(path)] = {'sha256': hashlib.sha256(path.read_bytes()).hexdigest(),
                                  'uid': info.st_uid, 'gid': info.st_gid,
                                  'mode': oct(stat.S_IMODE(info.st_mode)), 'nlink': info.st_nlink}
for target in ['/usr/local/sbin/fishbot-agent-evidence',
               '/usr/local/libexec/fishbot-agent-evidence.py',
               '/usr/local/libexec/fishbot-agent-launcher.py',
               '/etc/sudoers.d/fishbot-agent-evidence']:
    evidence['new_targets'][target] = os.path.lexists(target)
result = subprocess.run(['/usr/bin/python3', '-I', '-B',
                         '/home/kiki/agent_guard_20261119_v1/install_guard.py'],
                        stdin=subprocess.DEVNULL, capture_output=True, timeout=5,
                        env={'PATH': '/usr/bin:/bin', 'LANG': 'C', 'LC_ALL': 'C'})
evidence['ordinary_installer_exit'] = result.returncode
assert evidence['uid'] == 1000 and result.returncode == 77
assert not any(evidence['new_targets'].values())
assert evidence['files'][str(paths[0])]['sha256'] == '47237d859265243f8bebcb73fc74a04bef294b171fe5ebce47de33f6a79ec4be'
assert evidence['files'][str(paths[1])]['sha256'] == 'afd61fba44997b075aaf2f068508d629763f6e526723035f2171397feb5fc86d'
print(json.dumps(evidence, indent=2))
