#!/usr/bin/python3
"""Run as kiki after installation: one controlled launcher call, read-only.

No Docker lifecycle, ROS commands, robot movement, or sudo installation.
"""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import stat
import subprocess
import sys


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def main():
    require(os.getuid() == 1000 and os.geteuid() == 1000, 'Run as ordinary kiki')
    package = Path(__file__).resolve().parent
    manifest = json.loads((package / 'MANIFEST.json').read_text())['sha256']
    targets = (
        ('evidence.py', '/usr/local/libexec/fishbot-agent-evidence.py', 0, 0o644),
        ('launcher.py', '/usr/local/libexec/fishbot-agent-launcher.py', 0, 0o644),
        ('fishbot-agent-evidence', '/usr/local/sbin/fishbot-agent-evidence', 0, 0o755),
        ('start_agent.sh', '/home/kiki/start_agent.sh', 1000, 0o755),
    )
    for source, target, uid, mode in targets:
        path = Path(target)
        info = path.lstat()
        require(stat.S_ISREG(info.st_mode) and info.st_nlink == 1 and info.st_uid == uid
                and stat.S_IMODE(info.st_mode) == mode, 'Installed metadata mismatch: ' + target)
        require(hashlib.sha256(path.read_bytes()).hexdigest() == manifest[source],
                'Installed checksum mismatch: ' + target)
    rule = Path('/etc/sudoers.d/fishbot-agent-evidence').lstat()
    require(stat.S_ISREG(rule.st_mode) and rule.st_uid == 0 and rule.st_gid == 0
            and rule.st_nlink == 1 and stat.S_IMODE(rule.st_mode) == 0o440,
            'Sudoers metadata mismatch')
    spec = importlib.util.spec_from_file_location('installed_fishbot_launcher', targets[1][1])
    launcher = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launcher)
    before = launcher.request_evidence()
    result = subprocess.run(['/home/kiki/start_agent.sh', '8888'], stdin=subprocess.DEVNULL,
                            capture_output=True, timeout=40, check=False, close_fds=True,
                            env={'PATH': '/usr/bin:/bin', 'LANG': 'C', 'LC_ALL': 'C'})
    after = launcher.request_evidence()
    fields = ('boot_id', 'container_id', 'image_id', 'started_at', 'restart_count',
              'init', 'agent', 'socket')
    require(all(before[field] == after[field] for field in fields),
            'Agent identity changed during acceptance; do not declare success')
    require(result.returncode == 0 and result.stdout == b'READY_LOCAL: REUSED\n',
            'Launcher did not report a verified reuse')
    print(json.dumps({'result': 'ACCEPTED_LOCAL', 'launcher_calls': 1,
                      'unchanged': {field: after[field] for field in fields},
                      'scope': 'Local Agent only; robot and ROS data unverified'}, indent=2))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print('NOT_ACCEPTED: ' + str(error), file=sys.stderr)
        sys.exit(1)
