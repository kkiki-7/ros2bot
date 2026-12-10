#!/usr/bin/python3
"""One-time, administrator-run install/rollback. Never operates an Agent.

Run with /usr/bin/python3 -I -B. The sudoers rule does NOT authorize this file.
Source hashes are a transfer check; an administrator must review the package.
"""

import ast
import fcntl
import hashlib
import json
import os
from pathlib import Path
import pwd
import stat
import subprocess
import sys
import tempfile

BASELINE = "47237d859265243f8bebcb73fc74a04bef294b171fe5ebce47de33f6a79ec4be"
ORIGINAL = "afd61fba44997b075aaf2f068508d629763f6e526723035f2171397feb5fc86d"
LIVE = Path("/home/kiki/start_agent.sh")
ORIGINAL_BACKUP = Path("/home/kiki/start_agent.sh.stage1b-a1.bak")
STATE = Path("/var/lib/fishbot-agent-guard/20261119-v1")
RULE = b'kiki ALL=(root) NOPASSWD: /usr/local/sbin/fishbot-agent-evidence ""\n'
TARGETS = (
    ("evidence.py", Path("/usr/local/libexec/fishbot-agent-evidence.py"), 0o644),
    ("launcher.py", Path("/usr/local/libexec/fishbot-agent-launcher.py"), 0o644),
    ("fishbot-agent-evidence", Path("/usr/local/sbin/fishbot-agent-evidence"), 0o755),
    ("fishbot-agent-evidence.sudoers", Path("/etc/sudoers.d/fishbot-agent-evidence"), 0o440),
)
ENV = {"PATH": "/usr/sbin:/usr/bin:/sbin:/bin", "LANG": "C", "LC_ALL": "C"}


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def read_regular(path, uid=None, mode=None, limit=256 * 1024):
    """Read one generation, never follow symlinks or accept hardlinked files."""
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK | os.O_CLOEXEC)
    try:
        before = os.fstat(fd)
        require(stat.S_ISREG(before.st_mode) and before.st_nlink == 1,
                "Non-regular or hardlinked file: " + str(path))
        require(before.st_size <= limit, "Oversized file: " + str(path))
        if uid is not None:
            require(before.st_uid == uid, "Unexpected owner: " + str(path))
        if mode is not None:
            require(stat.S_IMODE(before.st_mode) == mode, "Unexpected mode: " + str(path))
        chunks = []
        remaining = limit + 1
        while remaining:
            part = os.read(fd, min(remaining, 65536))
            if not part:
                break
            chunks.append(part)
            remaining -= len(part)
        data = b"".join(chunks)
        after = os.fstat(fd)
        require(len(data) <= limit and (before.st_dev, before.st_ino, before.st_size,
                before.st_mtime_ns, before.st_ctime_ns) == (after.st_dev, after.st_ino,
                after.st_size, after.st_mtime_ns, after.st_ctime_ns), "File changed: " + str(path))
        current = os.lstat(path)
        require((current.st_dev, current.st_ino) == (after.st_dev, after.st_ino),
                "File path changed: " + str(path))
        return data
    finally:
        os.close(fd)


def trusted_directory(path):
    for item in (path,) + tuple(path.parents):
        info = item.lstat()
        require(stat.S_ISDIR(info.st_mode) and info.st_uid == 0 and not info.st_mode & 0o022,
                "Directory is not root controlled: " + str(item))


def ensure_directory(path, mode=0o755):
    if not path.exists():
        trusted_directory(path.parent)
        path.mkdir(mode=mode)
    trusted_directory(path)


def run_checked(argv):
    result = subprocess.run(argv, env=ENV, stdin=subprocess.DEVNULL,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                            timeout=10, check=False, close_fds=True)
    require(result.returncode == 0, "Validation failed: " + argv[0])


def write_exclusive(path, data, mode, uid=0, gid=0):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW | os.O_CLOEXEC, mode)
    try:
        os.fchown(fd, uid, gid)
        os.fchmod(fd, mode)
        with os.fdopen(fd, "wb", closefd=False) as stream:
            stream.write(data)
            stream.flush()
            os.fsync(fd)
    finally:
        os.close(fd)


def replace_live(data):
    # The /home/kiki directory is intentionally user controlled; fixed nofollow
    # source validation plus O_EXCL staging avoids following attacker links.
    fd, name = tempfile.mkstemp(prefix=".start_agent.guard-", dir=str(LIVE.parent))
    try:
        os.fchown(fd, 1000, 1000)
        os.fchmod(fd, 0o755)
        with os.fdopen(fd, "wb", closefd=False) as stream:
            stream.write(data)
            stream.flush()
            os.fsync(fd)
        os.replace(name, LIVE)
    finally:
        os.close(fd)
        if os.path.lexists(name):
            os.unlink(name)


def unpublish(published, path):
    expected = published.pop(path, None)
    if expected is not None and os.path.lexists(path):
        info = path.lstat()
        require((info.st_dev, info.st_ino) == expected,
                "Published target was replaced; refusing removal: " + str(path))
        path.unlink()


def load_package(source):
    manifest = json.loads(read_regular(source / "MANIFEST.json").decode("utf-8"))
    names = {"evidence.py", "launcher.py", "fishbot-agent-evidence", "start_agent.sh",
             "install_guard.py", "fishbot-agent-evidence.sudoers"}
    require(manifest.get("schema_version") == 1 and set(manifest.get("sha256", {})) == names,
            "Manifest file set mismatch")
    contents = {name: read_regular(source / name) for name in names}
    for name, data in contents.items():
        require(digest(data) == manifest["sha256"][name], "Source checksum mismatch: " + name)
        require(b"\r" not in data, "Sources must use LF newlines")
    require(contents["fishbot-agent-evidence.sudoers"] == RULE, "Sudoers rule mismatch")
    for name in ("evidence.py", "launcher.py", "install_guard.py"):
        ast.parse(contents[name], filename=name)
    return contents, manifest


def install():
    source = Path(__file__).resolve().parent
    contents, manifest = load_package(source)
    require(not os.path.lexists(STATE), "State directory exists; inspect it before reinstalling")
    require(pwd.getpwnam("kiki").pw_uid == 1000 and pwd.getpwnam("kiki").pw_gid == 1000,
            "Expected kiki UID/GID 1000")
    # /home and the account directory must be actual directories, not symlinks.
    trusted_directory(Path("/home"))
    home_info = LIVE.parent.lstat()
    require(stat.S_ISDIR(home_info.st_mode) and home_info.st_uid == 1000
            and not home_info.st_mode & 0o022, "Unexpected kiki home metadata")
    old = read_regular(LIVE, 1000, 0o755)
    require(digest(old) == BASELINE, "Production launcher differs from reviewed baseline")
    require(digest(read_regular(ORIGINAL_BACKUP, 1000, 0o755)) == ORIGINAL,
            "Original backup differs from stage 0/1A baseline")
    for _name, path, _mode in TARGETS:
        require(not os.path.lexists(path), "Refusing to replace an existing target: " + str(path))
    for parent in (Path("/usr/local/sbin"), Path("/usr/local/libexec"), Path("/etc/sudoers.d")):
        trusted_directory(parent)
    run_checked(["/usr/sbin/visudo", "-c"])
    ensure_directory(STATE.parent)
    STATE.mkdir(mode=0o700)
    installed = {}
    live_changed = False
    try:
        write_exclusive(STATE / "pre-integration-start_agent.sh", old, 0o600)
        write_exclusive(STATE / "install_guard.py", contents["install_guard.py"], 0o700)
        write_exclusive(STATE / "manifest.json", json.dumps(manifest, indent=2).encode() + b"\n", 0o600)
        for name in ("start_agent.sh", "fishbot-agent-evidence", "fishbot-agent-evidence.sudoers"):
            write_exclusive(STATE / name, contents[name], 0o600)
        run_checked(["/bin/bash", "-n", str(STATE / "start_agent.sh")])
        run_checked(["/bin/sh", "-n", str(STATE / "fishbot-agent-evidence")])
        run_checked(["/usr/sbin/visudo", "-cf", str(STATE / "fishbot-agent-evidence.sudoers")])
        for name, path, mode in TARGETS:
            # Stage on the destination filesystem, including systems with /usr
            # on a different mount. Linking publishes without replacing a file.
            with tempfile.TemporaryDirectory(prefix=".fishbot-agent-", dir=str(path.parent)) as temporary:
                staged = Path(temporary) / "ready"
                write_exclusive(staged, contents[name], mode)
                info = staged.lstat()
                # Register the inode before publication, including interruption
                # directly after link(). Cleanup never deletes an unrelated file.
                installed[path] = (info.st_dev, info.st_ino)
                os.link(staged, path, follow_symlinks=False)
                staged.unlink()
        run_checked(["/usr/sbin/visudo", "-c"])
        for name, path, mode in TARGETS:
            require(read_regular(path, 0, mode) == contents[name], "Installed content mismatch")
        require(digest(read_regular(LIVE, 1000, 0o755)) == BASELINE, "Launcher changed during install")
        live_changed = True
        replace_live(contents["start_agent.sh"])
        require(read_regular(LIVE, 1000, 0o755) == contents["start_agent.sh"], "Launcher verification failed")
        write_exclusive(STATE / "installed.json", json.dumps({"baseline": BASELINE,
                        "launcher": digest(contents["start_agent.sh"]),
                        "files": {str(path): digest(contents[name]) for name, path, _mode in TARGETS}},
                        indent=2).encode() + b"\n", 0o600)
    except BaseException:
        # Remove new privilege before recovering the previous ordinary launcher.
        rule_path = TARGETS[-1][1]
        unpublish(installed, rule_path)
        if live_changed:
            replace_live(old)
        for path in reversed(list(installed)):
            unpublish(installed, path)
        print("INSTALL_FAILED: new targets reverted; root state retained for inspection", file=sys.stderr)
        raise
    print("INSTALLED: no Agent, Docker lifecycle or robot command was executed")
    print("Rollback: sudo /usr/bin/python3 -I -B " + str(STATE / "install_guard.py") + " --rollback")


def rollback():
    trusted_directory(STATE)
    record = json.loads(read_regular(STATE / "installed.json", 0, 0o600))
    manifest = json.loads(read_regular(STATE / "manifest.json", 0, 0o600))
    old = read_regular(STATE / "pre-integration-start_agent.sh", 0, 0o600)
    require(digest(old) == BASELINE, "Rollback backup checksum mismatch")
    require(record.get("baseline") == BASELINE, "Rollback record baseline mismatch")
    require(record.get("launcher") == manifest["sha256"]["start_agent.sh"], "Rollback launcher record mismatch")
    require(digest(read_regular(LIVE, 1000, 0o755)) == record["launcher"],
            "Live launcher changed; refusing automatic rollback")
    require(digest(read_regular(ORIGINAL_BACKUP, 1000, 0o755)) == ORIGINAL, "Original backup changed")
    require(record.get("files") == {str(path): manifest["sha256"][name] for name, path, _mode in TARGETS},
            "Rollback target record mismatch")
    for name, path, mode in TARGETS:
        trusted_directory(path.parent)
        require(digest(read_regular(path, 0, mode)) == manifest["sha256"][name],
                "Installed target changed; refusing removal: " + str(path))
    # Revocation first; rollback does not stop/restart a container.
    TARGETS[-1][1].unlink()
    replace_live(old)
    for _name, path, _mode in reversed(TARGETS[:-1]):
        path.unlink()
    run_checked(["/usr/sbin/visudo", "-c"])
    print("ROLLED_BACK: launcher restored to " + BASELINE + "; backup/state retained")


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    if os.geteuid() != 0:
        print("Administrator authentication required; run this installer locally with sudo.", file=sys.stderr)
        return 77
    if args not in ([], ["--rollback"]):
        print("Only no arguments (install) or --rollback are accepted.", file=sys.stderr)
        return 64
    os.umask(0o077)
    handle = None
    try:
        trusted_directory(Path("/run"))
        handle = os.open("/run/fishbot-agent-guard.install.lock",
                         os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK, 0o600)
        item = os.fstat(handle)
        require(stat.S_ISREG(item.st_mode) and item.st_uid == 0 and item.st_nlink == 1
                and stat.S_IMODE(item.st_mode) == 0o600, "Untrusted installation lock")
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rollback() if args else install()
        return 0
    except Exception as error:
        print("FAILED: " + str(error), file=sys.stderr)
        return 1
    finally:
        if handle is not None:
            os.close(handle)


if __name__ == "__main__":
    sys.exit(main())
