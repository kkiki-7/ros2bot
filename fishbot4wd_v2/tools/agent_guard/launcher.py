"""Unprivileged FishBot Agent check/reuse entry point; never starts a container."""

import fcntl
import json
import math
import os
import pwd
import re
import stat
import subprocess
import sys
import time

HELPER = "/usr/local/sbin/fishbot-agent-evidence"
IMPLEMENTATION = "/usr/local/libexec/fishbot-agent-evidence.py"
IMAGE_ID = "sha256:76b7a4382ea1d34f65027449c518335dea5641154bcaa62bfe84b1691eb33c53"
LOCK_DIRECTORY = "/run/user/1000"
LOCK_NAME = "fishbot-micro-ros-agent-8888.lock"
MAX_OUTPUT = 16384


class Failure(Exception):
    def __init__(self, code, reason):
        super().__init__(reason)
        self.code, self.reason = code, reason


def acquire_lock(directory=LOCK_DIRECTORY):
    """Use one inode for every call; only correct permissions on our new inode."""
    parent = handle = None
    try:
        parent = os.open(directory, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC)
        metadata = os.fstat(parent)
        if metadata.st_uid != 1000 or stat.S_IMODE(metadata.st_mode) != 0o700:
            raise Failure(11, "LOCK_DIRECTORY_UNTRUSTED")
        if not os.access(directory, os.W_OK | os.X_OK):
            raise Failure(11, "LOCK_DIRECTORY_NOT_WRITABLE")
        flags = os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK
        try:
            handle = os.open(LOCK_NAME, flags | os.O_CREAT | os.O_EXCL, 0o600, dir_fd=parent)
            os.fchmod(handle, 0o600)
        except FileExistsError:
            handle = os.open(LOCK_NAME, flags, dir_fd=parent)
        item = os.fstat(handle)
        if (not stat.S_ISREG(item.st_mode) or item.st_uid != 1000
                or item.st_nlink != 1 or stat.S_IMODE(item.st_mode) != 0o600):
            raise Failure(11, "LOCK_FILE_UNTRUSTED")
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise Failure(10, "LOCK_BUSY") from None
        current = os.stat(LOCK_NAME, dir_fd=parent, follow_symlinks=False)
        current_parent = os.stat(directory, follow_symlinks=False)
        if ((item.st_dev, item.st_ino) != (current.st_dev, current.st_ino)
                or (metadata.st_dev, metadata.st_ino) != (current_parent.st_dev, current_parent.st_ino)):
            raise Failure(11, "LOCK_PATH_CHANGED")
        result, handle = handle, None
        return result
    except OSError:
        raise Failure(11, "LOCK_ACCESS_FAILED") from None
    finally:
        if handle is not None:
            os.close(handle)
        if parent is not None:
            os.close(parent)


def check_trusted_file(path):
    """The sudo target and every ancestor must be root controlled, no symlinks."""
    current = path
    while True:
        item = os.lstat(current)
        if item.st_uid != 0 or item.st_mode & 0o022 or stat.S_ISLNK(item.st_mode):
            raise Failure(31, "HELPER_PATH_UNTRUSTED")
        if current == path and (not stat.S_ISREG(item.st_mode) or item.st_nlink != 1):
            raise Failure(31, "HELPER_FILE_UNTRUSTED")
        if current != path and not stat.S_ISDIR(item.st_mode):
            raise Failure(31, "HELPER_PARENT_UNTRUSTED")
        if current == "/":
            break
        current = os.path.dirname(current)


def positive_integer(value):
    return type(value) is int and 0 < value <= 2 ** 63 - 1


def validate_evidence(data, boot_id, started, finished):
    """Reject malformed, old, incomplete or unrelated evidence."""
    if (not isinstance(data, dict) or type(data.get("schema_version")) is not int
            or data.get("schema_version") != 1):
        raise Failure(32, "HELPER_SCHEMA_INVALID")
    if (data.get("result") != "READY_LOCAL" or type(data.get("code")) is not int
            or data.get("code") != 0):
        code = data.get("code")
        raise Failure(code if type(code) is int and 0 < code < 126 else 32,
                      "HELPER_CHECK_FAILED")
    sampled = data.get("observed_monotonic")
    if (type(sampled) not in (int, float) or not math.isfinite(sampled)
            or not started <= sampled <= finished or finished - sampled > 35):
        raise Failure(32, "HELPER_EVIDENCE_STALE")
    if (data.get("target") != "micro_ros" or data.get("boot_id") != boot_id
            or data.get("image_id") != IMAGE_ID
            or data.get("network") != "host" or data.get("port") != 8888
            or type(data.get("port")) is not int or data.get("stable") is not True
            or not isinstance(data.get("container_id"), str)
            or not re.fullmatch(r"[0-9a-f]{64}", data["container_id"])):
        raise Failure(32, "HELPER_TARGET_MISMATCH")
    for role in ("init", "agent"):
        process = data.get(role)
        if (not isinstance(process, dict) or not positive_integer(process.get("pid"))
                or process["pid"] > 2 ** 31 - 1
                or not positive_integer(process.get("start_ticks"))):
            raise Failure(32, "HELPER_PROCESS_EVIDENCE_INVALID")
    endpoint = data.get("socket")
    if (not isinstance(endpoint, dict) or not isinstance(endpoint.get("inode"), str)
            or not re.fullmatch(r"[0-9]{1,20}", endpoint["inode"])
            or not 0 < int(endpoint["inode"]) <= 2 ** 64 - 1
            or not isinstance(endpoint.get("fds"), list) or not endpoint["fds"]
            or len(endpoint["fds"]) > 4096
            or any(type(fd) is not int or not 0 <= fd <= 2 ** 31 - 1 for fd in endpoint["fds"])
            or endpoint["fds"] != sorted(set(endpoint["fds"]))):
        raise Failure(32, "HELPER_SOCKET_EVIDENCE_INVALID")
    return data


def request_evidence():
    for path in (HELPER, IMPLEMENTATION):
        try:
            check_trusted_file(path)
        except OSError:
            raise Failure(31, "HELPER_NOT_INSTALLED") from None
    with open("/proc/sys/kernel/random/boot_id", encoding="ascii") as source:
        boot_id = source.read().strip()
    started = time.monotonic()
    try:
        result = subprocess.run(
            ["/usr/bin/sudo", "-n", "--", HELPER], stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=35, check=False,
            close_fds=True, env={"PATH": "/usr/bin:/bin", "LANG": "C", "LC_ALL": "C"},
        )
    except subprocess.TimeoutExpired:
        raise Failure(29, "HELPER_TIMEOUT") from None
    except OSError:
        raise Failure(31, "HELPER_UNAVAILABLE") from None
    if len(result.stdout) > MAX_OUTPUT or len(result.stderr) > MAX_OUTPUT:
        raise Failure(32, "HELPER_OUTPUT_TOO_LARGE")
    try:
        data = json.loads(result.stdout)
    except (ValueError, UnicodeError):
        raise Failure(31 if result.returncode else 32, "HELPER_AUTH_OR_OUTPUT_FAILED") from None
    if result.returncode:
        code = data.get("code") if isinstance(data, dict) else None
        if code == result.returncode and type(code) is int and 0 < code < 126:
            raise Failure(code, "HELPER_CHECK_FAILED")
        raise Failure(31, "HELPER_AUTH_OR_EXIT_FAILED")
    return validate_evidence(data, boot_id, started, time.monotonic())


def main(argv=None):
    handle = None
    try:
        arguments = sys.argv[1:] if argv is None else argv
        if (os.getuid() != 1000 or os.geteuid() != 1000
                or pwd.getpwuid(1000).pw_name != "kiki" or arguments not in ([], ["8888"])):
            raise Failure(64, "REQUIRES_KIKI_AND_FIXED_PORT_8888")
        handle = acquire_lock()
        data = request_evidence()
        # Never echo arbitrary helper fields or stderr to the caller.
        print(json.dumps({"code": 0, "result": "REUSED", "container_id": data["container_id"],
                          "agent_pid": data["agent"]["pid"], "inode": data["socket"]["inode"],
                          "scope": "Local Agent only; robot and ROS data unverified"}), file=sys.stderr)
        print("READY_LOCAL: REUSED", flush=True)
        return 0
    except Failure as error:
        if error.code == 20:
            print("NOT_FOUND_AUTO_CREATE_DISABLED", flush=True)
        print(json.dumps({"code": error.code, "reason": error.reason,
                          "udp_state": "UNKNOWN"}), file=sys.stderr)
        return error.code
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(json.dumps({"code": 70, "reason": "CHECK_FAILED",
                          "type": type(error).__name__}), file=sys.stderr)
        return 70
    finally:
        if handle is not None:
            os.close(handle)


if __name__ == "__main__":
    sys.exit(main())
