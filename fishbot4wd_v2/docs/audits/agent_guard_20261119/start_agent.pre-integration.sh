#!/usr/bin/env bash
# FishBot stage1B-A1: read-only local Agent checks and reuse only.
# Never source this file. Static validation does not verify live readiness.
if [[ ! -x /usr/bin/python3 ]]; then
    printf '%s\n' 'ERROR code=64 stage=environment reason=PYTHON3_REQUIRED' >&2
    exit 64
fi
exec /usr/bin/python3 -I -B - "$@" <<'FISHBOT_AGENT_CHECK_PY'
import fcntl
import json
import os
import pwd
import re
import shutil
import stat
import subprocess
import sys
import time

NAME = "micro_ros"
IMAGE_TAG = "microros/micro-ros-agent:jazzy"
IMAGE_ID = "sha256:76b7a4382ea1d34f65027449c518335dea5641154bcaa62bfe84b1691eb33c53"
AGENT_EXE = "/uros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent"
LOCK_DIR = "/run/user/1000"
LOCK_NAME = "fishbot-micro-ros-agent-8888.lock"
DOCKER_SOCKET = "unix:///var/run/docker.sock"
QUERY_PREFIXES = {
    "info": ("info",),
    "list": ("container", "ls"),
    "inspect": ("container", "inspect"),
    "top": ("container", "top"),
    "image": ("image", "inspect"),
}
CONTAINER_FORMAT = (
    '{"id":{{json .Id}},"name":{{json .Name}},'
    '"image_id":{{json .Image}},"image_ref":{{json .Config.Image}},'
    '"command":{{json .Config.Cmd}},"entrypoint":{{json .Config.Entrypoint}},'
    '"network":{{json .HostConfig.NetworkMode}},'
    '"restart_policy":{{json .HostConfig.RestartPolicy}},'
    '"privileged":{{json .HostConfig.Privileged}},'
    '"mounts":{{json .Mounts}},"restart_count":{{json .RestartCount}},'
    '"status":{{json .State.Status}},"running":{{json .State.Running}},'
    '"paused":{{json .State.Paused}},"restarting":{{json .State.Restarting}},'
    '"dead":{{json .State.Dead}},"init_pid":{{json .State.Pid}},'
    '"started_at":{{json .State.StartedAt}},"finished_at":{{json .State.FinishedAt}}}'
)
DEADLINE = time.monotonic() + 30.0
DOCKER = None


class CheckFailure(Exception):
    def __init__(self, code, stage, reason, **evidence):
        super().__init__(reason)
        self.code = code
        self.stage = stage
        self.reason = reason
        self.evidence = evidence


def fail(code, stage, reason, **evidence):
    raise CheckFailure(code, stage, reason, **evidence)


def remaining():
    value = DEADLINE - time.monotonic()
    if value <= 0:
        fail(29, "deadline", "CHECK_TIMEOUT")
    return value


def validate_inputs():
    if os.getuid() != 1000 or os.geteuid() != 1000:
        fail(64, "input", "REQUIRES_KIKI_UID_1000")
    if pwd.getpwuid(1000).pw_name != "kiki":
        fail(64, "input", "USER_NAME_MISMATCH")
    if sys.argv[1:] not in ([], ["8888"]):
        fail(64, "input", "ONLY_DEFAULT_OR_EXPLICIT_8888_ALLOWED")
    if not hasattr(os, "O_NOFOLLOW") or not hasattr(os, "O_CLOEXEC"):
        fail(64, "environment", "REQUIRED_SAFE_FILE_FLAGS_UNAVAILABLE")
    global DOCKER
    DOCKER = shutil.which("docker", path="/usr/bin:/bin")
    if not DOCKER:
        fail(30, "environment", "DOCKER_CLI_NOT_FOUND")


def acquire_lock():
    directory_fd = None
    lock_fd = None
    try:
        directory_fd = os.open(
            LOCK_DIR, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW | os.O_CLOEXEC
        )
        directory = os.fstat(directory_fd)
        if directory.st_uid != 1000 or stat.S_IMODE(directory.st_mode) != 0o700:
            fail(11, "lock", "LOCK_DIRECTORY_IDENTITY_OR_MODE_MISMATCH")
        if not os.access(LOCK_DIR, os.W_OK | os.X_OK):
            fail(11, "lock", "LOCK_DIRECTORY_NOT_WRITABLE")
        flags = os.O_RDWR | os.O_NOFOLLOW | os.O_CLOEXEC | os.O_NONBLOCK
        try:
            lock_fd = os.open(
                LOCK_NAME, flags | os.O_CREAT | os.O_EXCL, 0o600,
                dir_fd=directory_fd,
            )
            # Only our newly created inode may have its mode corrected for umask.
            os.fchmod(lock_fd, 0o600)
        except FileExistsError:
            lock_fd = os.open(LOCK_NAME, flags, dir_fd=directory_fd)
        locked_file = os.fstat(lock_fd)
        if (
            not stat.S_ISREG(locked_file.st_mode)
            or locked_file.st_uid != 1000
            or locked_file.st_nlink != 1
            or stat.S_IMODE(locked_file.st_mode) != 0o600
        ):
            fail(11, "lock", "LOCK_FILE_IDENTITY_TYPE_OR_MODE_MISMATCH")
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            fail(10, "lock", "LOCK_BUSY")
        path_file = os.stat(LOCK_NAME, dir_fd=directory_fd, follow_symlinks=False)
        path_dir = os.stat(LOCK_DIR, follow_symlinks=False)
        if (
            (path_file.st_dev, path_file.st_ino)
            != (locked_file.st_dev, locked_file.st_ino)
            or (path_dir.st_dev, path_dir.st_ino)
            != (directory.st_dev, directory.st_ino)
        ):
            fail(11, "lock", "LOCK_PATH_CHANGED")
        result = lock_fd
        lock_fd = None
        return result
    except OSError as exc:
        fail(11, "lock", "LOCK_ACCESS_FAILED", errno=exc.errno)
    finally:
        if lock_fd is not None:
            os.close(lock_fd)
        if directory_fd is not None:
            os.close(directory_fd)


def docker_query(kind, *arguments):
    if kind not in QUERY_PREFIXES:
        fail(70, "docker", "QUERY_NOT_ALLOWLISTED")
    command = [DOCKER, "--host", DOCKER_SOCKET, *QUERY_PREFIXES[kind], *arguments]
    try:
        result = subprocess.run(
            command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
            stderr=subprocess.PIPE, text=True, encoding="utf-8",
            errors="strict", timeout=min(3.0, remaining()), check=False,
            close_fds=True, env={"PATH": "/usr/bin:/bin", "LANG": "C", "LC_ALL": "C"},
        )
    except subprocess.TimeoutExpired:
        fail(29, "docker_" + kind, "READ_ONLY_QUERY_TIMEOUT")
    except OSError as exc:
        fail(30, "docker_" + kind, "DOCKER_QUERY_UNAVAILABLE", errno=exc.errno)
    if result.returncode != 0:
        # Docker stderr may contain private configuration; do not echo it.
        fail(30, "docker_" + kind, "DOCKER_QUERY_FAILED", query_exit=result.returncode)
    return result.stdout.strip()


def query_json(kind, *arguments):
    text = docker_query(kind, *arguments)
    try:
        return json.loads(text)
    except (ValueError, TypeError):
        fail(30, "docker_" + kind, "INVALID_QUERY_JSON")


def check_docker():
    version = query_json("info", "--format", "{{json .ServerVersion}}")
    if not isinstance(version, str) or not version:
        fail(30, "docker_info", "DAEMON_VERSION_UNAVAILABLE")


def inspect_existing_container():
    identifiers = docker_query(
        "list", "--all", "--no-trunc", "--filter", "name=^/micro_ros$",
        "--format", "{{.ID}}",
    ).splitlines()
    if not identifiers:
        fail(20, "container", "NOT_FOUND_AUTO_CREATE_DISABLED")
    if len(identifiers) != 1 or not re.fullmatch(r"[0-9a-f]{64}", identifiers[0]):
        fail(22, "container", "AMBIGUOUS_CONTAINER_IDENTITY")
    return identifiers[0]


def container_record(container_id):
    record = query_json("inspect", "--format", CONTAINER_FORMAT, container_id)
    if not isinstance(record, dict):
        fail(30, "container", "INVALID_CONTAINER_RECORD")
    return record


def check_container_identity(record, container_id):
    if record.get("id") != container_id or record.get("name") != "/" + NAME:
        fail(22, "container", "CONTAINER_IDENTITY_MISMATCH")
    if record.get("image_id") != IMAGE_ID or record.get("image_ref") != IMAGE_TAG:
        fail(23, "image", "IMAGE_ID_OR_REFERENCE_MISMATCH")
    if (
        record.get("status") != "running" or record.get("running") is not True
        or record.get("paused") is not False
        or record.get("restarting") is not False or record.get("dead") is not False
        or type(record.get("init_pid")) is not int or record["init_pid"] <= 0
    ):
        fail(21, "container", "CONTAINER_NOT_STABLY_RUNNING")
    if (
        record.get("network") != "host"
        or record.get("command") != ["udp4", "--port", "8888"]
        or record.get("entrypoint") != ["/bin/sh", "/micro-ros_entrypoint.sh"]
        or record.get("restart_policy")
        != {"Name": "always", "MaximumRetryCount": 0}
        or record.get("privileged") is not True
        or type(record.get("restart_count")) is not int
        or record["restart_count"] < 0
    ):
        fail(22, "container", "CONTAINER_CONFIGURATION_MISMATCH")
    mounts = record.get("mounts")
    expected = {"/dev": "/dev", "/dev/shm": "/dev/shm"}
    if not isinstance(mounts, list) or len(mounts) != 2:
        fail(22, "mounts", "MOUNT_SET_MISMATCH")
    destinations = set()
    for mount in mounts:
        destination = mount.get("Destination") if isinstance(mount, dict) else None
        if (
            destination not in expected or destination in destinations
            or mount.get("Type") != "bind"
            or mount.get("Source") != expected[destination]
            or mount.get("RW") is not True
        ):
            fail(22, "mounts", "MOUNT_CONFIGURATION_MISMATCH")
        destinations.add(destination)
    if destinations != set(expected):
        fail(22, "mounts", "REQUIRED_MOUNT_MISSING")
    image = query_json(
        "image", "--format", '{"id":{{json .Id}},"tags":{{json .RepoTags}}}', IMAGE_ID
    )
    if (
        not isinstance(image, dict) or image.get("id") != IMAGE_ID
        or not isinstance(image.get("tags"), list)
        or IMAGE_TAG not in image["tags"]
    ):
        fail(23, "image", "LOCAL_IMAGE_ID_OR_TAG_MISMATCH")
    record["mounts"] = sorted(mounts, key=lambda item: item["Destination"])
    return tuple(sorted(image["tags"]))


def read_text(path):
    remaining()
    try:
        with open(path, "r", encoding="utf-8") as source:
            return source.read()
    except PermissionError:
        fail(27, "proc", "PERMISSION_DENIED", path=path, udp_state="UNKNOWN")
    except FileNotFoundError:
        fail(28, "proc", "PROCESS_OR_EVIDENCE_DISAPPEARED", path=path)
    except OSError as exc:
        fail(26, "proc", "EVIDENCE_UNREADABLE", path=path, errno=exc.errno,
             udp_state="UNKNOWN")


def read_link(path):
    remaining()
    try:
        return os.readlink(path)
    except PermissionError:
        fail(27, "proc", "PERMISSION_DENIED", path=path, udp_state="UNKNOWN")
    except FileNotFoundError:
        fail(28, "proc", "PROCESS_OR_EVIDENCE_DISAPPEARED", path=path)
    except OSError as exc:
        fail(26, "proc", "LINK_UNREADABLE", path=path, errno=exc.errno,
             udp_state="UNKNOWN")


def process_record(pid, require_running=True):
    raw = read_text("/proc/" + str(pid) + "/stat")
    left, right = raw.find("("), raw.rfind(")")
    fields = raw[right + 2:].split() if right >= 0 else []
    if left < 0 or right <= left or len(fields) < 20:
        fail(26, "process", "INVALID_PROC_STAT", pid=pid, udp_state="UNKNOWN")
    if require_running and fields[0] not in ("R", "S"):
        fail(24, "process", "PROCESS_NOT_RUNNABLE_OR_SLEEPING",
             pid=pid, process_state=fields[0])
    if not require_running and fields[0] in ("Z", "X", "x"):
        fail(28, "process", "FOREIGN_PROCESS_NOT_LIVE", pid=pid)
    namespace_pids = None
    for line in read_text("/proc/" + str(pid) + "/status").splitlines():
        if line.startswith("NSpid:"):
            namespace_pids = [int(value) for value in line.split()[1:]]
    if not namespace_pids or namespace_pids[0] != pid:
        fail(26, "process", "PID_NAMESPACE_MAPPING_UNKNOWN", pid=pid,
             udp_state="UNKNOWN")
    return {
        "pid": pid, "ppid": int(fields[1]), "start_ticks": int(fields[19]),
        "comm": raw[left + 1:right], "nspid": namespace_pids,
        "pid_ns": read_link("/proc/" + str(pid) + "/ns/pid"),
        "net_ns": read_link("/proc/" + str(pid) + "/ns/net"),
        "cgroup": read_text("/proc/" + str(pid) + "/cgroup").strip(),
    }


def container_processes(container_id):
    lines = docker_query("top", container_id, "-eo", "pid,ppid,comm").splitlines()
    try:
        titles = [title.upper() for title in lines[0].split()]
        if titles[:2] != ["PID", "PPID"] or len(titles) != 3:
            raise ValueError("unexpected columns")
        rows = [line.split(None, 2) for line in lines[1:] if line.strip()]
        if any(len(row) != 3 for row in rows):
            raise ValueError("incomplete process row")
        pids = [int(row[0]) for row in rows]
    except (ValueError, TypeError, IndexError, AttributeError):
        fail(26, "process", "INVALID_DOCKER_PROCESS_TABLE", udp_state="UNKNOWN")
    if not pids or len(pids) != len(set(pids)) or any(pid <= 0 for pid in pids):
        fail(26, "process", "INVALID_DOCKER_PID_SET", udp_state="UNKNOWN")
    return sorted(pids)


def check_agent_process(container_id, container):
    pids = container_processes(container_id)
    init = process_record(container["init_pid"])
    if init["pid"] not in pids or init["nspid"][-1] != 1 or not init["cgroup"]:
        fail(26, "process", "CONTAINER_INIT_MEMBERSHIP_UNKNOWN", udp_state="UNKNOWN")
    host_net = read_link("/proc/self/ns/net")
    if init["net_ns"] != host_net:
        fail(22, "network", "CONTAINER_NOT_IN_HOST_NETWORK_NAMESPACE")
    records = {pid: process_record(pid) for pid in pids}
    agents = [record for record in records.values()
              if record["comm"] == "micro_ros_agent"]
    if len(agents) != 1:
        fail(24, "process", "EXPECTED_EXACTLY_ONE_ACTUAL_AGENT",
             actual_agent_count=len(agents))
    agent = agents[0]
    actual_executable = read_link("/proc/" + str(agent["pid"]) + "/exe")
    if actual_executable != AGENT_EXE:
        fail(22, "process", "ACTUAL_AGENT_EXECUTABLE_MISMATCH")
    if (
        agent["pid_ns"] != init["pid_ns"] or agent["net_ns"] != host_net
        or agent["cgroup"] != init["cgroup"]
    ):
        fail(26, "process", "AGENT_CONTAINER_MEMBERSHIP_UNKNOWN", udp_state="UNKNOWN")
    chain = []
    current = agent
    while True:
        if current["pid"] in chain:
            fail(26, "process", "INVALID_PROCESS_ANCESTRY", udp_state="UNKNOWN")
        chain.append(current["pid"])
        if current["pid"] == init["pid"]:
            break
        if current["ppid"] not in records:
            fail(26, "process", "AGENT_ANCESTRY_NOT_IN_CONTAINER", udp_state="UNKNOWN")
        current = records[current["ppid"]]
    command_path = "/proc/" + str(agent["pid"]) + "/cmdline"
    try:
        with open(command_path, "rb") as source:
            argv = source.read().rstrip(b"\0").split(b"\0")
    except PermissionError:
        fail(27, "process", "AGENT_COMMAND_PERMISSION_DENIED", udp_state="UNKNOWN")
    except FileNotFoundError:
        fail(28, "process", "AGENT_DISAPPEARED")
    if argv != [AGENT_EXE.encode(), b"udp4", b"--port", b"8888"]:
        fail(22, "process", "ACTUAL_AGENT_COMMAND_MISMATCH")
    return {"init": init, "agent": agent, "pids": pids, "chain": chain,
            "executable": actual_executable}


def port_table():
    rows = []
    for family in ("udp", "udp6"):
        lines = read_text("/proc/net/" + family).splitlines()
        if not lines or "local_address" not in lines[0] or "inode" not in lines[0]:
            fail(26, "udp", "UDP_TABLE_HEADER_UNKNOWN", udp_state="UNKNOWN")
        for line in lines[1:]:
            if not line.strip():
                continue
            fields = line.split()
            if len(fields) < 10 or ":" not in fields[1]:
                fail(26, "udp", "UDP_TABLE_INCOMPLETE", udp_state="UNKNOWN")
            address, port = fields[1].rsplit(":", 1)
            try:
                number = int(port, 16)
            except ValueError:
                fail(26, "udp", "INVALID_UDP_PORT", udp_state="UNKNOWN")
            if number == 8888:
                if not fields[9].isdigit() or int(fields[9]) <= 0:
                    fail(26, "udp", "UDP_SOCKET_INODE_UNKNOWN", udp_state="UNKNOWN")
                rows.append({"family": family, "local": fields[1],
                             "remote": fields[2], "state": fields[3],
                             "inode": fields[9]})
    return sorted(rows, key=lambda row: (row["family"], row["local"], row["inode"]))


def socket_fds(pid):
    directory = "/proc/" + str(pid) + "/fd"
    try:
        names = os.listdir(directory)
    except PermissionError:
        fail(27, "udp", "AGENT_FD_PERMISSION_DENIED", pid=pid, udp_state="UNKNOWN")
    except FileNotFoundError:
        fail(28, "udp", "AGENT_DISAPPEARED", pid=pid)
    found = {}
    for name in names:
        target = read_link(directory + "/" + name)
        match = re.fullmatch(r"socket:\[([0-9]+)\]", target)
        if match:
            found.setdefault(match.group(1), []).append(int(name))
    return {inode: sorted(numbers) for inode, numbers in found.items()}


def foreign_owners(inodes, excluded_pid):
    owners = []
    boot = read_text("/proc/sys/kernel/random/boot_id").strip()
    for name in os.listdir("/proc"):
        remaining()
        if not name.isdigit() or int(name) == excluded_pid:
            continue
        pid = int(name)
        directory = "/proc/" + name + "/fd"
        try:
            # Foreign owners need identity evidence, not the target Agent's
            # running-state policy. Stopped processes can still hold sockets.
            before = process_record(pid, require_running=False)
            matched = {}
            for fd in os.listdir(directory):
                remaining()
                target = os.readlink(directory + "/" + fd)
                match = re.fullmatch(r"socket:\[([0-9]+)\]", target)
                if match and match.group(1) in inodes:
                    matched[fd] = match.group(1)
            after = process_record(pid, require_running=False)
            if not matched or before != after:
                continue
            # Revalidate the exact FD links, bracketed by process identities.
            if any(os.readlink(directory + "/" + fd) != "socket:[" + inode + "]"
                   for fd, inode in matched.items()):
                continue
            final = process_record(pid, require_running=False)
            if (
                final != before
                or read_text("/proc/sys/kernel/random/boot_id").strip() != boot
            ):
                continue
            owners.append({"pid": pid, "start_ticks": before["start_ticks"],
                           "boot_id": boot, "inodes": sorted(set(matched.values()))})
        except CheckFailure as exc:
            if exc.code in (26, 27, 28):
                # An unreadable or changing candidate does not prove ownership.
                continue
            raise
        except OSError:
            continue
    return owners


def check_udp_port(processes):
    rows = port_table()
    if not rows:
        fail(24, "udp", "AGENT_NOT_BOUND_TO_8888", udp_state="FREE")
    pid = processes["agent"]["pid"]
    descriptors = socket_fds(pid)
    unexpected = {row["inode"] for row in rows if row["inode"] not in descriptors}
    if unexpected:
        owners = foreign_owners(unexpected, pid)
        if owners:
            fail(25, "udp", "UDP_8888_HAS_OTHER_PROCESS_OWNER", udp_state="OCCUPIED",
                 owners=owners)
        fail(26, "udp", "UDP_8888_OWNER_NOT_PROVEN", udp_state="UNKNOWN",
             observed_binding="OCCUPIED", inodes=sorted(unexpected))
    if (
        len(rows) != 1 or rows[0]["family"] != "udp"
        or rows[0]["local"] != "00000000:22B8"
        or rows[0]["remote"] != "00000000:0000" or rows[0]["state"] != "07"
    ):
        fail(26, "udp", "UNEXPECTED_8888_BINDING_SET", udp_state="UNKNOWN")
    return {"state": "OCCUPIED", "owner": "TARGET_AGENT", "rows": rows,
            "fds": descriptors[rows[0]["inode"]]}


def snapshot():
    remaining()
    container_id = inspect_existing_container()
    container = container_record(container_id)
    image_tags = check_container_identity(container, container_id)
    boot = read_text("/proc/sys/kernel/random/boot_id").strip()
    if not re.fullmatch(r"[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}", boot):
        fail(26, "process", "BOOT_ID_INVALID", udp_state="UNKNOWN")
    processes = check_agent_process(container_id, container)
    udp = check_udp_port(processes)
    verify_stable_snapshot(container_id, container, boot, processes, udp)
    return {"container": container, "image_tags": image_tags, "boot_id": boot,
            "processes": processes, "udp": udp}


def verify_stable_snapshot(container_id, container, boot, processes, expected_udp):
    remaining()
    latest = container_record(container_id)
    if latest != container:
        # The Docker API's mount ordering is not identity; normalize it first.
        if isinstance(latest.get("mounts"), list):
            latest["mounts"] = sorted(latest["mounts"],
                                      key=lambda item: item.get("Destination", ""))
        if latest != container:
            fail(28, "stability", "CONTAINER_STATE_OR_CONFIGURATION_CHANGED")
    if inspect_existing_container() != container_id:
        fail(28, "stability", "CONTAINER_NAME_REBOUND")
    if read_text("/proc/sys/kernel/random/boot_id").strip() != boot:
        fail(28, "stability", "BOOT_ID_CHANGED")
    if container_processes(container_id) != processes["pids"]:
        fail(28, "stability", "CONTAINER_PROCESS_SET_CHANGED")
    for role in ("init", "agent"):
        record = processes[role]
        if process_record(record["pid"]) != record:
            fail(28, "stability", "PROCESS_IDENTITY_CHANGED", role=role)
    if check_udp_port(processes) != expected_udp:
        fail(28, "stability", "UDP_BINDING_OR_AGENT_FD_CHANGED")
    if read_link("/proc/" + str(processes["agent"]["pid"]) + "/exe") != processes["executable"]:
        fail(28, "stability", "AGENT_EXECUTABLE_CHANGED")
    for role in ("init", "agent"):
        record = processes[role]
        if process_record(record["pid"]) != record:
            fail(28, "stability", "PROCESS_CHANGED_DURING_SOCKET_CHECK", role=role)


def report_status(code, stage, reason, **evidence):
    print(json.dumps({"code": code, "stage": stage, "reason": reason, **evidence},
                     ensure_ascii=True, sort_keys=True), file=sys.stderr, flush=True)


def main():
    lock_fd = None
    try:
        validate_inputs()
        lock_fd = acquire_lock()
        check_docker()
        first = snapshot()
        if remaining() < 0.5:
            fail(29, "stability", "CHECK_TIMEOUT")
        time.sleep(0.5)
        second = snapshot()
        if first != second:
            fail(28, "stability", "TWO_SNAPSHOTS_DIFFER")
        verify_stable_snapshot(second["container"]["id"], second["container"],
                               second["boot_id"], second["processes"], second["udp"])
        remaining()
        agent = second["processes"]["agent"]
        init = second["processes"]["init"]
        report_status(
            0, "reuse", "LOCAL_PROCESS_AND_PORT_ONLY",
            container_id=second["container"]["id"], image_id=IMAGE_ID,
            image_ref=IMAGE_TAG, network="host", port=8888,
            restart_count=second["container"]["restart_count"],
            boot_id=second["boot_id"], init_pid=init["pid"],
            init_start_ticks=init["start_ticks"], agent_pid=agent["pid"],
            agent_container_pid=agent["nspid"][-1],
            agent_start_ticks=agent["start_ticks"], udp_state="OCCUPIED",
            socket_inode=second["udp"]["rows"][0]["inode"], agent_fds=second["udp"]["fds"],
            observed_at_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            observed_at_monotonic=time.monotonic(),
            scope="Local Agent reuse only; ESP32, sensors, ROS topics and control unverified",
        )
        print("READY_LOCAL: REUSED", flush=True)
        return 0
    except CheckFailure as exc:
        if exc.reason == "NOT_FOUND_AUTO_CREATE_DISABLED":
            print("NOT_FOUND_AUTO_CREATE_DISABLED", flush=True)
        report_status(exc.code, exc.stage, exc.reason, **exc.evidence)
        return exc.code
    except KeyboardInterrupt:
        report_status(130, "interrupted", "CHECK_INTERRUPTED")
        return 130
    except PermissionError:
        report_status(27, "permission", "EVIDENCE_ACCESS_DENIED", udp_state="UNKNOWN")
        return 27
    except OSError as exc:
        report_status(26, "evidence", "OS_QUERY_FAILED", errno=exc.errno,
                      udp_state="UNKNOWN")
        return 26
    except Exception as exc:
        report_status(70, "internal", "UNCLASSIFIED_CHECK_FAILURE",
                      error_type=type(exc).__name__, udp_state="UNKNOWN")
        return 70
    finally:
        if lock_fd is not None:
            os.close(lock_fd)


if __name__ == "__main__":
    sys.exit(main())
FISHBOT_AGENT_CHECK_PY
