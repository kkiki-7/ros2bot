#!/usr/bin/python3
"""Collect bounded, read-only evidence for the one fixed FishBot Agent.

This module never creates or starts containers.  Its public entry point accepts
no arguments.  The small reader interfaces make the collector testable without
a Docker daemon, root privileges, or a real process tree.

Test API: EvidenceCollector(docker=None, proc=None, clock=None).collect() returns
the success dict or raises EvidenceError(code, message, exit_code). Docker has
get(path)->decoded JSON. Proc has identity(pid)->ProcIdentity, fds(pid)->a dict
mapping integer FD to integer socket inode, udp(pid)->list[UdpSocket], boot_id()
and host_netns(). Clock has monotonic(), sleep(seconds), utcnow()->UTC string.
ProcIdentity fields are pid, ppid, comm, state, start_ticks, nspids (tuple of
ints), namespaces (tuple of (kind, symlink) pairs), cgroup (tuple of lines), exe,
argv (tuple). UdpSocket fields are family (4 or 6), local_address (uppercase
proc hex), local_port (int), remote_address, remote_port, state (proc hex), inode.
Use the exported CONTAINER_LIST_PATH and TOP_SUFFIX constants in fake Docker.
The success schema is schema_version=1, result=READY_LOCAL, code=0, stable=true,
observed_monotonic (host monotonic seconds), target=micro_ros,
image_id, network=host, port=8888, boot_id, container_id, started_at,
restart_count, init/agent={pid,start_ticks}, socket={inode (decimal string),fds}, observed_at,
checks={stable:true,snapshots:2,interval_seconds:0.5}. Error output has
schema_version=1, result=ERROR, target=micro_ros, code (nonzero int), reason,
message. main(argv=None,
collector_factory=EvidenceCollector) prints one JSON and returns its exit code.
"""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime, timezone
import http.client
import json
import os
from pathlib import Path
import re
import signal
import socket
import sys
import threading
import time
from urllib.parse import quote


SCHEMA_VERSION = 1
TARGET = "micro_ros"
IMAGE_TAG = "microros/micro-ros-agent:jazzy"
IMAGE_ID = "sha256:76b7a4382ea1d34f65027449c518335dea5641154bcaa62bfe84b1691eb33c53"
AGENT_EXE = "/uros_ws/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent"
AGENT_COMM = "micro_ros_agent"
PORT = 8888
DOCKER_SOCKET = "/var/run/docker.sock"
MAX_RESPONSE = 1024 * 1024
MAX_PROC = 1024 * 1024
MAX_PROCESSES = 256
MAX_FDS = 4096
MAX_OUTPUT = 16384
TOTAL_SECONDS = 30.0
QUERY_SECONDS = 3.0
CONTAINER_LIST_PATH = "/containers/json?all=1&filters=" + quote(
    json.dumps({"name": ["^/micro_ros$"]}, separators=(",", ":")), safe=""
)
TOP_SUFFIX = "/top?ps_args=-eo%20pid%2Cppid%2Ccomm"
_FULL_ID = re.compile(r"[0-9a-f]{64}\Z")
_BOOT_ID = re.compile(r"[0-9a-f]{8}(?:-[0-9a-f]{4}){3}-[0-9a-f]{12}\Z")
_NS = re.compile(r"(?:net|pid|mnt):\[[0-9]+\]\Z")


class EvidenceError(Exception):
    """A fixed, non-sensitive diagnostic and a nonzero process exit code."""

    def __init__(self, code: str, message: str, exit_code: int = 22):
        super().__init__(message)
        self.code = code
        self.message = message
        self.exit_code = exit_code


def _require(condition, message="Evidence does not match the fixed target."):
    if not condition:
        raise EvidenceError("UNKNOWN", message)


def _integer(value):
    return isinstance(value, int) and not isinstance(value, bool)


class SystemClock:
    def monotonic(self):
        return time.monotonic()

    def sleep(self, seconds):
        time.sleep(seconds)

    def utcnow(self):
        return datetime.now(timezone.utc).isoformat(timespec="milliseconds").replace("+00:00", "Z")


class Deadline:
    def __init__(self, clock, seconds=TOTAL_SECONDS):
        self.clock = clock
        self.end = clock.monotonic() + seconds

    def check(self):
        remaining = self.end - self.clock.monotonic()
        if remaining <= 0:
            raise EvidenceError("TIMEOUT", "The evidence collection deadline expired.", 24)
        return remaining

    @contextmanager
    def limited(self, seconds=None):
        """Linux real-time alarms also bound slow-drip HTTP and procfs reads."""
        timeout = min(self.check(), seconds if seconds is not None else TOTAL_SECONDS)
        usable = hasattr(signal, "setitimer") and threading.current_thread() is threading.main_thread()
        previous = None
        started = time.monotonic()
        if usable:
            previous = (signal.getsignal(signal.SIGALRM), signal.getitimer(signal.ITIMER_REAL))

            def expired(_number, _frame):
                raise EvidenceError("TIMEOUT", "The evidence collection deadline expired.", 24)

            signal.signal(signal.SIGALRM, expired)
            old_delay = previous[1][0]
            signal.setitimer(signal.ITIMER_REAL, min(timeout, old_delay) if old_delay else timeout)
        try:
            yield
            self.check()
        finally:
            if usable:
                signal.setitimer(signal.ITIMER_REAL, 0)
                signal.signal(signal.SIGALRM, previous[0])
                delay, interval = previous[1]
                if delay:
                    signal.setitimer(signal.ITIMER_REAL, max(0.000001, delay - (time.monotonic() - started)), interval)


class _UnixHTTPConnection(http.client.HTTPConnection):
    def __init__(self, timeout):
        super().__init__("localhost", timeout=timeout)

    def connect(self):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.settimeout(self.timeout)
        self.sock.connect(DOCKER_SOCKET)


class _BoundedHTTPReader:
    """Bound headers, chunk framing and body together, before JSON parsing."""

    def __init__(self, stream):
        self.stream = stream
        self.remaining = MAX_RESPONSE

    def _consume(self, method, size=-1):
        allowed = self.remaining + 1 if size < 0 else min(size, self.remaining + 1)
        data = getattr(self.stream, method)(allowed)
        self.remaining -= len(data)
        _require(self.remaining >= 0, "A Docker response exceeded its bound.")
        return data

    def read(self, size=-1):
        return self._consume("read", size)

    def read1(self, size=-1):
        return self._consume("read1", size)

    def readline(self, size=-1):
        return self._consume("readline", size)

    def readinto(self, buffer):
        data = self.read(len(buffer))
        buffer[:len(data)] = data
        return len(data)

    def close(self):
        self.stream.close()

    def flush(self):
        # http.client.HTTPResponse.close() flushes its file-like body before
        # closing.  Forward that operation without bypassing the byte bound.
        flush = getattr(self.stream, "flush", None)
        if flush is not None:
            flush()

    @property
    def closed(self):
        return self.stream.closed


class _BoundedHTTPResponse(http.client.HTTPResponse):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.fp = _BoundedHTTPReader(self.fp)


_UnixHTTPConnection.response_class = _BoundedHTTPResponse


class DockerClient:
    """Only GET the fixed local socket, fixed image, and full-ID endpoints."""

    def __init__(self, deadline=None, clock=None):
        self.deadline = deadline or Deadline(clock or SystemClock())

    def get(self, path):
        allowed = path in ("/version", CONTAINER_LIST_PATH, "/images/" + IMAGE_ID + "/json")
        if not allowed:
            allowed = bool(re.fullmatch(r"/containers/[0-9a-f]{64}(?:/json|/top\?ps_args=-eo%20pid%2Cppid%2Ccomm)", path))
        _require(allowed, "An unsupported Docker read was rejected.")
        connection = _UnixHTTPConnection(min(QUERY_SECONDS, self.deadline.check()))
        try:
            with self.deadline.limited(QUERY_SECONDS):
                connection.request("GET", path, headers={"Host": "localhost", "Connection": "close"})
                response = connection.getresponse()
                _require(response.status == 200, "A required Docker read did not succeed.")
                length = response.getheader("Content-Length")
                if length is not None:
                    _require(length.isdigit() and int(length) <= MAX_RESPONSE, "A Docker response exceeded its bound.")
                raw = response.read(MAX_RESPONSE + 1)
                _require(len(raw) <= MAX_RESPONSE, "A Docker response exceeded its bound.")
                return json.loads(raw.decode("utf-8"))
        except EvidenceError:
            raise
        except PermissionError:
            raise EvidenceError("PERMISSION_DENIED", "A required local read was denied.", 23) from None
        except (TimeoutError, socket.timeout):
            raise EvidenceError("TIMEOUT", "A Docker read timed out.", 24) from None
        except (OSError, ValueError, http.client.HTTPException):
            raise EvidenceError("UNKNOWN", "A required Docker read could not be verified.") from None
        finally:
            connection.close()


@dataclass(frozen=True)
class ProcIdentity:
    pid: int
    ppid: int
    comm: str
    state: str
    start_ticks: int
    nspids: tuple
    namespaces: tuple
    cgroup: tuple
    exe: str
    argv: tuple

    def stable_key(self):
        return (self.pid, self.ppid, self.comm, self.start_ticks, self.nspids,
                self.namespaces, self.cgroup, self.exe, self.argv)


@dataclass(frozen=True)
class UdpSocket:
    family: int
    local_address: str
    local_port: int
    remote_address: str
    remote_port: int
    state: str
    inode: int


class ProcReader:
    """Read only explicit Docker-top PIDs, their FDs, and fixed proc files."""

    def __init__(self, root="/proc"):
        self.root = Path(root)

    @staticmethod
    def _read(path, bound=MAX_PROC):
        try:
            with path.open("rb") as stream:
                data = stream.read(bound + 1)
            _require(len(data) <= bound, "A procfs read exceeded its bound.")
            return data
        except PermissionError:
            raise EvidenceError("PERMISSION_DENIED", "A required process read was denied.", 23) from None
        except OSError:
            raise EvidenceError("UNKNOWN", "A required process read became unavailable.") from None

    @staticmethod
    def _link(path):
        try:
            result = os.readlink(path)
            _require(len(result) <= 4096, "A process link exceeded its bound.")
            return result
        except PermissionError:
            raise EvidenceError("PERMISSION_DENIED", "A required process link was denied.", 23) from None
        except OSError:
            raise EvidenceError("UNKNOWN", "A required process link became unavailable.") from None

    @staticmethod
    def _decode(raw, encoding="utf-8"):
        try:
            return raw.decode(encoding, "strict")
        except UnicodeError:
            raise EvidenceError("UNKNOWN", "A process record contained invalid text.") from None

    @staticmethod
    def _stat(raw, expected_pid):
        try:
            value = raw.decode("utf-8", "strict").strip()
            left, right = value.index("("), value.rindex(")")
            pid = int(value[:left].strip())
            fields = value[right + 1:].split()
            result = (pid, int(fields[1]), value[left + 1:right], fields[0], int(fields[19]))
            _require(pid == expected_pid and result[4] > 0, "A process identity could not be verified.")
            return result
        except (ValueError, IndexError, UnicodeError):
            raise EvidenceError("UNKNOWN", "A process stat record was malformed.") from None

    def boot_id(self):
        result = self._decode(self._read(self.root / "sys/kernel/random/boot_id", 128), "ascii").strip()
        _require(bool(_BOOT_ID.fullmatch(result)), "The boot identity could not be verified.")
        return result

    def host_netns(self):
        value = self._link(self.root / "1/ns/net")
        _require(bool(re.fullmatch(r"net:\[[0-9]+\]", value)), "The host network namespace could not be verified.")
        return value

    def identity(self, pid):
        _require(_integer(pid) and 0 < pid <= 2 ** 31 - 1, "A process ID was invalid.")
        directory = self.root / str(pid)
        before = self._stat(self._read(directory / "stat", 65536), pid)
        status = self._decode(self._read(directory / "status", 65536))
        lines = [line.split()[1:] for line in status.splitlines() if line.startswith("NSpid:")]
        _require(len(lines) == 1 and 1 <= len(lines[0]) <= 32, "A process namespace identity was unavailable.")
        try:
            nspids = tuple(int(part) for part in lines[0])
        except ValueError:
            raise EvidenceError("UNKNOWN", "A process namespace identity was malformed.") from None
        _require(nspids[0] == pid and all(value > 0 for value in nspids), "A process namespace identity was inconsistent.")
        namespaces = tuple((kind, self._link(directory / "ns" / kind)) for kind in ("pid", "net", "mnt"))
        _require(all(_NS.fullmatch(value) and value.startswith(kind + ":") for kind, value in namespaces), "A process namespace was malformed.")
        cgroup = tuple(self._decode(self._read(directory / "cgroup", 65536)).splitlines())
        _require(bool(cgroup) and all(re.fullmatch(r"[0-9]+:[^:\n]*:/[^\n]*", row) for row in cgroup), "A process cgroup was malformed.")
        exe = self._link(directory / "exe")
        raw_argv = self._read(directory / "cmdline", 65536)
        _require(bool(raw_argv) and raw_argv.endswith(b"\0"), "A process argument record was unavailable.")
        argv = tuple(self._decode(part) for part in raw_argv[:-1].split(b"\0"))
        after = self._stat(self._read(directory / "stat", 65536), pid)
        _require(before[:3] + before[4:] == after[:3] + after[4:], "A process changed while its identity was read.")
        _require(before[3] in ("R", "S") and after[3] in ("R", "S"), "A target process was not runnable or sleeping.")
        return ProcIdentity(pid, after[1], after[2], after[3], after[4], nspids, namespaces, cgroup, exe, argv)

    def fds(self, pid):
        result = {}
        try:
            with os.scandir(self.root / str(pid) / "fd") as entries:
                for count, entry in enumerate(entries, 1):
                    _require(count <= MAX_FDS, "A process FD listing exceeded its bound.")
                    _require(entry.name.isdigit(), "A process FD entry was malformed.")
                    target = self._link(Path(entry.path))
                    match = re.fullmatch(r"socket:\[([0-9]+)\]", target)
                    if match:
                        result[int(entry.name)] = int(match.group(1))
        except PermissionError:
            raise EvidenceError("PERMISSION_DENIED", "A required process FD read was denied.", 23) from None
        except OSError:
            raise EvidenceError("UNKNOWN", "A process FD listing became unavailable.") from None
        return result

    def udp(self, pid):
        result = []
        for family, filename, digits in ((4, "udp", 8), (6, "udp6", 32)):
            raw = self._read(self.root / str(pid) / "net" / filename)
            try:
                lines = raw.decode("ascii").splitlines()
                _require(bool(lines) and "local_address" in lines[0], "A UDP table header was malformed.")
                for line in lines[1:]:
                    fields = line.split()
                    _require(len(fields) >= 10, "A UDP table row was malformed.")
                    local_address, local_port = fields[1].split(":")
                    remote_address, remote_port = fields[2].split(":")
                    _require(bool(re.fullmatch(r"[0-9A-Fa-f]{" + str(digits) + "}", local_address)) and bool(re.fullmatch(r"[0-9A-Fa-f]{" + str(digits) + "}", remote_address)), "A UDP address was malformed.")
                    _require(bool(re.fullmatch(r"[0-9A-Fa-f]{4}", local_port)) and bool(re.fullmatch(r"[0-9A-Fa-f]{4}", remote_port)), "A UDP port was malformed.")
                    inode = int(fields[9])
                    _require(inode >= 0, "A UDP inode was malformed.")
                    result.append(UdpSocket(family, local_address.upper(), int(local_port, 16), remote_address.upper(), int(remote_port, 16), fields[3].upper(), inode))
            except (ValueError, IndexError, UnicodeError):
                raise EvidenceError("UNKNOWN", "A UDP table was malformed.") from None
        return result


@dataclass(frozen=True)
class _Snapshot:
    boot_id: str
    container: tuple
    init: ProcIdentity
    agent: ProcIdentity
    processes: tuple
    inode: int
    fds: tuple

    def stable_key(self):
        return (self.boot_id, self.container, self.init.stable_key(), self.agent.stable_key(),
                self.processes, self.inode, self.fds)


class EvidenceCollector:
    def __init__(self, docker=None, proc=None, clock=None):
        self.clock = clock or SystemClock()
        self.deadline = Deadline(self.clock)
        self.docker = docker or DockerClient(self.deadline)
        self.proc = proc or ProcReader()

    def _get(self, path):
        self.deadline.check()
        value = self.docker.get(path)
        self.deadline.check()
        return value

    def _container(self, container_id):
        value = self._get("/containers/" + container_id + "/json")
        _require(isinstance(value, dict), "The container inspection was malformed.")
        config, host, state = value.get("Config"), value.get("HostConfig"), value.get("State")
        _require(all(isinstance(item, dict) for item in (config, host, state)), "The container inspection was incomplete.")
        _require(value.get("Id") == container_id and value.get("Name") == "/" + TARGET, "The fixed container identity did not match.")
        _require(value.get("Image") == IMAGE_ID and config.get("Image") == IMAGE_TAG, "The fixed container image did not match.")
        _require(config.get("Cmd") == ["udp4", "--port", "8888"] and config.get("Entrypoint") == ["/bin/sh", "/micro-ros_entrypoint.sh"], "The fixed Agent command did not match.")
        _require(host.get("NetworkMode") == "host" and host.get("Privileged") is True, "The fixed host settings did not match.")
        policy = host.get("RestartPolicy")
        _require(isinstance(policy, dict) and policy.get("Name") == "always" and _integer(policy.get("MaximumRetryCount")) and policy.get("MaximumRetryCount") == 0, "The fixed restart policy did not match.")
        binds = host.get("Binds")
        _require(isinstance(binds, list) and len(binds) == 2 and all(isinstance(bind, str) for bind in binds), "The fixed bind mounts did not match.")
        _require({bind[:-3] if bind.endswith(":rw") else bind for bind in binds} == {"/dev:/dev", "/dev/shm:/dev/shm"}, "The fixed bind mounts did not match.")
        mounts = value.get("Mounts")
        _require(isinstance(mounts, list) and len(mounts) == 2, "The fixed mount set did not match.")
        seen = set()
        for mount in mounts:
            _require(isinstance(mount, dict) and mount.get("Type") == "bind" and mount.get("RW") is True and mount.get("Source") == mount.get("Destination") and mount.get("Source") in ("/dev", "/dev/shm"), "The fixed bind mounts did not match.")
            seen.add(mount["Source"])
        _require(seen == {"/dev", "/dev/shm"}, "The fixed mount set did not match.")
        _require(state.get("Running") is True and state.get("Status") == "running" and state.get("Paused") is False and state.get("Restarting") is False and state.get("Dead") is False, "The fixed container was not running normally.")
        pid, restarts, started = state.get("Pid"), value.get("RestartCount"), state.get("StartedAt")
        _require(_integer(pid) and 0 < pid <= 2 ** 31 - 1 and _integer(restarts) and restarts >= 0, "The container process identity was malformed.")
        _require(isinstance(started, str) and len(started) <= 64 and bool(re.fullmatch(r"[0-9]{4}-[0-9]{2}-[0-9]{2}T[0-9:.]+Z", started)), "The container start time was malformed.")
        return (container_id, pid, started, restarts)

    def _top(self, container_id):
        value = self._get("/containers/" + container_id + TOP_SUFFIX)
        _require(isinstance(value, dict), "The container process listing was malformed.")
        titles, rows = value.get("Titles"), value.get("Processes")
        _require(isinstance(titles, list) and titles[:2] == ["PID", "PPID"] and len(titles) == 3 and titles[2] in ("COMMAND", "COMM", "CMD"), "The container process listing columns did not match.")
        _require(isinstance(rows, list) and 0 < len(rows) <= MAX_PROCESSES, "The container process listing exceeded its bound or was empty.")
        result = {}
        for row in rows:
            _require(isinstance(row, list) and len(row) == 3 and all(isinstance(item, str) for item in row), "The container process listing was malformed.")
            _require(row[0].isdigit() and row[1].isdigit() and len(row[2]) <= 256, "The container process listing was malformed.")
            pid, ppid = int(row[0]), int(row[1])
            _require(0 < pid <= 2 ** 31 - 1 and 0 <= ppid <= 2 ** 31 - 1 and pid not in result, "The container process IDs were inconsistent.")
            result[pid] = (ppid, row[2])
        return result

    def _socket(self, agent_pid):
        before = self.proc.identity(agent_pid)
        fds = self.proc.fds(agent_pid)
        _require(isinstance(fds, dict) and len(fds) <= MAX_FDS and all(_integer(fd) and fd >= 0 and _integer(inode) and inode > 0 for fd, inode in fds.items()), "The Agent FD evidence was malformed.")
        rows = [row for row in self.proc.udp(agent_pid) if row.local_port == PORT]
        after_fds = self.proc.fds(agent_pid)
        _require(fds == after_fds, "The Agent socket FDs changed while the UDP table was read.")
        after = self.proc.identity(agent_pid)
        _require(before.stable_key() == after.stable_key(), "The Agent changed while its socket was read.")
        _require(len(rows) == 1, "UDP 8888 was absent or had multiple bindings.")
        row = rows[0]
        _require(row.family == 4 and row.local_address == "00000000" and row.remote_address == "00000000" and row.remote_port == 0 and row.state == "07" and row.inode > 0, "UDP 8888 did not match the fixed IPv4 listener.")
        owned_fds = tuple(sorted(fd for fd, inode in fds.items() if inode == row.inode))
        _require(bool(owned_fds), "UDP 8888 ownership could not be attributed to the fixed Agent.")
        return before, row.inode, owned_fds

    def _snapshot(self, container_id):
        self.deadline.check()
        boot = self.proc.boot_id()
        host_netns = self.proc.host_netns()
        container = self._container(container_id)
        top = self._top(container_id)
        init_pid = container[1]
        _require(init_pid in top, "The container init was absent from its process listing.")
        identities = {pid: self.proc.identity(pid) for pid in top}
        init = identities[init_pid]
        _require(init.nspids[-1] == 1 and len(init.nspids) >= 2, "The container init namespace PID was not one.")
        _require(dict(init.namespaces).get("net") == host_netns, "The container network namespace did not match the host.")
        candidates = []
        for pid, identity in identities.items():
            _require(identity.state in ("R", "S"), "A listed process was not runnable or sleeping.")
            _require(identity.ppid == top[pid][0] and identity.comm == top[pid][1], "Docker and procfs process evidence disagreed.")
            _require(identity.cgroup == init.cgroup and identity.namespaces == init.namespaces and dict(identity.namespaces).get("net") == host_netns, "A listed process did not belong to the fixed container.")
            current, visited = pid, set()
            while current != init_pid:
                _require(current not in visited and current in identities, "A listed process ancestry did not reach the container init.")
                visited.add(current)
                current = identities[current].ppid
            if identity.comm == AGENT_COMM or identity.exe == AGENT_EXE or (identity.argv and identity.argv[0] == AGENT_EXE):
                candidates.append(identity)
        _require(len(candidates) == 1, "Exactly one fixed Agent process could not be established.")
        agent = candidates[0]
        _require(agent.comm == AGENT_COMM and agent.exe == AGENT_EXE and agent.argv in ((AGENT_EXE, "udp4", "--port", "8888"), (AGENT_COMM, "udp4", "--port", "8888")), "The Agent executable or argument vector did not match.")
        fd_agent, inode, fds = self._socket(agent.pid)
        _require(agent.stable_key() == fd_agent.stable_key(), "The Agent generation changed before its socket was read.")
        after = {pid: self.proc.identity(pid) for pid in top}
        _require(all(identities[pid].stable_key() == after[pid].stable_key() for pid in top), "The container process identities changed during observation.")
        _require(self.proc.boot_id() == boot and self.proc.host_netns() == host_netns, "The host identity changed during observation.")
        _require(self._top(container_id) == top and self._container(container_id) == container, "The container changed during observation.")
        processes = tuple(sorted((pid, identity.stable_key()) for pid, identity in identities.items()))
        return _Snapshot(boot, container, init, agent, processes, inode, fds)

    def collect(self):
        with self.deadline.limited():
            version = self._get("/version")
            _require(isinstance(version, dict) and isinstance(version.get("ApiVersion"), str), "The local Docker endpoint was not verified.")
            listing = self._get(CONTAINER_LIST_PATH)
            _require(isinstance(listing, list), "The fixed container lookup was malformed.")
            if not listing:
                raise EvidenceError("NOT_FOUND_AUTO_CREATE_DISABLED", "The fixed container is absent; automatic creation is disabled.", 20)
            _require(len(listing) == 1 and isinstance(listing[0], dict), "The fixed container lookup was ambiguous.")
            row = listing[0]
            container_id = row.get("Id")
            _require(isinstance(container_id, str) and bool(_FULL_ID.fullmatch(container_id)) and row.get("Names") == ["/" + TARGET], "The fixed container lookup did not match exactly.")
            image = self._get("/images/" + IMAGE_ID + "/json")
            _require(isinstance(image, dict) and image.get("Id") == IMAGE_ID, "The fixed image identity did not match.")
            first = self._snapshot(container_id)
            self.clock.sleep(0.5)
            self.deadline.check()
            second = self._snapshot(container_id)
            _require(first.stable_key() == second.stable_key(), "The two bounded observations were not stable.")
            # Bracket the last socket read with the same full container identity.
            _require(self._container(container_id) == second.container, "The container changed before the final check.")
            agent, inode, fds = self._socket(second.agent.pid)
            final_init = self.proc.identity(second.init.pid)
            _require(agent.stable_key() == second.agent.stable_key() and final_init.stable_key() == second.init.stable_key() and inode == second.inode and fds == second.fds, "The final process or socket identity changed.")
            final_top = self._top(container_id)
            expected_top = {pid: (key[1], key[2]) for pid, key in second.processes}
            _require(final_top == expected_top, "The final container process set changed.")
            _require(self.proc.boot_id() == second.boot_id and self.proc.host_netns() == dict(second.agent.namespaces)["net"] and self._container(container_id) == second.container, "The final host or container identity changed.")
            self.deadline.check()
            return {
                "schema_version": SCHEMA_VERSION, "result": "READY_LOCAL", "code": 0,
                "stable": True, "observed_monotonic": self.clock.monotonic(), "target": TARGET,
                "image_id": IMAGE_ID, "network": "host", "port": PORT,
                "boot_id": second.boot_id, "container_id": container_id,
                "started_at": second.container[2], "restart_count": second.container[3],
                "init": {"pid": second.init.pid, "start_ticks": second.init.start_ticks},
                "agent": {"pid": second.agent.pid, "start_ticks": second.agent.start_ticks},
                "socket": {"inode": str(inode), "fds": list(fds)},
                "observed_at": self.clock.utcnow(),
                "checks": {"stable": True, "snapshots": 2, "interval_seconds": 0.5},
            }


def main(argv=None, collector_factory=EvidenceCollector):
    arguments = sys.argv[1:] if argv is None else list(argv)
    try:
        if arguments:
            raise EvidenceError("INVALID_ARGUMENTS", "This helper accepts no arguments.", 2)
        if not hasattr(os, "geteuid") or os.geteuid() != 0:
            raise EvidenceError("PRIVILEGE_REQUIRED", "This fixed helper requires effective UID zero.", 21)
        result = collector_factory().collect()
        exit_code = 0
    except EvidenceError as error:
        result = {"schema_version": SCHEMA_VERSION, "result": "ERROR", "target": TARGET,
                  "code": error.exit_code, "reason": error.code, "message": error.message}
        exit_code = error.exit_code
    except PermissionError:
        result = {"schema_version": SCHEMA_VERSION, "result": "ERROR", "target": TARGET,
                  "code": 23, "reason": "PERMISSION_DENIED", "message": "A required local read was denied."}
        exit_code = 23
    except Exception:
        # Never serialize exception text, daemon content, environment or proc data.
        result = {"schema_version": SCHEMA_VERSION, "result": "ERROR", "target": TARGET,
                  "code": 22, "reason": "UNKNOWN", "message": "The fixed target evidence could not be verified."}
        exit_code = 22
    output = json.dumps(result, ensure_ascii=True, separators=(",", ":"), allow_nan=False)
    if len(output.encode("ascii")) > MAX_OUTPUT:
        output = '{"schema_version":1,"result":"ERROR","target":"micro_ros","code":22,"reason":"UNKNOWN","message":"The evidence output exceeded its bound."}'
        exit_code = 22
    print(output)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
