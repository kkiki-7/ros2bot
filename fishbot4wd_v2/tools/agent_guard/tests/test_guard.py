#!/usr/bin/env python3
"""Isolated security and race regressions; never query Docker or real /proc.

Run from any directory with:
    python3 -I -B -m unittest discover -s tools/agent_guard/tests -v
"""

import ast
import copy
from dataclasses import replace
import importlib.util
import io
import json
import os
from pathlib import Path
import stat
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

sys.dont_write_bytecode = True

SOURCE = Path(__file__).resolve().parents[1] / "evidence.py"


def load_evidence():
    spec = importlib.util.spec_from_file_location("fishbot_agent_evidence_under_test", str(SOURCE))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


E = load_evidence()
CID = "a" * 64
BOOT = "12345678-1234-1234-1234-123456789abc"
INIT_PID = 1001
AGENT_PID = 1002
INODE = 2001
NAMESPACES = (("pid", "pid:[20]"), ("net", "net:[10]"), ("mnt", "mnt:[30]"))


class FakeClock:
    def __init__(self):
        self.now = 1000.0
        self.sleeps = []

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.sleeps.append(seconds)
        self.now += seconds

    def utcnow(self):
        return "2026-11-19T00:00:00.000Z"


def valid_container():
    return {
        "Id": CID, "Name": "/micro_ros", "Image": E.IMAGE_ID,
        "Config": {"Image": E.IMAGE_TAG, "Cmd": ["udp4", "--port", "8888"],
                   "Entrypoint": ["/bin/sh", "/micro-ros_entrypoint.sh"]},
        "HostConfig": {"NetworkMode": "host", "Privileged": True,
                       "RestartPolicy": {"Name": "always", "MaximumRetryCount": 0},
                       "Binds": ["/dev:/dev", "/dev/shm:/dev/shm"]},
        "Mounts": [{"Type": "bind", "Source": path, "Destination": path, "RW": True}
                   for path in ("/dev", "/dev/shm")],
        "State": {"Running": True, "Status": "running", "Paused": False,
                  "Restarting": False, "Dead": False, "Pid": INIT_PID,
                  "StartedAt": "2026-11-17T11:18:42.912686674Z"},
        "RestartCount": 0,
    }


class FakeDocker:
    def __init__(self):
        self.calls = []
        self.counts = {}
        self.hook = None
        self.container = valid_container()
        self.listing = [{"Id": CID, "Names": ["/micro_ros"]}]
        self.top = {"Titles": ["PID", "PPID", "COMMAND"],
                    "Processes": [[str(INIT_PID), "999", "ros2"],
                                  [str(AGENT_PID), str(INIT_PID), E.AGENT_COMM]]}
        self.version = {"ApiVersion": "1.47"}
        self.image = {"Id": E.IMAGE_ID}

    def get(self, path):
        self.calls.append(path)
        self.counts[path] = self.counts.get(path, 0) + 1
        mapping = {"/version": self.version, E.CONTAINER_LIST_PATH: self.listing,
                   "/images/" + E.IMAGE_ID + "/json": self.image,
                   "/containers/" + CID + "/json": self.container,
                   "/containers/" + CID + E.TOP_SUFFIX: self.top}
        if path not in mapping:
            raise AssertionError("Unexpected Docker endpoint: " + path)
        value = copy.deepcopy(mapping[path])
        return self.hook(path, self.counts[path], value) if self.hook else value


class FakeProc:
    def __init__(self):
        self.calls = []
        self.counts = {}
        self.hook = None
        common = {"state": "S", "namespaces": NAMESPACES,
                  "cgroup": ("0::/system.slice/docker-" + CID + ".scope",)}
        self.identities = {
            INIT_PID: E.ProcIdentity(pid=INIT_PID, ppid=999, comm="ros2", start_ticks=100,
                                    nspids=(INIT_PID, 1), exe="/usr/bin/python3",
                                    argv=("/usr/bin/python3", "/opt/ros/jazzy/bin/ros2", "run",
                                          "micro_ros_agent", E.AGENT_COMM, "udp4", "--port", "8888"),
                                    **common),
            AGENT_PID: E.ProcIdentity(pid=AGENT_PID, ppid=INIT_PID, comm=E.AGENT_COMM,
                                     start_ticks=101, nspids=(AGENT_PID, 11), exe=E.AGENT_EXE,
                                     argv=(E.AGENT_EXE, "udp4", "--port", "8888"), **common),
        }
        self.fd_map = {3: INODE}
        self.rows = [E.UdpSocket(4, "00000000", 8888, "00000000", 0, "07", INODE)]
        self.boot = BOOT
        self.net = "net:[10]"

    def _value(self, kind, pid, value):
        self.calls.append((kind, pid))
        key = (kind, pid)
        self.counts[key] = self.counts.get(key, 0) + 1
        value = copy.deepcopy(value)
        return self.hook(kind, pid, self.counts[key], value) if self.hook else value

    def identity(self, pid):
        if pid not in self.identities:
            raise AssertionError("Unexpected process inspection: " + str(pid))
        return self._value("identity", pid, self.identities[pid])

    def fds(self, pid):
        if pid != AGENT_PID:
            raise AssertionError("Unexpected FD inspection: " + str(pid))
        return self._value("fds", pid, self.fd_map)

    def udp(self, pid):
        if pid != AGENT_PID:
            raise AssertionError("Unexpected UDP inspection: " + str(pid))
        return self._value("udp", pid, self.rows)

    def boot_id(self):
        return self._value("boot", None, self.boot)

    def host_netns(self):
        return self._value("netns", None, self.net)


class CollectorTests(unittest.TestCase):
    def setUp(self):
        self.docker, self.proc, self.clock = FakeDocker(), FakeProc(), FakeClock()

    def collect(self):
        return E.EvidenceCollector(self.docker, self.proc, self.clock).collect()

    def rejected(self, code=None):
        with self.assertRaises(E.EvidenceError) as caught:
            self.collect()
        if code is not None:
            self.assertEqual(caught.exception.code, code)
        return caught.exception

    def test_valid_ready_is_local_and_does_not_scan_foreign_pids(self):
        result = self.collect()
        self.assertEqual(result["result"], "READY_LOCAL")
        self.assertEqual(result["target"], "micro_ros")
        self.assertEqual(result["container_id"], CID)
        self.assertEqual(result["agent"], {"pid": AGENT_PID, "start_ticks": 101})
        self.assertEqual(str(result["socket"]["inode"]), str(INODE))
        self.assertEqual(result["socket"]["fds"], [3])
        self.assertEqual(self.clock.sleeps, [0.5])
        self.assertEqual(set(pid for _kind, pid in self.proc.calls), {None, INIT_PID, AGENT_PID})
        self.assertNotIn("robot_healthy", result)

    def test_no_container_is_explicit_no_create(self):
        self.docker.listing = []
        self.rejected("NOT_FOUND_AUTO_CREATE_DISABLED")
        self.assertEqual(self.docker.calls, ["/version", E.CONTAINER_LIST_PATH])
        self.assertEqual(self.proc.calls, [])

    def test_ambiguous_container_lookup_rejected(self):
        self.docker.listing *= 2
        self.rejected()

    def test_inexact_name_or_id_rejected(self):
        for field, value in (("Names", ["/micro_ros", "/extra"]), ("Names", ["/micro_ros2"]),
                             ("Id", "a" * 12), ("Id", "../etc/passwd"), ("Id", "A" * 64)):
            with self.subTest(field=field, value=value):
                self.setUp()
                self.docker.listing[0][field] = value
                self.rejected()

    def test_expected_image_id_rejected_before_proc(self):
        self.docker.image["Id"] = "sha256:" + "0" * 64
        self.rejected()
        self.assertEqual(self.proc.calls, [])

    def test_configuration_mismatches_rejected(self):
        cases = [
            (("Name",), "/other"), (("Image",), "sha256:" + "0" * 64),
            (("Config", "Image"), "microros/micro-ros-agent:latest"),
            (("Config", "Cmd"), ["udp4", "--port", "8889"]),
            (("Config", "Cmd"), ["udp4", "--port", "8888", "-v", "6"]),
            (("Config", "Entrypoint"), ["/bin/bash"]),
            (("HostConfig", "NetworkMode"), "bridge"),
            (("HostConfig", "Privileged"), False),
            (("HostConfig", "RestartPolicy", "Name"), "no"),
            (("HostConfig", "RestartPolicy", "MaximumRetryCount"), 1),
            (("HostConfig", "Binds"), ["/:/host", "/dev:/dev"]),
            (("State", "Running"), False), (("State", "Paused"), True),
            (("State", "Restarting"), True), (("State", "Dead"), True),
            (("State", "Status"), "exited"), (("State", "Pid"), 0),
            (("State", "Pid"), True), (("RestartCount",), -1),
            (("State", "StartedAt"), "untrusted"),
        ]
        for path, value in cases:
            with self.subTest(path=path):
                self.setUp()
                target = self.docker.container
                for part in path[:-1]:
                    target = target[part]
                target[path[-1]] = value
                self.rejected()

    def test_mount_set_not_just_bind_configuration_must_match(self):
        for field, value in (("RW", False), ("Type", "volume"), ("Source", "/tmp"),
                             ("Destination", "/other")):
            with self.subTest(field=field):
                self.setUp()
                self.docker.container["Mounts"][0][field] = value
                self.rejected()

    def test_top_columns_and_pid_records_rejected(self):
        cases = [None, {}, {"Titles": ["PID", "COMMAND", "PPID"], "Processes": []},
                 {"Titles": ["PID", "PPID", "COMMAND"], "Processes": []}]
        for item in cases:
            with self.subTest(item=item):
                self.setUp()
                self.docker.top = item
                self.rejected()

    def test_duplicate_top_pid_rejected(self):
        self.docker.top["Processes"].append(self.docker.top["Processes"][0])
        self.rejected()

    def test_init_must_be_present_and_namespace_pid_one(self):
        self.proc.identities[INIT_PID] = replace(self.proc.identities[INIT_PID], nspids=(INIT_PID, 2))
        self.rejected()

    def test_docker_and_proc_parent_disagreement_rejected(self):
        self.proc.identities[AGENT_PID] = replace(self.proc.identities[AGENT_PID], ppid=777)
        self.rejected()

    def test_process_ancestry_cycle_rejected(self):
        self.docker.top["Processes"][1][1] = str(AGENT_PID)
        self.proc.identities[AGENT_PID] = replace(self.proc.identities[AGENT_PID], ppid=AGENT_PID)
        self.rejected()

    def test_cgroup_namespace_and_executable_mismatches_rejected(self):
        for changes in ({"cgroup": ("0::/other",)},
                        {"namespaces": (("pid", "pid:[99]"), ("net", "net:[10]"), ("mnt", "mnt:[30]"))},
                        {"namespaces": (("pid", "pid:[20]"), ("net", "net:[99]"), ("mnt", "mnt:[30]"))},
                        {"exe": "/tmp/micro_ros_agent"},
                        {"argv": (E.AGENT_EXE, "udp4", "--port", "9999")}):
            with self.subTest(changes=changes):
                self.setUp()
                self.proc.identities[AGENT_PID] = replace(self.proc.identities[AGENT_PID], **changes)
                self.rejected()

    def test_zero_or_multiple_agent_candidates_rejected(self):
        self.proc.identities[AGENT_PID] = replace(self.proc.identities[AGENT_PID],
                                                comm="sleep", exe="/usr/bin/sleep", argv=("sleep", "10"))
        self.docker.top["Processes"][1][2] = "sleep"
        self.rejected()
        self.setUp()
        self.proc.identities[INIT_PID] = replace(self.proc.identities[INIT_PID], exe=E.AGENT_EXE)
        self.rejected()

    def test_foreign_binding_is_unknown_without_foreign_fd_scan(self):
        self.proc.fd_map = {3: INODE + 1}
        self.rejected()
        self.assertEqual({pid for kind, pid in self.proc.calls if kind == "fds"}, {AGENT_PID})

    def test_extra_ipv4_or_ipv6_binding_rejected(self):
        for extra in (self.proc.rows[0], E.UdpSocket(6, "0" * 32, 8888, "0" * 32, 0, "07", INODE + 1)):
            with self.subTest(family=extra.family):
                self.setUp()
                self.proc.rows.append(extra)
                self.rejected()

    def test_wrong_socket_address_state_remote_or_inode_rejected(self):
        for changes in ({"family": 6}, {"local_address": "0100007F"},
                        {"remote_address": "0100007F"}, {"remote_port": 20},
                        {"state": "01"}, {"inode": 0}):
            with self.subTest(changes=changes):
                self.setUp()
                self.proc.rows[0] = replace(self.proc.rows[0], **changes)
                self.rejected()

    def test_absent_socket_rejected(self):
        self.proc.rows = []
        self.rejected()

    def test_invalid_fd_evidence_rejected(self):
        for mapping in ({True: INODE}, {-1: INODE}, {3: 0}, {3: "2001"}, []):
            with self.subTest(mapping=mapping):
                self.setUp()
                self.proc.fd_map = mapping
                self.rejected()

    def test_restart_generation_between_snapshots_rejected(self):
        def hook(path, count, value):
            if path.endswith("/json") and path.startswith("/containers/") and count >= 3:
                value["RestartCount"] = 1
            return value
        self.docker.hook = hook
        self.rejected()

    def test_process_generation_changed_during_fd_read_rejected(self):
        def hook(kind, pid, count, value):
            if kind == "identity" and pid == AGENT_PID and count >= 3:
                return replace(value, start_ticks=value.start_ticks + 1)
            return value
        self.proc.hook = hook
        self.rejected()

    def test_socket_changed_between_snapshots_rejected(self):
        def hook(kind, pid, count, value):
            if kind == "udp" and count >= 2:
                return [replace(value[0], inode=INODE + 1)]
            return value
        self.proc.hook = hook
        self.rejected()

    def test_boot_changed_during_snapshot_rejected(self):
        self.proc.hook = lambda kind, pid, count, value: (
            "00000000-0000-0000-0000-000000000000" if kind == "boot" and count >= 2 else value)
        self.rejected()

    def test_final_socket_change_rejected(self):
        def hook(kind, pid, count, value):
            if kind == "fds" and count >= 5:
                return {4: INODE}
            return value
        self.proc.hook = hook
        self.rejected()

    def test_fd_closed_between_table_and_revalidation_rejected(self):
        self.proc.hook = lambda kind, pid, count, value: ({} if kind == "fds" and count == 2 else value)
        self.rejected()

    def test_final_docker_top_process_set_change_rejected(self):
        def hook(path, count, value):
            if path.endswith(E.TOP_SUFFIX) and count >= 5:
                value["Processes"] = value["Processes"][:1]
            return value
        self.docker.hook = hook
        self.rejected()

    def test_valid_explicit_and_mixed_rw_bind_modes_are_allowed(self):
        for binds in (["/dev:/dev:rw", "/dev/shm:/dev/shm:rw"],
                      ["/dev:/dev", "/dev/shm:/dev/shm:rw"]):
            with self.subTest(binds=binds):
                self.setUp()
                self.docker.container["HostConfig"]["Binds"] = binds
                self.assertEqual(self.collect()["result"], "READY_LOCAL")

    def test_nonrunning_process_and_mount_namespace_mismatch_rejected(self):
        for changes in ({"state": "Z"}, {"state": "T"},
                        {"namespaces": (("pid", "pid:[20]"), ("net", "net:[10]"), ("mnt", "mnt:[99]"))}):
            with self.subTest(changes=changes):
                self.setUp()
                self.proc.identities[AGENT_PID] = replace(self.proc.identities[AGENT_PID], **changes)
                self.rejected()

    def test_final_container_or_top_change_rejected(self):
        def hook(path, count, value):
            if path.endswith("/json") and path.startswith("/containers/") and count >= 6:
                value["State"]["StartedAt"] = "2026-11-18T11:18:42.000000000Z"
            return value
        self.docker.hook = hook
        self.rejected()

    def test_total_deadline_is_enforced(self):
        def hook(path, count, value):
            self.clock.now += 31
            return value
        self.docker.hook = hook
        self.rejected("TIMEOUT")


class FakeResponse:
    def __init__(self, raw=b"{}", status=200, content_length=None):
        self.raw, self.status, self.content_length = raw, status, content_length
        self.read_sizes = []

    def getheader(self, _name):
        return self.content_length

    def read(self, size):
        self.read_sizes.append(size)
        return self.raw[:size]


class FakeConnection:
    def __init__(self, response):
        self.response, self.requests, self.closed = response, [], False

    def request(self, *args, **kwargs):
        self.requests.append((args, kwargs))

    def getresponse(self):
        return self.response

    def close(self):
        self.closed = True


class TransportTests(unittest.TestCase):
    def get(self, path="/version", response=None):
        self.connection = FakeConnection(response or FakeResponse())
        with mock.patch.object(E, "_UnixHTTPConnection", return_value=self.connection):
            return E.DockerClient(clock=FakeClock()).get(path)

    def test_only_allowlisted_get_reads(self):
        for path in ("/version", E.CONTAINER_LIST_PATH, "/images/" + E.IMAGE_ID + "/json",
                     "/containers/" + CID + "/json", "/containers/" + CID + E.TOP_SUFFIX):
            with self.subTest(path=path):
                self.assertEqual(self.get(path), {})
                self.assertEqual(self.connection.requests[0][0], ("GET", path))
                self.assertTrue(self.connection.closed)

    def test_mutation_and_unbounded_paths_rejected_before_connect(self):
        for path in ("/containers/create", "/containers/micro_ros/json", "/containers/" + CID + "/start",
                     "/containers/" + CID + "/logs", "/containers/" + CID + "/exec",
                     "/images/other/json", "/containers/json?all=1", "http://evil/version",
                     "/containers/" + "a" * 12 + "/json", "/version\r\nPOST /exec"):
            with self.subTest(path=path), mock.patch.object(E, "_UnixHTTPConnection") as factory:
                with self.assertRaises(E.EvidenceError):
                    E.DockerClient(clock=FakeClock()).get(path)
                factory.assert_not_called()

    def test_response_length_and_actual_bytes_are_bounded(self):
        for response in (FakeResponse(content_length=str(E.MAX_RESPONSE + 1)),
                         FakeResponse(content_length="-1"), FakeResponse(content_length="NaN"),
                         FakeResponse(raw=b" " * (E.MAX_RESPONSE + 1))):
            with self.subTest(length=response.content_length), self.assertRaises(E.EvidenceError):
                self.get(response=response)
            self.assertTrue(self.connection.closed)

    def test_malformed_json_and_http_errors_fail_closed(self):
        for response in (FakeResponse(raw=b"not json"), FakeResponse(raw=b"\xff"),
                         FakeResponse(status=404), FakeResponse(status=500)):
            with self.subTest(raw=response.raw, status=response.status), self.assertRaises(E.EvidenceError):
                self.get(response=response)
            self.assertTrue(self.connection.closed)

    def test_permission_and_timeout_are_finite_diagnostics(self):
        for error, code in ((PermissionError("sensitive"), "PERMISSION_DENIED"),
                            (TimeoutError("sensitive"), "TIMEOUT")):
            with self.subTest(code=code), mock.patch.object(E, "_UnixHTTPConnection") as factory:
                factory.return_value.request.side_effect = error
                with self.assertRaises(E.EvidenceError) as caught:
                    E.DockerClient(clock=FakeClock()).get("/version")
                self.assertEqual(caught.exception.code, code)
                self.assertNotIn("sensitive", caught.exception.message)
                factory.return_value.close.assert_called_once()

    def test_combined_header_framing_and_body_reader_is_bounded(self):
        with mock.patch.object(E, "MAX_RESPONSE", 8):
            reader = E._BoundedHTTPReader(io.BytesIO(b"ab\ncd\nefgh"))
            self.assertEqual(reader.readline(), b"ab\n")
            self.assertEqual(reader.read(2), b"cd")
            with self.assertRaises(E.EvidenceError):
                reader.read()

    def test_bounded_response_still_parses_chunked_json(self):
        wire = b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n2\r\n{}\r\n0\r\n\r\n"
        stream = io.BytesIO(wire)
        socket = SimpleNamespace(makefile=lambda *_args, **_kwargs: stream)
        response = E._BoundedHTTPResponse(socket)
        response.begin()
        self.assertEqual(response.status, 200)
        self.assertEqual(response.read(), b"{}")
        response.close()

    def test_chunked_framing_also_consumes_response_bound(self):
        wire = b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n" + b"1\r\nx\r\n" * 20 + b"0\r\n\r\n"
        with mock.patch.object(E, "MAX_RESPONSE", 80):
            stream = io.BytesIO(wire)
            socket = SimpleNamespace(makefile=lambda *_args, **_kwargs: stream)
            response = E._BoundedHTTPResponse(socket)
            response.begin()
            with self.assertRaises(E.EvidenceError):
                response.read()
            response.close()


def proc_stat(pid=AGENT_PID, ppid=INIT_PID, comm="micro_ros_agent", state="S", ticks=101):
    tail = [state, str(ppid)] + ["0"] * 17 + [str(ticks)]
    return ("{} ({}) {}\n".format(pid, comm, " ".join(tail))).encode()


class ProcReaderTests(unittest.TestCase):
    def test_stat_parser_handles_parentheses_and_space_in_comm(self):
        raw = proc_stat(comm="a (b) c")
        self.assertEqual(E.ProcReader._stat(raw, AGENT_PID), (AGENT_PID, INIT_PID, "a (b) c", "S", 101))

    def test_malformed_stat_and_pid_reuse_rejected(self):
        for raw in (b"", b"bad", proc_stat(pid=9999), proc_stat(ticks=0)):
            with self.subTest(raw=raw), self.assertRaises(E.EvidenceError):
                E.ProcReader._stat(raw, AGENT_PID)

    def _identity(self, status=None, stat_values=None, cmdline=None):
        reader = E.ProcReader("/fake-proc")
        stats = iter(stat_values or [proc_stat(), proc_stat()])
        def read(path, bound=E.MAX_PROC):
            name = path.name
            if name == "stat":
                return next(stats)
            return {"status": status or b"Name:\tmicro_ros_agent\nNSpid:\t1002 11\n",
                    "cgroup": ("0::/system.slice/docker-" + CID + ".scope\n").encode(),
                    "cmdline": cmdline if cmdline is not None else (E.AGENT_EXE + "\0udp4\0--port\08888\0").encode()}[name]
        def link(path):
            return {"pid": "pid:[20]", "net": "net:[10]", "mnt": "mnt:[30]", "exe": E.AGENT_EXE}[path.name]
        with mock.patch.object(reader, "_read", side_effect=read), mock.patch.object(reader, "_link", side_effect=link):
            return reader.identity(AGENT_PID)

    def test_real_identity_parser_accepts_bounded_valid_records(self):
        item = self._identity()
        self.assertEqual(item.pid, AGENT_PID)
        self.assertEqual(item.nspids, (AGENT_PID, 11))
        self.assertEqual(item.argv, (E.AGENT_EXE, "udp4", "--port", "8888"))

    def test_real_identity_parser_rejects_bad_namespace_or_cmdline(self):
        cases = [{"status": b"Name:\tx\n"}, {"status": b"NSpid:\t9999 11\n"},
                 {"status": b"NSpid:\t1002 invalid\n"}, {"status": b"NSpid:\t1002 0\n"},
                 {"cmdline": b"missing nul"}, {"cmdline": b""},
                 {"stat_values": [proc_stat(), proc_stat(ticks=102)]},
                 {"stat_values": [proc_stat(state="Z"), proc_stat(state="Z")]}]
        for kwargs in cases:
            with self.subTest(kwargs=kwargs), self.assertRaises(E.EvidenceError):
                self._identity(**kwargs)

    def test_udp_parser_preserves_ipv4_and_ipv6(self):
        reader = E.ProcReader("/fake-proc")
        def read(path, bound=E.MAX_PROC):
            address = "0" * (32 if path.name == "udp6" else 8)
            return ("sl local_address rem_address\n0: {}:22B8 {}:0000 07 00000000:00000000 00:00000000 00000000 0 0 2001\n".format(address, address)).encode()
        with mock.patch.object(reader, "_read", side_effect=read):
            rows = reader.udp(AGENT_PID)
        self.assertEqual([row.family for row in rows], [4, 6])
        self.assertEqual([row.local_port for row in rows], [8888, 8888])
        self.assertEqual([row.inode for row in rows], [INODE, INODE])

    def test_udp_malformed_records_fail_closed(self):
        for raw in (b"", b"bad header\n", b"sl local_address\nshort\n",
                    b"sl local_address\n0: GG:22B8 00000000:0000 07 0 0 0 0 0 2001\n"):
            with self.subTest(raw=raw), mock.patch.object(E.ProcReader, "_read", return_value=raw), self.assertRaises(E.EvidenceError):
                E.ProcReader("/fake").udp(AGENT_PID)

    def test_proc_read_bound_and_permission_diagnostic(self):
        path = mock.MagicMock()
        path.open.return_value.__enter__.return_value = io.BytesIO(b"12345")
        with self.assertRaises(E.EvidenceError):
            E.ProcReader._read(path, 4)
        path.open.side_effect = PermissionError("secret-path")
        with self.assertRaises(E.EvidenceError) as caught:
            E.ProcReader._read(path)
        self.assertEqual(caught.exception.code, "PERMISSION_DENIED")
        self.assertNotIn("secret-path", caught.exception.message)

    def test_proc_link_is_bounded_and_diagnostics_do_not_echo_paths(self):
        for value in ("x" * 4097, PermissionError("/private/data")):
            with self.subTest(kind=type(value).__name__):
                patch = mock.patch.object(E.os, "readlink", side_effect=value) if isinstance(value, Exception) else mock.patch.object(E.os, "readlink", return_value=value)
                with patch, self.assertRaises(E.EvidenceError) as caught:
                    E.ProcReader._link(Path("/fake/link"))
                self.assertNotIn("/private/data", caught.exception.message)

    def test_real_fd_parser_does_not_read_targets_outside_given_pid(self):
        entries = [SimpleNamespace(name="3", path="/fake-proc/1002/fd/3"),
                   SimpleNamespace(name="4", path="/fake-proc/1002/fd/4")]
        scan = mock.MagicMock()
        scan.__enter__.return_value = iter(entries)
        with mock.patch.object(E.os, "scandir", return_value=scan) as scandir, \
                mock.patch.object(E.ProcReader, "_link", side_effect=["socket:[2001]", "/dev/null"]) as link:
            self.assertEqual(E.ProcReader("/fake-proc").fds(AGENT_PID), {3: INODE})
        scandir.assert_called_once_with(Path("/fake-proc/1002/fd"))
        self.assertEqual(link.call_args_list, [mock.call(Path(item.path)) for item in entries])

    def test_disappearing_fd_does_not_get_ignored(self):
        scan = mock.MagicMock()
        scan.__enter__.return_value = iter([SimpleNamespace(name="3", path="/fake/fd/3")])
        with mock.patch.object(E.os, "scandir", return_value=scan), \
                mock.patch.object(E.ProcReader, "_link", side_effect=E.EvidenceError("UNKNOWN", "Disappeared.")), \
                self.assertRaises(E.EvidenceError):
            E.ProcReader("/fake").fds(AGENT_PID)

    def test_too_many_fd_entries_rejected(self):
        scan = mock.MagicMock()
        scan.__enter__.return_value = iter(SimpleNamespace(name=str(i), path="/fake/fd/" + str(i)) for i in range(3))
        with mock.patch.object(E, "MAX_FDS", 2), mock.patch.object(E.os, "scandir", return_value=scan), \
                mock.patch.object(E.ProcReader, "_link", return_value="/dev/null"), self.assertRaises(E.EvidenceError):
            E.ProcReader("/fake").fds(AGENT_PID)


class EntryPointTests(unittest.TestCase):
    def invoke(self, args, uid=0, factory=None):
        output = io.StringIO()
        factory = factory or mock.Mock()
        with mock.patch.object(E.os, "geteuid", return_value=uid, create=True), mock.patch.object(sys, "stdout", output):
            code = E.main(args, collector_factory=factory)
        return code, json.loads(output.getvalue()), factory

    def test_helper_rejects_all_caller_parameters_before_collecting(self):
        for args in (["8888"], ["--pid", "1"], ["micro_ros"], ["/etc/shadow"]):
            with self.subTest(args=args):
                code, output, factory = self.invoke(args)
                self.assertEqual(code, 2)
                self.assertEqual(output["result"], "ERROR")
                factory.assert_not_called()

    def test_helper_requires_root_before_collecting(self):
        code, output, factory = self.invoke([], uid=1000)
        self.assertEqual(code, 21)
        self.assertEqual(output["code"], 21)
        self.assertEqual(output["reason"], "PRIVILEGE_REQUIRED")
        factory.assert_not_called()

    def test_helper_never_echoes_unexpected_exception_text(self):
        factory = mock.Mock()
        factory.return_value.collect.side_effect = RuntimeError("PRIVATE SECRET VALUE")
        code, output, _ = self.invoke([], factory=factory)
        self.assertEqual(code, 22)
        self.assertNotIn("PRIVATE SECRET", json.dumps(output))

    def test_helper_permission_error_is_not_ready(self):
        factory = mock.Mock()
        factory.return_value.collect.side_effect = PermissionError("/secret")
        code, output, _ = self.invoke([], factory=factory)
        self.assertEqual(code, 23)
        self.assertEqual(output["result"], "ERROR")
        self.assertEqual(output["code"], 23)
        self.assertEqual(output["reason"], "PERMISSION_DENIED")

    def test_helper_output_is_bounded(self):
        factory = mock.Mock()
        factory.return_value.collect.return_value = {"result": "READY_LOCAL", "untrusted": "x" * E.MAX_OUTPUT}
        code, output, _ = self.invoke([], factory=factory)
        self.assertEqual(code, 22)
        self.assertEqual(output["result"], "ERROR")
        self.assertLess(len(json.dumps(output)), E.MAX_OUTPUT)

    def test_successful_entrypoint_serializes_only_bounded_evidence(self):
        factory = mock.Mock()
        expected = E.EvidenceCollector(FakeDocker(), FakeProc(), FakeClock()).collect()
        factory.return_value.collect.return_value = expected
        code, output, _ = self.invoke([], factory=factory)
        self.assertEqual(code, 0)
        self.assertEqual(output, expected)
        self.assertLess(len(json.dumps(output)), E.MAX_OUTPUT)


class SourcePolicyTests(unittest.TestCase):
    """Keep dangerous general-purpose execution out of a privileged helper."""

    def setUp(self):
        self.tree = ast.parse(SOURCE.read_text(encoding="utf-8"))

    def test_no_process_or_shell_modules(self):
        forbidden = {"subprocess", "pty", "multiprocessing", "ctypes", "pickle", "marshal"}
        imported = set()
        for node in ast.walk(self.tree):
            if isinstance(node, ast.Import):
                imported.update(alias.name.split(".")[0] for alias in node.names)
            elif isinstance(node, ast.ImportFrom) and node.module:
                imported.add(node.module.split(".")[0])
        self.assertFalse(imported & forbidden)

    def test_no_dynamic_code_execution_or_shell_calls(self):
        forbidden_names = {"eval", "exec", "compile", "__import__"}
        forbidden_os = {"system", "popen", "fork", "forkpty", "posix_spawn", "posix_spawnp"}
        bad = []
        for node in ast.walk(self.tree):
            if not isinstance(node, ast.Call):
                continue
            called = node.func
            if isinstance(called, ast.Name) and called.id in forbidden_names:
                bad.append(called.id)
            if isinstance(called, ast.Attribute) and isinstance(called.value, ast.Name):
                if called.value.id == "os" and (called.attr in forbidden_os or called.attr.startswith("exec")):
                    bad.append("os." + called.attr)
        self.assertEqual(bad, [])


def load_launcher():
    path = SOURCE.parent / "launcher.py"
    spec = importlib.util.spec_from_file_location("fishbot_agent_launcher_under_test", str(path))
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    if os.name == "nt":
        with mock.patch.dict(sys.modules, {"fcntl": mock.Mock(), "pwd": mock.Mock()}):
            spec.loader.exec_module(module)
    else:
        spec.loader.exec_module(module)
    return module


L = load_launcher()


def valid_evidence():
    return {"schema_version": 1, "code": 0, "result": "READY_LOCAL", "target": "micro_ros",
            "observed_monotonic": 1000.5, "boot_id": BOOT, "image_id": E.IMAGE_ID,
            "network": "host", "port": 8888, "stable": True, "container_id": CID,
            "init": {"pid": INIT_PID, "start_ticks": 100},
            "agent": {"pid": AGENT_PID, "start_ticks": 101},
            "socket": {"inode": str(INODE), "fds": [3]}}


class LauncherValidationTests(unittest.TestCase):
    def rejected(self, value, reason=None):
        with self.assertRaises(L.Failure) as caught:
            L.validate_evidence(value, BOOT, 1000.0, 1001.0)
        if reason:
            self.assertEqual(caught.exception.reason, reason)

    def test_valid_fixed_target_evidence_is_accepted(self):
        self.assertEqual(L.validate_evidence(valid_evidence(), BOOT, 1000.0, 1001.0), valid_evidence())

    def test_schema_result_and_target_must_match(self):
        for changes in ({"schema_version": 2}, {"schema_version": True}, {"code": False},
                        {"result": "READY"}, {"target": "other"}, {"target": None}):
            with self.subTest(changes=changes):
                value = valid_evidence()
                value.update(changes)
                self.rejected(value)

    def test_old_future_nonfinite_and_boolean_observations_rejected(self):
        for sampled in (999.9, 1001.1, float("nan"), float("inf"), True, "1000.5", None):
            with self.subTest(sampled=sampled):
                value = valid_evidence()
                value["observed_monotonic"] = sampled
                self.rejected(value, "HELPER_EVIDENCE_STALE")

    def test_boot_image_network_port_and_container_id_must_match(self):
        for changes in ({"boot_id": "other"}, {"image_id": "sha256:" + "0" * 64},
                        {"network": "bridge"}, {"port": 8889}, {"port": True},
                        {"stable": 1}, {"container_id": "a" * 12}, {"container_id": "A" * 64}):
            with self.subTest(changes=changes):
                value = valid_evidence()
                value.update(changes)
                self.rejected(value)

    def test_process_and_socket_proof_must_be_complete(self):
        for changes in ({"init": {}}, {"agent": {"pid": True, "start_ticks": 1}},
                        {"agent": {"pid": AGENT_PID, "start_ticks": 0}},
                        {"socket": {"inode": "0", "fds": [3]}},
                        {"socket": {"inode": INODE, "fds": [3]}},
                        {"socket": {"inode": str(INODE), "fds": []}},
                        {"socket": {"inode": str(INODE), "fds": [True]}},
                        {"socket": {"inode": str(INODE), "fds": [-1]}}):
            with self.subTest(changes=changes):
                value = valid_evidence()
                value.update(changes)
                self.rejected(value)

    def test_helper_error_is_never_ready(self):
        for code in (20, 22, 23, 24, "0", -1, 999):
            with self.subTest(code=code):
                value = valid_evidence()
                value.update(result="ERROR", code=code)
                self.rejected(value)

    def test_current_helper_output_satisfies_launcher_contract(self):
        evidence = E.EvidenceCollector(FakeDocker(), FakeProc(), FakeClock()).collect()
        self.assertEqual(L.validate_evidence(evidence, BOOT, 1000.0, 1001.0), evidence)


class LauncherRequestTests(unittest.TestCase):
    def invoke(self, result=None, error=None):
        result = result or SimpleNamespace(returncode=0, stdout=json.dumps(valid_evidence()).encode(), stderr=b"")
        with mock.patch.object(L, "check_trusted_file") as trust, mock.patch("builtins.open", mock.mock_open(read_data=BOOT)), \
                mock.patch.object(L.time, "monotonic", side_effect=[1000.0, 1001.0]), \
                mock.patch.object(L.subprocess, "run", return_value=result, side_effect=error) as run:
            value = L.request_evidence()
        return value, run, trust

    def test_only_fixed_noarg_sudo_command_is_called(self):
        value, run, trust = self.invoke()
        self.assertEqual(value, valid_evidence())
        self.assertEqual(run.call_args[0], (["/usr/bin/sudo", "-n", "--", L.HELPER],))
        self.assertEqual(run.call_args[1]["stdin"], L.subprocess.DEVNULL)
        self.assertEqual(run.call_args[1]["timeout"], 35)
        self.assertEqual(run.call_args[1]["env"], {"PATH": "/usr/bin:/bin", "LANG": "C", "LC_ALL": "C"})
        self.assertTrue(run.call_args[1]["close_fds"])
        self.assertEqual(trust.call_args_list, [mock.call(L.HELPER), mock.call(L.IMPLEMENTATION)])

    def test_bad_json_auth_failure_and_large_output_fail_closed(self):
        results = [SimpleNamespace(returncode=1, stdout=b"", stderr=b"password required"),
                   SimpleNamespace(returncode=0, stdout=b"not json", stderr=b""),
                   SimpleNamespace(returncode=0, stdout=b"x" * (L.MAX_OUTPUT + 1), stderr=b""),
                   SimpleNamespace(returncode=0, stdout=b"{}", stderr=b"x" * (L.MAX_OUTPUT + 1)),
                   SimpleNamespace(returncode=1, stdout=json.dumps(valid_evidence()).encode(), stderr=b"")]
        for result in results:
            with self.subTest(returncode=result.returncode, length=len(result.stdout)), self.assertRaises(L.Failure):
                self.invoke(result=result)

    def test_timeout_is_not_a_ready_result(self):
        with self.assertRaises(L.Failure) as caught:
            self.invoke(error=L.subprocess.TimeoutExpired("fixed-helper", 35))
        self.assertEqual(caught.exception.reason, "HELPER_TIMEOUT")


class LauncherTrustTests(unittest.TestCase):
    def metadata(self, path, uid=0, mode=None, nlink=1):
        return SimpleNamespace(st_uid=uid, st_mode=mode if mode is not None else (
            stat.S_IFREG | 0o755 if path == L.HELPER else stat.S_IFDIR | 0o755), st_nlink=nlink)

    def test_every_ancestor_must_be_root_controlled(self):
        seen = []
        def metadata(path):
            seen.append(path)
            return self.metadata(path)
        with mock.patch.object(L.os, "lstat", side_effect=metadata):
            L.check_trusted_file(L.HELPER)
        self.assertEqual(seen, [L.HELPER, "/usr/local/sbin", "/usr/local", "/usr", "/"])

    def test_user_owned_writable_linked_or_symlink_helper_rejected(self):
        for item in (self.metadata(L.HELPER, uid=1000), self.metadata(L.HELPER, mode=stat.S_IFREG | 0o775),
                     self.metadata(L.HELPER, mode=stat.S_IFLNK | 0o777), self.metadata(L.HELPER, nlink=2)):
            with self.subTest(item=item), mock.patch.object(L.os, "lstat", return_value=item), self.assertRaises(L.Failure):
                L.check_trusted_file(L.HELPER)

    def test_writable_ancestor_rejected(self):
        def metadata(path):
            return self.metadata(path, mode=stat.S_IFDIR | 0o777) if path == "/usr/local" else self.metadata(path)
        with mock.patch.object(L.os, "lstat", side_effect=metadata), self.assertRaises(L.Failure):
            L.check_trusted_file(L.HELPER)


class LauncherEntryTests(unittest.TestCase):
    def test_invalid_uid_or_port_rejected_before_lock(self):
        for uid, args in ((0, []), (1000, ["9999"]), (1000, ["8888", "extra"]), (1000, ["--help"]),
                          (1000, ["$(touch /tmp/unwanted)"])):
            with self.subTest(uid=uid, args=args), mock.patch.object(L.os, "getuid", return_value=uid, create=True), \
                    mock.patch.object(L.os, "geteuid", return_value=uid, create=True), \
                    mock.patch.object(L.pwd, "getpwuid", return_value=SimpleNamespace(pw_name="kiki")), \
                    mock.patch.object(L, "acquire_lock") as lock, \
                    mock.patch.object(sys, "stdout", io.StringIO()), mock.patch.object(sys, "stderr", io.StringIO()):
                self.assertEqual(L.main(args), 64)
                lock.assert_not_called()

    def test_success_and_failure_release_lock_without_deleting_it(self):
        for failure in (None, L.Failure(20, "NOT_FOUND_AUTO_CREATE_DISABLED")):
            with self.subTest(failure=failure), mock.patch.object(L.os, "getuid", return_value=1000, create=True), \
                    mock.patch.object(L.os, "geteuid", return_value=1000, create=True), \
                    mock.patch.object(L.pwd, "getpwuid", return_value=SimpleNamespace(pw_name="kiki")), \
                    mock.patch.object(L, "acquire_lock", return_value=123), \
                    mock.patch.object(L, "request_evidence", return_value=valid_evidence(), side_effect=failure), \
                    mock.patch.object(L.os, "close") as close, mock.patch.object(L.os, "unlink") as unlink, \
                    mock.patch.object(sys, "stdout", io.StringIO()) as stdout, mock.patch.object(sys, "stderr", io.StringIO()):
                result = L.main([])
                self.assertEqual(result, failure.code if failure else 0)
                close.assert_called_once_with(123)
                unlink.assert_not_called()
                if failure:
                    self.assertNotIn("READY", stdout.getvalue())
                else:
                    self.assertEqual(stdout.getvalue(), "READY_LOCAL: REUSED\n")


@unittest.skipUnless(os.name == "posix" and hasattr(os, "getuid") and os.getuid() == 1000,
                     "Real lock checks require unprivileged Linux UID 1000")
class LauncherRealLockTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="fishbot-guard-test-")
        self.directory = self.temporary.name
        os.chmod(self.directory, 0o700)

    def tearDown(self):
        self.temporary.cleanup()

    def test_umask_0777_new_lock_gets_0600_and_stays_same_inode(self):
        old = os.umask(0o777)
        try:
            first = L.acquire_lock(self.directory)
        finally:
            os.umask(old)
        item = os.fstat(first)
        self.assertEqual(stat.S_IMODE(item.st_mode), 0o600)
        os.close(first)
        second = L.acquire_lock(self.directory)
        try:
            self.assertEqual(os.fstat(second).st_ino, item.st_ino)
        finally:
            os.close(second)

    def test_competing_lock_fails_without_deleting_original(self):
        handle = L.acquire_lock(self.directory)
        try:
            with self.assertRaises(L.Failure) as caught:
                L.acquire_lock(self.directory)
            self.assertEqual(caught.exception.reason, "LOCK_BUSY")
            self.assertEqual(os.stat(os.path.join(self.directory, L.LOCK_NAME)).st_ino, os.fstat(handle).st_ino)
        finally:
            os.close(handle)

    def test_existing_bad_mode_is_rejected_without_chmod(self):
        path = os.path.join(self.directory, L.LOCK_NAME)
        with open(path, "wb"):
            pass
        os.chmod(path, 0o644)
        with self.assertRaises(L.Failure):
            L.acquire_lock(self.directory)
        self.assertEqual(stat.S_IMODE(os.stat(path).st_mode), 0o644)

    def test_symlink_hardlink_fifo_and_bad_directory_rejected(self):
        path = os.path.join(self.directory, L.LOCK_NAME)
        target = os.path.join(self.directory, "target")
        with open(target, "wb"):
            pass
        os.chmod(target, 0o600)
        for kind in ("symlink", "hardlink", "fifo"):
            with self.subTest(kind=kind):
                if kind == "symlink":
                    os.symlink(target, path)
                elif kind == "hardlink":
                    os.link(target, path)
                else:
                    os.mkfifo(path, 0o600)
                with self.assertRaises(L.Failure):
                    L.acquire_lock(self.directory)
                os.unlink(path)
        os.chmod(self.directory, 0o755)
        with self.assertRaises(L.Failure):
            L.acquire_lock(self.directory)


if __name__ == "__main__":
    unittest.main()
