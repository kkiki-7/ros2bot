"""控制台：激光 numpy 向量化与缓存、HTTP/1.1 长连接（每个分支都带 Content-Length）。纯逻辑，不需要 ROS 图。"""
import http.client
import math
import socket
import threading
import time
import types
from http.server import ThreadingHTTPServer
from unittest.mock import Mock

import pytest

import test_console_security as tcs
from web_console import geometry as console_geometry

console = tcs.console
TOKEN = tcs.TOKEN
H = {"Content-Type": "application/json", console.TOKEN_HEADER: TOKEN}


def legacy_scan_world(scan, lx, ly, lyaw):
    out = []
    for i in range(len(scan.ranges)):
        r = scan.ranges[i]
        if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            a = lyaw + scan.angle_min + i * scan.angle_increment
            out.append([round(lx + r * math.cos(a), 2), round(ly + r * math.sin(a), 2)])
    return out


def make_scan(n=720):
    ranges = [0.5 + 0.01 * (i % 400) for i in range(n)]
    ranges[3] = float("inf")
    ranges[10] = float("nan")
    ranges[20] = 0.001
    ranges[30] = 99.0
    return types.SimpleNamespace(ranges=ranges, range_min=0.1, range_max=8.0,
                                 angle_min=-math.pi, angle_increment=2 * math.pi / n)


def test_compute_scan_world_matches_loop():
    s = make_scan()
    new = console.compute_scan_world(s, 1.234, -0.567, 0.7)
    old = legacy_scan_world(s, 1.234, -0.567, 0.7)
    assert len(new) == len(old) == 720 - 4
    for a, b in zip(new, old):
        assert a == pytest.approx(b, abs=0.011)  # 允许舍入边界相差 1 cm
    assert isinstance(new, list) and isinstance(new[0], list)
    assert all(len(repr(v).split(".")[-1]) <= 2 for p in new for v in p)  # 最多 2 位小数
    assert console.compute_scan_world(types.SimpleNamespace(
        ranges=[], range_min=0.1, range_max=8.0, angle_min=0.0, angle_increment=0.1), 0, 0, 0) == []


def test_scan_cache_computes_once_per_frame(monkeypatch):
    n = tcs.make_node()
    calls = []
    real = console.compute_scan_world
    monkeypatch.setattr(console_geometry, "compute_scan_world", lambda *a, **k: (calls.append(1), real(*a, **k))[1])
    s1, s2 = make_scan(), make_scan()
    a = n.scan_world_cached(s1, 0.0, 0.0, 0.0)
    b = n.scan_world_cached(s1, 0.0, 0.0, 0.0)
    assert a is b and len(calls) == 1
    n.scan_world_cached(s1, 0.1, 0.0, 0.0)  # TF 变了：重算
    assert len(calls) == 2
    n.scan_world_cached(s2, 0.1, 0.0, 0.0)  # 新帧：重算
    assert len(calls) == 3


# ---------------------------------------------------------------- HTTP 长连接
@pytest.fixture
def srv():
    node = Mock()
    node.lock = threading.RLock()
    node.mode = "locked"
    node.get_live_payload.return_value = {"mode": "locked", "scan_world": [[1.23, 4.56]]}
    node.get_map_payload.return_value = {"has_map": False}
    node.get_cost_payload.return_value = {"has_map": False}
    node.set_mode.return_value = ""
    s = ThreadingHTTPServer(("127.0.0.1", 0), console.make_handler(node, TOKEN))
    threading.Thread(target=s.serve_forever, daemon=True).start()
    try:
        yield s.server_address[1]
    finally:
        s.shutdown()
        s.server_close()


def test_handler_is_http11_with_timeout():
    h = console.make_handler(Mock(lock=threading.RLock()), TOKEN)
    assert h.protocol_version == "HTTP/1.1"
    assert 0 < h.timeout <= 60


def test_keepalive_reuses_one_connection(srv):
    c = http.client.HTTPConnection("127.0.0.1", srv, timeout=5)
    for _ in range(3):
        c.request("GET", "/api/live", headers={console.TOKEN_HEADER: TOKEN})
        r = c.getresponse()
        body = r.read()
        assert r.status == 200 and r.getheader("Content-Length") == str(len(body))
        assert b" " not in body  # 紧凑 JSON
        assert c.sock is not None  # 连接没有被服务端关闭
    c.request("GET", "/")
    r = c.getresponse()
    page = r.read()
    assert r.status == 200 and r.getheader("Content-Length") == str(len(page))
    c.request("POST", "/api/estop", body=b"{}", headers=H)
    r = c.getresponse()
    assert r.read() and r.status == 200 and c.sock is not None
    c.close()


@pytest.mark.parametrize("method,path,body,headers,status", [
    ("GET", "/api/live", None, {}, 403),
    ("GET", "/nope", None, {}, 404),
    ("POST", "/api/estop", b"{}", {}, 403),
    ("POST", "/api/estop", b"{}", {console.TOKEN_HEADER: TOKEN, "Content-Type": "text/plain"}, 415),
    ("POST", "/api/nope", b"{}", H, 404),
    ("POST", "/api/cmd", b"not json", H, 400),
])
def test_error_branches_have_content_length_and_close(srv, method, path, body, headers, status):
    c = http.client.HTTPConnection("127.0.0.1", srv, timeout=5)
    c.request(method, path, body=body, headers=headers)
    r = c.getresponse()
    data = r.read()  # 若缺 Content-Length 且连接不关，这里会超时
    assert r.status == status
    assert r.getheader("Content-Length") == str(len(data))
    c.close()


def _raw(port, head, body=b""):
    s = socket.create_connection(("127.0.0.1", port), timeout=5)
    s.sendall(head.encode() + b"\r\n\r\n" + body)
    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = s.recv(4096)
        if not chunk:
            break
        buf += chunk
    s.close()
    headers = buf.split(b"\r\n\r\n")[0].decode().lower()
    return int(buf.split(b" ", 2)[1]), headers


def test_411_and_413_have_content_length(srv):
    st, hd = _raw(srv, "\r\n".join(["POST /api/estop HTTP/1.1", "Host: x", "Content-Type: application/json",
                                    f"{console.TOKEN_HEADER}: {TOKEN}"]))
    assert st == 411 and "content-length:" in hd
    st, hd = _raw(srv, "\r\n".join(["POST /api/estop HTTP/1.1", "Host: x", "Content-Type: application/json",
                                    f"{console.TOKEN_HEADER}: {TOKEN}",
                                    f"Content-Length: {console.MAX_BODY_BYTES + 1}"]))
    assert st == 413 and "content-length:" in hd


def test_idle_keepalive_connection_is_dropped(srv):
    # 响应读完后连接保持空闲，服务端必须在 Handler.timeout 后关闭（线程不能无限挂着）
    s = socket.create_connection(("127.0.0.1", srv), timeout=console.BODY_READ_TIMEOUT_S + 5)
    s.sendall(b"GET /api/live HTTP/1.1\r\nHost: x\r\n" + f"{console.TOKEN_HEADER}: {TOKEN}\r\n\r\n".encode())
    buf = b""
    while b"\r\n\r\n" not in buf or len(buf.split(b"\r\n\r\n", 1)[1]) < int(
            buf.lower().split(b"content-length: ")[1].split(b"\r\n")[0]):
        buf += s.recv(65536)
    t0 = time.monotonic()
    assert s.recv(10) == b""  # 空闲超时后服务端关闭
    assert time.monotonic() - t0 < console.BODY_READ_TIMEOUT_S + 3
    s.close()
