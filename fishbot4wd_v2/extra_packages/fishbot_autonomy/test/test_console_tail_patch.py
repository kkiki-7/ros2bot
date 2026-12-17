"""Web 控制台 Wave 1 收尾补丁回归测试（A 项）。

验证：
1. /api/initialpose 在非锁死状态（mode=teleop、mode=nav、gate.enabled=True）返回 HTTP 409 且不发布消息；
2. /api/initialpose 在锁死状态（mode=locked 且 gate.enabled=False）正常发布并返回 HTTP 200；
3. send_nav_goal 的 on_sent 回调中 future.result() 抛异常时不会空等 3 s（耗时 < 1.0 s）并返回失败；
4. _nav_goal_lock 不再作为 FishbotWebConsole 的类属性存在。
"""
import json
import threading
import time
from http.server import ThreadingHTTPServer
from unittest.mock import Mock

import pytest

from test_console_security import JSON_H, TOKEN, console, make_node, request

try:
    from builtin_interfaces.msg import Time as RosTime
except ImportError:
    RosTime = None


def _make_stamp():
    return RosTime() if RosTime is not None else Mock()


def _make_console_node(tmp_path=None):
    node = make_node()
    node.nav_seq = 0
    node.nav_handle = None
    node.gate_saved_max_run = None
    node.get_clock = lambda: Mock(now=lambda: Mock(to_msg=_make_stamp))
    node.gate_set_cli = Mock(service_is_ready=Mock(return_value=False), wait_for_service=Mock(return_value=False))
    if tmp_path is not None:
        node.nav_log_path = tmp_path / "nav_runs.jsonl"
    return node


@pytest.fixture
def real_node_server():
    node = _make_console_node()
    srv = ThreadingHTTPServer(("127.0.0.1", 0), console.make_handler(node, TOKEN))
    thread = threading.Thread(target=srv.serve_forever, daemon=True)
    thread.start()
    try:
        yield srv.server_address[1], node
    finally:
        srv.shutdown()
        srv.server_close()


@pytest.mark.parametrize(
    "mode,gate",
    [
        ("teleop", {"known": True, "enabled": False}),
        ("nav", {"known": True, "enabled": False}),
        ("locked", {"known": True, "enabled": True}),
        ("teleop", {"known": True, "enabled": True}),
    ],
)
def test_initialpose_returns_409_when_not_locked_or_gate_enabled(real_node_server, mode, gate):
    port, node = real_node_server
    with node.lock:
        node.mode = mode
        node.gate = dict(gate)
    body = json.dumps({"x": 1.0, "y": -0.5, "yaw": 0.2}).encode("utf-8")
    status, raw = request(port, "POST", "/api/initialpose", body=body, headers=JSON_H)
    payload = json.loads(raw.decode("utf-8"))
    assert status == 409
    assert payload["ok"] is False
    assert console.INITIALPOSE_NOT_LOCKED_PREFIX in payload["error"]
    node.initialpose_pub.publish.assert_not_called()


def test_initialpose_returns_200_when_locked_and_gate_disabled(real_node_server):
    port, node = real_node_server
    with node.lock:
        node.mode = "locked"
        node.gate = {"known": True, "enabled": False}
    body = json.dumps({"x": 1.25, "y": -0.5, "yaw": 0.5}).encode("utf-8")
    status, raw = request(port, "POST", "/api/initialpose", body=body, headers=JSON_H)
    payload = json.loads(raw.decode("utf-8"))
    assert status == 200
    assert payload == {"ok": True, "pose": {"x": 1.25, "y": -0.5, "yaw": 0.5}}
    node.initialpose_pub.publish.assert_called_once()


def test_send_nav_goal_on_sent_exception_returns_fast_without_waiting_3s(tmp_path):
    node = _make_console_node(tmp_path)
    node.map_cell_value = Mock(return_value=0)
    node.keepout_ready = Mock(return_value=(True, ""))
    node.planner_name = Mock(return_value="ThetaStar")
    node.robot_pose = Mock(return_value={"x": 0.0, "y": 0.0, "yaw": 0.0})
    node.get_gate_max_run = Mock(return_value=60.0)
    node.set_gate_max_run = Mock(return_value=True)
    node.call_setbool = Mock(return_value=(True, ""))

    failing_future = Mock()
    failing_future.result.side_effect = RuntimeError("action server crashed")
    failing_future.add_done_callback.side_effect = lambda cb: cb(failing_future)

    node.nav_client = Mock()
    node.nav_client.wait_for_server.return_value = True
    node.nav_client.send_goal_async.return_value = failing_future

    t0 = time.monotonic()
    ok, err = node.send_nav_goal(1.0, 2.0, 0.0)
    elapsed = time.monotonic() - t0

    assert ok is False
    assert elapsed < 1.0, f"on_sent 异常后不应空等 3 s，实际耗时 {elapsed:.3f} s"
    assert "action server crashed" in err
    assert node.mode == "locked"
    assert node.nav_owns_gate is False
    assert node.nav["state"] == "failed"
    assert node._nav_goal_lock.acquire(blocking=False)
    node._nav_goal_lock.release()


def test_nav_goal_lock_is_not_class_attribute():
    assert not hasattr(console.FishbotWebConsole, "_nav_goal_lock")
