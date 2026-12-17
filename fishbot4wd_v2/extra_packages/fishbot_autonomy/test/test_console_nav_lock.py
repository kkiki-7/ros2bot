"""Web 控制台 /api/nav_goal 并发锁回归测试（Wave 1 P0-2）。

验证并发提交两个导航目标时：
- 第一个请求被正常接受（HTTP 200）；
- 第二个请求立即被拒绝（HTTP 429，NAV_GOAL_BUSY_MSG）；
- 门控 max_run_seconds 仅由第一个请求放宽一次，保存的原值不被第二个请求污染；
- 结束后锁已正确释放。
"""
import json
import threading
from http.server import ThreadingHTTPServer
from unittest.mock import Mock

from test_console_security import JSON_H, TOKEN, console, make_node, request

try:
    from builtin_interfaces.msg import Time as RosTime
except ImportError:
    RosTime = None


def _make_stamp():
    return RosTime() if RosTime is not None else Mock()


def _make_accepted_future():
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Mock()
    fut = Mock()
    fut.result.return_value = handle
    fut.add_done_callback.side_effect = lambda cb: cb(fut)
    return fut


def test_concurrent_nav_goal_returns_429_and_preserves_gate_max_run():
    node = make_node()
    node._nav_goal_lock = threading.Lock()
    node.nav_seq = 0
    node.nav_handle = None
    node.gate_saved_max_run = None
    node.map_cell_value = Mock(return_value=0)
    node.keepout_ready = Mock(return_value=(True, ""))
    node.planner_name = Mock(return_value="ThetaStar")
    node.robot_pose = Mock(return_value=(0.0, 0.0, 0.0))
    node.get_clock = lambda: Mock(now=lambda: Mock(to_msg=_make_stamp))
    node.call_setbool = Mock(return_value=(True, ""))

    gate_state = {"value": 60.0, "set_calls": []}

    def _set_max_run(val):
        gate_state["value"] = val
        gate_state["set_calls"].append(val)
        return True

    node.get_gate_max_run = Mock(side_effect=lambda: gate_state["value"])
    node.set_gate_max_run = Mock(side_effect=_set_max_run)

    first_entered = threading.Event()
    release_first = threading.Event()

    def _wait_for_server(timeout_sec=1.5):
        first_entered.set()
        release_first.wait(5.0)
        return True

    node.nav_client = Mock()
    node.nav_client.wait_for_server.side_effect = _wait_for_server
    node.nav_client.send_goal_async.side_effect = lambda *_a, **_k: _make_accepted_future()

    srv = ThreadingHTTPServer(("127.0.0.1", 0), console.make_handler(node, TOKEN))
    port = srv.server_address[1]
    srv_thread = threading.Thread(target=srv.serve_forever, daemon=True)
    srv_thread.start()

    first_result = {}

    def _call_first():
        body = json.dumps({"x": 1.0, "y": 2.0, "yaw": 0.0}).encode()
        first_result["resp"] = request(port, "POST", "/api/nav_goal", body=body, headers=JSON_H)

    t1 = threading.Thread(target=_call_first, daemon=True)
    try:
        t1.start()
        assert first_entered.wait(3.0), "首个 /api/nav_goal 未进入提交流程"

        # 首个请求持有锁期间，并发发送第二个请求
        body2 = json.dumps({"x": 3.0, "y": 4.0, "yaw": 0.0}).encode()
        status2, raw2 = request(port, "POST", "/api/nav_goal", body=body2, headers=JSON_H)
        payload2 = json.loads(raw2.decode())
        assert status2 == 429
        assert payload2["ok"] is False
        assert payload2["error"] == console.NAV_GOAL_BUSY_MSG

        # 第二个并发请求未触碰门控 max_run_seconds
        assert node.get_gate_max_run.call_count == 0
        assert gate_state["set_calls"] == []
        assert gate_state["value"] == 60.0

        release_first.set()
        t1.join(timeout=5.0)
        assert not t1.is_alive()

        status1, raw1 = first_result["resp"]
        payload1 = json.loads(raw1.decode())
        assert status1 == 200
        assert payload1["ok"] is True

        # 门控 max_run_seconds 仅由第一个请求放宽一次，且保存的原值未被污染
        assert gate_state["set_calls"] == [console.NAV_GATE_BACKSTOP_S]
        assert node.gate_saved_max_run == 60.0
        assert node.nav_client.send_goal_async.call_count == 1
        assert node._nav_goal_lock.acquire(blocking=False)
        node._nav_goal_lock.release()
    finally:
        release_first.set()
        srv.shutdown()
        srv.server_close()
