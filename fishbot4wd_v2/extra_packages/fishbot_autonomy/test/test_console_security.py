"""Web 控制台加固测试：口令/415/413/411/403、遥控拒绝路径、禁行带门禁、发布者并发安全、spin 监管。

纯逻辑测试，不需要真实 ROS 图；本机没有 rclpy 时用桩模块代替（Pi 上有 rclpy 则用真实模块，
节点用 object.__new__ 构造，不会创建 DDS 参与者，因此无需 ROS_DOMAIN_ID=91）。
"""
import http.client
import json
import os
import socket
import sys
import threading
import time
import types
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest.mock import MagicMock, Mock, patch

import pytest

# 主机仓库：<repo>/fishbot4wd_v2/extra_packages/fishbot_autonomy/test → <repo>/fishbot4wd_v2/tools
# Pi/VM 部署：~/fishbot_ws/src/fishbot_autonomy/test，控制台在 ~/fishbot4wd_v2/tools
_CANDIDATES = [Path(os.environ["FISHBOT_TOOLS"]) / "fishbot_web_console.py"] if os.environ.get("FISHBOT_TOOLS") else []
_CANDIDATES += [Path(__file__).resolve().parents[3] / "tools" / "fishbot_web_console.py",
                Path.home() / "fishbot4wd_v2" / "tools" / "fishbot_web_console.py"]
CONSOLE = next((c for c in _CANDIDATES if c.exists()), _CANDIDATES[0])
if not CONSOLE.exists():
    pytest.skip("找不到 tools/fishbot_web_console.py", allow_module_level=True)

TOKEN = "unit-test-token"


def _install_ros_stubs():
    class _Node:
        pass

    names = ["rclpy", "rclpy.action", "rclpy.executors", "rclpy.node", "rclpy.signals", "rclpy.qos",
             "rclpy.time", "action_msgs", "action_msgs.msg", "geometry_msgs", "geometry_msgs.msg",
             "lifecycle_msgs", "lifecycle_msgs.msg", "lifecycle_msgs.srv", "nav2_msgs", "nav2_msgs.action",
             "nav2_msgs.msg", "nav_msgs", "nav_msgs.msg", "sensor_msgs", "sensor_msgs.msg", "std_msgs",
             "std_msgs.msg", "std_srvs", "std_srvs.srv", "rcl_interfaces", "rcl_interfaces.msg",
             "rcl_interfaces.srv", "tf2_ros"]
    for n in names:
        sys.modules[n] = MagicMock(name=n)
    sys.modules["rclpy.node"].Node = _Node
    sys.modules["tf2_ros"].TransformException = type("TransformException", (Exception,), {})
    sys.modules["lifecycle_msgs.msg"].State.PRIMARY_STATE_ACTIVE = 3
    sys.modules["geometry_msgs.msg"].Twist = lambda: types.SimpleNamespace(
        linear=types.SimpleNamespace(x=0.0), angular=types.SimpleNamespace(z=0.0))
    sys.modules["geometry_msgs.msg"].PoseWithCovarianceStamped = lambda: types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="", stamp=None),
        pose=types.SimpleNamespace(
            pose=types.SimpleNamespace(
                position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
            ),
            covariance=[0.0] * 36,
        ),
    )


try:
    import rclpy  # noqa: F401
    import lifecycle_msgs.srv  # noqa: F401
    import nav2_msgs.msg  # noqa: F401
except ImportError:
    _install_ros_stubs()

_TOOLS_DIR = str(CONSOLE.parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)
from web_console import config as _cfg, geometry as _geo, http_api as _http, node as _node, runtime as _rt, security as _sec  # noqa: E402

console = types.SimpleNamespace(
    BODY_READ_TIMEOUT_S=_cfg.BODY_READ_TIMEOUT_S,
    GATE_DEFAULT_MAX_RUN_S=_cfg.GATE_DEFAULT_MAX_RUN_S,
    INITIALPOSE_NOT_LOCKED_PREFIX=_cfg.INITIALPOSE_NOT_LOCKED_PREFIX,
    KEEPOUT_NODES=_cfg.KEEPOUT_NODES,
    MAX_BODY_BYTES=_cfg.MAX_BODY_BYTES,
    NAV_GATE_BACKSTOP_S=_cfg.NAV_GATE_BACKSTOP_S,
    NAV_GOAL_BUSY_MSG=_cfg.NAV_GOAL_BUSY_MSG,
    SPIN_RESTART_INTERVAL_S=_cfg.SPIN_RESTART_INTERVAL_S,
    TOKEN_HEADER=_cfg.TOKEN_HEADER,
    compute_scan_world=_geo.compute_scan_world,
    make_handler=_http.make_handler,
    FishbotWebConsole=_node.FishbotWebConsole,
    heartbeat_watchdog=_rt.heartbeat_watchdog,
    reset_gate_max_run_on_startup=_rt.reset_gate_max_run_on_startup,
    supervised_spin=_rt.supervised_spin,
    load_console_token=_sec.load_console_token,
    token_ok=_sec.token_ok,
)
Console = _node.FishbotWebConsole


# ---------------------------------------------------------------- 构造不带 ROS 的节点
class FakePub:
    """发布者桩：销毁后再 publish 就是 use-after-free，直接记为违规。"""

    def __init__(self, sink):
        self.destroyed = False
        self.sink = sink

    def publish(self, _msg):
        time.sleep(0.0003)  # 拉宽竞态窗口
        if self.destroyed:
            self.sink.append("publish-after-destroy")


def make_node():
    n = object.__new__(Console)
    n.lock = threading.RLock()
    n.pub_lock = threading.RLock()
    n._nav_goal_lock = threading.Lock()
    n.estop_epoch = 0
    n.ros_heartbeat = time.monotonic()
    n.keepout_info_time = None
    n.mode = "locked"
    n.cmd_vx = n.cmd_wz = 0.0
    n.last_cmd_time = 0.0
    n.gate = {"known": False, "enabled": False}
    n.nav = {"state": "idle", "goal": None, "message": "", "distance_remaining": None,
             "recoveries": None, "started": None, "finished": None}
    n.nav_stats = None
    n.nav_owns_gate = False
    n.cmd_pub = None
    n.violations = []
    n.created = []
    n.explore_cli = Mock(service_is_ready=Mock(return_value=False))
    n.gate_cli = Mock()
    n.get_logger = lambda: Mock()
    n.get_clock = lambda: Mock(now=Mock(return_value=Mock(to_msg=Mock(return_value="stamp"))))
    n.initialpose_pub = Mock()

    def create_publisher(*_a, **_k):
        p = FakePub(n.violations)
        n.created.append(p)
        return p

    def destroy_publisher(p):
        p.destroyed = True

    n.create_publisher = create_publisher
    n.destroy_publisher = destroy_publisher
    return n


# ---------------------------------------------------------------- HTTP：口令 / 内容类型 / 长度
@pytest.fixture
def server():
    node = Mock()
    node.lock = threading.RLock()
    node.mode = "locked"
    node.get_live_payload.return_value = {"mode": "locked", "ros_alive": True}
    node.get_map_payload.return_value = {"has_map": False}
    node.get_cost_payload.return_value = {"has_map": False}
    node.set_mode.return_value = ""
    srv = ThreadingHTTPServer(("127.0.0.1", 0), console.make_handler(node, TOKEN))
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    try:
        yield srv.server_address[1], node
    finally:
        srv.shutdown()
        srv.server_close()


def request(port, method, path, body=None, headers=None):
    c = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
    c.request(method, path, body=body, headers=headers or {})
    r = c.getresponse()
    data = r.read()
    c.close()
    return r.status, data


def raw_post(port, head_lines, body=b""):
    s = socket.create_connection(("127.0.0.1", port), timeout=5)
    s.sendall(("\r\n".join(head_lines) + "\r\n\r\n").encode() + body)
    resp = b""
    while True:
        try:
            chunk = s.recv(4096)
        except socket.timeout:
            break
        if not chunk:
            break
        resp += chunk
    s.close()
    return int(resp.split(b" ", 2)[1])


JSON_H = {"Content-Type": "application/json", console.TOKEN_HEADER: TOKEN}


def test_index_page_served_without_token_and_mentions_token(server):
    port, _ = server
    status, data = request(port, "GET", "/")
    assert status == 200
    assert "带口令的链接".encode() in data


@pytest.mark.parametrize("path", ["/api/live", "/api/map", "/api/costmap"])
def test_api_get_requires_token(server, path):
    port, node = server
    assert request(port, "GET", path)[0] == 403
    assert request(port, "GET", path, headers={console.TOKEN_HEADER: "wrong"})[0] == 403
    assert request(port, "GET", path, headers={console.TOKEN_HEADER: TOKEN})[0] == 200
    # 错误口令不应泄漏数据
    status, data = request(port, "GET", "/api/live")
    assert b"ros_alive" not in data


def test_post_without_or_wrong_token_is_403_and_has_no_side_effect(server):
    port, node = server
    for hdr in ({"Content-Type": "application/json"},
                {"Content-Type": "application/json", console.TOKEN_HEADER: "nope"}):
        assert request(port, "POST", "/api/estop", b"{}", hdr)[0] == 403
        assert request(port, "POST", "/api/cmd", b'{"vx":0.2,"wz":0}', hdr)[0] == 403
    node.estop.assert_not_called()
    node.set_cmd.assert_not_called()


def test_post_text_plain_simple_request_is_415(server):
    """恶意网页 no-cors 只能发 text/plain 简单请求（且带不了自定义头）；即使口令泄漏也要 415。"""
    port, node = server
    hdr = {"Content-Type": "text/plain", console.TOKEN_HEADER: TOKEN}
    assert request(port, "POST", "/api/cmd", b'{"vx":0.2,"wz":0}', hdr)[0] == 415
    assert request(port, "POST", "/api/cmd", b'{}', {console.TOKEN_HEADER: TOKEN})[0] == 415
    node.set_cmd.assert_not_called()


def test_post_missing_content_length_is_411(server):
    port, node = server
    status = raw_post(port, ["POST /api/estop HTTP/1.0", "Content-Type: application/json",
                             f"{console.TOKEN_HEADER}: {TOKEN}"])
    assert status == 411
    node.estop.assert_not_called()


def test_post_oversize_body_is_413_without_reading_it(server):
    port, node = server
    status = raw_post(port, ["POST /api/cmd HTTP/1.0", "Content-Type: application/json",
                             f"{console.TOKEN_HEADER}: {TOKEN}",
                             f"Content-Length: {console.MAX_BODY_BYTES + 1}"])
    assert status == 413
    node.set_cmd.assert_not_called()


def test_post_valid_json_passes_and_bad_json_is_400(server):
    port, node = server
    assert request(port, "POST", "/api/cmd", b'{"vx":0.1,"wz":0.2}',
                   {**JSON_H, "Content-Type": "application/json; charset=utf-8"})[0] == 200
    node.set_cmd.assert_called_once_with(0.1, 0.2)
    assert request(port, "POST", "/api/cmd", b"{not json", JSON_H)[0] == 400
    assert request(port, "POST", "/api/cmd", b"[1,2]", JSON_H)[0] == 400
    assert request(port, "POST", "/api/estop", b"{}", JSON_H)[0] == 200
    node.estop.assert_called_once()


def test_handler_has_read_timeout():
    h = console.make_handler(Mock(lock=threading.RLock()), TOKEN)
    assert 0 < h.timeout <= 5.0


def test_token_ok_and_token_file(tmp_path):
    assert console.token_ok("abc", "abc")
    assert not console.token_ok("abd", "abc")
    assert not console.token_ok("", "abc")
    assert not console.token_ok("abc", "")
    assert not console.token_ok("口令", "abc")      # 非 ASCII 不抛异常
    f = tmp_path / "sub" / "console_token"
    t1 = console.load_console_token(f, env={})
    t2 = console.load_console_token(f, env={})
    assert len(t1) >= 16 and t1 == t2          # 重启沿用已保存的口令
    assert f.read_text().strip() == t2
    f.write_text("short\n")                      # 损坏/过短的口令文件 → 重新生成
    t3 = console.load_console_token(f, env={})
    assert len(t3) >= 16 and t3 != "short"
    if os.name == "posix":
        assert (f.stat().st_mode & 0o777) == 0o600
    assert console.load_console_token(f, env={"FISHBOT_CONSOLE_TOKEN": "fixed-token-for-tests"}) == "fixed-token-for-tests"
    assert f.read_text().strip() == "fixed-token-for-tests"


# ---------------------------------------------------------------- set_mode 拒绝路径
def test_teleop_refused_when_gate_lock_cannot_be_confirmed():
    n = make_node()
    n.call_setbool = Mock(return_value=(False, "timeout"))
    msg = n.set_mode("teleop")
    assert "拒绝进入遥控" in msg
    assert n.mode == "locked" and n.cmd_pub is None and n.created == []


def test_teleop_refused_when_gate_status_stale_or_enabled():
    n = make_node()
    n.call_setbool = Mock(return_value=(False, "service_unavailable"))
    n.gate = {"known": True, "enabled": False, "time": time.monotonic() - 10}    # 不新鲜
    assert "拒绝进入遥控" in n.set_mode("teleop")
    n.gate = {"known": True, "enabled": True, "time": time.monotonic()}          # 新鲜但仍在放行
    assert "拒绝进入遥控" in n.set_mode("teleop")
    assert n.created == [] and n.mode == "locked"


def test_teleop_allowed_when_service_confirms_lock():
    n = make_node()
    n.call_setbool = Mock(return_value=(True, "motion disabled"))
    assert n.set_mode("teleop") == ""
    assert n.mode == "teleop" and len(n.created) == 1
    n.call_setbool.assert_called_once_with(n.gate_cli, False, timeout=2.0)


def test_teleop_allowed_when_status_fresh_and_disabled_even_if_service_fails():
    n = make_node()
    n.call_setbool = Mock(return_value=(False, "timeout"))
    n.gate = {"known": True, "enabled": False, "time": time.monotonic()}
    assert n.set_mode("teleop") == ""
    assert n.mode == "teleop" and len(n.created) == 1


def test_estop_during_confirmation_aborts_teleop():
    n = make_node()

    def confirm(*_a, **_k):
        n.estop_epoch += 1      # 确认门控期间用户按了急停
        return True, ""

    n.call_setbool = Mock(side_effect=confirm)
    assert "急停" in n.set_mode("teleop")
    assert n.mode == "locked" and n.created == []


def test_set_mode_locked_releases_publisher():
    n = make_node()
    n.call_setbool = Mock(return_value=(True, ""))
    n.set_mode("teleop")
    pub = n.cmd_pub
    n.set_mode("locked")
    assert n.cmd_pub is None and pub.destroyed and n.mode == "locked"


# ---------------------------------------------------------------- 禁行带门禁
def make_nav_node():
    n = make_node()
    n.map_cell_value = lambda x, y: 0
    n.nav_client = Mock(wait_for_server=Mock(return_value=False))
    n.keepout_state_clis = {k: Mock() for k in console.KEEPOUT_NODES}
    n._wait_future = Mock()
    return n


def lifecycle_result(state_id, label="active"):
    return types.SimpleNamespace(current_state=types.SimpleNamespace(id=state_id, label=label))


def test_nav_goal_refused_when_filter_info_never_received():
    n = make_nav_node()
    ok, err = n.send_nav_goal(1.0, 1.0, 0.0)
    assert not ok and "禁行带未生效，拒绝导航" in err
    n.nav_client.wait_for_server.assert_not_called()    # 没有任何放行动作


def test_nav_goal_refused_when_keepout_node_not_active():
    n = make_nav_node()
    n.keepout_info_time = time.monotonic()
    n._wait_future.return_value = lifecycle_result(2, "inactive")
    ok, err = n.send_nav_goal(1.0, 1.0, 0.0)
    assert not ok and "禁行带未生效，拒绝导航" in err
    n.nav_client.wait_for_server.assert_not_called()


def test_nav_goal_refused_when_lifecycle_query_times_out_or_service_missing():
    n = make_nav_node()
    n.keepout_info_time = time.monotonic()
    n._wait_future.return_value = None
    assert "禁行带未生效，拒绝导航" in n.send_nav_goal(1.0, 1.0, 0.0)[1]
    for cli in n.keepout_state_clis.values():
        cli.wait_for_service.return_value = False
    assert "禁行带未生效，拒绝导航" in n.send_nav_goal(1.0, 1.0, 0.0)[1]


def test_nav_goal_passes_keepout_check_when_everything_active():
    n = make_nav_node()
    n.keepout_info_time = time.monotonic()
    n._wait_future.return_value = lifecycle_result(3)
    ok, err = n.send_nav_goal(1.0, 1.0, 0.0)
    assert not ok and "Nav2" in err                      # 越过禁行带门禁，停在后面的 Nav2 检查
    assert n._wait_future.call_count == len(console.KEEPOUT_NODES)


# ---------------------------------------------------------------- 发布者并发安全
def test_teleop_tick_never_publishes_on_destroyed_publisher():
    n = make_node()
    n.call_setbool = Mock(return_value=(True, ""))
    stop = threading.Event()
    errors = []

    def ticker():
        while not stop.is_set():
            try:
                n.last_cmd_time = time.monotonic()
                n.teleop_tick()
            except Exception as e:  # noqa: BLE001
                errors.append(repr(e))

    def toggler():
        while not stop.is_set():
            n.set_mode("teleop")
            n.set_mode("locked")

    threads = [threading.Thread(target=ticker) for _ in range(2)] + \
              [threading.Thread(target=toggler) for _ in range(2)]
    for t in threads:
        t.start()
    time.sleep(1.0)
    stop.set()
    for t in threads:
        t.join(5)
    assert not errors
    assert n.violations == []
    assert n.created, "测试没有真正触发创建发布者"


def test_concurrent_set_mode_creates_single_publisher():
    n = make_node()
    n.call_setbool = Mock(return_value=(True, ""))
    barrier = threading.Barrier(8)

    def go():
        barrier.wait()
        n.set_mode("teleop")

    ts = [threading.Thread(target=go) for _ in range(8)]
    for t in ts:
        t.start()
    for t in ts:
        t.join(5)
    assert len(n.created) == 1 and n.mode == "teleop"


def test_estop_destroys_publisher_and_locks():
    n = make_node()
    n.call_setbool = Mock(return_value=(True, ""))
    n.disable_autonomy = Mock()
    n.set_mode("teleop")
    pub = n.cmd_pub
    n.estop()
    assert n.mode == "locked" and n.cmd_pub is None and pub.destroyed
    n.disable_autonomy.assert_called_once()


# ---------------------------------------------------------------- spin 监管 / 心跳 / ros_alive
def test_supervised_spin_restarts_then_exits_process_after_repeated_failures():
    ex = Mock()
    ex.spin.side_effect = RuntimeError("boom")
    exits, sleeps = [], []
    console.supervised_spin(ex, Mock(), threading.Event(), max_failures=3, exit_fn=exits.append,
                            sleep=sleeps.append)
    assert exits == [1]
    assert ex.spin.call_count == 3
    assert sleeps == [console.SPIN_RESTART_INTERVAL_S] * 2


def test_supervised_spin_recovers_after_transient_failure():
    stop = threading.Event()
    calls = []

    def spin():
        calls.append(1)
        if len(calls) < 3:
            raise RuntimeError("transient")
        stop.set()

    ex = Mock(spin=spin)
    exits = []
    console.supervised_spin(ex, Mock(), stop, max_failures=5, exit_fn=exits.append, sleep=lambda _s: None)
    assert exits == [] and len(calls) == 3


def test_supervised_spin_unexpected_return_counts_as_failure():
    ex = Mock()
    ex.spin.return_value = None
    exits = []
    console.supervised_spin(ex, Mock(), threading.Event(), max_failures=2, exit_fn=exits.append,
                            sleep=lambda _s: None)
    assert exits == [1] and ex.spin.call_count == 2


def test_heartbeat_watchdog_exits_when_heartbeat_stalls():
    node = Mock(ros_heartbeat=100.0)
    exits = []
    console.heartbeat_watchdog(node, Mock(), threading.Event(), fatal_s=15.0, period=0.0,
                               exit_fn=exits.append, clock=lambda: 200.0)
    assert exits == [1]


def test_live_payload_reports_ros_alive():
    n = make_node()
    n.robot_pose = lambda: None
    n.latest_scan = None
    n.odom_times = n.scan_times = []
    n.odom_vx = n.odom_wz = 0.0
    n.plan, n.plan_length, n.plan_time, n.trail = [], 0.0, 0.0, []
    assert n.get_live_payload()["ros_alive"] is True
    n.ros_heartbeat = time.monotonic() - 5.0
    assert n.get_live_payload()["ros_alive"] is False


# ---------------------------------------------------------------- 启动复位门控时限
def test_startup_reset_gate_max_run():
    n = make_node()
    n.gate_get_cli = Mock(wait_for_service=Mock(return_value=True))
    n.get_gate_max_run = Mock(return_value=600.0)
    n.set_gate_max_run = Mock(return_value=True)
    assert console.reset_gate_max_run_on_startup(n, wait_s=1.0) is True
    n.set_gate_max_run.assert_called_once_with(console.GATE_DEFAULT_MAX_RUN_S)
    n.set_gate_max_run.reset_mock()
    n.get_gate_max_run.return_value = 20.0                 # 正常值不动
    assert console.reset_gate_max_run_on_startup(n, wait_s=1.0) is False
    n.get_gate_max_run.return_value = 600.0
    n.gate = {"known": True, "enabled": True}              # 门控正在运行不动
    assert console.reset_gate_max_run_on_startup(n, wait_s=1.0) is False
    n.set_gate_max_run.assert_not_called()


# ---------------------------------------------------------------- 重定位（/initialpose）
def test_initialpose_http_auth_and_validation(server):
    port, node = server
    node.send_initial_pose.return_value = (True, "", {"x": 1.25, "y": -0.5, "yaw": 1.57})
    # 无口令 / 错口令 / 错误 Content-Type 均拒绝且不调用后端
    assert request(port, "POST", "/api/initialpose", b'{"x":1,"y":2,"yaw":0}',
                   {"Content-Type": "application/json"})[0] == 403
    assert request(port, "POST", "/api/initialpose", b'{"x":1,"y":2,"yaw":0}',
                   {"Content-Type": "application/json", console.TOKEN_HEADER: "bad"})[0] == 403
    assert request(port, "POST", "/api/initialpose", b'{"x":1,"y":2,"yaw":0}',
                   {"Content-Type": "text/plain", console.TOKEN_HEADER: TOKEN})[0] == 415
    node.send_initial_pose.assert_not_called()

    # 合法请求
    status, data = request(port, "POST", "/api/initialpose",
                           b'{"x":1.25,"y":-0.5,"yaw":1.57}', JSON_H)
    assert status == 200
    payload = json.loads(data.decode("utf-8"))
    assert payload == {"ok": True, "pose": {"x": 1.25, "y": -0.5, "yaw": 1.57}}
    node.send_initial_pose.assert_called_once_with(1.25, -0.5, 1.57)

    # 后端校验失败返回 400
    node.send_initial_pose.return_value = (False, "初始位姿超出合理范围", None)
    status, data = request(port, "POST", "/api/initialpose",
                           b'{"x":9999,"y":0,"yaw":0}', JSON_H)
    assert status == 400
    assert json.loads(data.decode("utf-8")) == {"ok": False, "error": "初始位姿超出合理范围"}


def test_send_initial_pose_publishes_standard_msg_without_touching_motion():
    import math
    n = make_node()
    ok, err, pose = n.send_initial_pose(2.0, -1.5, math.pi / 2)
    assert ok is True and err == ""
    assert pose == {"x": 2.0, "y": -1.5, "yaw": pytest.approx(math.pi / 2)}
    n.initialpose_pub.publish.assert_called_once()
    msg = n.initialpose_pub.publish.call_args[0][0]
    assert msg.header.frame_id == "map"
    assert msg.pose.pose.position.x == pytest.approx(2.0)
    assert msg.pose.pose.position.y == pytest.approx(-1.5)
    assert msg.pose.pose.orientation.z == pytest.approx(math.sin(math.pi / 4))
    assert msg.pose.pose.orientation.w == pytest.approx(math.cos(math.pi / 4))
    cov = list(msg.pose.covariance)
    assert len(cov) == 36
    assert cov[0] == pytest.approx(0.25)
    assert cov[7] == pytest.approx(0.25)
    assert cov[35] == pytest.approx(0.0685)
    assert sum(1 for i, v in enumerate(cov) if i not in (0, 7, 35) and v != 0.0) == 0
    # 安全红线：不改动模式、不创建 /cmd_vel 发布者、不触发门控或探索服务
    assert n.mode == "locked"
    assert n.cmd_pub is None and n.created == []
    n.gate_cli.call_async.assert_not_called()
    n.explore_cli.call_async.assert_not_called()


@pytest.mark.parametrize("x,y,yaw", [
    (None, 0.0, 0.0),
    (0.0, None, 0.0),
    (0.0, 0.0, None),
    (True, 0.0, 0.0),
    ("abc", 0.0, 0.0),
    (float("nan"), 0.0, 0.0),
    (0.0, float("inf"), 0.0),
    (0.0, 0.0, float("-inf")),
    (1001.0, 0.0, 0.0),
    (0.0, -1001.0, 0.0),
    (0.0, 0.0, 101.0),
])
def test_send_initial_pose_rejects_invalid_values(x, y, yaw):
    n = make_node()
    ok, err, pose = n.send_initial_pose(x, y, yaw)
    assert ok is False and err and pose is None
    n.initialpose_pub.publish.assert_not_called()


def test_html_page_includes_reloc_controls(server):
    port, _ = server
    status, data = request(port, "GET", "/")
    html = data.decode("utf-8")
    assert status == 200
    assert "btnReloc" in html
    assert "enterRelocTool()" in html
    assert "/api/initialpose" in html
    assert "请观察红色激光点是否与地图墙体对齐" in html
