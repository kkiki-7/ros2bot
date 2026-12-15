"""执行器选择与 EventsExecutor 兼容性：真实 rclpy 下验证控制台的跨线程 future 与 TF。

需要隔离的 ROS_DOMAIN_ID（非 0），例如：
    ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 -m pytest -q test/test_executor_select.py
"""
import os
import threading
import time
from unittest.mock import patch

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("nav2_msgs.action")

if os.environ.get("ROS_DOMAIN_ID") in (None, "", "0"):
    pytest.skip("需要隔离的 ROS_DOMAIN_ID（非 0）", allow_module_level=True)

from geometry_msgs.msg import TransformStamped  # noqa: E402
from nav2_msgs.action import NavigateToPose  # noqa: E402
from rclpy.action import ActionServer  # noqa: E402
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rcl_interfaces.msg import ParameterType  # noqa: E402,F401
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_srvs.srv import SetBool  # noqa: E402
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster  # noqa: E402

from fishbot_autonomy import executor_select  # noqa: E402
from fishbot_autonomy.executor_select import make_executor  # noqa: E402

import test_console_security as tcs  # noqa: E402  复用控制台模块加载逻辑

console = tcs.console


# ---------------------------------------------------------------- make_executor 选择逻辑
def test_single_env_forces_single_threaded():
    rclpy.init()
    try:
        assert isinstance(make_executor(env={"FISHBOT_EXECUTOR": "single"}), SingleThreadedExecutor)
        assert isinstance(make_executor(env={"FISHBOT_EXECUTOR": " Single "}), SingleThreadedExecutor)
    finally:
        rclpy.shutdown()


def test_default_prefers_events_executor():
    rclpy.init()
    try:
        ex = make_executor(env={})
        assert type(ex).__name__ == "EventsExecutor"
    finally:
        rclpy.shutdown()


def test_fallback_when_events_unavailable():
    rclpy.init()
    try:
        logs = []

        class L:
            def info(self, m): logs.append(("i", m))
            def warning(self, m): logs.append(("w", m))

        import rclpy.experimental as exp
        with patch.object(exp, "EventsExecutor", side_effect=RuntimeError("boom")):
            ex = make_executor(env={}, log=L())
        assert isinstance(ex, SingleThreadedExecutor)
        assert any(k == "w" and "boom" in m for k, m in logs)
    finally:
        rclpy.shutdown()


def test_spin_node_returns_after_shutdown():
    rclpy.init()
    node = Node("spin_node_probe")
    ex = make_executor(env={})
    res = {}
    t = threading.Thread(target=lambda: res.setdefault("ex", executor_select.spin_node(node, ex)), daemon=True)
    t.start()
    time.sleep(0.3)
    rclpy.shutdown()
    t.join(5)
    assert not t.is_alive()
    assert res["ex"] is ex
    node.destroy_node()


# ---------------------------------------------------------------- 真实 rclpy：控制台跨线程 future / TF
class Peer(Node):
    """被控制台调用的对端：SetBool 服务、门控参数服务（参数 max_run_seconds）、Nav2 动作服务、TF 发布。"""

    def __init__(self):
        super().__init__("fishbot_velocity_gate")  # 控制台按此节点名取 max_run_seconds
        self.declare_parameter("max_run_seconds", 20.0)
        self.create_service(SetBool, "/autonomy/enable_motion", self.on_setbool)
        self.action = ActionServer(self, NavigateToPose, "/navigate_to_pose", self.on_goal)
        self.tfb = TransformBroadcaster(self)
        self.stb = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id = "base_footprint"
        st.child_frame_id = "laser_frame"
        st.transform.translation.x = -0.09
        st.transform.rotation.w = 1.0
        self.stb.sendTransform(st)
        self.create_timer(0.05, self.pub_tf)

    def on_setbool(self, req, res):
        res.success = bool(req.data)
        res.message = "ok"
        return res

    def on_goal(self, goal_handle):
        goal_handle.succeed()
        return NavigateToPose.Result()

    def pub_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "map"
        t.child_frame_id = "base_footprint"
        t.transform.translation.x = 1.0
        t.transform.translation.y = 2.0
        t.transform.rotation.w = 1.0
        self.tfb.sendTransform(t)


def _scan():
    m = LaserScan()
    m.header.frame_id = "laser_frame"
    m.angle_min = 0.0
    m.angle_increment = 0.1
    m.range_min = 0.1
    m.range_max = 8.0
    m.ranges = [1.0, float("inf"), 2.0, 0.01, 9.0, float("nan")]
    return m


@pytest.fixture(params=["single", "events"])
def rig(request):
    rclpy.init()
    env = {"FISHBOT_EXECUTOR": "single"} if request.param == "single" else {}
    executor = make_executor(env=env)
    assert (type(executor).__name__ == "EventsExecutor") == (request.param == "events")
    peer = Peer()
    node = console.FishbotWebConsole()
    executor.add_node(peer)
    executor.add_node(node)
    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    th = threading.Thread(target=spin, daemon=True)
    th.start()
    try:
        yield node, executor
    finally:
        rclpy.shutdown()
        th.join(5)
        try:
            node.destroy_node()
            peer.destroy_node()
        except Exception:  # noqa: BLE001
            pass


def _in_thread(fn, timeout=10.0):
    box = {}

    def run():
        try:
            box["v"] = fn()
        except BaseException as exc:  # noqa: BLE001
            box["e"] = exc

    t = threading.Thread(target=run, daemon=True)
    t.start()
    t.join(timeout)
    assert not t.is_alive(), "跨线程调用卡死"
    if "e" in box:
        raise box["e"]
    return box["v"]


def test_cross_thread_setbool_and_params(rig):
    node, _ = rig
    ok, msg = _in_thread(lambda: node.call_setbool(node.gate_cli, True))
    assert (ok, msg) == (True, "ok")
    ok, msg = _in_thread(lambda: node.call_setbool(node.gate_cli, False))
    assert (ok, msg) == (False, "ok")
    assert _in_thread(node.get_gate_max_run) == 20.0
    assert _in_thread(lambda: node.set_gate_max_run(33.0)) is True
    assert _in_thread(node.get_gate_max_run) == 33.0


def test_cross_thread_action_client(rig):
    node, _ = rig

    def go():
        assert node.nav_client.wait_for_server(timeout_sec=5.0)
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        fut = node.nav_client.send_goal_async(goal)
        ev = threading.Event()
        fut.add_done_callback(lambda _f: ev.set())
        assert ev.wait(5.0), "send_goal 未完成"
        handle = fut.result()
        assert handle.accepted
        rf = handle.get_result_async()
        ev2 = threading.Event()
        rf.add_done_callback(lambda _f: ev2.set())
        assert ev2.wait(5.0), "get_result 未完成"
        return rf.result().status

    assert _in_thread(go) == 4  # STATUS_SUCCEEDED


def test_tf_lookup_and_live_payload(rig):
    node, _ = rig
    deadline = time.monotonic() + 8.0
    pose = None
    while time.monotonic() < deadline and pose is None:
        pose = node.robot_pose()
        time.sleep(0.1)
    assert pose is not None, "EventsExecutor/Single 下 TransformListener 没收到 /tf"
    assert pose["x"] == pytest.approx(1.0) and pose["y"] == pytest.approx(2.0)
    node.on_scan(_scan())
    payload = None
    while time.monotonic() < deadline:
        payload = _in_thread(node.get_live_payload)
        if payload["scan_world"]:
            break
        time.sleep(0.1)
    # 有效点：r=1.0（i=0）、2.0（i=2，a=0.2）；0.01<range_min、9.0>range_max、inf/nan 丢弃
    # 激光在 base_footprint 后方 0.09 m：x = 1.0 - 0.09 + r*cos(a)，y = 2.0 + r*sin(a)
    assert payload["scan_world"] == [[1.91, 2.0], [2.87, 2.4]]
