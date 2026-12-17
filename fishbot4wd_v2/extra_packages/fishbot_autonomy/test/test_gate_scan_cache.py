"""VelocityGate 雷达点帧缓存单测：同帧同 TF 复用 scan_points，帧或 TF 变更时重算。"""
import math
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch


def _install_ros_stubs():
    class _Node:
        pass

    names = [
        "rclpy", "rclpy.executors", "rclpy.node", "rclpy.parameter", "rclpy.qos", "rclpy.time",
        "geometry_msgs", "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg",
        "rcl_interfaces", "rcl_interfaces.msg", "sensor_msgs", "sensor_msgs.msg",
        "std_msgs", "std_msgs.msg", "std_srvs", "std_srvs.srv", "tf2_ros",
    ]
    for name in names:
        sys.modules.setdefault(name, MagicMock(name=name))
    sys.modules["rclpy.node"].Node = _Node
    sys.modules["tf2_ros"].TransformException = type("TransformException", (Exception,), {})


try:
    import rclpy  # noqa: F401
    import sensor_msgs.msg  # noqa: F401
    import tf2_ros  # noqa: F401
except ImportError:
    _install_ros_stubs()

from fishbot_autonomy import velocity_gate as vg_mod  # noqa: E402


def _make_scan(sec, nsec, frame_id="laser_frame", dist=1.0):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec), frame_id=frame_id),
        angle_min=-math.pi, angle_increment=math.pi / 18,
        range_min=0.08, range_max=8.0, ranges=[dist] * 36,
    )


def _make_tf(tx=-0.09, ty=0.0, yaw=0.0):
    return SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=tx, y=ty),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)),
    ))


def test_scan_points_cache_reuses_same_frame_and_invalidates_on_change():
    gate = object.__new__(vg_mod.VelocityGate)
    gate._scan_cache = None
    gate.buffer = Mock()
    gate.buffer.lookup_transform.return_value = _make_tf(-0.09, 0.0, 0.0)
    gate.on_scan(_make_scan(10, 100, dist=1.0))

    with patch.object(vg_mod, "scan_points", wraps=vg_mod.scan_points) as spy:
        pts1 = gate._scan_points()
        pts2 = gate._scan_points()
        assert spy.call_count == 1
        assert pts1 is pts2

        # TF 变化时必须重算，不能复用旧点
        gate.buffer.lookup_transform.return_value = _make_tf(-0.05, 0.02, 0.1)
        pts3 = gate._scan_points()
        assert spy.call_count == 2
        assert pts3 is not pts1

        # 同帧同新 TF 再次命中缓存
        pts4 = gate._scan_points()
        assert spy.call_count == 2
        assert pts4 is pts3

        # 新雷达帧到达（即使时间戳不同或经 on_scan 覆盖）必须重算
        gate.on_scan(_make_scan(10, 200, dist=2.0))
        pts5 = gate._scan_points()
        assert spy.call_count == 3
        assert pts5 is not pts3
