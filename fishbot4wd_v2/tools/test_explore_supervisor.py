"""explore_supervisor 离线单测：坏 JSON 容错、gate_off client 复用、numpy known 计数与围栏边界。

纯逻辑测试，不依赖真实 ROS 图；缺少 rclpy 时使用桩模块代替。
"""
import math
import sys
import types
from pathlib import Path
from unittest.mock import MagicMock, Mock, patch

import numpy as np


def _install_ros_stubs():
    names = [
        "rclpy", "rclpy.signals", "rclpy.qos", "rclpy.time",
        "nav_msgs", "nav_msgs.msg", "std_msgs", "std_msgs.msg",
        "std_srvs", "std_srvs.srv", "tf2_ros",
    ]
    for name in names:
        sys.modules.setdefault(name, MagicMock(name=name))
    sys.modules["std_srvs.srv"].SetBool = types.SimpleNamespace(
        Request=lambda data=False: types.SimpleNamespace(data=data)
    )


try:
    import rclpy  # noqa: F401
    import nav_msgs.msg  # noqa: F401
    import std_srvs.srv  # noqa: F401
    import tf2_ros  # noqa: F401
except ImportError:
    _install_ros_stubs()

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import explore_supervisor as sup_mod  # noqa: E402


def _make_supervisor(fence_margin=0.3):
    created_clients = []
    fake_node = Mock()

    def _create_client(srv_type, srv_name):
        cli = Mock(name=f"cli:{srv_name}")
        cli.wait_for_service.return_value = True
        created_clients.append((srv_type, srv_name, cli))
        return cli

    fake_node.create_client.side_effect = _create_client
    args = types.SimpleNamespace(
        max_hours=2.0, round_seconds=120.0, cooldown=20.0,
        max_load=6.0, print_every=10.0, fence=None, fence_margin=fence_margin,
    )
    with patch.object(sup_mod.rclpy, "create_node", return_value=fake_node), \
            patch.object(sup_mod.tf2_ros, "Buffer", return_value=Mock()), \
            patch.object(sup_mod.tf2_ros, "TransformListener", return_value=Mock()):
        sup = sup_mod.Supervisor(args)
    return sup, fake_node, created_clients


def test_gate_and_expl_ignore_bad_json_without_polluting_state():
    sup, _, _ = _make_supervisor()
    with patch.object(sup_mod, "log") as mock_log:
        sup._gate(types.SimpleNamespace(data='{"enabled": true}'))
        sup._expl(types.SimpleNamespace(data='{"state": "navigating"}'))
        prev_gate, prev_gate_t = sup.gate, sup.gate_t
        prev_expl, prev_expl_t = sup.expl, sup.expl_t
        assert prev_gate == {"enabled": True} and prev_gate_t > 0.0
        assert prev_expl == {"state": "navigating"} and prev_expl_t > 0.0

        for bad in ("{not json", "", None, 123, "[1, 2]", "null"):
            sup._gate(types.SimpleNamespace(data=bad))
            sup._expl(types.SimpleNamespace(data=bad))
        assert sup.gate is prev_gate and sup.gate_t == prev_gate_t
        assert sup.expl is prev_expl and sup.expl_t == prev_expl_t
        assert mock_log.call_count == 12


def test_gate_off_reuses_single_client():
    sup, fake_node, created = _make_supervisor()
    gate_clients = [c for c in created if c[1] == "/autonomy/enable_motion"]
    assert len(gate_clients) == 1
    gate_cli = gate_clients[0][2]
    assert sup.gate_cli is gate_cli
    initial_calls = fake_node.create_client.call_count

    with patch.object(sup_mod.rclpy, "spin_until_future_complete") as spin_mock:
        sup.gate_off()
        sup.gate_off()
        sup.gate_off()

    assert fake_node.create_client.call_count == initial_calls
    assert gate_cli.wait_for_service.call_count == 3
    assert gate_cli.call_async.call_count == 3
    assert spin_mock.call_count == 3
    for call in gate_cli.call_async.call_args_list:
        assert call.args[0].data is False


def test_known_counts_non_unknown_cells_with_numpy():
    sup, _, _ = _make_supervisor()
    assert sup.known() == 0 and type(sup.known()) is int

    sup.map = types.SimpleNamespace(data=[])
    assert sup.known() == 0 and type(sup.known()) is int

    sup.map = types.SimpleNamespace(data=[-1, -1, -1])
    assert sup.known() == 0

    sup.map = types.SimpleNamespace(data=[-1, 0, 50, 100, -1, 0])
    count = sup.known()
    assert count == 4 and type(count) is int

    sup.map = types.SimpleNamespace(data=np.array([-1, 0, 100, -1, 100], dtype=np.int8))
    assert sup.known() == 3


def test_fence_breach_boundary_and_outside():
    sup, _, _ = _make_supervisor(fence_margin=0.3)
    # 未设置围栏或位姿缺失不越界
    assert sup.fence_breach((10.0, 10.0, 0.0)) == ""
    sup.fence = (1.0, 2.0, 0.0, 1.5, 2.0, 1.0, 1.2)  # fwd=1.5, back=2.0, left=1.0, right=1.2; margin=0.3
    assert sup.fence_breach(None) == ""

    # 正好落在四条边界上（<= / >= 判定）：不越界
    assert sup.fence_breach((1.0 + 1.8, 2.0, 0.0)) == ""       # lx == fwd + m
    assert sup.fence_breach((1.0 - 2.3, 2.0, 0.0)) == ""       # lx == -(back + m)
    assert sup.fence_breach((1.0, 2.0 + 1.3, 0.0)) == ""       # ly == left + m
    assert sup.fence_breach((1.0, 2.0 - 1.5, 0.0)) == ""       # ly == -(right + m)

    # 越过各条边界
    assert sup.fence_breach((1.0 + 1.801, 2.0, 0.0)).startswith("forward ")
    assert sup.fence_breach((1.0 - 2.301, 2.0, 0.0)).startswith("back ")
    assert sup.fence_breach((1.0, 2.0 + 1.301, 0.0)).startswith("left ")
    assert sup.fence_breach((1.0, 2.0 - 1.501, 0.0)).startswith("right ")

    # 旋转围栏（车头朝 +y，yaw=pi/2）：世界 +y 为车前，世界 -x 为车左
    sup.fence = (0.0, 0.0, math.pi / 2, 1.0, 1.0, 0.5, 0.5)
    assert sup.fence_breach((0.0, 1.3, 0.0)) == ""
    assert sup.fence_breach((0.0, 1.31, 0.0)).startswith("forward ")
    assert sup.fence_breach((-0.8, 0.0, 0.0)) == ""
    assert sup.fence_breach((-0.81, 0.0, 0.0)).startswith("left ")
