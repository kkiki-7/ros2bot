"""前沿搜索 10 s 超时时关闭旧线程池并重建新 ThreadPoolExecutor，防止卡死线程阻塞后续轮次。"""
from concurrent.futures import ThreadPoolExecutor
import sys
from types import MethodType, SimpleNamespace
from unittest.mock import MagicMock, Mock, patch


def _install_ros_stubs():
    class _Node:
        pass

    names = [
        "rclpy", "rclpy.action", "rclpy.executors", "rclpy.node", "rclpy.qos", "rclpy.time",
        "action_msgs", "action_msgs.msg", "geometry_msgs", "geometry_msgs.msg",
        "nav_msgs", "nav_msgs.msg", "nav2_msgs", "nav2_msgs.action",
        "rcl_interfaces", "rcl_interfaces.msg", "std_msgs", "std_msgs.msg",
        "std_srvs", "std_srvs.srv", "tf2_ros",
    ]
    for name in names:
        sys.modules.setdefault(name, MagicMock(name=name))
    sys.modules["rclpy.node"].Node = _Node
    sys.modules["tf2_ros"].TransformException = type("TransformException", (Exception,), {})


try:
    import rclpy  # noqa: F401
    import nav2_msgs.action  # noqa: F401
    import tf2_ros  # noqa: F401
except ImportError:
    _install_ros_stubs()

from fishbot_autonomy.frontier_explorer import FrontierExplorer  # noqa: E402
from fishbot_autonomy.recovery import ObstaclePersistence  # noqa: E402


def _make_node():
    node = SimpleNamespace(
        enabled=True, started=0., grid=SimpleNamespace(
            info=SimpleNamespace(origin=SimpleNamespace(
                orientation=SimpleNamespace(w=1., x=0., y=0., z=0.),
                position=SimpleNamespace(x=0., y=0.)),
                width=1, height=1, resolution=.05), data=[0]),
        map_time=100., goal_started=0., goal_handle=None, pending=False,
        cancel_pending=False, cancel_started=0., blacklist=[], blacklist_times=[],
        blacklist_ttl_seconds=600., blacklist_radius=.75, candidates=[],
        min_goal_map_gain=30, goal_start_known_cells=None,
        stuck_timeout_seconds=15., stuck_radius_m=.20, stuck_ref_pose=None, stuck_ref_time=0.,
        max_empty_frontier_retries=3, empty_frontier_retry_delay=2.,
        empty_frontier_retries=0, empty_retry_until=0.,
        progress_reset_distance=.30, last_progress_pose=None,
        gate_status={'enabled': True, 'health_reason': '', 'stop_reason': ''}, gate_status_time=100.,
        awaiting_gate_enabled=False, obstacle=ObstaclePersistence(), obstacle_retry_seconds=3.,
        recovery_stage='', recovery_attempts=0, max_recovery_attempts=3, recovery_reason='',
        recovery_held_at=0., recovery_escaped=False, recovery_escape_seen=False,
        recovery_trigger_stop_reason='', escape=None,
        selection_future=None, selection_started=0., frontier_worker=Mock(),
        hold=Mock(), begin_recovery=Mock(), current_goal=None, pose=lambda: (0., 0.),
        robot_yaw=lambda: None, fence=lambda: None, open_clearance=lambda: 0.,
        get_parameter=lambda name: SimpleNamespace(value=1200. if name == 'max_run_seconds' else 45.),
        stop=Mock(), report=Mock(), get_logger=Mock(),
    )
    for m in ('_tick_recovery', '_tick_navigating', '_tick_selecting'):
        setattr(node, m, MethodType(getattr(FrontierExplorer, m), node))
    return node


def test_frontier_search_timeout_rebuilds_executor_and_clears_future():
    node = _make_node()
    old_worker = Mock()
    pending_future = Mock()
    pending_future.done.return_value = False
    node.frontier_worker = old_worker
    node.selection_future = pending_future
    node.selection_started = 100.0
    node.map_time = node.gate_status_time = 111.0
    try:
        with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=111.0):
            FrontierExplorer.tick(node)
        old_worker.shutdown.assert_called_once_with(wait=False, cancel_futures=True)
        assert isinstance(node.frontier_worker, ThreadPoolExecutor)
        assert node.frontier_worker is not old_worker
        assert node.frontier_worker._max_workers == 1
        assert node.selection_future is None
        node.stop.assert_called_once_with('frontier_search_timeout')
    finally:
        if isinstance(node.frontier_worker, ThreadPoolExecutor):
            node.frontier_worker.shutdown(wait=False)


def test_frontier_search_within_timeout_keeps_executor():
    node = _make_node()
    old_worker = Mock()
    pending_future = Mock()
    pending_future.done.return_value = False
    node.frontier_worker = old_worker
    node.selection_future = pending_future
    node.selection_started = 100.0
    node.map_time = node.gate_status_time = 109.5
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=109.5):
        FrontierExplorer.tick(node)
    old_worker.shutdown.assert_not_called()
    assert node.frontier_worker is old_worker
    assert node.selection_future is pending_future
    node.stop.assert_not_called()
