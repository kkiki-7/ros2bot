"""探索器单元测试共享假节点构造器（不创建 ROS 2 Node / DDS 参与者）。"""
from types import MethodType, SimpleNamespace
from unittest.mock import Mock

from fishbot_autonomy.frontier_explorer import FrontierExplorer
from fishbot_autonomy.recovery import ObstaclePersistence

_DEFAULT_METHODS = (
    'recovery_held', 'recovery_released', 'begin_recovery',
    '_tick_recovery', '_tick_navigating', '_tick_selecting',
)


def make_fake_explorer(**overrides):
    attrs = dict(
        enabled=True, started=0., recovery_stage='', recovery_generation=0,
        recovery_attempts=0, max_recovery_attempts=3, recovery_started=0.,
        recovery_reason='', recovery_held_at=0., recovery_escaped=False,
        recovery_escape_seen=False, recovery_trigger_stop_reason='',
        obstacle=ObstaclePersistence(), obstacle_retry_seconds=3.,
        hold=Mock(), escape=None, grid=None, map_time=0.,
        gate_status=None, gate_status_time=0., awaiting_gate_enabled=False,
        goal_started=0., goal_handle=Mock(), cancel_pending=False, cancel_started=0.,
        pending=False, current_goal={'x': 1., 'y': 0., 'yaw': 0.}, candidates=[],
        blacklist=[], blacklist_times=[], blacklist_ttl_seconds=600., blacklist_radius=.75,
        min_goal_map_gain=30, goal_start_known_cells=None,
        stuck_timeout_seconds=15., stuck_radius_m=.20, stuck_ref_pose=None, stuck_ref_time=0.,
        max_empty_frontier_retries=3, empty_frontier_retry_delay=2.,
        empty_frontier_retries=0, empty_retry_until=0.,
        progress_reset_distance=.30, last_progress_pose=None,
        selection_future=None, selection_started=0., frontier_worker=Mock(),
        robot_yaw=lambda: None, fence=lambda: None, open_clearance=lambda: 0.,
        report=Mock(), stop=Mock(), send_current_goal=Mock(), get_logger=Mock(),
    )
    attrs.update(overrides)
    node = SimpleNamespace(**attrs)
    for m in _DEFAULT_METHODS:
        if m not in overrides:
            setattr(node, m, MethodType(getattr(FrontierExplorer, m), node))
    return node
