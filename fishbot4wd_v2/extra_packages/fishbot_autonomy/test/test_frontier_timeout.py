"""Timeouts cancel one goal before exploring another, without releasing a gate."""
from types import MethodType, SimpleNamespace
from unittest.mock import Mock, patch
from tf2_ros import TransformException

from fishbot_autonomy.frontier_explorer import FrontierExplorer
from fishbot_autonomy.recovery import ObstaclePersistence


def explorer_fixture():
    handle = Mock()
    node = SimpleNamespace(
        enabled=True, started=0., grid=SimpleNamespace(
            info=SimpleNamespace(origin=SimpleNamespace(
                orientation=SimpleNamespace(w=1., x=0., y=0., z=0.),
                position=SimpleNamespace(x=0., y=0.)),
                width=1, height=1, resolution=.05), data=[0]),
        map_time=100., goal_started=0., goal_handle=handle, pending=False,
        cancel_pending=False, cancel_started=0., blacklist=[], blacklist_times=[], blacklist_ttl_seconds=600.,
        blacklist_radius=.75, candidates=[], min_goal_map_gain=30, goal_start_known_cells=None,
        stuck_timeout_seconds=15., stuck_radius_m=.20, stuck_ref_pose=None, stuck_ref_time=0.,
        max_empty_frontier_retries=3, empty_frontier_retry_delay=2., empty_frontier_retries=0, empty_retry_until=0.,
        progress_reset_distance=.30, last_progress_pose=None, recovery_held_at=0., recovery_escaped=False,
        recovery_escape_seen=False, recovery_trigger_stop_reason='', escape=None,
        gate_status={'enabled': True, 'health_reason': '', 'stop_reason': ''}, gate_status_time=100.,
        awaiting_gate_enabled=False, obstacle=ObstaclePersistence(), obstacle_retry_seconds=3.,
        recovery_stage='', recovery_attempts=0, max_recovery_attempts=3, recovery_reason='',
        selection_future=None, selection_started=0., frontier_worker=Mock(), hold=Mock(), begin_recovery=Mock(),
        current_goal={'x': 1., 'y': 0.}, pose=lambda: (0., 0.), robot_yaw=lambda: None,
        fence=lambda: None, open_clearance=lambda: 0., stop=Mock(), report=Mock(),
        get_parameter=lambda name: SimpleNamespace(value=1200. if name == 'max_run_seconds' else 45.))
    for m in ('_tick_recovery', '_tick_navigating', '_tick_selecting'):
        setattr(node, m, MethodType(getattr(FrontierExplorer, m), node))
    return node, handle


def test_goal_timeout_requests_a_hold_before_cancel():
    node, handle = explorer_fixture()
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.), \
            patch('fishbot_autonomy.frontier_explorer.find_frontiers', return_value=[{'x': 2.}]):
        FrontierExplorer.tick(node)
    node.begin_recovery.assert_called_once_with('goal_timeout')
    handle.cancel_goal_async.assert_not_called()
    node.stop.assert_not_called()
    assert node.enabled and node.goal_handle is handle
    node.recovery_stage = 'cancelling'
    node.cancel_pending = True
    future = Mock()
    future.result.return_value.status = 5  # cancelled
    FrontierExplorer.goal_finished(node, future)
    assert node.enabled and node.goal_handle is None and not node.cancel_pending
    assert node.blacklist == [(1., 0.)]
    assert node.recovery_stage == 'selecting'


def test_unconfirmed_cancel_stops_the_run():
    node, _ = explorer_fixture()
    node.cancel_pending = True
    node.cancel_started = 90.
    node.recovery_stage = 'cancelling'
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.), \
            patch('fishbot_autonomy.frontier_explorer.find_frontiers', return_value=[]):
        FrontierExplorer.tick(node)
    node.stop.assert_called_once_with('goal_cancel_timeout')


def test_overall_run_limit_takes_priority_over_goal_retry():
    node, handle = explorer_fixture()
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=1201.):
        FrontierExplorer.tick(node)
    node.stop.assert_called_once_with('time_budget_finished')
    handle.cancel_goal_async.assert_not_called()


def test_active_goal_leaves_executor_free_for_tf_and_action_updates():
    node, handle = explorer_fixture()
    node.goal_started = 90.
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.), \
            patch('fishbot_autonomy.frontier_explorer.find_frontiers') as find:
        FrontierExplorer.tick(node)
    find.assert_not_called()
    node.stop.assert_not_called()
    handle.cancel_goal_async.assert_not_called()


def test_active_goal_still_stops_when_map_transform_is_missing():
    node, _ = explorer_fixture()
    node.pose = Mock(side_effect=TransformException('missing transform'))
    node.get_logger = Mock()
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.), \
            patch('fishbot_autonomy.frontier_explorer.find_frontiers') as find:
        FrontierExplorer.tick(node)
    node.stop.assert_called_once_with('map_tf_missing')
    find.assert_not_called()


def test_start_waits_for_new_gate_status_instead_of_using_old_disabled_fault():
    node, handle = explorer_fixture()
    node.awaiting_gate_enabled = True
    node.started = 99.
    node.gate_status = {'enabled': False, 'fault_reason': 'motion_stall_suspected'}
    node.gate_status_time = 99.
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.):
        FrontierExplorer.tick(node)
    node.stop.assert_not_called()
    handle.cancel_goal_async.assert_not_called()


def test_slow_frontier_search_runs_off_executor_and_returns_candidate():
    node, _ = explorer_fixture()
    node.goal_handle = None
    node.current_goal = None
    future = Mock()
    future.done.return_value = False
    node.frontier_worker.submit.return_value = future
    node.send_current_goal = Mock()
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.):
        FrontierExplorer.tick(node)
    node.frontier_worker.submit.assert_called_once()
    node.report.assert_called_once_with('selecting_frontiers')
    node.stop.assert_not_called()
    node.gate_status_time = 100.
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=102.):
        FrontierExplorer.tick(node)
    node.stop.assert_not_called()
    node.send_current_goal.assert_not_called()
    future.done.return_value = True
    future.result.return_value = [{'x': 2., 'y': 0., 'yaw': 0.}]
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=102.5):
        FrontierExplorer.tick(node)
    assert node.current_goal['x'] == 2.
    node.send_current_goal.assert_called_once()
