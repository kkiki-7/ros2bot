"""Recovery must hold, await the terminal action result, then release once."""
from types import MethodType, SimpleNamespace
from unittest.mock import Mock, patch

from fishbot_autonomy.frontier_explorer import FrontierExplorer
from fishbot_autonomy.recovery import ObstaclePersistence


def fixture():
    node = SimpleNamespace(
        enabled=True, recovery_stage='', recovery_generation=0,
        recovery_attempts=0, max_recovery_attempts=3, recovery_started=0.,
        recovery_reason='', obstacle=ObstaclePersistence(), hold=Mock(),
        goal_handle=Mock(), cancel_pending=False, cancel_started=0.,
        pending=False, current_goal={'x': 1., 'y': 0., 'yaw': 0.},
        blacklist=[], report=Mock(), stop=Mock(), send_current_goal=Mock(),
        get_logger=Mock(),
    )
    node.recovery_held = MethodType(FrontierExplorer.recovery_held, node)
    node.recovery_released = MethodType(FrontierExplorer.recovery_released, node)
    node.begin_recovery = MethodType(FrontierExplorer.begin_recovery, node)
    return node


def response(success=True):
    future = Mock()
    future.result.return_value.success = success
    return future


def test_pause_ack_precedes_cancel_and_terminal_result_precedes_reselect():
    node = fixture()
    handle = node.goal_handle
    node.begin_recovery('obstacle_persistent')
    assert node.recovery_attempts == 1 and node.recovery_stage == 'holding'
    assert node.hold.call_async.call_args.args[0].data is True
    handle.cancel_goal_async.assert_not_called()
    callback = node.hold.call_async.return_value.add_done_callback.call_args.args[0]
    callback(response())
    assert node.recovery_stage == 'cancelling' and node.cancel_pending
    handle.cancel_goal_async.assert_called_once()
    node.send_current_goal.assert_not_called()
    result = Mock()
    result.result.return_value.status = 5
    FrontierExplorer.goal_finished(node, result)
    assert node.recovery_stage == 'selecting' and node.goal_handle is None
    assert node.blacklist == [(1., 0.)]
    node.send_current_goal.assert_not_called()


def test_no_new_goal_until_release_ack_and_failures_stop():
    node = fixture()
    node.recovery_stage = 'releasing'
    node.recovery_released(response(False), 0)
    node.stop.assert_called_once_with('recovery_release_refused')
    node.send_current_goal.assert_not_called()
    node.stop.reset_mock()
    node.recovery_released(response(), 0)
    node.send_current_goal.assert_called_once()


def test_retry_budget_and_unavailable_hold_never_send_motion():
    node = fixture()
    node.recovery_attempts = 3
    node.begin_recovery('obstacle_persistent')
    node.stop.assert_called_once_with('recovery_attempts_exhausted')
    node.hold.call_async.assert_not_called()
    node = fixture()
    node.hold.service_is_ready.return_value = False
    node.begin_recovery('navigation_failed')
    node.stop.assert_called_once_with('recovery_hold_unavailable')
    node.hold.call_async.assert_not_called()


def test_late_callbacks_after_user_stop_do_not_cancel_or_restart():
    node = fixture()
    node.begin_recovery('goal_timeout')
    callback = node.hold.call_async.return_value.add_done_callback.call_args.args[0]
    node.enabled = False
    callback(response())
    node.goal_handle.cancel_goal_async.assert_not_called()
    node.recovery_stage = 'releasing'
    node.recovery_released(response(), node.recovery_generation)
    node.send_current_goal.assert_not_called()


def test_old_generation_callbacks_cannot_advance_new_recovery():
    node = fixture()
    node.recovery_stage = 'holding'
    node.recovery_generation = 2
    node.recovery_held(response(), 1)
    node.goal_handle.cancel_goal_async.assert_not_called()
    node.recovery_stage = 'releasing'
    node.recovery_released(response(), 1)
    node.send_current_goal.assert_not_called()


def test_hold_refusal_and_transport_exception_stop():
    node = fixture()
    node.recovery_stage = 'holding'
    node.recovery_held(response(False), 0)
    node.stop.assert_called_once_with('recovery_hold_refused')
    node = fixture()
    node.recovery_stage = 'holding'
    failed = Mock()
    failed.result.side_effect = RuntimeError('lost service')
    node.recovery_held(failed, 0)
    node.stop.assert_called_once_with('recovery_hold_error')


def test_terminal_abort_during_hold_waits_for_ack_before_selecting():
    node = fixture()
    node.begin_recovery('obstacle_persistent')
    callback = node.hold.call_async.return_value.add_done_callback.call_args.args[0]
    handle = node.goal_handle
    result = Mock()
    result.result.return_value.status = 6
    FrontierExplorer.goal_finished(node, result)
    assert node.recovery_stage == 'holding'
    callback(response())
    assert node.recovery_stage == 'selecting'
    handle.cancel_goal_async.assert_not_called()


def test_goal_succeeded_resets_recovery_attempts():
    node = fixture()
    node.recovery_attempts = 5
    result = Mock()
    result.result.return_value.status = 4  # GoalStatus.STATUS_SUCCEEDED
    FrontierExplorer.goal_finished(node, result)
    assert node.recovery_attempts == 0


def test_progress_displacement_resets_recovery_attempts():
    node = fixture()
    node.started = 0.0
    node.grid = SimpleNamespace(
        info=SimpleNamespace(
            origin=SimpleNamespace(
                orientation=SimpleNamespace(w=1., x=0., y=0., z=0.),
                position=SimpleNamespace(x=0., y=0.)),
            width=1, height=1, resolution=.05),
        data=[0])
    node.map_time = 100.0
    node.goal_started = 95.0
    node.gate_status = {'enabled': True, 'health_reason': '', 'stop_reason': ''}
    node.gate_status_time = 100.0
    node.awaiting_gate_enabled = False
    node.obstacle_retry_seconds = 3.0
    node.recovery_attempts = 4
    node.last_progress_pose = (0.0, 0.0)
    node.progress_reset_distance = 0.30
    node.pose = lambda: (0.35, 0.0)
    node.get_parameter = lambda name: SimpleNamespace(value=1200.0 if name == 'max_run_seconds' else 45.0)
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.0):
        FrontierExplorer.tick(node)
    assert node.recovery_attempts == 0
    assert node.last_progress_pose == (0.35, 0.0)


def test_blacklist_ttl_expires_after_90_seconds():
    from fishbot_autonomy.frontier_explorer import _add_blacklist_entry, _prune_blacklist_entries
    node = fixture()
    node.blacklist_times = []
    node.blacklist_ttl_seconds = 90.0
    _add_blacklist_entry(node, 1.0, 0.0, now=10.0)
    _add_blacklist_entry(node, 2.0, 0.0, now=50.0)
    _prune_blacklist_entries(node, now=105.0)
    assert node.blacklist == [(2.0, 0.0)]
    assert node.blacklist_times == [50.0]


def test_empty_frontiers_clears_blacklist_and_retries_3_times_before_stopping():
    node = fixture()
    node.started = 0.0
    node.grid = SimpleNamespace(
        info=SimpleNamespace(
            origin=SimpleNamespace(
                orientation=SimpleNamespace(w=1., x=0., y=0., z=0.),
                position=SimpleNamespace(x=0., y=0.)),
            width=1, height=1, resolution=.05),
        data=[0])
    node.map_time = 100.0
    node.goal_handle = None
    node.gate_status = {'enabled': True, 'health_reason': '', 'stop_reason': ''}
    node.gate_status_time = 100.0
    node.awaiting_gate_enabled = False
    node.pose = lambda: (0.0, 0.0)
    node.get_parameter = lambda name: SimpleNamespace(value=1200.0 if name == 'max_run_seconds' else 45.0)
    node.blacklist = [(1.0, 0.0)]
    node.blacklist_times = [90.0]
    node.empty_frontier_retries = 0
    node.max_empty_frontier_retries = 3
    node.empty_frontier_retry_delay = 2.0
    node.empty_retry_until = 0.0

    for idx in range(3):
        future = Mock()
        future.done.return_value = True
        future.result.return_value = []
        node.selection_future = future
        now = 100.0 + idx * 3.0
        node.map_time = now
        node.gate_status_time = now
        with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=now):
            FrontierExplorer.tick(node)
        node.stop.assert_not_called()
        assert node.empty_frontier_retries == idx + 1
        assert node.blacklist == []

    future = Mock()
    future.done.return_value = True
    future.result.return_value = []
    node.selection_future = future
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=109.0):
        node.map_time = 109.0
        node.gate_status_time = 109.0
        FrontierExplorer.tick(node)
    node.stop.assert_called_once_with('no_reachable_frontiers')


def test_turn_envelope_recovery_triggers_escape_before_selecting():
    node = fixture()
    node.started = 0.0
    node.grid = SimpleNamespace(
        info=SimpleNamespace(
            origin=SimpleNamespace(
                orientation=SimpleNamespace(w=1., x=0., y=0., z=0.),
                position=SimpleNamespace(x=0., y=0.)),
            width=1, height=1, resolution=.05),
        data=[0])
    node.map_time = 100.0
    node.goal_handle = None
    node.obstacle_retry_seconds = 3.0
    node.gate_status = {'enabled': True, 'health_reason': '', 'stop_reason': 'obstacle_in_turn_envelope', 'escaping': False}
    node.gate_status_time = 100.0
    node.awaiting_gate_enabled = False
    node.pose = lambda: (0.0, 0.0)
    node.get_parameter = lambda name: SimpleNamespace(value=1200.0 if name == 'max_run_seconds' else 45.0)
    node.recovery_reason = 'obstacle_persistent'
    node.recovery_stage = 'selecting'
    node.recovery_escaped = False
    node.recovery_escape_seen = False
    node.recovery_trigger_stop_reason = 'obstacle_in_turn_envelope'
    node.escape = Mock()
    node.escape.service_is_ready.return_value = True
    node.recovery_escape_started = MethodType(FrontierExplorer.recovery_escape_started, node)

    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.0):
        FrontierExplorer.tick(node)
    assert node.recovery_stage == 'escape_requesting'
    node.escape.call_async.assert_called_once()
    cb = node.escape.call_async.return_value.add_done_callback.call_args.args[0]
    cb(response(True))
    assert node.recovery_stage == 'escaping'
    node.gate_status['escaping'] = True
    node.map_time = 100.5
    node.gate_status_time = 100.5
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.5):
        FrontierExplorer.tick(node)
    assert node.recovery_escape_seen
    node.gate_status['escaping'] = False
    node.map_time = 101.0
    node.gate_status_time = 101.0
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=101.0):
        FrontierExplorer.tick(node)
    assert node.recovery_stage == 'selecting' and node.recovery_escaped
