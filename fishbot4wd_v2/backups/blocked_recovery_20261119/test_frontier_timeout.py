"""Timeouts cancel one goal before exploring another, without releasing a gate."""
from types import SimpleNamespace
from unittest.mock import Mock, patch
from tf2_ros import TransformException

from fishbot_autonomy.frontier_explorer import FrontierExplorer


def explorer_fixture():
    handle = Mock()
    node = SimpleNamespace(
        enabled=True, started=0., grid=SimpleNamespace(
            info=SimpleNamespace(origin=SimpleNamespace(
                orientation=SimpleNamespace(w=1., x=0., y=0., z=0.),
                position=SimpleNamespace(x=0., y=0.)),
                width=1, height=1, resolution=.05), data=[0]),
        map_time=100., goal_started=0., goal_handle=handle, pending=False,
        cancel_pending=False, cancel_started=0., blacklist=[], candidates=[],
        current_goal={'x': 1., 'y': 0.}, pose=lambda: (0., 0.),
        get_parameter=lambda name: SimpleNamespace(value=1200. if name == 'max_run_seconds' else 45.),
        stop=Mock(), report=Mock())
    return node, handle


def test_goal_timeout_waits_for_cancel_result():
    node, handle = explorer_fixture()
    with patch('fishbot_autonomy.frontier_explorer.time.monotonic', return_value=100.), \
            patch('fishbot_autonomy.frontier_explorer.find_frontiers', return_value=[{'x': 2.}]):
        FrontierExplorer.tick(node)
        FrontierExplorer.tick(node)
    handle.cancel_goal_async.assert_called_once()
    node.stop.assert_not_called()
    assert node.enabled and node.goal_handle is handle and node.cancel_pending
    node.report.assert_called_once_with('goal_timeout_cancelling')
    future = Mock()
    future.result.return_value.status = 5  # cancelled
    FrontierExplorer.goal_finished(node, future)
    assert node.enabled and node.goal_handle is None and not node.cancel_pending
    assert node.blacklist == [(1., 0.)]


def test_unconfirmed_cancel_stops_the_run():
    node, _ = explorer_fixture()
    node.cancel_pending = True
    node.cancel_started = 90.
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
