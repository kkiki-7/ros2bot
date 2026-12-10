import math

from fishbot_autonomy.recovery import MotionWatchdog, ObstaclePersistence, prefer_other_direction


def obstacle(reason="obstacle_in_front_envelope", **overrides):
    return dict(enabled=True, health_reason="", stop_reason=reason, **overrides)


def test_continuous_obstacle_requires_fresh_healthy_samples():
    monitor = ObstaclePersistence()
    for t in range(4):
        monitor.update(float(t), obstacle())
    assert monitor.ready(3.1, 3.0)
    assert not monitor.ready(5.0, 3.0)
    monitor.update(5.0, obstacle())
    assert not monitor.ready(5.0, 3.0)
    monitor.update(6.0, obstacle("command_stale"))
    assert not monitor.ready(9.0, 3.0)


def test_scan_fault_or_disabled_is_never_an_obstacle_retry():
    for change in ({"enabled": False}, {"health_reason": "scan_stale"},
                   {"stop_reason": "motion_stall_suspected"}):
        monitor = ObstaclePersistence()
        for t in range(5):
            status = obstacle()
            status.update(change)
            monitor.update(float(t), status)
        assert not monitor.ready(4., 3.)


def test_prefers_opposite_bearing_over_nearby_blocked_direction():
    candidates = [{"x": 2., "y": .1}, {"x": -1., "y": 0.}, {"x": 0., "y": 1.}]
    ordered = prefer_other_direction(candidates, (0., 0.), {"x": 1., "y": 0.})
    assert ordered[0] == candidates[1]
    assert ordered[-1] == candidates[0]
    assert candidates[0]["x"] == 2.  # Does not mutate the original ranking.


def run_watchdog(pose, vx=.15, wz=0.):
    watchdog = MotionWatchdog()
    result = ""
    for i in range(85):
        t = i*.05
        result = watchdog.update(t, pose(t), vx, wz) or result
    return result


def test_fixed_encoders_with_linear_command_latch_suspicion():
    assert run_watchdog(lambda t: (0., 0., 0.)) == "motion_stall_suspected"


def test_fixed_yaw_with_turn_command_latches_suspicion():
    assert run_watchdog(lambda t: (0., 0., 0.), vx=0., wz=.25) == "motion_stall_suspected"


def test_actual_encoder_motion_and_yaw_wrap_do_not_trip():
    assert run_watchdog(lambda t: (.15*t, 0., 0.)) == ""
    assert run_watchdog(lambda t: (0., 0., math.atan2(math.sin(3.+.25*t),
                                                    math.cos(3.+.25*t))), vx=0., wz=.25) == ""


def test_slow_or_stopped_commands_do_not_claim_contact():
    assert run_watchdog(lambda t: (0., 0., 0.), vx=0., wz=0.) == ""
    assert run_watchdog(lambda t: (0., 0., 0.), vx=.02, wz=0.) == ""
    # Slip reports encoder movement even during physical contact: not detectable.
    assert run_watchdog(lambda t: (.15*t, 0., 0.)) == ""


def test_telemetry_gap_and_invalid_pose_reset_stall_window():
    watchdog = MotionWatchdog()
    for i in range(60):
        assert not watchdog.update(i*.05, (0., 0., 0.), .15, 0.)
    assert not watchdog.update(5., (0., 0., 0.), .15, 0.)
    assert not watchdog.update(5.05, (math.nan, 0., 0.), .15, 0.)
    assert not watchdog.update(5.10, (0., 0., 0.), .15, 0.)
