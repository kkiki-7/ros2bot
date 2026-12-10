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


def first_watchdog_fault(pose, command, seconds, start=0.):
    watchdog = MotionWatchdog()
    for i in range(round(seconds / .05) + 1):
        elapsed = i * .05
        vx, wz = command(elapsed)
        if watchdog.update(start + elapsed, pose(elapsed), vx, wz):
            return elapsed
    return None


def test_linear_stall_is_not_hidden_by_earlier_progress():
    for stopped_at in (1., 3., 5., 7.):
        fault = first_watchdog_fault(
            lambda t: (.15 * min(t, stopped_at), 0., 0.),
            lambda t: (.15, 0.), stopped_at + 4.2)
        assert fault is not None, stopped_at
        assert stopped_at + 3.8 <= fault <= stopped_at + 4.1, (stopped_at, fault)


def test_angular_stall_is_not_hidden_by_earlier_progress():
    fault = first_watchdog_fault(
        lambda t: (0., 0., .25 * min(t, 5.)),
        lambda t: (0., .25), 9.2)
    assert fault is not None and 8.8 <= fault <= 9.1, fault


def test_new_turn_requires_its_own_observation_window():
    fault = first_watchdog_fault(
        lambda t: (.15 * min(t, 3.), 0., 0.),
        lambda t: (.15, 0.) if t < 3. else (0., .25), 7.2)
    assert fault is not None and 7. <= fault <= 7.1, fault


def test_new_linear_motion_requires_its_own_observation_window():
    fault = first_watchdog_fault(
        lambda t: (0., 0., .25 * min(t, 3.)),
        lambda t: (0., .25) if t < 3. else (.15, 0.), 7.2)
    assert fault is not None and 7. <= fault <= 7.1, fault


def test_subthreshold_turn_does_not_borrow_linear_monitoring():
    assert first_watchdog_fault(lambda t: (.15 * t, 0., 0.),
                                lambda t: (.15, .07), 20.) is None


def test_subthreshold_translation_does_not_borrow_turn_monitoring():
    assert first_watchdog_fault(lambda t: (0., 0., .25 * t),
                                lambda t: (.025, .25), 20.) is None


def test_moving_axis_does_not_mask_a_stalled_other_axis():
    assert first_watchdog_fault(lambda t: (.15 * t, 0., 0.),
                                lambda t: (.15, .25), 4.2) is not None
    assert first_watchdog_fault(lambda t: (0., 0., .25 * t),
                                lambda t: (.15, .25), 4.2) is not None


def test_alternating_turn_requests_do_not_reset_stall_evidence():
    fault = first_watchdog_fault(
        lambda t: (0., 0., 0.),
        lambda t: (0., .25 if int(t / .5) % 2 == 0 else -.25), 4.2)
    assert fault is not None and 4. <= fault <= 4.1, fault


def test_normal_curved_motion_survives_multiple_windows_and_yaw_wraps():
    assert first_watchdog_fault(
        lambda t: (.6 * math.sin(.25 * t), .6 * (1. - math.cos(.25 * t)),
                   math.atan2(math.sin(.25 * t), math.cos(.25 * t))),
        lambda t: (.15, .25), 60.) is None


def test_normal_alternating_turns_are_not_stalls():
    assert first_watchdog_fault(
        lambda t: (0., 0., .25 * (t % 4. if t % 4. < 2. else 4. - t % 4.)),
        lambda t: (0., .25 if t % 4. < 2. else -.25), 20.) is None


def test_stop_and_resume_require_a_new_full_window():
    fault = first_watchdog_fault(
        lambda t: (0., 0., 0.),
        lambda t: (.15, 0.) if t < 3. or t >= 4. else (0., 0.), 8.2)
    assert fault is not None and 8. <= fault <= 8.1, fault


def test_nonfinite_input_and_time_discontinuity_discard_partial_evidence():
    for invalid_time, invalid_pose in ((3.6, (math.nan, 0., 0.)),
                                       (math.nan, (0., 0., 0.)),
                                       (math.inf, (0., 0., 0.)),
                                       (2., (0., 0., 0.)),
                                       (6., (0., 0., 0.))):
        watchdog = MotionWatchdog()
        for i in range(71):
            assert not watchdog.update(i * .05, (0., 0., 0.), .15, 0.)
        assert not watchdog.update(invalid_time, invalid_pose, .15, 0.)
        for i in range(80):
            assert not watchdog.update(10. + i * .05, (0., 0., 0.), .15, 0.)
        assert any(watchdog.update(14. + i * .05, (0., 0., 0.), .15, 0.)
                   for i in range(4))


def test_stall_timing_is_independent_of_monotonic_clock_origin():
    fault = first_watchdog_fault(
        lambda t: (.15 * min(t, 5.), 0., 0.),
        lambda t: (.15, 0.), 9.2, start=100000.)
    assert fault is not None and 8.8 <= fault <= 9.1, fault
