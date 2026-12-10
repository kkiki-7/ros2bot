import math

from fishbot_autonomy.safety import obstacle_reason, scan_points


def test_front_obstacle_and_reverse_stop():
    clear = [(1.0, float(y)/100) for y in range(-10,11)]
    assert not obstacle_reason(clear,0.07,0)
    assert obstacle_reason(clear+[(.20,0)],.07,0) == "obstacle_in_front_envelope"
    assert obstacle_reason(clear,-.07,0) == "reverse_disabled"


def test_swept_turn_envelope_and_missing_returns():
    assert obstacle_reason([(-.1,.1)],0,.25) == "obstacle_in_turn_envelope"
    assert obstacle_reason([],0.07,0) == "insufficient_front_returns"


def test_laser_offset_and_invalid_ranges():
    points = scan_points([.3,math.inf,math.nan],0,.1,.08,8,(-.09,0,0))
    assert len(points) == 1
    assert abs(points[0][0]-.21) < 1e-6
    assert obstacle_reason(points,.07,0) == "obstacle_in_front_envelope"


def test_braking_to_zero_still_checks_forward_motion():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    # Nav2 has requested zero, but the gate is still decelerating from 0.12 m/s.
    assert obstacle_reason(clear + [(.24, 0)], 0, 0, .12, 0) == "obstacle_in_front_envelope"


def test_braking_envelope_covers_requested_015_mps_limit():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    assert obstacle_reason(clear + [(.30, 0)], 0, 0, .15, 0) == "obstacle_in_front_envelope"


def test_switching_to_rotation_still_checks_forward_motion():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    # The point is outside the turn circle but inside the forward stopping area.
    assert obstacle_reason(clear + [(.26, 0)], 0, .30, .12, 0) == "obstacle_in_front_envelope"


def test_braking_rotation_keeps_turn_envelope():
    assert obstacle_reason([(0, .20)], 0, 0, 0, .25) == "obstacle_in_turn_envelope"
    assert obstacle_reason([(0, .20)], 0, 0, 0, -.25) == "obstacle_in_turn_envelope"


def test_stationary_output_needs_no_swept_envelope():
    assert obstacle_reason([(0, .20)], 0, 0, 0, 0) == ""
