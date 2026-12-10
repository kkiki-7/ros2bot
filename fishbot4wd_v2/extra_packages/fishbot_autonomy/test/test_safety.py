import math

from fishbot_autonomy.safety import escape_direction, obstacle_reason, rear_obstacle_reason, scan_points


def test_front_obstacle_and_reverse_stop():
    clear = [(1.0, float(y)/100) for y in range(-10,11)]
    assert not obstacle_reason(clear,0.07,0)
    assert obstacle_reason(clear+[(.20,0),(.20,.02)],.07,0) == "obstacle_in_front_envelope"
    assert obstacle_reason(clear,-.07,0) == "reverse_disabled"


def test_swept_turn_envelope_and_missing_returns():
    assert obstacle_reason([(-.1,.1),(-.1,.12)],0,.25) == "obstacle_in_turn_envelope"
    assert obstacle_reason([],0.07,0) == "insufficient_front_returns"


def test_laser_offset_and_invalid_ranges():
    points = scan_points([.3,.3,math.inf,math.nan],0,.1,.08,8,(-.09,0,0))
    assert len(points) == 2
    assert abs(points[0][0]-.21) < 1e-6
    assert obstacle_reason(points,.07,0) == "obstacle_in_front_envelope"


def test_braking_to_zero_still_checks_forward_motion():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    # Nav2 has requested zero, but the gate is still decelerating from 0.12 m/s.
    assert obstacle_reason(clear + [(.24, 0), (.24, .02)], 0, 0, .12, 0) == "obstacle_in_front_envelope"


def test_braking_envelope_covers_requested_015_mps_limit():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    assert obstacle_reason(clear + [(.30, 0), (.30, .02)], 0, 0, .15, 0) == "obstacle_in_front_envelope"


def test_braking_envelope_expands_for_025_mps_limit():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    # An obstacle beyond the 0.15 m/s envelope must stop the 0.25 m/s case,
    # including deceleration after the controller has requested zero.
    obstacle = clear + [(.34, 0), (.34, .02)]
    assert not obstacle_reason(obstacle, .15, 0)
    assert obstacle_reason(obstacle, .25, 0) == "obstacle_in_front_envelope"
    assert obstacle_reason(obstacle, 0, 0, .25, 0) == "obstacle_in_front_envelope"


def test_switching_to_rotation_still_checks_forward_motion():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    # The point is outside the turn circle but inside the forward stopping area.
    assert obstacle_reason(clear + [(.26, 0), (.26, .02)], 0, .30, .12, 0) == "obstacle_in_front_envelope"


def test_braking_rotation_keeps_turn_envelope():
    assert obstacle_reason([(0, .20), (.02, .20)], 0, 0, 0, .25) == "obstacle_in_turn_envelope"
    assert obstacle_reason([(0, .20), (.02, .20)], 0, 0, 0, -.25) == "obstacle_in_turn_envelope"


def test_stationary_output_needs_no_swept_envelope():
    assert obstacle_reason([(0, .20), (.02, .20)], 0, 0, 0, 0) == ""


def test_single_stray_ray_does_not_trigger_envelope_stop():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    assert obstacle_reason(clear + [(.20, 0)], 0.07, 0) == ""
    assert obstacle_reason([(-.1, .1)], 0, 0.25) == ""


def test_chassis_self_occlusion_points_are_ignored():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    chassis_pts = [(-0.14, 0.05), (-0.14, -0.05), (0.10, 0.09), (0.0, -0.09)]
    assert obstacle_reason(clear + chassis_pts, 0.12, 0.35) == ""


def test_two_external_points_still_trigger_immediate_stop():
    clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    assert obstacle_reason(clear + [(0.22, 0.01), (0.22, -0.01)], 0.12, 0.0) == "obstacle_in_front_envelope"
    assert obstacle_reason(clear + [(0.0, 0.18), (0.02, 0.18)], 0.0, 0.35) == "obstacle_in_turn_envelope"


def test_rear_obstacle_reason_and_escape_direction_prefers_reverse():
    front_clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    rear_clear = [(-1.0, float(y)/100) for y in range(-10, 11)]
    side_block = [(0.04, -0.225), (0.05, -0.221)]
    pts = front_clear + rear_clear + side_block
    assert obstacle_reason(pts, 0.0, 0.35) == "obstacle_in_turn_envelope"
    assert rear_obstacle_reason(pts, 0.08) == ""
    assert escape_direction(pts, 0.08) == -1


def test_escape_direction_falls_back_to_forward_or_blocks_when_surrounded():
    front_clear = [(1.0, float(y)/100) for y in range(-10, 11)]
    rear_clear = [(-1.0, float(y)/100) for y in range(-10, 11)]
    rear_block = [(-0.22, 0.01), (-0.22, -0.01)]
    front_block = [(0.22, 0.01), (0.22, -0.01)]
    assert rear_obstacle_reason(front_clear + rear_clear + rear_block, 0.08) == "obstacle_in_rear_envelope"
    assert escape_direction(front_clear + rear_clear + rear_block, 0.08) == 1
    assert escape_direction(front_clear + rear_clear + rear_block + front_block, 0.08) == 0


def test_rear_envelope_ignores_single_ray_and_chassis_points():
    rear_clear = [(-1.0, float(y)/100) for y in range(-10, 11)]
    chassis = [(-0.14, 0.05), (0.10, -0.08)]
    single_stray = [(-0.22, 0.0)]
    assert rear_obstacle_reason(rear_clear + chassis + single_stray, 0.08) == ""
