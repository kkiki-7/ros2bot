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
