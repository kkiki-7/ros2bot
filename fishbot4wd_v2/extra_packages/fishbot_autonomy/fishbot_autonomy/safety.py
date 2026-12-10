"""Pure geometry for the autonomous velocity gate (metres and radians)."""
import math


def _external_points(points):
    """过滤掉底盘自身遮挡区内的点（底盘 0.280 m x 0.185 m，含 5 mm 线缆/支架余量）。"""
    return [(x, y) for x, y in points if not (abs(x) <= 0.145 and abs(y) <= 0.095)]


def obstacle_reason(points, vx, wz, previous_vx=0.0, previous_wz=0.0):
    if vx < -0.001:
        return "reverse_disabled"
    external = _external_points(points)
    # Acceleration limiting can keep the previous motion active after Nav2
    # requests zero or a new direction. Check both motions before smoothing.
    vx = max(vx, previous_vx)
    if max(abs(wz), abs(previous_wz)) > 0.01:
        # Swept circle encloses the 28 x 18.5 cm chassis with margin; require >= 2 external returns.
        if sum(math.hypot(x, y) < 0.235 for x, y in external) >= 2:
            return "obstacle_in_turn_envelope"
    if vx > 0.001:
        stopping_x = 0.14 + 0.09 + vx * 0.5
        if sum(-0.14 <= x <= stopping_x and abs(y) < 0.165 for x, y in external) >= 2:
            return "obstacle_in_front_envelope"
        # Missing returns may represent glass, occlusion, or insufficient data.
        if sum(x > 0.14 and abs(math.atan2(y, x)) < math.pi/4 for x, y in external) < 5:
            return "insufficient_front_returns"
    return ""


def rear_obstacle_reason(points, speed, previous_speed=0.0):
    """受控倒车脱困专用后向激光安全包络判定。"""
    external = _external_points(points)
    back_speed = max(abs(speed), abs(previous_speed))
    stopping_back_x = 0.14 + 0.09 + back_speed * 0.5
    if sum(-stopping_back_x <= x <= 0.14 and abs(y) < 0.165 for x, y in external) >= 2:
        return "obstacle_in_rear_envelope"
    if sum(x < -0.14 and abs(math.atan2(y, -x)) < math.pi / 4 for x, y in external) < 5:
        return "insufficient_rear_returns"
    return ""


def escape_direction(points, escape_speed=0.08):
    """返回安全的直线脱困方向：优先后退(-1)，其次前进(1)，前后均不安全返回 0。"""
    if not rear_obstacle_reason(points, escape_speed):
        return -1
    if not obstacle_reason(points, escape_speed, 0.0):
        return 1
    return 0


def scan_points(ranges, angle_min, increment, minimum, maximum, mount):
    x0, y0, yaw = mount
    return [(x0 + distance * math.cos(angle_min+i*increment+yaw),
             y0 + distance * math.sin(angle_min+i*increment+yaw))
            for i, distance in enumerate(ranges)
            if math.isfinite(distance) and minimum <= distance <= maximum]
