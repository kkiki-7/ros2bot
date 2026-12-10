"""Pure geometry for the autonomous velocity gate (metres and radians)."""
import math


def obstacle_reason(points, vx, wz):
    if vx < -0.001:
        return "reverse_disabled"
    if abs(wz) > 0.01:
        # Swept circle encloses the 28 x 18.5 cm chassis with margin.
        if any(math.hypot(x, y) < 0.235 for x, y in points):
            return "obstacle_in_turn_envelope"
    if vx > 0.001:
        stopping_x = 0.14 + 0.09 + vx * 0.5
        if any(-0.14 <= x <= stopping_x and abs(y) < 0.165 for x, y in points):
            return "obstacle_in_front_envelope"
        # Missing returns may represent glass, occlusion, or insufficient data.
        if sum(x > 0.14 and abs(math.atan2(y, x)) < math.pi/4 for x, y in points) < 5:
            return "insufficient_front_returns"
    return ""


def scan_points(ranges, angle_min, increment, minimum, maximum, mount):
    x0, y0, yaw = mount
    return [(x0 + distance * math.cos(angle_min+i*increment+yaw),
             y0 + distance * math.sin(angle_min+i*increment+yaw))
            for i, distance in enumerate(ranges)
            if math.isfinite(distance) and minimum <= distance <= maximum]
