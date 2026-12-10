"""Supervised tiny forward pulse, then stop publishing to verify board watchdog."""
import json
import math
import statistics
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from fishbot_autonomy.safety import obstacle_reason, scan_points

rclpy.init()
node = Node("fishbot_watchdog_trial")
publisher = node.create_publisher(Twist, "/cmd_vel", 1)
odoms, scans = [], []
node.create_subscription(Odometry, "/odom", lambda m: odoms.append((time.monotonic(), m)), qos_profile_sensor_data)
node.create_subscription(LaserScan, "/scan", lambda m: scans.append((time.monotonic(), m)), qos_profile_sensor_data)


def wait(seconds):
    deadline = time.monotonic()+seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.01)


try:
    wait(3.0)
    others = [p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")
              if p.node_name != node.get_name()]
    assert not others, f"other publishers: {others}"
    assert len(odoms) >= 10 and len(scans) >= 5, "sensors unavailable"
    assert time.monotonic()-odoms[-1][0] < .3 and time.monotonic()-scans[-1][0] < .3
    scan = scans[-1][1]
    points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment,
                         scan.range_min, scan.range_max, (-.09, 0, 0))
    assert not obstacle_reason(points, .05, 0), "front envelope not clear"
    origin = odoms[-1][1].pose.pose.position
    started = time.monotonic()
    cmd = Twist()
    cmd.linear.x = .05
    for _ in range(6):
        publisher.publish(cmd)
        wait(.05)
    last_command = time.monotonic()
    # No further messages: a persistent last target would be visible here.
    wait(1.8)
    speeds = [(t, abs(m.twist.twist.linear.x)) for t, m in odoms if t >= started]
    tail = [v for t, v in speeds if t > last_command+1.1]
    position = odoms[-1][1].pose.pose.position
    distance = math.hypot(position.x-origin.x, position.y-origin.y)
    peak = max(v for _, v in speeds)
    stopped = bool(tail) and statistics.median(tail) < .008
    passed = peak > .015 and stopped and distance < .10
    print(json.dumps(dict(passed=passed, peak_odom_speed_mps=peak,
                         final_median_speed_mps=statistics.median(tail) if tail else None,
                         odom_displacement_m=distance,
                         no_command_observation_s=1.8), indent=2))
    if not passed:
        raise SystemExit(1)
finally:
    for _ in range(10):
        publisher.publish(Twist())
        wait(.05)
    node.destroy_node()
    rclpy.shutdown()
