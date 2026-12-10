"""Capture angular range medians, or compare a cardboard target with baseline."""
import argparse
import json
import math
import statistics
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

parser = argparse.ArgumentParser()
parser.add_argument("--output", required=True)
parser.add_argument("--baseline")
args = parser.parse_args()
rclpy.init()
node = Node("fishbot_scan_direction_probe")
bins = [[] for _ in range(360)]
count = [0]


def on_scan(msg):
    count[0] += 1
    for i, distance in enumerate(msg.ranges):
        if math.isfinite(distance) and msg.range_min <= distance <= msg.range_max:
            angle = msg.angle_min + i * msg.angle_increment
            degree = int(round(math.degrees(angle))) % 360
            bins[degree].append(distance)


node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
deadline = time.monotonic() + 4
while time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.1)
median = [statistics.median(values) if values else None for values in bins]
result = {"scan_count": count[0], "median_ranges_by_degree": median}
if args.baseline:
    before = json.loads(Path(args.baseline).read_text())["median_ranges_by_degree"]
    changes = []
    for degree, distance in enumerate(median):
        if distance is not None and 0.15 < distance < 1.2:
            improvement = (before[degree] if before[degree] is not None else 8) - distance
            if improvement > 0.15:
                changes.append((degree, distance, improvement))
    result["changed_bins"] = changes
    if changes:
        x = sum(math.cos(math.radians(a)) for a, _, _ in changes)
        y = sum(math.sin(math.radians(a)) for a, _, _ in changes)
        result["target_bearing_degrees"] = math.degrees(math.atan2(y, x))
        result["target_median_distance_m"] = statistics.median(d for _, d, _ in changes)
Path(args.output).write_text(json.dumps(result, indent=2))
print(json.dumps({key: val for key, val in result.items() if key != "median_ranges_by_degree"}))
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if count[0] >= 10 else 1)
