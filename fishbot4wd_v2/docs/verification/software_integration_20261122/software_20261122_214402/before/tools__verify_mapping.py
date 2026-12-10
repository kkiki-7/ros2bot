"""Observe mapping for 60 seconds without publishing any motion commands."""
import json
import math
import time

import rclpy
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener, TransformException

rclpy.init()
node = Node("fishbot_mapping_verification")
buffer = Buffer()
listener = TransformListener(buffer, node)
scan_times = []
odom_times = []
pending_scans = []
scan_stats = []
maps = []
scan_tf_ok = 0
scan_tf_failed = 0


def on_scan(msg):
    now = time.monotonic()
    scan_times.append(now)
    pending_scans.append((now, msg.header))
    finite = sum(math.isfinite(v) and msg.range_min <= v <= msg.range_max for v in msg.ranges)
    scan_stats.append({"points": len(msg.ranges), "finite_ranges": finite,
                       "span_rad": msg.angle_max-msg.angle_min,
                       "range_max": msg.range_max, "frame": msg.header.frame_id,
                       "age_s": (node.get_clock().now().nanoseconds -
                                 rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds) / 1e9})


node.create_subscription(LaserScan, "/scan", on_scan, qos_profile_sensor_data)
node.create_subscription(Odometry, "/odom", lambda msg: odom_times.append(time.monotonic()),
                         qos_profile_sensor_data)
node.create_subscription(OccupancyGrid, "/map", maps.append,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
client = node.create_client(GetState, "/slam_toolbox/get_state")
future = None
start = time.monotonic()
while time.monotonic()-start < 60:
    rclpy.spin_once(node, timeout_sec=0.02)
    if future is None and client.service_is_ready():
        future = client.call_async(GetState.Request())
    while pending_scans and time.monotonic()-pending_scans[0][0] >= 0.4:
        _, header = pending_scans.pop(0)
        try:
            buffer.lookup_transform("odom", header.frame_id, rclpy.time.Time.from_msg(header.stamp))
            scan_tf_ok += 1
        except TransformException:
            scan_tf_failed += 1


def hz(times):
    return (len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0


result = {"duration_s": time.monotonic()-start, "scan_hz": hz(scan_times),
          "odom_hz": hz(odom_times), "scan_count": len(scan_times),
          "scan_tf_ok": scan_tf_ok, "scan_tf_failed": scan_tf_failed,
          "map_messages": len(maps), "last_scan": scan_stats[-1] if scan_stats else None}
if scan_times:
    result["scan_max_gap_s"] = max((b-a for a,b in zip(scan_times,scan_times[1:])), default=0)
    result["scan_min_finite_ranges"] = min(s["finite_ranges"] for s in scan_stats)
    result["scan_max_age_s"] = max(s["age_s"] for s in scan_stats)
if future is not None and future.done():
    result["slam_state"] = future.result().current_state.label
if maps:
    grid = maps[-1]
    result["map"] = {"width": grid.info.width, "height": grid.info.height,
                     "resolution": grid.info.resolution, "frame": grid.header.frame_id,
                     "known_cells": sum(v >= 0 for v in grid.data),
                     "occupied_cells": sum(v >= 65 for v in grid.data)}
try:
    tf = buffer.lookup_transform("map", "laser_frame", rclpy.time.Time())
    result["map_to_laser_tf"] = [tf.transform.translation.x, tf.transform.translation.y,
                                 tf.transform.translation.z]
except TransformException as exc:
    result["map_tf_error"] = str(exc)
result["passed"] = (hz(scan_times) >= 8 and bool(maps) and
                    result.get("map", {}).get("known_cells", 0) > 0 and
                    result.get("slam_state") == "active" and
                    "map_to_laser_tf" in result and scan_tf_ok > 0 and
                    scan_tf_failed/max(1, scan_tf_ok+scan_tf_failed) < 0.05)
print(json.dumps(result, indent=2), flush=True)
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if result["passed"] else 1)
