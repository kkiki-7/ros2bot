"""Check live FishBot odometry, scan frames and the TF chain without moving."""
import json
import math
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener
from tf2_msgs.msg import TFMessage

rclpy.init()
node = Node("fishbot_tf_verification")
buffer = Buffer()
listener = TransformListener(buffer, node)
odom = []
scans = []
tf_counts = {}


def on_tf(message):
    for tf in message.transforms:
        key = f"{tf.header.frame_id}->{tf.child_frame_id}"
        tf_counts[key] = tf_counts.get(key, 0) + 1


node.create_subscription(Odometry, "/odom", odom.append, qos_profile_sensor_data)
node.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
node.create_subscription(TFMessage, "/tf", on_tf, qos_profile_sensor_data)
start = time.monotonic()
while time.monotonic() - start < 15:
    rclpy.spin_once(node, timeout_sec=0.05)

result = {"observation_s": time.monotonic()-start, "odom_count": len(odom),
          "scan_count": len(scans), "dynamic_tf_counts": tf_counts,
          "tf_publishers": [info.node_name for info in node.get_publishers_info_by_topic("/tf")]}
transforms = {}
passed = bool(odom)
for parent, child in (("odom", "base_footprint"), ("base_footprint", "base_link"),
                      ("base_link", "laser_frame"), ("base_footprint", "laser_frame"),
                      ("odom", "laser_frame")):
    key = f"{parent}->{child}"
    try:
        tf = buffer.lookup_transform(parent, child, rclpy.time.Time())
        t = tf.transform.translation
        q = tf.transform.rotation
        transforms[key] = {"xyz": [t.x, t.y, t.z], "quaternion": [q.x, q.y, q.z, q.w]}
        passed &= all(math.isfinite(v) for v in [t.x, t.y, t.z, q.x, q.y, q.z, q.w])
    except TransformException as exc:
        transforms[key] = {"error": str(exc)}
        passed = False
mount = transforms.get("base_footprint->laser_frame", {}).get("xyz")
passed &= mount is not None and all(abs(a-b) < 1e-6 for a, b in zip(mount, [-0.09, 0, 0.145]))
result["transforms"] = transforms
if scans:
    result["scan_frames"] = sorted({m.header.frame_id for m in scans})
    result["last_scan_points"] = len(scans[-1].ranges)
    stamp = rclpy.time.Time.from_msg(scans[-1].header.stamp)
    try:
        buffer.lookup_transform("odom", scans[-1].header.frame_id, stamp)
        result["last_scan_stamp_transformable"] = True
    except TransformException as exc:
        result["last_scan_stamp_transformable"] = False
        result["scan_tf_error"] = str(exc)
result["passed_tf"] = bool(passed)
print(json.dumps(result, indent=2), flush=True)
node.destroy_node()
rclpy.shutdown()
raise SystemExit(0 if passed else 1)
