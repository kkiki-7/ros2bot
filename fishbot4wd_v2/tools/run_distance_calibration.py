"""Run a short straight-line odometry calibration trial.

The robot must have a clear path. This script publishes only forward velocity,
then publishes zero velocity in a finally block.
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

parser = argparse.ArgumentParser()
parser.add_argument("--speed", type=float, default=0.1, help="m/s")
parser.add_argument("--duration", type=float, default=5.0, help="seconds")
parser.add_argument("--settle", type=float, default=1.0, help="seconds before/after")
args = parser.parse_args()


class Trial(Node):
    def __init__(self):
        super().__init__("distance_calibration_trial")
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.samples = []
        self.create_subscription(Odometry, "/odom", self.odom_cb,
                                 qos_profile_sensor_data)
        self.timer = self.create_timer(0.05, self.publish_command)
        self.command = Twist()
        self.command.linear.x = args.speed

    def odom_cb(self, msg):
        self.samples.append((time.monotonic(), msg.pose.pose.position.x,
                             msg.pose.pose.position.y))

    def publish_command(self):
        self.pub.publish(self.command)

    def stop(self):
        self.command = Twist()
        for _ in range(10):
            self.pub.publish(self.command)
            time.sleep(0.05)


def spin_for(node, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)


rclpy.init()
node = Trial()
try:
    print(json.dumps({"phase": "waiting_for_odom"}), flush=True)
    deadline = time.monotonic() + 10
    while not node.samples and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not node.samples:
        raise RuntimeError("No /odom received")
    spin_for(node, args.settle)
    start_count = len(node.samples)
    start = node.samples[-1]
    print(json.dumps({"phase": "moving", "speed_mps": args.speed,
                      "duration_s": args.duration, "start_odom": start[1:]}), flush=True)
    spin_for(node, args.duration)
    end = node.samples[-1]
    node.stop()
    spin_for(node, args.settle)
    dx = end[1] - start[1]
    dy = end[2] - start[2]
    print(json.dumps({"phase": "complete", "odom_end": end[1:],
                      "odom_delta_m": [dx, dy],
                      "odom_distance_m": math.hypot(dx, dy),
                      "odom_samples_during_trial": len(node.samples)-start_count,
                      "actual_distance_required_m": "measure with tape"}), flush=True)
finally:
    node.stop()
    node.destroy_node()
    rclpy.shutdown()
