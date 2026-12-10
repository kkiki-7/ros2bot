"""Supervised 1.2-second straight command through the normal safety gate."""
import collections
import json
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import SetBool

rclpy.init()
node = Node("fishbot_motor_diagnostic")
raw = node.create_publisher(TwistStamped, "/autonomy/cmd_vel_raw", 1)
gate = node.create_client(SetBool, "/autonomy/enable_motion")
samples = dict(wheels=[], odom=[], commands=[], gate=[])
node.create_subscription(Float32MultiArray, "/wheel_speeds", lambda m: samples["wheels"].append(list(m.data)), qos_profile_sensor_data)
node.create_subscription(Odometry, "/odom", lambda m: samples["odom"].append([m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x,m.twist.twist.angular.z]), qos_profile_sensor_data)
node.create_subscription(Twist, "/cmd_vel", lambda m: samples["commands"].append([m.linear.x,m.angular.z]), 10)
node.create_subscription(String, "/autonomy/gate_status", lambda m: samples["gate"].append(json.loads(m.data)), 10)


def wait(seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.01)


def enable(value):
    assert gate.wait_for_service(timeout_sec=2)
    future = gate.call_async(SetBool.Request(data=value))
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    assert future.done() and future.result().success, "motion gate refused"


try:
    wait(2)
    assert len(samples["odom"]) >= 10
    assert samples["gate"] and not samples["gate"][-1]["enabled"]
    deadline = time.monotonic()+20
    clear_since = None
    while time.monotonic() < deadline:
        healthy = samples["gate"] and not samples["gate"][-1].get("health_reason")
        if healthy:
            clear_since = clear_since or time.monotonic()
            if time.monotonic()-clear_since >= 2:
                break
        else:
            clear_since = None
        wait(.1)
    assert clear_since is not None and time.monotonic()-clear_since >= 2, "sensors not stable"
    enable(True)
    for _ in range(12):
        cmd = TwistStamped()
        cmd.header.stamp = node.get_clock().now().to_msg()
        cmd.twist.linear.x = .07
        raw.publish(cmd)
        wait(.1)
finally:
    enable(False)
    wait(1)
    result = dict(max_wheel_speed_mmps=[max((abs(row[i]) for row in samples["wheels"]), default=0) for i in range(4)],
                  max_output_vx=max((row[0] for row in samples["commands"]), default=0),
                  odom_start=samples["odom"][0] if samples["odom"] else None,
                  odom_end=samples["odom"][-1] if samples["odom"] else None,
                  gate=samples["gate"])
    Path("/tmp/motor_motion_diagnostic.json").write_text(json.dumps(dict(summary=result,samples=samples),indent=2))
    print(json.dumps(result,indent=2))
    node.destroy_node()
    rclpy.shutdown()
