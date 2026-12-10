"""Exercise ROS transport and stop conditions in an isolated ROS domain only."""
import json
import math
import os
import time

if int(os.environ.get("ROS_DOMAIN_ID", "0")) != 91:
    raise SystemExit("Run with ROS_DOMAIN_ID=91; never use the robot domain")

test_linear_limit = float(os.environ.get("FISHBOT_GATE_TEST_MAX_LINEAR_SPEED", "0.07"))
if not 0 < test_linear_limit <= 0.25:
    raise SystemExit("FISHBOT_GATE_TEST_MAX_LINEAR_SPEED must be in (0, 0.25]")
settle_seconds = max(1.8, test_linear_limit / 0.10 + 0.5)

import rclpy
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from fishbot_autonomy.velocity_gate import VelocityGate

rclpy.init(args=["--ros-args", "-p", f"max_linear_speed:={test_linear_limit}"])
gate = VelocityGate()
gate.set_parameters([rclpy.parameter.Parameter("max_run_seconds", value=60.0)])
linear_limit = gate.get_parameter("max_linear_speed").value
angular_limit = gate.get_parameter("max_angular_speed").value
fixture = Node("gate_test_fixture")
executor = SingleThreadedExecutor()
executor.add_node(gate)
executor.add_node(fixture)
scan_pub = fixture.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
odom_pub = fixture.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
cmd_pub = fixture.create_publisher(TwistStamped, "/autonomy/cmd_vel_raw", 1)
outputs = []
fixture.create_subscription(Twist, "/cmd_vel", outputs.append, 10)
client = fixture.create_client(SetBool, "/autonomy/enable_motion")
broadcaster = TransformBroadcaster(fixture)
static = StaticTransformBroadcaster(fixture)
mount = TransformStamped()
mount.header.frame_id, mount.child_frame_id = "base_footprint", "laser_frame"
mount.transform.translation.x = -.09
mount.transform.rotation.w = 1.
static.sendTransform(mount)
state = dict(scan=True, odom=True, tf=True, command=True, obstacle=False, vx=.5,
             wz=0., old_odom=False, obstacle_index=180, obstacle_range=.25)
sim_pose = [0., 0., 0.]
sim_last = time.monotonic()


def run(seconds):
    global sim_last
    outputs.clear()
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        now = time.monotonic()
        dt = min(now-sim_last, .1)
        sim_last = now
        sim_pose[0] += gate.vx*math.cos(sim_pose[2])*dt
        sim_pose[1] += gate.vx*math.sin(sim_pose[2])*dt
        sim_pose[2] += gate.wz*dt
        stamp = fixture.get_clock().now().to_msg()
        if state["scan"]:
            scan = LaserScan()
            scan.header.stamp, scan.header.frame_id = stamp, "laser_frame"
            scan.angle_min, scan.angle_increment = -math.pi, math.pi/180
            scan.range_min, scan.range_max = .08, 8.
            scan.ranges = [1.] * 360
            if state["obstacle"]:
                scan.ranges[state["obstacle_index"]] = state["obstacle_range"]
            scan_pub.publish(scan)
        if state["odom"]:
            odom = Odometry()
            odom.header.stamp = stamp if not state["old_odom"] else rclpy.time.Time().to_msg()
            odom.pose.pose.position.x, odom.pose.pose.position.y = sim_pose[:2]
            odom.pose.pose.orientation.z = math.sin(sim_pose[2]/2)
            odom.pose.pose.orientation.w = math.cos(sim_pose[2]/2)
            odom.twist.twist.linear.x, odom.twist.twist.angular.z = float(gate.vx), float(gate.wz)
            odom_pub.publish(odom)
        if state["tf"]:
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, "map", "base_footprint"
            tf.transform.translation.x, tf.transform.translation.y = sim_pose[:2]
            tf.transform.rotation.z = math.sin(sim_pose[2]/2)
            tf.transform.rotation.w = math.cos(sim_pose[2]/2)
            broadcaster.sendTransform(tf)
        if state["command"]:
            cmd = TwistStamped()
            cmd.header.stamp = stamp
            cmd.twist.linear.x = state["vx"]
            cmd.twist.angular.z = state["wz"]
            cmd_pub.publish(cmd)
        until = time.monotonic()+.04
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.005)


def enable(value):
    future = client.call_async(SetBool.Request(data=value))
    executor.spin_until_future_complete(future, timeout_sec=2.)
    assert future.done(), "enable service timed out"
    assert future.result().success, future.result().message


def stopped():
    assert outputs, "no gate output received"
    assert all(msg.linear.x == 0 and msg.angular.z == 0 for msg in outputs[-3:])


checks = []
try:
    run(1.2)
    stopped()
    checks.append("default_disabled")
    enable(True)
    run(settle_seconds)
    assert outputs and abs(outputs[-1].linear.x-linear_limit) < .001
    assert all(0 <= msg.linear.x <= linear_limit for msg in outputs)
    checks.append("fresh_command_and_speed_limit")
    state["vx"], state["wz"] = 0., 1.
    run(1.4)
    assert abs(outputs[-1].angular.z-angular_limit) < .001
    assert all(abs(msg.angular.z) <= angular_limit for msg in outputs)
    state["wz"] = -1.
    run(2.)
    assert abs(outputs[-1].angular.z+angular_limit) < .001
    assert all(abs(msg.angular.z) <= angular_limit for msg in outputs)
    checks.append("angular_speed_limit_both_directions")
    state.update(wz=0., obstacle=True, obstacle_index=270, obstacle_range=.20)
    run(.2)
    stopped()
    checks.append("obstacle_during_angular_braking")
    state.update(obstacle=False, obstacle_index=180, obstacle_range=.25)
    state["vx"], state["wz"] = .5, 0.
    run(settle_seconds)
    state.update(vx=0., obstacle=True, obstacle_range=.33)
    run(.2)
    stopped()
    checks.append("obstacle_during_linear_braking")
    state.update(vx=.5, obstacle=False, obstacle_range=.25)
    run(settle_seconds)
    for field, value, name in [("command", False, "command_timeout"),
                                ("obstacle", True, "front_obstacle"),
                                ("odom", False, "odom_timeout"),
                                ("old_odom", True, "old_odom_timestamp"),
                                ("scan", False, "scan_timeout"),
                                ("tf", False, "tf_timeout"),
                                ("vx", -.07, "reverse_refused")]:
        previous = state[field]
        state[field] = value
        run(.85)
        stopped()
        checks.append(name)
        state[field] = previous
        run(.7)
        assert outputs[-1].linear.x > 0, f"did not recover after {name}"
    enable(False)
    run(.2)
    stopped()
    checks.append("explicit_disable")
    gate.set_parameters([rclpy.parameter.Parameter("max_run_seconds", value=.3)])
    enable(True)
    run(.6)
    stopped()
    assert not gate.enabled
    checks.append("independent_time_limit")
    print(json.dumps({"passed": True, "linear_limit": linear_limit,
                      "angular_limit": angular_limit, "checks": checks}, indent=2))
finally:
    gate.enabled = False
    executor.shutdown()
    gate.destroy_node()
    fixture.destroy_node()
    rclpy.shutdown()
