"""ROS node tests are restricted to the isolated test domain."""
import math
import os
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool

from fishbot_autonomy.velocity_gate import VelocityGate


@pytest.fixture
def gate():
    if os.environ.get("ROS_DOMAIN_ID") != "91":
        pytest.skip("gate node tests require isolated ROS_DOMAIN_ID=91")
    rclpy.init()
    node = VelocityGate()
    scan = LaserScan()
    scan.header.stamp = node.get_clock().now().to_msg()
    scan.header.frame_id = 'laser_frame'
    scan.angle_min, scan.angle_increment = -math.pi, math.pi/180
    scan.range_min, scan.range_max = .08, 8.
    scan.ranges = [1.]*360
    node.on_scan(scan)
    odom = Odometry()
    odom.header.stamp = node.get_clock().now().to_msg()
    odom.pose.pose.orientation.w = 1.
    node.on_odom(odom)
    node.publisher = Mock()
    node.health_reason = Mock(return_value='')
    node.get_publishers_info_by_topic = Mock(return_value=[])
    tf = SimpleNamespace(transform=SimpleNamespace(
        translation=SimpleNamespace(x=-.09, y=0.),
        rotation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    node.buffer.lookup_transform = Mock(return_value=tf)
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def service(method, value):
    return method(SetBool.Request(data=value), SetBool.Response())


def command(gate, stamp=None):
    message = TwistStamped()
    message.header.stamp = stamp or gate.get_clock().now().to_msg()
    message.twist.linear.x = .15
    gate.on_command(message)
    return message


def settled_release(gate):
    for offset in (0., .4):
        odom = Odometry()
        odom.header.stamp = gate.get_clock().now().to_msg()
        odom.pose.pose.orientation.w = 1.
        with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=gate.hold_started+offset):
            gate.on_odom(odom)
    with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=gate.hold_started+.6):
        return service(gate.on_hold, False)


def test_hold_drops_commands_and_release_requires_a_new_stamp(gate):
    assert service(gate.on_enable, True).success
    started = gate.enabled_at
    command(gate)
    assert service(gate.on_hold, True).success
    assert gate.paused and gate.enabled_at == started
    old = command(gate)
    assert gate.command_time == 0
    gate.tick()
    assert gate.publisher.publish.call_args.args[0].linear.x == 0
    assert settled_release(gate).success
    assert gate.command_time == 0 and gate.enabled_at == started
    command(gate, old.header.stamp)
    assert gate.command_time == 0
    command(gate)
    assert gate.command_time > 0


def test_duplicate_enable_cannot_extend_budget(gate):
    assert service(gate.on_enable, True).success
    started = gate.enabled_at
    assert not service(gate.on_enable, True).success
    assert gate.enabled_at == started


def test_time_budget_expires_while_paused_and_cannot_release(gate):
    assert service(gate.on_enable, True).success
    assert service(gate.on_hold, True).success
    with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=gate.enabled_at+21.):
        gate.tick()
        result = service(gate.on_hold, False)
    assert not gate.enabled and not result.success
    assert gate.publisher.publish.call_args.args[0].linear.x == 0


def test_hold_release_refuses_unhealthy_or_disabled_motion(gate):
    assert not service(gate.on_hold, False).success
    assert service(gate.on_enable, True).success
    assert service(gate.on_hold, True).success
    gate.health_reason.return_value = 'scan_stale'
    assert not service(gate.on_hold, False).success
    assert gate.paused


def test_hold_needs_post_hold_still_odometry_before_release(gate):
    assert service(gate.on_enable, True).success
    assert service(gate.on_hold, True).success
    assert service(gate.on_hold, False).message == 'motion_not_settled'
    odom = Odometry()
    odom.header.stamp = gate.get_clock().now().to_msg()
    odom.pose.pose.orientation.w = 1.
    odom.twist.twist.linear.x = .1
    with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=gate.hold_started+1.):
        gate.on_odom(odom)
        assert service(gate.on_hold, False).message == 'motion_not_settled'
    assert settled_release(gate).success


def test_stall_latches_zero_until_an_explicit_new_enable(gate):
    assert service(gate.on_enable, True).success
    base = time.monotonic()
    for i in range(111):
        with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=base+i*.05):
            command(gate)
            gate.tick()
    assert gate.fault_reason == 'motion_stall_suspected' and not gate.enabled
    output = gate.publisher.publish.call_args.args[0]
    assert output.linear.x == 0 and output.angular.z == 0
    assert not service(gate.on_hold, False).success
    assert service(gate.on_enable, False).success
    assert gate.fault_reason == 'motion_stall_suspected'
    assert service(gate.on_enable, True).success
    assert gate.fault_reason == '' and gate.command_time == 0


def test_escape_motion_backs_up_safely_and_stops_at_distance_limit(gate):
    assert service(gate.on_enable, True).success
    base = time.monotonic()
    odom = Odometry()
    odom.header.stamp = gate.get_clock().now().to_msg()
    odom.pose.pose.orientation.w = 1.
    gate.on_odom(odom)
    # Place 2 side obstacle points blocking turn envelope while rear & front remain clear.
    scan = LaserScan()
    scan.header.stamp = gate.get_clock().now().to_msg()
    scan.header.frame_id = 'laser_frame'
    scan.angle_min, scan.angle_increment = -math.pi, math.pi / 180
    scan.range_min, scan.range_max = .08, 8.
    scan.ranges = [1.] * 360
    scan.ranges[90] = .22  # right side point inside turn envelope
    scan.ranges[91] = .22
    gate.on_scan(scan)
    with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=base):
        assert service(gate.on_escape, True).success
    assert gate.escaping and gate.paused
    with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=base + 0.05):
        gate.tick()
    output = gate.publisher.publish.call_args.args[0]
    assert output.linear.x < 0.0 and output.angular.z == 0.0
    # Simulate having backed up 0.21 m (>= 0.20 m limit).
    moved = Odometry()
    moved.header.stamp = gate.get_clock().now().to_msg()
    moved.pose.pose.position.x = -0.21
    moved.pose.pose.orientation.w = 1.
    gate.on_odom(moved)
    with patch('fishbot_autonomy.velocity_gate.time.monotonic', return_value=base + 0.10):
        gate.tick()
    assert not gate.escaping and gate.paused
    output = gate.publisher.publish.call_args.args[0]
    assert output.linear.x == 0.0 and output.angular.z == 0.0


def test_escape_motion_refuses_when_blocked_both_sides_and_normal_reverse_stays_disabled(gate):
    assert service(gate.on_enable, True).success
    # Normal negative command from Nav2 must still be rejected.
    bad = TwistStamped()
    bad.header.stamp = gate.get_clock().now().to_msg()
    bad.twist.linear.x = -0.05
    gate.on_command(bad)
    gate.tick()
    assert gate.publisher.publish.call_args.args[0].linear.x == 0.0
    # Block both front and rear with >= 2 points.
    scan = LaserScan()
    scan.header.stamp = gate.get_clock().now().to_msg()
    scan.header.frame_id = 'laser_frame'
    scan.angle_min, scan.angle_increment = -math.pi, math.pi / 180
    scan.range_min, scan.range_max = .08, 8.
    scan.ranges = [1.] * 360
    scan.ranges[0] = scan.ranges[1] = 0.10    # rear (x ~ -0.19)
    scan.ranges[180] = scan.ranges[181] = 0.28  # front (x ~ +0.19)
    gate.on_scan(scan)
    assert service(gate.on_escape, True).success
    gate.tick()
    assert not gate.escaping
    assert gate.publisher.publish.call_args.args[0].linear.x == 0.0
