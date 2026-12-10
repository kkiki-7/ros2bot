"""Transport test with a fake Nav2 action server; NEVER runs in robot domain."""
import json
import math
import os
import time
from unittest.mock import patch

if (os.environ.get("ROS_DOMAIN_ID") != "91" or
        os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
    raise SystemExit("Requires loopback-only ROS_DOMAIN_ID=91; no robot-domain testing")

import rclpy
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.task import Future
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from fishbot_autonomy.frontier_explorer import FrontierExplorer
from fishbot_autonomy.velocity_gate import VelocityGate


def main():
    rclpy.init(args=["--ros-args", "-p", "max_run_seconds:=60.0"])
    executor = SingleThreadedExecutor()
    gate, explorer = VelocityGate(), FrontierExplorer()
    fixture = Node("recovery_transport_fixture")
    for node in (gate, explorer, fixture):
        executor.add_node(node)
    scan_pub = fixture.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
    odom_pub = fixture.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
    map_pub = fixture.create_publisher(OccupancyGrid, "/map", QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    cmd_pub = fixture.create_publisher(TwistStamped, "/autonomy/cmd_vel_raw", 1)
    outputs, statuses, executions, cancellations, checks = [], [], [], [], []
    fixture.create_subscription(Twist, "/cmd_vel", lambda msg: outputs.append(
        (time.monotonic(), msg.linear.x, msg.angular.z)), 10)
    fixture.create_subscription(String, "/autonomy/exploration_status",
                                lambda msg: statuses.append(json.loads(msg.data)), 10)
    tf_pub = TransformBroadcaster(fixture)
    static = StaticTransformBroadcaster(fixture)
    mount = TransformStamped()
    mount.header.frame_id, mount.child_frame_id = "base_footprint", "laser_frame"
    mount.transform.translation.x, mount.transform.rotation.w = -.09, 1.
    static.sendTransform(mount)
    state = dict(obstacle=False, freeze_odom=False, force_command=None)
    pose = [0., 0., 0.]
    last = time.monotonic()

    async def execute(handle):
        result_ready = Future(executor=executor)
        record = dict(handle=handle, ready=result_ready, done=False)
        executions.append(record)
        outcome = await result_ready
        record['done'] = True
        if outcome == 'cancel':
            handle.canceled()
        elif outcome == 'success':
            handle.succeed()
        else:
            handle.abort()
        return NavigateToPose.Result()

    def cancel(handle):
        cancellations.append(handle)
        return CancelResponse.ACCEPT

    server = ActionServer(fixture, NavigateToPose, "/navigate_to_pose",
                          execute_callback=execute, cancel_callback=cancel)
    explore = fixture.create_client(SetBool, "/autonomy/explore")
    motion = fixture.create_client(SetBool, "/autonomy/enable_motion")
    hold = fixture.create_client(SetBool, "/autonomy/hold_motion")

    def sensors():
        nonlocal last
        now = time.monotonic()
        dt, last = min(now-last, .1), now
        if not state['freeze_odom']:
            pose[0] += gate.vx*math.cos(pose[2])*dt
            pose[1] += gate.vx*math.sin(pose[2])*dt
            pose[2] += gate.wz*dt
        stamp = fixture.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, "laser_frame"
        scan.angle_min, scan.angle_increment = -math.pi, math.pi/180
        scan.range_min, scan.range_max = .08, 8.
        scan.ranges = [1.]*360
        if state['obstacle']:
            scan.ranges[180] = scan.ranges[181] = .37  # x=.28: blocks forward, outside the turn circle.
        scan_pub.publish(scan)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose[:2]
        odom.pose.pose.orientation.z = math.sin(pose[2]/2)
        odom.pose.pose.orientation.w = math.cos(pose[2]/2)
        odom.twist.twist.linear.x = 0. if state['freeze_odom'] else float(gate.vx)
        odom.twist.twist.angular.z = 0. if state['freeze_odom'] else float(gate.wz)
        odom_pub.publish(odom)
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'map', 'base_footprint'
        tf.transform.translation.x, tf.transform.translation.y = pose[:2]
        tf.transform.rotation = odom.pose.pose.orientation
        tf_pub.sendTransform(tf)
        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id = stamp, 'map'
        grid.info.width, grid.info.height, grid.info.resolution = 4, 4, .5
        grid.info.origin.orientation.w = 1.
        grid.data = [0]*16
        map_pub.publish(grid)
        active = executions and not executions[-1]['done']
        vx, wz = (state['force_command'] if state['force_command'] is not None else
                  ((.12, 0.) if len(executions) == 1 and active else
                   ((0., .20) if active else (0., 0.))))
        command = TwistStamped()
        command.header.stamp = stamp
        command.twist.linear.x, command.twist.angular.z = vx, wz
        cmd_pub.publish(command)

    timer = fixture.create_timer(.04, sensors)

    def pump(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.01)

    def wait_for(predicate, seconds, description):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.01)
            if predicate():
                return
        raise AssertionError(description)

    def call(client, value):
        wait_for(client.service_is_ready, 3., 'service discovery failed')
        future = client.call_async(SetBool.Request(data=value))
        wait_for(future.done, 3., 'service response timed out')
        return future.result()

    def candidates(*args):
        blacklist = args[-1]
        if not hasattr(candidates, 'first_call_finished'):
            time.sleep(3.0)  # Exercise gate-status callbacks during map work.
            candidates.first_call_finished = True
        goals = [dict(x=1., y=0., yaw=0., score=0.),
                 dict(x=0., y=1.5, yaw=math.pi/2, score=1.)]
        return [g for g in goals if all(math.hypot(g['x']-x, g['y']-y) >= .35
                                       for x, y in blacklist)]

    try:
        with patch('fishbot_autonomy.frontier_explorer.find_frontiers', side_effect=candidates):
            pump(1.5)
            assert not gate.enabled and all(vx == wz == 0 for _, vx, wz in outputs)
            checks.append('default_disabled')
            assert call(explore, True).success
            wait_for(lambda: len(executions) == 1, 8., 'first action not sent')
            started_at = gate.enabled_at
            state['obstacle'] = True
            wait_for(lambda: bool(cancellations), 7., 'persistent obstacle did not cancel')
            assert gate.paused and explorer.recovery_stage == 'cancelling'
            checks.append('obstacle_hold_before_cancel')
            hold_start = time.monotonic()
            pump(.6)
            assert len(executions) == 1
            assert all(vx == wz == 0 for t, vx, wz in outputs if t >= hold_start)
            checks.append('no_new_goal_or_motion_before_terminal_result')
            executions[0]['ready'].set_result('cancel')
            wait_for(lambda: len(executions) == 2, 5., 'alternative goal not sent')
            assert (1., 0.) in explorer.blacklist
            target = executions[1]['handle'].request.pose.pose.position
            assert abs(target.x) < 1e-6 and target.y == 1.5
            assert gate.enabled_at == started_at and not gate.paused
            checks.append('blacklist_reselect_and_unchanged_budget')
            pump(.8)
            assert any(abs(wz) > .01 for _, _, wz in outputs[-10:])
            assert all(vx >= 0 for _, vx, _ in outputs)
            checks.append('guarded_turn_output_without_reverse')
            assert call(explore, False).success
            pump(.3)
            assert not gate.enabled and not explorer.enabled
            assert all(vx == wz == 0 for _, vx, wz in outputs[-3:])
            executions[1]['ready'].set_result('cancel')
            pump(.3)
            checks.append('explicit_stop_not_auto_restarted')

            state['obstacle'] = False
            gate.set_parameters([rclpy.parameter.Parameter('max_run_seconds', value=.5)])
            assert call(motion, True).success
            assert call(hold, True).success
            pump(.7)
            assert not gate.enabled and not call(hold, False).success
            checks.append('budget_expires_during_hold')

            gate.set_parameters([rclpy.parameter.Parameter('max_run_seconds', value=30.)])
            state.update(freeze_odom=True, force_command=(.12, 0.))
            assert call(motion, True).success
            wait_for(lambda: bool(gate.fault_reason), 6., 'fixed encoder pose did not latch')
            assert gate.fault_reason == 'motion_stall_suspected' and not gate.enabled
            pump(.3)
            assert not call(hold, False).success
            assert all(vx == wz == 0 for _, vx, wz in outputs[-3:])
            checks.append('suspected_stall_latches_without_reverse_or_auto_release')
        print(json.dumps(dict(passed=True, domain=91, fake_nav2=True,
                              production_commands_sent=False, checks=checks), indent=2))
    finally:
        call(explore, False)
        call(motion, False)
        for record in executions:
            if not record['ready'].done():
                record['ready'].set_result('cancel')
        pump(.1)
        timer.cancel()
        server.destroy()
        executor.shutdown()
        for node in (gate, explorer, fixture):
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
