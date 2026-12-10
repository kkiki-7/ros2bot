"""NEW software workflow tests; domain 91 / localhost only, no real board.

Exercises real SLAM Toolbox, map_saver, AMCL and Nav2 planner using synthetic
stationary sensors. Does not rerun the existing eight recovery transport tests.
"""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

if (os.environ.get('ROS_DOMAIN_ID') != '91' or
        os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
    raise SystemExit('Requires ROS_DOMAIN_ID=91 and LOCALHOST; refuse robot domain')

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, PointCloud2
from slam_toolbox.srv import DeserializePoseGraph
from std_msgs.msg import Float32MultiArray, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from fishbot_interfaces.srv import FishBotConfig
from fishbot_autonomy.velocity_gate import VelocityGate
from fishbot_autonomy.frontier_explorer import FrontierExplorer


def negative_cases(root):
    """Fresh tests for diagnostic rejection; no production command is sent."""
    root.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    nodes = [Node('fishbot_motion_control'), Node('fishbot_motion_control'), Node('injected_bad_fixture')]
    for node in nodes:
        executor.add_node(node)
    publishers = []
    for node in nodes[:2]:
        publishers.append(node.create_publisher(Odometry, '/odom', qos_profile_sensor_data))
        def config(request, response):
            return response
        node.create_service(FishBotConfig, '/fishbot_config', config)
    broadcasters = [StaticTransformBroadcaster(n) for n in nodes[:2]]
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'base_footprint', 'base_link'
    transform.transform.rotation.w = 1.
    for broadcaster in broadcasters:
        broadcaster.sendTransform(transform)
    cmd = nodes[2].create_publisher(Twist, '/cmd_vel', 10)
    message = Twist()
    message.linear.x = .01  # Isolated detector input; no real board/actuator.
    timer = nodes[2].create_timer(.05, lambda: cmd.publish(message))
    log = (root/'checker.log').open('x')
    child = subprocess.Popen(['/usr/bin/python3', str(Path(__file__).parent/'verify_static_chain.py'),
                              '--seconds', '4', '--output-dir', str(root/'injected')], stdout=log, stderr=subprocess.STDOUT)
    try:
        until = time.monotonic()+15
        while child.poll() is None and time.monotonic() < until:
            executor.spin_once(timeout_sec=.02)
        assert child.poll() == 1
        report = json.loads((root/'injected'/'check.json').read_text())
        for name in ('/cmd_vel', 'unique_nodes', 'config_servers', '/odom:publishers',
                     'tf_owner:base_footprint->base_link'):
            assert report['checks'][name]['status'] == 'FAIL', (name, report['checks'][name])
        assert report['checks']['config_servers']['data']['service_count'] == 2
        assert report['checks']['/cmd_vel']['data']['nonzero_count'] > 0
        result = dict(passed=True, domain=91, fake_sensors=True, real_hardware_tested=False,
                      rejected=['nonzero command', 'duplicate node', 'duplicate odom publisher',
                                'two ROS config servers', 'two publishers of same TF edge'])
        (root/'result.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2))
    finally:
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=5)
        log.close()
        timer.cancel()
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


def mode_guard_cases(root):
    root.mkdir(parents=True, exist_ok=False)
    rclpy.init(args=[])
    probe = Node('mapping_mode_guard_fixture')
    amcl = Node('amcl')
    args = ['/usr/bin/python3', '/opt/ros/lyrical/bin/ros2', 'launch', 'fishbot_bringup',
            'mapping.launch.py', 'publish_description:=false']
    result = subprocess.run(args, text=True, capture_output=True, timeout=12)
    (root/'conflict.log').write_text(result.stdout+result.stderr)
    assert result.returncode != 0 and 'refuse duplicate launch' in result.stdout+result.stderr
    assert 'amcl' in result.stdout+result.stderr
    amcl.destroy_node()
    log = (root/'positive.log').open('x')
    child = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        client = probe.create_client(GetState, '/slam_toolbox/get_state')
        deadline = time.monotonic()+15
        active = False
        while time.monotonic() < deadline:
            if client.service_is_ready():
                future = client.call_async(GetState.Request())
                rclpy.spin_until_future_complete(probe, future, timeout_sec=2)
                if future.done() and future.result().current_state.label == 'active':
                    active = True
                    break
            rclpy.spin_once(probe, timeout_sec=.05)
        assert active, 'uncontested mapping failed to activate'
        result = dict(passed=True, domain=91, real_hardware_tested=False,
                      checks=['mapping_refuses_existing_amcl', 'uncontested_mapping_still_activates'])
        (root/'result.json').write_text(json.dumps(result, indent=2))
        print(json.dumps(result, indent=2))
    finally:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            child.wait(timeout=8)
        log.close()
        probe.destroy_node()
        rclpy.shutdown()


def main():
    root = Path(sys.argv[1])
    root.mkdir(parents=True, exist_ok=False)
    tools = Path(__file__).parent
    rclpy.init(args=[])
    executor = SingleThreadedExecutor()
    board, laser, fixture = Node('fishbot_motion_control'), Node('ydlidar_node'), Node('software_workflow_fixture')
    gate, explorer = VelocityGate(), FrontierExplorer()
    nodes = [board, laser, fixture, gate, explorer]
    fakes = []
    for name in ('controller_server', 'planner_server', 'bt_navigator'):
        node = Node(name)
        node.declare_parameter('FollowPath.desired_linear_vel', .25)
        node.declare_parameter('FollowPath.allow_reversing', False)
        node.declare_parameter('FollowPath.use_regulated_linear_velocity_scaling', False)
        def state(request, response):
            response.current_state = State(id=3, label='active')
            return response
        node.create_service(GetState, '/'+name+'/get_state', state)
        fakes.append(node)
    nodes.extend(fakes)
    for node in nodes:
        executor.add_node(node)
    raw_pub = fakes[0].create_publisher(TwistStamped, '/autonomy/cmd_vel_raw', 1)
    board.create_subscription(Twist, '/cmd_vel', lambda msg: None, 10)
    def config(request, response):
        response.key, response.value = request.key, 'synthetic fixture; no writes'
        return response
    board.create_service(FishBotConfig, '/fishbot_config', config)
    scan_pub = laser.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    odom_pub = board.create_publisher(Odometry, '/odom', qos_profile_sensor_data)
    imu_pub = board.create_publisher(Imu, '/imu', qos_profile_sensor_data)
    wheel_pub = board.create_publisher(Float32MultiArray, '/wheel_speeds', qos_profile_sensor_data)
    dynamic, static = TransformBroadcaster(board), StaticTransformBroadcaster(fixture)
    transforms = []
    for parent, child, xyz in [('base_footprint', 'base_link', (0., 0., .075)),
                               ('base_link', 'laser_frame', (-.09, 0., .07))]:
        transform = TransformStamped()
        transform.header.frame_id, transform.child_frame_id = parent, child
        transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = xyz
        transform.transform.rotation.w = 1.
        transforms.append(transform)
    static.sendTransform(transforms)
    def sensors():
        stamp = fixture.get_clock().now().to_msg()
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, 'laser_frame'
        scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi-math.pi/180, math.pi/180
        scan.range_min, scan.range_max, scan.scan_time, scan.time_increment = .08, 8., .05, 0.
        # Square room in synthetic scan; fixture and robot never translate.
        scan.ranges = [2./max(abs(math.cos(a)), abs(math.sin(a))) for a in
                       [scan.angle_min+i*scan.angle_increment for i in range(360)]]
        scan_pub.publish(scan)
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, 'odom', 'base_footprint'
        odom.pose.pose.orientation.w = 1.
        odom_pub.publish(odom)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'imu'
        imu.orientation.w, imu.linear_acceleration.z = 1., 9.81
        imu_pub.publish(imu)
        wheel_pub.publish(Float32MultiArray(data=[0.]*4))
        tf = TransformStamped()
        tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, 'odom', 'base_footprint'
        tf.transform.rotation.w = 1.
        dynamic.sendTransform(tf)
    timer = fixture.create_timer(.05, sensors)
    maps = []
    fixture.create_subscription(OccupancyGrid, '/map', maps.append,
                                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    children, handles, checks = [], [], []

    def start(name, args):
        log = (root/(name+'.log')).open('x')
        process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        children.append(process)
        handles.append(log)
        return process

    def stop(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)

    def wait(predicate, seconds, label):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate():
                return
        raise AssertionError(label)

    def run_process(name, args, seconds=40, expected=0):
        process = start(name, args)
        wait(lambda: process.poll() is not None, seconds, name+' timed out')
        if process.returncode != expected:
            raise AssertionError(name+' exit='+str(process.returncode)+'; see '+str(root/(name+'.log')))
        return process

    def call(client, request):
        wait(client.service_is_ready, 5, 'service unavailable')
        future = client.call_async(request)
        wait(future.done, 15, 'service timeout')
        return future.result()

    try:
        slam = start('mapping', ['/usr/bin/python3', '/opt/ros/lyrical/bin/ros2', 'launch',
                                 'fishbot_bringup', 'mapping.launch.py', 'publish_description:=false'])
        wait(lambda: bool(maps), 25, 'synthetic SLAM map did not arrive')
        wait(lambda: gate.health_reason() == '', 8, 'synthetic gate health not ready')
        assert not gate.enabled and not explorer.enabled
        run_process('static_check', ['/usr/bin/python3', str(tools/'verify_static_chain.py'), '--seconds', '5',
                                    '--physical-inhibit-confirmed', '--output-dir', str(root/'static_check')])
        result = json.loads((root/'static_check'/'check.json').read_text())
        assert result['status'] == 'PASS' and result['evidence'] == 'isolated' and not result['motion_ready']
        checks.append('stationary_observer_full_synthetic_chain')

        run_process('checkpoint', ['/usr/bin/python3', str(tools/'mapping_checkpoint.py'),
                                  '--output-root', str(root/'checkpoints')])
        manifests = list((root/'checkpoints').glob('*/manifest.json'))
        saved = json.loads(manifests[0].read_text())
        assert saved['status'] == 'PASS' and set(saved['artifacts']) == {'map.yaml', 'map.pgm', 'session.posegraph', 'session.data'}
        checks.append('real_slam_grid_and_posegraph_saved_with_hashes')
        deserialize = fixture.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
        response = call(deserialize, DeserializePoseGraph.Request(filename=saved['session_base'],
                                                                 match_type=DeserializePoseGraph.Request.START_AT_FIRST_NODE))
        assert response.result == 0
        checks.append('real_slam_deserialize_synthetic_session')

        # Existing SLAM must make the localization launch reject a conflict.
        run_process('localization_conflict', ['/usr/bin/python3', '/opt/ros/lyrical/bin/ros2', 'launch',
                    'fishbot_bringup', 'localization.launch.py', 'map:='+saved['grid_base']+'.yaml'], expected=1)
        conflict_log = (root/'localization_conflict.log').read_text()
        assert 'refuse duplicate launch' in conflict_log and 'slam_toolbox' in conflict_log
        checks.append('localization_refuses_existing_slam')
        stop(slam)
        for node in fakes:
            executor.remove_node(node)
            node.destroy_node()
            nodes.remove(node)
        del raw_pub
        # Wait for graph removal rather than launching a competing planner.
        wait(lambda: not any(n in ('slam_toolbox', 'planner_server') for n, _ in fixture.get_node_names_and_namespaces()),
             12, 'old isolated mapping/planner graph still present')
        localization = start('localization', ['/usr/bin/python3', '/opt/ros/lyrical/bin/ros2', 'launch',
                             'fishbot_bringup', 'localization.launch.py', 'map:='+saved['grid_base']+'.yaml'])
        amcl_client = fixture.create_client(GetState, '/amcl/get_state')
        wait(amcl_client.service_is_ready, 15, 'AMCL service missing')
        wait(lambda: call(amcl_client, GetState.Request()).current_state.label == 'active', 10, 'AMCL not active')
        initial = fixture.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id, pose.header.stamp = 'map', fixture.get_clock().now().to_msg()
        pose.pose.pose.orientation.w = 1.
        pose.pose.covariance[0], pose.pose.covariance[7], pose.pose.covariance[35] = .01, .01, .01
        wait(lambda: initial.get_subscription_count() > 0, 5, 'initial pose subscriber missing')
        initial.publish(pose)
        wait(lambda: gate.health_reason() == '', 15, 'AMCL map chain not healthy')
        planner = ActionClient(fixture, ComputePathToPose, '/compute_path_to_pose')
        wait(planner.server_is_ready, 15, 'planner server not available')
        planner_state = fixture.create_client(GetState, '/planner_server/get_state')
        wait(planner_state.service_is_ready, 8, 'planner lifecycle unavailable')
        wait(lambda: call(planner_state, GetState.Request()).current_state.label == 'active',
             15, 'planner/costmap has not activated after initial pose')
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id, goal.goal.header.stamp = 'map', fixture.get_clock().now().to_msg()
        goal.goal.pose.position.x, goal.goal.pose.orientation.w = .5, 1.
        goal.planner_id = 'GridBased'
        future = planner.send_goal_async(goal)
        wait(future.done, 5, 'planner goal response missing')
        handle = future.result()
        assert handle.accepted
        future = handle.get_result_async()
        wait(future.done, 15, 'planning timed out')
        result = future.result()
        (root/'planning_result.json').write_text(json.dumps(dict(status=result.status,
            error_code=result.result.error_code, error_msg=result.result.error_msg,
            poses=len(result.result.path.poses))))
        assert result.status == 4 and len(result.result.path.poses) > 1
        (root/'planned_path.json').write_text(json.dumps(dict(status=result.status, poses=len(result.result.path.poses))))
        assert not gate.enabled and not explorer.enabled
        checks.append('real_amcl_initial_pose_and_real_nav2_plan_no_motion')
        stop(localization)

        # Optional full software mode uses the existing navigation launch. Only
        # controller->raw commands run; its new Gate and Explorer stay disabled.
        for node in (gate, explorer):
            executor.remove_node(node)
            if node is explorer:
                explorer.action.destroy()
            node.destroy_node()
            nodes.remove(node)
        explorer.frontier_worker.shutdown(wait=False)
        wait(lambda: not any(n in ('amcl', 'planner_server', 'controller_server', 'bt_navigator',
                                  'map_server', 'fishbot_velocity_gate', 'fishbot_frontier_explorer')
                             for n, _ in fixture.get_node_names_and_namespaces()), 15, 'preview graph did not exit')
        outputs, raw_commands, gate_status = [], [], []
        fixture.create_subscription(Twist, '/cmd_vel', outputs.append, 10)
        fixture.create_subscription(TwistStamped, '/autonomy/cmd_vel_raw', raw_commands.append, 10)
        fixture.create_subscription(String, '/autonomy/gate_status',
                                    lambda msg: gate_status.append(json.loads(msg.data)), 10)
        navigation = start('static_navigation', ['/usr/bin/python3', '/opt/ros/lyrical/bin/ros2', 'launch',
                           'fishbot_bringup', 'localization.launch.py', 'map:='+saved['grid_base']+'.yaml',
                           'navigation:=true'])
        wait(amcl_client.service_is_ready, 15, 'new AMCL unavailable')
        wait(lambda: call(amcl_client, GetState.Request()).current_state.label == 'active', 15, 'new AMCL not active')
        pose.header.stamp = fixture.get_clock().now().to_msg()
        initial.publish(pose)
        bt_state = fixture.create_client(GetState, '/bt_navigator/get_state')
        wait(bt_state.service_is_ready, 10, 'BT lifecycle unavailable')
        wait(lambda: call(bt_state, GetState.Request()).current_state.label == 'active', 20, 'BT not active')
        wait(lambda: gate_status and gate_status[-1]['health_reason'] == '', 10, 'new gate health unavailable')
        navigator = ActionClient(fixture, NavigateToPose, '/navigate_to_pose')
        wait(navigator.server_is_ready, 8, 'navigate action unavailable')
        future = navigator.send_goal_async(NavigateToPose.Goal(pose=goal.goal))
        wait(future.done, 5, 'navigate goal acknowledgement missing')
        handle = future.result()
        assert handle.accepted
        wait(lambda: any(abs(m.twist.linear.x)+abs(m.twist.angular.z) > 0 for m in raw_commands),
             10, 'real controller emitted no raw command')
        assert outputs and all(m.linear.x == m.angular.z == 0. for m in outputs)
        assert gate_status and all(s['enabled'] is False for s in gate_status)
        checks.append('real_nav2_raw_commands_cannot_bypass_disabled_gate')
        cancel = handle.cancel_goal_async()
        wait(cancel.done, 5, 'navigate cancellation acknowledgement missing')
        assert cancel.result().goals_canceling
        future = handle.get_result_async()
        wait(future.done, 8, 'real navigate action did not reach terminal after cancel')
        assert future.result().status == 5
        checks.append('real_nav2_cancel_reaches_terminal_without_motion')
        stop(navigation)

        # Publish a single map; late cloud subscriber must receive the cache
        # without any second map publication to conceal a volatile QoS defect.
        cloud = start('map_cloud', ['/usr/bin/python3', str(tools/'map_to_cloud.py')])
        map_pub = fixture.create_publisher(OccupancyGrid, '/map',
                                           QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        wait(lambda: any(i.node_name == 'fishbot_map_cloud' for i in fixture.get_subscriptions_info_by_topic('/map')),
             8, 'cloud subscription not discovered')
        map_pub.publish(maps[-1])
        wait(lambda: any(i.node_name == 'fishbot_map_cloud' for i in fixture.get_publishers_info_by_topic('/map_cloud')),
             5, 'cloud publisher not discovered')
        # Allow processing before creating the late subscriber.
        until = time.monotonic()+1
        wait(lambda: time.monotonic() >= until, 2, 'settle')
        clouds = []
        fixture.create_subscription(PointCloud2, '/map_cloud', clouds.append,
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        wait(lambda: bool(clouds), 5, 'late subscriber did not receive cached map cloud')
        checks.append('late_map_cloud_subscriber_receives_single_cached_map')
        assert outputs and all(m.linear.x == m.angular.z == 0. for m in outputs)
        report = dict(passed=True, domain=91, discovery='LOCALHOST', fake_sensors=True,
                      actual_motion=False, real_hardware_tested=False, checks=checks)
        (root/'result.json').write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2))
    finally:
        for process in reversed(children):
            stop(process)
        for log in handles:
            log.close()
        timer.cancel()
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--mode-guards-only':
        mode_guard_cases(Path(sys.argv[2]))
    elif len(sys.argv) == 3 and sys.argv[1] == '--negative-only':
        negative_cases(Path(sys.argv[2]))
    else:
        main()
