"""Exercise installed Nav2 planner on a saved map in loopback-only domain 92.

Creates no controller, navigator, explorer or velocity publisher. The map->base
transform is a test fixture in domain 92, never a real robot localization.
"""
from collections import deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

assert os.environ.get('ROS_DOMAIN_ID') == '92', 'Require isolated domain 92'
assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST', 'Require loopback discovery'

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState, GetState
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster
import yaml

MAP = '/home/kiki/fishbot_maps/exploration_attempt_20261117_2038.yaml'
PARAMS = '/home/kiki/fishbot_ws/install/fishbot_autonomy/share/fishbot_autonomy/config/navigation.yaml'
LOG_DIR = Path(tempfile.mkdtemp(prefix='fishbot-planner-check-', dir='/home/kiki'))
children, logs = [], []
report = {'domain': 92, 'discovery': 'LOCALHOST', 'map_yaml': MAP,
          'installed_parameters': PARAMS, 'log_directory': str(LOG_DIR),
          'controller_started': False, 'velocity_publishers_started': False,
          'obstacle_layer_in_test': False, 'passed': False}
rclpy.init()
node = Node('fishbot_isolated_planner_probe')
grids, costmaps = [], []
node.create_subscription(OccupancyGrid, '/map', grids.append,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
node.create_subscription(OccupancyGrid, '/global_costmap/costmap', costmaps.append,
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
broadcaster = StaticTransformBroadcaster(node)


def start(name, binary, args):
    handle = (LOG_DIR / (name + '.log')).open('wb')
    logs.append(handle)
    child = subprocess.Popen([binary] + args, stdin=subprocess.DEVNULL, stdout=handle,
                             stderr=subprocess.STDOUT, close_fds=True, start_new_session=True)
    children.append(child)
    return child


def wait_for(future, seconds=10):
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done() or future.result() is None:
        raise RuntimeError('Required isolated operation timed out')
    return future.result()


def transition(name, value):
    client = node.create_client(ChangeState, '/' + name + '/change_state')
    if not client.wait_for_service(timeout_sec=8):
        raise RuntimeError(name + ' lifecycle service missing')
    result = wait_for(client.call_async(ChangeState.Request(transition=Transition(id=value))), 15)
    if not result.success:
        raise RuntimeError(name + ' lifecycle transition failed')


def state(name):
    client = node.create_client(GetState, '/' + name + '/get_state')
    if not client.wait_for_service(timeout_sec=3):
        return 'UNAVAILABLE'
    return wait_for(client.call_async(GetState.Request()), 4).current_state.label


def select_endpoints(grid):
    width, height = grid.info.width, grid.info.height
    clearance = int(math.ceil(0.35 / grid.info.resolution))
    distance = [-1] * (width * height)
    queue = deque()
    for i, value in enumerate(grid.data):
        x, y = i % width, i // width
        if value != 0 or x == 0 or y == 0 or x == width - 1 or y == height - 1:
            distance[i] = 0
            queue.append(i)
    while queue:
        i = queue.popleft()
        if distance[i] >= clearance:
            continue
        x, y = i % width, i // width
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                nx, ny = x + dx, y + dy
                if 0 <= nx < width and 0 <= ny < height:
                    nxt = ny * width + nx
                    if distance[nxt] == -1:
                        distance[nxt] = distance[i] + 1
                        queue.append(nxt)
    safe = {i for i, value in enumerate(grid.data) if value == 0
            and (distance[i] == -1 or distance[i] >= clearance)}
    if not safe:
        raise RuntimeError('No known-free region with 0.35 m test clearance')
    # Start near a central clear area, then choose a connected goal >=1 m away.
    start_cell = min(safe, key=lambda i: (i % width - width / 2) ** 2
                     + (i // width - height / 2) ** 2)
    queue = deque([start_cell])
    visited = {start_cell}
    goal = None
    while queue:
        i = queue.popleft()
        x, y = i % width, i // width
        separation = math.hypot(x - start_cell % width, y - start_cell // width) * grid.info.resolution
        if separation >= 1.0:
            goal = i
            break
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            nxt = ny * width + nx
            if 0 <= nx < width and 0 <= ny < height and nxt in safe and nxt not in visited:
                visited.add(nxt)
                queue.append(nxt)
    if goal is None:
        raise RuntimeError('No connected test goal at least 1 m from start')
    q = grid.info.origin.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    def world(i):
        x = (i % width + 0.5) * grid.info.resolution
        y = (i // width + 0.5) * grid.info.resolution
        return [grid.info.origin.position.x + x * math.cos(yaw) - y * math.sin(yaw),
                grid.info.origin.position.y + x * math.sin(yaw) + y * math.cos(yaw)]
    return world(start_cell), world(goal)


try:
    config = yaml.safe_load(Path(PARAMS).read_text())
    global_map = config['global_costmap']['global_costmap']['ros__parameters']
    global_map['plugins'] = ['static_layer', 'inflation_layer']
    global_map['update_frequency'] = 2.0
    config['planner_server']['ros__parameters']['bond_heartbeat_period'] = 0.0
    params_file = LOG_DIR / 'isolated-navigation.yaml'
    params_file.write_text(yaml.safe_dump(config))
    start('map_server', '/opt/ros/lyrical/lib/nav2_map_server/map_server',
          ['--ros-args', '-p', 'yaml_filename:=' + MAP, '-p', 'use_sim_time:=false',
           '-p', 'bond_heartbeat_period:=0.0'])
    transition('map_server', Transition.TRANSITION_CONFIGURE)
    transition('map_server', Transition.TRANSITION_ACTIVATE)
    deadline = time.monotonic() + 6
    while not grids and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not grids:
        raise RuntimeError('Saved map was not published')
    grid = grids[-1]
    start_xy, goal_xy = select_endpoints(grid)
    report['map'] = {'width': grid.info.width, 'height': grid.info.height,
                     'resolution': grid.info.resolution, 'known_cells': sum(v >= 0 for v in grid.data)}
    report['start_xy'], report['goal_xy'] = start_xy, goal_xy
    transform = TransformStamped()
    transform.header.frame_id, transform.child_frame_id = 'map', 'base_footprint'
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.transform.translation.x, transform.transform.translation.y = start_xy
    transform.transform.rotation.w = 1.0
    broadcaster.sendTransform(transform)
    start('planner_server', '/opt/ros/lyrical/lib/nav2_planner/planner_server',
          ['--ros-args', '--params-file', str(params_file)])
    transition('planner_server', Transition.TRANSITION_CONFIGURE)
    transition('planner_server', Transition.TRANSITION_ACTIVATE)
    deadline = time.monotonic() + 8
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if costmaps and costmaps[-1].info.width == grid.info.width and any(v >= 0 for v in costmaps[-1].data):
            break
    if not costmaps or costmaps[-1].info.width != grid.info.width:
        raise RuntimeError('Global costmap not initialized from saved map')
    report['costmap_messages_before_goal'] = len(costmaps)
    action = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    if not action.wait_for_server(timeout_sec=8):
        raise RuntimeError('Planner action missing')
    request = ComputePathToPose.Goal()
    request.planner_id, request.use_start = 'GridBased', True
    for pose, xy in ((request.start, start_xy), (request.goal, goal_xy)):
        pose.header.frame_id, pose.header.stamp = 'map', node.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = xy
        pose.pose.orientation.w = 1.0
    handle = wait_for(action.send_goal_async(request), 8)
    if not handle.accepted:
        raise RuntimeError('Isolated planner rejected request')
    response = wait_for(handle.get_result_async(), 15)
    result = response.result
    poses = result.path.poses
    length = sum(math.hypot(b.pose.position.x - a.pose.position.x,
                           b.pose.position.y - a.pose.position.y) for a, b in zip(poses, poses[1:]))
    report.update(action_status=response.status, error_code=result.error_code,
                  error_message=result.error_msg, path_poses=len(poses), path_length_m=length,
                  lifecycle={n: state(n) for n in ('map_server', 'planner_server')},
                  cmd_vel_publishers=[p.node_name for p in node.get_publishers_info_by_topic('/cmd_vel')])
    report['passed'] = (response.status == 4 and result.error_code == 0 and len(poses) > 2
                        and length >= 0.9 and not report['cmd_vel_publishers'])
except Exception as error:
    report['error'] = str(error)
finally:
    for child in reversed(children):
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGTERM)
                child.wait(timeout=5)
    for handle in logs:
        handle.close()
    report['children_exited'] = all(child.poll() is not None for child in children)
    (LOG_DIR / 'result.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2), flush=True)
    node.destroy_node()
    rclpy.shutdown()
