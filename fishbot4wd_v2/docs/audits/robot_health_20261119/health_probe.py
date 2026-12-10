"""Passive live communication/navigation probe; publishes no motion or goals."""
from collections import deque
from datetime import datetime, timezone
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Float32MultiArray
from tf2_ros import Buffer, TransformException, TransformListener


parser = argparse.ArgumentParser()
parser.add_argument('--seconds', type=float, default=35)
args = parser.parse_args()
assert 10 <= args.seconds <= 60, 'Observation must be between 10 and 60 seconds'
rclpy.init()
node = Node('fishbot_passive_health_probe')
buffer = Buffer()
listener = TransformListener(buffer, node)
times, ages, last, invalid = {}, {}, {}, {}
pending = deque()
scan_tf = {'success': 0, 'failure': 0}
nonzero_commands = 0
max_wheel_speed = 0.0


def record(topic, message):
    times.setdefault(topic, []).append(time.monotonic())
    last[topic] = message
    if hasattr(message, 'header'):
        age = (node.get_clock().now().nanoseconds -
               rclpy.time.Time.from_msg(message.header.stamp).nanoseconds) / 1e9
        ages.setdefault(topic, []).append(age)


def scan(message):
    record('/scan', message)
    finite = sum(math.isfinite(v) and message.range_min <= v <= message.range_max
                 for v in message.ranges)
    if finite < 30:
        invalid['scan_sparse_frames'] = invalid.get('scan_sparse_frames', 0) + 1
    pending.append((time.monotonic(), message.header))


def odom(message):
    record('/odom', message)
    p, q = message.pose.pose.position, message.pose.pose.orientation
    v, w = message.twist.twist.linear, message.twist.twist.angular
    if not all(math.isfinite(x) for x in (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                          v.x, v.y, v.z, w.x, w.y, w.z)):
        invalid['odom_nonfinite'] = invalid.get('odom_nonfinite', 0) + 1


def wheels(message):
    global max_wheel_speed
    record('/wheel_speeds', message)
    if len(message.data) != 4 or not all(math.isfinite(v) for v in message.data):
        invalid['wheel_speeds_invalid'] = invalid.get('wheel_speeds_invalid', 0) + 1
    else:
        max_wheel_speed = max(max_wheel_speed, *(abs(v) for v in message.data))


def command(message):
    global nonzero_commands
    record('/cmd_vel', message)
    if any(abs(v) > 1e-5 for v in (message.linear.x, message.linear.y, message.linear.z,
                                   message.angular.x, message.angular.y, message.angular.z)):
        nonzero_commands += 1


node.create_subscription(Odometry, '/odom', odom, qos_profile_sensor_data)
node.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
node.create_subscription(Float32MultiArray, '/wheel_speeds', wheels, qos_profile_sensor_data)
node.create_subscription(Imu, '/imu', lambda m: record('/imu', m), qos_profile_sensor_data)
node.create_subscription(Twist, '/cmd_vel', command, qos_profile_sensor_data)
node.create_subscription(OccupancyGrid, '/map', lambda m: record('/map', m),
                         QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
lifecycle = {}
futures = {}
clients = {name: node.create_client(GetState, '/' + name + '/get_state') for name in
           ('map_server', 'amcl', 'slam_toolbox', 'planner_server', 'controller_server', 'bt_navigator')}
started = time.monotonic()
while time.monotonic() - started < args.seconds:
    rclpy.spin_once(node, timeout_sec=0.02)
    for name, client in clients.items():
        if name not in futures and client.service_is_ready():
            futures[name] = client.call_async(GetState.Request())
    while pending and time.monotonic() - pending[0][0] >= 0.3:
        _, header = pending.popleft()
        try:
            buffer.lookup_transform('odom', header.frame_id, rclpy.time.Time.from_msg(header.stamp))
            scan_tf['success'] += 1
        except TransformException as error:
            scan_tf['failure'] += 1
            scan_tf['last_error'] = str(error)[:350]

duration = time.monotonic() - started
report = {'observed_at': datetime.now(timezone.utc).isoformat(), 'duration_s': duration,
          'nodes': sorted('/' + n if ns == '/' else ns + '/' + n
                          for n, ns in node.get_node_names_and_namespaces()
                          if n != node.get_name()),
          'topics': dict(node.get_topic_names_and_types()),
          'actions': dict(node.get_action_names_and_types()), 'streams': {},
          'scan_timestamp_tf': scan_tf, 'invalid_data': invalid,
          'command_messages': len(times.get('/cmd_vel', [])),
          'nonzero_command_messages': nonzero_commands, 'max_abs_wheel_speed': max_wheel_speed}


def endpoint(info):
    return {'node': info.node_name, 'namespace': info.node_namespace,
            'type': info.topic_type, 'reliability': info.qos_profile.reliability.name,
            'durability': info.qos_profile.durability.name}


for topic in ('/odom', '/scan', '/wheel_speeds', '/imu', '/map', '/cmd_vel'):
    ts = times.get(topic, [])
    item = {'count': len(ts), 'hz': (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 else 0,
            'max_receive_gap_s': max((b - a for a, b in zip(ts, ts[1:])), default=None),
            'last_receive_age_s': time.monotonic() - ts[-1] if ts else None,
            'publishers': [endpoint(i) for i in node.get_publishers_info_by_topic(topic)],
            'subscribers': [endpoint(i) for i in node.get_subscriptions_info_by_topic(topic)
                            if i.node_name != node.get_name()]}
    if topic in ages:
        item['stamp_age_s'] = {'min': min(ages[topic]), 'max': max(ages[topic]),
                               'last': ages[topic][-1]}
    report['streams'][topic] = item
if '/odom' in last:
    m = last['/odom']
    report['odom'] = {'frame': m.header.frame_id, 'child': m.child_frame_id,
                       'xy': [m.pose.pose.position.x, m.pose.pose.position.y],
                       'vx': m.twist.twist.linear.x, 'wz': m.twist.twist.angular.z}
if '/scan' in last:
    m = last['/scan']
    valid = [v for v in m.ranges if math.isfinite(v) and m.range_min <= v <= m.range_max]
    report['scan'] = {'frame': m.header.frame_id, 'points': len(m.ranges),
                      'finite_points': len(valid), 'nearest_m': min(valid) if valid else None,
                      'span_rad': m.angle_max - m.angle_min, 'range_max': m.range_max}
if '/wheel_speeds' in last:
    report['last_wheel_speeds'] = list(last['/wheel_speeds'].data)
if '/imu' in last:
    m = last['/imu']
    q, a, w = m.orientation, m.linear_acceleration, m.angular_velocity
    report['imu'] = {'frame': m.header.frame_id,
                      'orientation': [q.x, q.y, q.z, q.w],
                      'orientation_norm': math.sqrt(sum(v*v for v in (q.x, q.y, q.z, q.w))),
                      'acceleration': [a.x, a.y, a.z],
                      'angular_velocity': [w.x, w.y, w.z],
                      'hardware_sensor_validated': False}
if '/map' in last:
    m = last['/map']
    report['map'] = {'frame': m.header.frame_id, 'width': m.info.width,
                     'height': m.info.height, 'resolution': m.info.resolution,
                     'known_cells': sum(v >= 0 for v in m.data)}
for name, future in futures.items():
    if future.done() and future.result():
        lifecycle[name] = future.result().current_state.label
report['lifecycle'] = {name: lifecycle.get(name, 'UNAVAILABLE') for name in clients}
report['transforms'] = {}
for parent, child in (('odom', 'base_footprint'), ('base_footprint', 'base_link'),
                       ('base_link', 'laser_frame'), ('base_footprint', 'laser_frame'),
                       ('map', 'odom'), ('map', 'base_footprint')):
    try:
        transform = buffer.lookup_transform(parent, child, rclpy.time.Time())
        t = transform.transform.translation
        stamp = rclpy.time.Time.from_msg(transform.header.stamp).nanoseconds
        report['transforms'][parent + '->' + child] = {
            'xyz': [t.x, t.y, t.z],
            'age_s': (node.get_clock().now().nanoseconds - stamp) / 1e9 if stamp else None}
    except TransformException as error:
        report['transforms'][parent + '->' + child] = {'error': str(error)[:350]}
report['communication_passed'] = (report['streams']['/odom']['hz'] >= 15
    and report['streams']['/scan']['hz'] >= 8 and report['streams']['/wheel_speeds']['hz'] >= 15
    and all(report['streams'][t]['last_receive_age_s'] is not None
            and report['streams'][t]['last_receive_age_s'] < 0.5 for t in ('/odom', '/scan'))
    and scan_tf['success'] > 0 and scan_tf['failure'] / max(1, scan_tf['success'] + scan_tf['failure']) < 0.05
    and not invalid)
report['navigation_running'] = all(lifecycle.get(n) == 'active' for n in
                                   ('planner_server', 'controller_server', 'bt_navigator'))
print(json.dumps(report, indent=2), flush=True)
node.destroy_node()
rclpy.shutdown()
