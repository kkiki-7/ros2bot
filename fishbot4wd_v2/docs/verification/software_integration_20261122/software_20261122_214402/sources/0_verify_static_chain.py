"""Bounded, observation-only ROS 2 chain recorder. Never creates motion clients.

Limits come from velocity_gate.health_reason, explorer status freshness and the
existing verify_mapping scan frequency check. PASS is stationary data evidence,
never permission to move. No messages is BLOCKED, never a zero-speed result.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import time


def check(status, reason, data=None):
    return dict(status=status, reason=reason, data=data)


def finite_json(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: finite_json(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [finite_json(item) for item in value]
    return value


class Samples:
    def __init__(self):
        self.times, self.ages, self.last = [], [], None
        self.invalid, self.nonzero, self.stamp_regressions = 0, 0, 0
        self.last_stamp = None

    def add(self, received, age=None, stamp=None):
        self.times.append(received)
        if age is not None:
            self.ages.append(age)
        if stamp is not None:
            if self.last_stamp is not None and stamp < self.last_stamp:
                self.stamp_regressions += 1
            self.last_stamp = stamp

    def summary(self, end, gap_limit=None):
        gaps = [b-a for a, b in zip(self.times, self.times[1:])]
        tail = end-self.times[-1] if self.times else None
        return dict(count=len(self.times),
                    hz=((len(self.times)-1)/(self.times[-1]-self.times[0])
                        if len(self.times) > 1 and self.times[-1] > self.times[0] else None),
                    max_gap_s=max(gaps) if gaps else None,
                    trailing_silence_s=tail,
                    gap_violations=(sum(v > gap_limit for v in gaps) +
                                    int(tail > gap_limit) if gap_limit is not None and tail is not None else None),
                    min_age_s=min(self.ages) if self.ages else None,
                    max_age_s=max(self.ages) if self.ages else None,
                    invalid_count=self.invalid, nonzero_count=self.nonzero,
                    stamp_regressions=self.stamp_regressions, last=self.last)


def sample_check(stats, end, gap_limit=None, stamped=False, min_hz=None):
    data = stats.summary(end, gap_limit)
    if not stats.times:
        return check('BLOCKED', 'no messages; values not measured', data)
    if stats.invalid or stats.nonzero or stats.stamp_regressions:
        return check('FAIL', 'invalid, nonzero or regressing data observed', data)
    if len(stats.times) < 2:
        return check('BLOCKED', 'insufficient samples', data)
    if data['gap_violations']:
        return check('FAIL', 'message gap exceeds existing freshness budget', data)
    if stamped and (not stats.ages or min(stats.ages) < -.1 or max(stats.ages) >= .5):
        return check('FAIL', 'stamp outside gate freshness window [-0.1, 0.5)', data)
    if min_hz is not None and data['hz'] < min_hz:
        return check('FAIL', 'rate below existing verifier minimum', data)
    return check('PASS', 'observed samples satisfy stationary checks', data)


def overall(checks):
    states = {v['status'] for v in checks.values()}
    return 'FAIL' if 'FAIL' in states else 'BLOCKED' if 'BLOCKED' in states else 'PASS'


def command(args):
    try:
        result = subprocess.run(args, text=True, capture_output=True, timeout=8)
        return dict(command=args, returncode=result.returncode, stdout=result.stdout, stderr=result.stderr)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return dict(command=args, returncode=None, stdout=None, error=str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=30)
    parser.add_argument('--output-dir', type=Path, required=True, help='must not already exist')
    parser.add_argument('--mode', choices=('mapping', 'localization'), default='mapping')
    parser.add_argument('--physical-inhibit-confirmed', action='store_true',
                        help='operator confirmed motor drive physically inhibited; not inferred from ROS')
    parser.add_argument('--config', type=Path, action='append', default=[])
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 2 <= args.seconds <= 300:
        parser.error('--seconds must be in [2, 300]')
    args.output_dir.mkdir(parents=True, exist_ok=False)

    import rclpy
    from geometry_msgs.msg import Twist, TwistStamped
    from lifecycle_msgs.srv import GetState
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rcl_interfaces.srv import GetParameters
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import Float32MultiArray, String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener

    rclpy.init(args=[])
    node = Node('fishbot_static_chain_observer')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    started, stamp = time.monotonic(), datetime.now(timezone.utc).isoformat()
    topics = {'/scan': LaserScan, '/odom': Odometry, '/imu': Imu,
              '/wheel_speeds': Float32MultiArray, '/cmd_vel': Twist,
              '/autonomy/cmd_vel_raw': TwistStamped, '/autonomy/gate_status': String,
              '/autonomy/exploration_status': String, '/map': OccupancyGrid}
    samples = {topic: Samples() for topic in topics}
    edges, tf_ages, tf_errors, pending_scans = {}, {}, {}, []
    scan_tf = dict(ok=0, failed=0, errors=[])
    raw = (args.output_dir/'messages.jsonl').open('x', encoding='utf-8')
    events = (args.output_dir/'events.jsonl').open('x', encoding='utf-8')
    exception = None

    def log(stream, item):
        stream.write(json.dumps(finite_json(item), allow_nan=False, default=str)+'\n')

    def receive(topic, msg):
        stats = samples[topic]
        elapsed = time.monotonic()-started
        header = getattr(msg, 'header', None)
        ns = header.stamp.sec*10**9+header.stamp.nanosec if header else None
        age = (node.get_clock().now().nanoseconds-ns)/1e9 if ns is not None else None
        stats.add(elapsed, age, ns)
        item = message_to_ordereddict(msg)
        log(raw, dict(t_s=elapsed, topic=topic, data=item))
        if topic in ('/autonomy/gate_status', '/autonomy/exploration_status'):
            try:
                stats.last = json.loads(msg.data)
                if not isinstance(stats.last, dict) or type(stats.last.get('enabled')) is not bool:
                    raise ValueError('missing boolean enabled')
                if stats.last['enabled']:
                    stats.nonzero += 1
                if topic.endswith('gate_status') and (stats.last.get('health_reason') or stats.last.get('fault_reason')):
                    stats.invalid += 1
            except (ValueError, TypeError):
                stats.invalid += 1
        elif topic in ('/cmd_vel', '/autonomy/cmd_vel_raw'):
            twist = msg if topic == '/cmd_vel' else msg.twist
            values = [getattr(v, axis) for v in (twist.linear, twist.angular) for axis in 'xyz']
            stats.last = values
            if not all(math.isfinite(v) for v in values):
                stats.invalid += 1
            elif any(v != 0.0 for v in values):
                stats.nonzero += 1
        elif topic == '/scan':
            finite = sum(math.isfinite(v) and msg.range_min <= v <= msg.range_max for v in msg.ranges)
            stats.last = dict(frame=header.frame_id, points=len(msg.ranges), valid_returns=finite)
            if header.frame_id != 'laser_frame' or finite < 20:
                stats.invalid += 1
            pending_scans.append((elapsed, header))
        elif topic == '/odom':
            p, q, t = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
            values = [p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                      t.linear.x, t.linear.y, t.linear.z, t.angular.x, t.angular.y, t.angular.z]
            stats.last = dict(frame=header.frame_id, child=msg.child_frame_id, values=values)
            if (header.frame_id != 'odom' or msg.child_frame_id != 'base_footprint'
                    or not all(math.isfinite(v) for v in values)
                    or not .99 <= sum(v*v for v in values[3:7]) <= 1.01):
                stats.invalid += 1
            if abs(t.linear.x) >= .01 or abs(t.angular.z) >= .03:
                stats.nonzero += 1
        elif topic == '/map':
            stats.last = dict(frame=header.frame_id, width=msg.info.width, height=msg.info.height,
                              resolution=msg.info.resolution, known_cells=sum(v >= 0 for v in msg.data))
            if (header.frame_id != 'map' or not msg.info.width or not msg.info.height
                    or len(msg.data) != msg.info.width*msg.info.height or not any(v >= 0 for v in msg.data)):
                stats.invalid += 1
        elif topic == '/wheel_speeds':
            stats.last = list(msg.data)
            if len(msg.data) != 4 or not all(math.isfinite(v) for v in msg.data):
                stats.invalid += 1
        elif topic == '/imu':
            values = [getattr(v, axis) for v in (msg.angular_velocity, msg.linear_acceleration) for axis in 'xyz']
            stats.last = dict(frame=header.frame_id, values=values)
            if not all(math.isfinite(v) for v in values):
                stats.invalid += 1

    for topic, msg_type in topics.items():
        qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
               if topic == '/map' else qos_profile_sensor_data)
        node.create_subscription(msg_type, topic, lambda msg, t=topic: receive(t, msg), qos)

    def on_tf(msg, info, topic):
        gid_value = info['publisher_gid'] if isinstance(info, dict) else info.publisher_gid
        gid = bytes(gid_value['data'] if isinstance(gid_value, dict) else gid_value).hex()
        log(raw, dict(t_s=time.monotonic()-started, topic=topic, gid=gid,
                      data=message_to_ordereddict(msg)))
        for transform in msg.transforms:
            edge = transform.header.frame_id+'->'+transform.child_frame_id
            edges.setdefault(edge, set()).add(gid)

    def dynamic_tf(msg, info):
        on_tf(msg, info, '/tf')

    def static_tf(msg, info):
        on_tf(msg, info, '/tf_static')

    node.create_subscription(TFMessage, '/tf', dynamic_tf, qos_profile_sensor_data)
    node.create_subscription(TFMessage, '/tf_static', static_tf,
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    lifecycle = {}
    requests, params = {}, {}
    for name in ('slam_toolbox', 'map_server', 'amcl', 'controller_server', 'planner_server', 'bt_navigator'):
        requests[name] = (node.create_client(GetState, '/'+name+'/get_state'), None)
    param_names = {
        'fishbot_velocity_gate': ['max_linear_speed', 'max_angular_speed', 'max_run_seconds'],
        'fishbot_frontier_explorer': ['max_run_seconds', 'max_recovery_attempts'],
        'controller_server': ['FollowPath.desired_linear_vel', 'FollowPath.allow_reversing',
                              'FollowPath.use_regulated_linear_velocity_scaling'],
        'slam_toolbox': ['restamp_tf', 'scan_topic', 'map_frame', 'odom_frame', 'base_frame'],
        'amcl': ['transform_tolerance', 'base_frame_id', 'odom_frame_id', 'global_frame_id'],
    }
    param_requests = {n: (node.create_client(GetParameters, '/'+n+'/get_parameters'), None) for n in param_names}

    def endpoint(info):
        return dict(node=info.node_namespace.rstrip('/')+'/'+info.node_name,
                    gid=bytes(info.endpoint_gid).hex(), type=info.topic_type,
                    qos=str(info.qos_profile))

    def snapshot():
        return dict(nodes=[ns.rstrip('/')+'/'+n for n, ns in node.get_node_names_and_namespaces()],
                    topics=dict(node.get_topic_names_and_types()),
                    endpoints={t: dict(publishers=[endpoint(v) for v in node.get_publishers_info_by_topic(t)],
                                       subscribers=[endpoint(v) for v in node.get_subscriptions_info_by_topic(t)]) for t in topics},
                    config_service_count=node.count_services('/fishbot_config'),
                    config_servers=[dict(node=i.node_namespace.rstrip('/')+'/'+i.node_name,
                                         gids=str(i.endpoint_gids), endpoint_count=i.endpoint_count, type=i.service_type)
                                    for i in node.get_servers_info_by_service('/fishbot_config')])

    system = dict(agent=command(['docker', 'inspect', 'micro_ros', '--format', '{{json .State}}']),
                  processes=command(['ps', '-eo', 'pid,ppid,lstart,etime,pcpu,pmem,args']))
    initial, final, next_snapshot = None, None, 1.0
    last_tf_poll = 0
    try:
        while time.monotonic()-started < args.seconds:
            rclpy.spin_once(node, timeout_sec=.02)
            # TF listener and raw TF recorder have separate callbacks. Drain
            # already-ready callbacks before judging latest TF freshness, so
            # callback ordering cannot make a fresh queued TF appear stale.
            for _ in range(16):
                rclpy.spin_once(node, timeout_sec=0)
            elapsed = time.monotonic()-started
            for name, (client, future) in list(requests.items()):
                if future is None and client.service_is_ready():
                    requests[name] = (client, client.call_async(GetState.Request()))
                elif future is not None and future.done() and name not in lifecycle:
                    try:
                        lifecycle[name] = future.result().current_state.label
                    except Exception as exc:
                        lifecycle[name] = 'error: '+str(exc)
            for name, (client, future) in list(param_requests.items()):
                if future is None and client.service_is_ready():
                    param_requests[name] = (client, client.call_async(GetParameters.Request(names=param_names[name])))
                elif future is not None and future.done() and name not in params:
                    try:
                        params[name] = dict(zip(param_names[name], [message_to_ordereddict(v) for v in future.result().values]))
                    except Exception as exc:
                        params[name] = dict(error=str(exc))
            while pending_scans and elapsed-pending_scans[0][0] >= .4:
                _, header = pending_scans.pop(0)
                try:
                    buffer.lookup_transform('odom', header.frame_id, rclpy.time.Time.from_msg(header.stamp))
                    scan_tf['ok'] += 1
                except TransformException as exc:
                    scan_tf['failed'] += 1
                    if len(scan_tf['errors']) < 10:
                        scan_tf['errors'].append(str(exc))
            if elapsed >= next_snapshot:
                current = snapshot()
                if initial is None:
                    initial = current
                log(events, dict(t_s=elapsed, graph=current, loadavg=os.getloadavg(),
                                 cpu=command(['ps', '-eo', 'pid,comm,pcpu,pmem'])))
                next_snapshot += 2.0
            if elapsed-last_tf_poll > .2:
                last_tf_poll = elapsed
                for parent, child in (('odom', 'base_footprint'), ('base_footprint', 'laser_frame'),
                                      ('map', 'odom'), ('map', 'base_footprint')):
                    edge = parent+'->'+child
                    try:
                        tf = buffer.lookup_transform(parent, child, rclpy.time.Time())
                        age = (node.get_clock().now().nanoseconds-rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds)/1e9
                        tf_ages.setdefault(edge, []).append(age)
                    except TransformException as exc:
                        tf_errors[edge] = dict(count=tf_errors.get(edge, {}).get('count', 0)+1, last_error=str(exc))
        final = snapshot()
    except (Exception, KeyboardInterrupt) as exc:
        import traceback
        traceback.print_exc()
        exception = repr(exc)
    finally:
        elapsed = time.monotonic()-started
        raw.close()
        events.close()
        node.destroy_node()
        rclpy.shutdown()

    checks = {t: sample_check(s, elapsed, .4 if t in ('/scan', '/odom', '/imu', '/wheel_speeds', '/cmd_vel') else
                             2.5 if t.startswith('/autonomy/') and t.endswith('_status') else None,
                             t in ('/scan', '/odom'), 8 if t == '/scan' else None)
              for t, s in samples.items()}
    # No Nav2 goal is expected: an inactive raw command topic may be silent.
    if not samples['/autonomy/cmd_vel_raw'].times:
        checks['/autonomy/cmd_vel_raw'] = check('NOT_TESTED', 'no goal sent; raw command silence is not a measured zero')
    if samples['/map'].times and not samples['/map'].invalid:
        checks['/map'] = check('PASS', 'valid cached map; periodic publication not required', samples['/map'].summary(elapsed))
    checks['physical_inhibit'] = check('PASS' if args.physical_inhibit_confirmed else 'BLOCKED',
                                        'operator confirmation' if args.physical_inhibit_confirmed else 'not confirmed by operator')
    if exception:
        checks['observer'] = check('FAIL', exception)
    checks['scan_stamp_tf'] = check('BLOCKED' if not scan_tf['ok'] and not scan_tf['failed'] else
                                     'FAIL' if scan_tf['failed'] else 'PASS',
                                     'scan-time odom TF after 0.4 s observation delay', scan_tf)
    graph = final or initial
    if graph:
        for topic, field, expected_node in (('/cmd_vel', 'publishers', '/fishbot_velocity_gate'),
                                            ('/cmd_vel', 'subscribers', '/fishbot_motion_control'),
                                            ('/odom', 'publishers', '/fishbot_motion_control'),
                                            ('/scan', 'publishers', None),
                                            ('/autonomy/cmd_vel_raw', 'publishers', '/controller_server')):
            found = graph['endpoints'][topic][field]
            # A passive observer is itself a subscriber. Count board endpoints,
            # retain all readers in evidence, never call the recorder a board.
            required = ([v for v in found if v['node'] == expected_node]
                        if field == 'subscribers' and expected_node else found)
            checks[topic+':'+field] = check('BLOCKED' if not required else 'PASS' if len(required) == 1 and
                (expected_node is None or required[0]['node'] == expected_node) else 'FAIL', 'required unique production endpoint', found)
        servers = graph['config_servers']
        count = graph['config_service_count']
        checks['config_servers'] = check('BLOCKED' if not count else 'PASS' if count == 1 else 'FAIL',
                                         'one ROS server; DDS request/reply endpoints counted separately',
                                         dict(service_count=count, endpoints=servers))
        dup = [n for n, count in Counter(graph['nodes']).items() if count > 1]
        checks['unique_nodes'] = check('FAIL' if dup else 'PASS', 'duplicate fully qualified names', dup)
        nodes = set(graph['nodes'])
        conflict = '/slam_toolbox' in nodes and '/amcl' in nodes
        checks['map_tf_mode'] = check('FAIL' if conflict else 'PASS', 'SLAM and AMCL must not coexist', sorted(nodes))
        required_types = {'/scan': 'sensor_msgs/msg/LaserScan', '/odom': 'nav_msgs/msg/Odometry',
                          '/imu': 'sensor_msgs/msg/Imu', '/wheel_speeds': 'std_msgs/msg/Float32MultiArray',
                          '/cmd_vel': 'geometry_msgs/msg/Twist',
                          '/autonomy/cmd_vel_raw': 'geometry_msgs/msg/TwistStamped'}
        for topic, expected in required_types.items():
            publishers = graph['endpoints'][topic]['publishers']
            checks['type:'+topic] = check('BLOCKED' if not publishers else 'PASS' if
                all(i['type'] == expected for i in publishers) else 'FAIL', 'publisher message type', publishers)
        if initial and final:
            vanished = sorted(set(initial['nodes'])-set(final['nodes']))
            checks['node_disappearance'] = check('FAIL' if vanished else 'PASS',
                                                  'graph visibility only; does not prove process exit code', vanished)
    def parameter(name, key):
        value = params.get(name, {}).get(key, {})
        return (value.get('integer_value') if value.get('type') == 2 else
                value.get('double_value') if value.get('type') == 3 else
                value.get('bool_value') if value.get('type') == 1 else None)
    for label, values in {
            'linear_speed_source': [parameter('controller_server', 'FollowPath.desired_linear_vel'),
                                    parameter('fishbot_velocity_gate', 'max_linear_speed')],
            'run_budget_source': [parameter('fishbot_velocity_gate', 'max_run_seconds'),
                                 parameter('fishbot_frontier_explorer', 'max_run_seconds')],
    }.items():
        checks['parameters:'+label] = check('BLOCKED' if None in values else 'PASS' if
            all(type(v) in (float, int) and math.isfinite(v) and v > 0 for v in values) and
            math.isclose(values[0], values[1], abs_tol=1e-6) else 'FAIL', 'same positive source required', values)
    for key in ('FollowPath.allow_reversing', 'FollowPath.use_regulated_linear_velocity_scaling'):
        value = parameter('controller_server', key)
        checks['parameters:'+key] = check('BLOCKED' if value is None else 'PASS' if value is False else 'FAIL',
                                           'existing execution-plan value false required', value)
    for edge in ('odom->base_footprint', 'base_footprint->base_link', 'base_link->laser_frame', 'map->odom'):
        owners = edges.get(edge, set())
        checks['tf_owner:'+edge] = check('BLOCKED' if not owners else 'PASS' if len(owners) == 1 else 'FAIL',
                                         'one publisher GID per TF edge', sorted(owners))
    parents = {}
    for edge in edges:
        parent, child = edge.split('->')
        parents.setdefault(child, set()).add(parent)
    conflicts = {child: sorted(values) for child, values in parents.items() if len(values) > 1}
    checks['tf_parent_conflicts'] = check('FAIL' if conflicts else 'PASS', 'one parent per child frame', conflicts)
    for edge in ('odom->base_footprint', 'map->odom', 'map->base_footprint'):
        ages = tf_ages.get(edge, [])
        future_limit = .3
        if args.mode == 'localization' and edge == 'map->odom':
            future_limit = params.get('amcl', {}).get('transform_tolerance', {}).get('double_value')
            if future_limit is None:
                checks['tf_age:'+edge] = check('BLOCKED', 'AMCL TF future tolerance not measured')
                continue
            future_limit += .1
        checks['tf_age:'+edge] = check('BLOCKED' if not ages else
                                      'PASS' if min(ages) >= -future_limit and max(ages) < .5 else 'FAIL',
                                      'gate chain freshness; direct AMCL edge uses measured future tolerance',
                                      dict(min_age_s=min(ages) if ages else None, max_age_s=max(ages) if ages else None,
                                           lookup_failures=tf_errors.get(edge)))
    required_lifecycle = ('slam_toolbox',) if args.mode == 'mapping' else ('map_server', 'amcl')
    for n in required_lifecycle+('controller_server', 'planner_server', 'bt_navigator'):
        checks['lifecycle:'+n] = check('BLOCKED' if n not in lifecycle else
                                       'PASS' if lifecycle[n] == 'active' else 'FAIL', 'active required', lifecycle.get(n))
    agent = system['agent']
    try:
        agent_running = json.loads(agent['stdout'])['Running'] if agent['returncode'] == 0 else None
    except (KeyError, TypeError, ValueError):
        agent_running = None
    checks['agent'] = check('BLOCKED' if agent_running is None else 'PASS' if agent_running else 'FAIL',
                            'existing micro_ros container status; not restarted', agent)
    report = dict(schema_version=1, started_utc=stamp, finished_utc=datetime.now(timezone.utc).isoformat(),
                  duration_s=elapsed, mode=args.mode, domain=os.environ.get('ROS_DOMAIN_ID', '0'),
                  evidence='isolated' if os.environ.get('ROS_DOMAIN_ID') == '91' else 'stationary_ros_observation',
                  motion_authorized=False, motion_ready=False, physical_inhibit_confirmed=args.physical_inhibit_confirmed,
                  battery=None, battery_reason='not measured', checks=checks, status=overall(checks),
                  lifecycle=lifecycle, parameters=params, initial_graph=initial, final_graph=final, system=system,
                  untested=['physical obstacle clearance', 'real contact detection', 'recovery action branches',
                            'IMU units/axes/covariance', 'firmware identity', 'motion safety', 'map quality'])
    (args.output_dir/'check.json').write_text(json.dumps(finite_json(report), indent=2, allow_nan=False), encoding='utf-8')
    record = ['# Stationary ROS observation', '', 'RUN_ID: '+args.output_dir.name,
              'Started UTC: '+stamp, 'Finished UTC: '+report['finished_utc'],
              'Evidence: '+report['evidence'], 'Status: '+report['status'],
              'Motion ready: false', '',
              'Physical inhibit: operator-confirmed' if args.physical_inhibit_confirmed else
              'Physical inhibit: not confirmed',
              'Site clearance / battery / payload / photos: null (operator evidence pending)', '',
              '| Check | Status | Reason |', '|---|---|---|']
    record += ['| '+name+' | '+value['status']+' | '+value['reason'].replace('|', '/')+' |'
               for name, value in checks.items()]
    (args.output_dir/'RECORD.md').write_text('\n'.join(record)+'\n', encoding='utf-8')
    config_dir = args.output_dir/'configs'
    config_dir.mkdir()
    origins = [Path(__file__)]+args.config
    missing_configs = []
    for i, path in enumerate(origins):
        if path.is_file():
            (config_dir/(str(i)+'_'+path.name)).write_bytes(path.read_bytes())
        else:
            missing_configs.append(str(path))
    manifest = dict(run_id=args.output_dir.name, sources=[str(p) for p in origins], missing_configs=missing_configs,
                    files={str(p.relative_to(args.output_dir)): hashlib.sha256(p.read_bytes()).hexdigest()
                           for p in args.output_dir.rglob('*') if p.is_file()})
    (args.output_dir/'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(json.dumps(dict(status=report['status'], output_dir=str(args.output_dir), motion_ready=False)))
    return 1 if report['status'] == 'FAIL' else 2 if report['status'] == 'BLOCKED' else 0


if __name__ == '__main__':
    raise SystemExit(main())
