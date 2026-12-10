"""Save a unique stationary SLAM checkpoint; never enables motion or restores it.

YAML/image and posegraph/data are distinct artifacts. Partial writes are kept
with status=FAIL for diagnosis. --count schedules attempts, never stops a robot;
the operator must already have disabled motion before every checkpoint.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time
import uuid


def validate_artifacts(directory):
    import yaml
    files = [directory/'map.yaml', directory/'session.posegraph', directory/'session.data']
    for path in files:
        if not path.is_file() or path.stat().st_size == 0:
            raise RuntimeError('missing or empty artifact: '+str(path))
    config = yaml.safe_load(files[0].read_text())
    image = Path(config['image'])
    image = image if image.is_absolute() else directory/image
    if image.resolve().parent != directory.resolve() or not image.is_file() or not image.stat().st_size:
        raise RuntimeError('map image missing or outside checkpoint directory')
    return files+[image]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root', type=Path, required=True)
    parser.add_argument('--count', type=int, default=1)
    parser.add_argument('--interval-seconds', type=float, default=240.)
    args = parser.parse_args()
    if not 1 <= args.count <= 100 or not math.isfinite(args.interval_seconds) or args.interval_seconds < 1:
        parser.error('count must be 1..100 and interval must be finite and >=1 second')
    import rclpy
    from geometry_msgs.msg import Twist
    from lifecycle_msgs.srv import GetState
    from rclpy.node import Node
    from slam_toolbox.srv import SerializePoseGraph
    from std_msgs.msg import String
    import yaml

    rclpy.init(args=[])
    node = Node('fishbot_stationary_checkpoint')
    statuses, commands = [], []

    def gate(msg):
        try:
            statuses.append((time.monotonic(), json.loads(msg.data)))
        except ValueError:
            statuses.append((time.monotonic(), None))

    def cmd(msg):
        commands.append((time.monotonic(), [getattr(v, axis) for v in (msg.linear, msg.angular) for axis in 'xyz']))

    node.create_subscription(String, '/autonomy/gate_status', gate, 10)
    node.create_subscription(Twist, '/cmd_vel', cmd, 10)
    state = node.create_client(GetState, '/slam_toolbox/get_state')
    serialize = node.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')

    def wait(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)

    def call(client, request):
        if not client.wait_for_service(timeout_sec=3):
            raise RuntimeError('required service unavailable: '+client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=15)
        if not future.done() or future.exception():
            raise RuntimeError('service failed or timed out: '+client.srv_name)
        return future.result()

    def stationary():
        now = time.monotonic()
        recent = [value for t, value in commands if now-t <= 1.5]
        if not recent or now-commands[-1][0] > .4 or not all(all(v == 0.0 for v in values) for values in recent):
            raise RuntimeError('no fresh continuous zero command evidence; not a stop command')
        if not statuses or now-statuses[-1][0] > 2.5 or not statuses[-1][1] or statuses[-1][1].get('enabled') is not False:
            raise RuntimeError('gate not confirmed disabled')
        owners = node.get_publishers_info_by_topic('/cmd_vel')
        if len(owners) != 1 or owners[0].node_name != 'fishbot_velocity_gate':
            raise RuntimeError('cmd_vel publisher is not the unique gate')
        if any(n == 'amcl' for n, _ in node.get_node_names_and_namespaces()):
            raise RuntimeError('AMCL present; refuse mapping checkpoint')

    result = 0
    try:
        for index in range(args.count):
            if index:
                wait(args.interval_seconds)
            observation_start = time.monotonic()
            while time.monotonic()-observation_start < 8:
                wait(.1)
                if statuses and commands and time.monotonic()-observation_start >= 1.5:
                    break
            run = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')+'_'+uuid.uuid4().hex[:8]
            directory = args.output_root/run
            directory.mkdir(parents=True, exist_ok=False)
            record = dict(run_id=run, started_utc=datetime.now(timezone.utc).isoformat(), status='FAIL',
                          domain=None, motion_authorized=False, session_base=str(directory/'session'),
                          grid_base=str(directory/'map'), artifacts=None, error=None)
            record['precheck'] = dict(gate_samples=len(statuses), command_samples=len(commands),
                                      last_gate=statuses[-1][1] if statuses else None,
                                      last_command=commands[-1][1] if commands else None)
            try:
                import os
                record['domain'] = os.environ.get('ROS_DOMAIN_ID', '0')
                stationary()
                record['slam_state'] = call(state, GetState.Request()).current_state.label
                if record['slam_state'] != 'active':
                    raise RuntimeError('SLAM not active')
                saver = subprocess.run(['/opt/ros/lyrical/lib/nav2_map_server/map_saver_cli', '-f', str(directory/'map'),
                                        '--ros-args', '-p', 'save_map_timeout:=10.0'],
                                       text=True, capture_output=True, timeout=15)
                (directory/'map_saver.log').write_text(saver.stdout+saver.stderr)
                if saver.returncode:
                    raise RuntimeError('map_saver failed: '+str(saver.returncode))
                # Spin queued status/commands after the blocking external saver.
                wait(.2)
                stationary()
                record['serialize_result'] = call(serialize, SerializePoseGraph.Request(filename=str(directory/'session'))).result
                if record['serialize_result'] != SerializePoseGraph.Response.RESULT_SUCCESS:
                    raise RuntimeError('SLAM serialization refused: '+str(record['serialize_result']))
                files = validate_artifacts(directory)
                # nav2 may write absolute image paths: make checkpoint movable.
                map_yaml = directory/'map.yaml'
                data = yaml.safe_load(map_yaml.read_text())
                data['image'] = Path(data['image']).name
                map_yaml.write_text(yaml.safe_dump(data, sort_keys=False))
                record['artifacts'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
                record['status'] = 'PASS'
            except Exception as exc:
                record['error'] = str(exc)
                result = 1
            record['finished_utc'] = datetime.now(timezone.utc).isoformat()
            (directory/'manifest.json').write_text(json.dumps(record, indent=2))
            print(json.dumps(record), flush=True)
            if result:
                break  # No repeated failure/restart loop.
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return result


if __name__ == '__main__':
    raise SystemExit(main())
