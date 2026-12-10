"""Observe disabled navigation, or supervise one explicitly requested bounded run."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.msg import SpeedLimit
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool

parser = argparse.ArgumentParser()
parser.add_argument("--start", action="store_true")
parser.add_argument("--seconds", type=float, default=12)
parser.add_argument(
    "--max-run-seconds",
    type=float,
    default=None,
    help="max_run_seconds passed to the autonomy launch (recorded for timeout analysis)",
)
parser.add_argument("--output", required=True)
args = parser.parse_args()
if not math.isfinite(args.seconds) or args.seconds <= 0:
    parser.error("--seconds must be positive and finite")
if args.max_run_seconds is not None and (
        not math.isfinite(args.max_run_seconds) or args.max_run_seconds <= 0):
    parser.error("--max-run-seconds must be positive and finite")
rclpy.init()
node = Node("fishbot_autonomy_observer")
report = dict(start_requested=args.start, gate=[], exploration=[], lifecycle={},
              command_count=0, nonzero_command_count=0, scan_count=0, odom_count=0,
              schema_version=2, cmd_vel_samples=[], raw_cmd_vel_samples=[],
              gate_samples=[], exploration_samples=[], speed_limit_samples=[], map_samples=[],
              odom_samples=[], status_errors=[], max_run_seconds=None,
              observer_requested_seconds=args.seconds)
odom_positions = []
observer_started = time.monotonic()
run_started_monotonic = None
phase = "preflight"


def sample_time():
    """Return run-relative time and phase without changing old report fields."""
    if run_started_monotonic is None:
        return None, "preflight"
    return max(0.0, time.monotonic() - run_started_monotonic), phase


def timed(item):
    t_s, sample_phase = sample_time()
    return dict(item, t_s=t_s, phase=sample_phase)


def command(message):
    report["command_count"] += 1
    if abs(message.linear.x) > .0001 or abs(message.angular.z) > .0001:
        report["nonzero_command_count"] += 1
    report["last_command"] = [message.linear.x, message.angular.z]
    report["cmd_vel_samples"].append(timed({
        "linear_x": float(message.linear.x),
        "angular_z": float(message.angular.z),
    }))


def raw_command(message):
    report["raw_cmd_vel_samples"].append(timed({
        "linear_x": float(message.twist.linear.x),
        "angular_z": float(message.twist.angular.z),
    }))


def speed_limit(message):
    report["speed_limit_samples"].append(timed({
        "speed_limit": float(message.speed_limit), "percentage": message.percentage,
        "publishers": [{"node_name": info.node_name,
                        "node_namespace": info.node_namespace}
                       for info in node.get_publishers_info_by_topic("/speed_limit")],
    }))


def status_json(message, topic):
    try:
        item = json.loads(message.data)
        if not isinstance(item, dict):
            raise ValueError("status is not an object")
        return item
    except (TypeError, ValueError) as exc:
        report["status_errors"].append(timed({
            "topic": topic, "raw": message.data, "error": str(exc)}))
        return None


def gate_status(message):
    item = status_json(message, "/autonomy/gate_status")
    if item is None:
        return
    report["gate"].append(item)
    report["gate_samples"].append(timed(item))


def exploration_status(message):
    item = status_json(message, "/autonomy/exploration_status")
    if item is not None:
        report["exploration"].append(item)
        report["exploration_samples"].append(timed(item))


def odom(message):
    report["odom_count"] += 1
    p = message.pose.pose.position
    odom_positions.append((p.x, p.y))
    report["odom_samples"].append(timed({"x": p.x, "y": p.y,
        "linear_x": message.twist.twist.linear.x,
        "angular_z": message.twist.twist.angular.z}))


def grid(message):
    report["map"] = dict(width=message.info.width, height=message.info.height,
                         known_cells=sum(v >= 0 for v in message.data),
                         occupied_cells=sum(v >= 50 for v in message.data),
                         resolution=message.info.resolution)
    report["map_samples"].append(timed(report["map"]))


node.create_subscription(Twist, "/cmd_vel", command, 10)
node.create_subscription(TwistStamped, "/autonomy/cmd_vel_raw", raw_command, 10)
node.create_subscription(SpeedLimit, "/speed_limit", speed_limit, qos_profile_sensor_data)
node.create_subscription(String, "/autonomy/gate_status", gate_status, 10)
node.create_subscription(String, "/autonomy/exploration_status", exploration_status, 10)
node.create_subscription(LaserScan, "/scan", lambda m: report.update(scan_count=report["scan_count"]+1), qos_profile_sensor_data)
node.create_subscription(Odometry, "/odom", odom, qos_profile_sensor_data)
node.create_subscription(OccupancyGrid, "/map", grid, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
explore = node.create_client(SetBool, "/autonomy/explore")
gate = node.create_client(SetBool, "/autonomy/enable_motion")


def wait(seconds):
    end = time.monotonic()+seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.05)


def call(client, value):
    if not client.wait_for_service(timeout_sec=3):
        return dict(success=False, message="service unavailable")
    future = client.call_async(SetBool.Request(data=value))
    rclpy.spin_until_future_complete(node, future, timeout_sec=3)
    if not future.done():
        return dict(success=False, message="service timed out")
    return dict(success=future.result().success, message=future.result().message)


def read_run_limit(name):
    client = node.create_client(GetParameters, f"/{name}/get_parameters")
    if not client.wait_for_service(timeout_sec=2):
        raise RuntimeError(f"cannot read {name}.max_run_seconds")
    future = client.call_async(GetParameters.Request(names=["max_run_seconds"]))
    rclpy.spin_until_future_complete(node, future, timeout_sec=2)
    if not future.done() or future.exception() is not None:
        raise RuntimeError(f"cannot read {name}.max_run_seconds")
    values = future.result().values
    if not values or values[0].type not in (2, 3):
        raise RuntimeError(f"invalid {name}.max_run_seconds")
    value = values[0].integer_value if values[0].type == 2 else values[0].double_value
    if not math.isfinite(value) or value <= 0:
        raise RuntimeError(f"invalid {name}.max_run_seconds")
    return float(value)


try:
    wait(4)
    for name in ("controller_server", "planner_server", "bt_navigator"):
        client = node.create_client(GetState, f"/{name}/get_state")
        if client.wait_for_service(timeout_sec=1):
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2)
            if future.done():
                report["lifecycle"][name] = future.result().current_state.label
    if args.start:
        assert report["lifecycle"] == dict.fromkeys(("controller_server", "planner_server", "bt_navigator"), "active")
        assert report["scan_count"] >= 20 and report["odom_count"] >= 30
        healthy = report["gate"] and report["gate"][-1].get("health_reason") == ""
        assert healthy, "motion gate health check is not clear"
        limits = {name: read_run_limit(name) for name in
                  ("fishbot_velocity_gate", "fishbot_frontier_explorer")}
        report["launch_run_limits"] = limits
        if len(set(limits.values())) != 1:
            raise RuntimeError("gate/explorer max_run_seconds differ; do not start")
        report["max_run_seconds"] = next(iter(limits.values()))
        if args.max_run_seconds is not None and not math.isclose(
                args.max_run_seconds, report["max_run_seconds"], abs_tol=1e-6):
            raise RuntimeError("--max-run-seconds differs from launch; do not start")
        # Origin precedes the enable request, so startup callbacks are timed too.
        run_started_monotonic = time.monotonic()
        report["run_start_unix_s"] = time.time()
        report["run_started_monotonic"] = run_started_monotonic
        phase = "run"
        report["start_response"] = call(explore, True)
        if report["start_response"]["success"]:
            start_deadline = time.monotonic() + 12
            while time.monotonic() < start_deadline:
                wait(.25)
                active = (report["gate"] and report["gate"][-1].get("enabled", False) and
                          report["exploration"] and
                          any(item.get("state") in ("started", "navigating")
                              for item in report["exploration"][-3:]))
                if active:
                    report["run_started"] = True
                    break
                refused = any(item.get("state") in ("motion_gate_refused_start",
                                                       "map_stale",
                                                       "map_tf_missing")
                              for item in report["exploration"][-3:])
                if refused:
                    break
        report["run_started"] = report.get("run_started", False)
        if report["run_started"]:
            run_start = run_started_monotonic
            deadline = run_start + args.seconds
            next_progress = run_start
            print(json.dumps({"event": "run_started", "run_started": True}), flush=True)
            while time.monotonic() < deadline:
                wait(min(1.0, deadline-time.monotonic()))
                report["elapsed_s"] = time.monotonic() - run_start
                if time.monotonic() >= next_progress:
                    print(json.dumps({"event": "progress", "elapsed_s": report["elapsed_s"],
                                      "gate": report["gate"][-1] if report["gate"] else None,
                                      "exploration": report["exploration"][-1] if report["exploration"] else None,
                                      "map": report.get("map"),
                                      "nonzero_command_count": report["nonzero_command_count"]}), flush=True)
                    next_progress = time.monotonic() + 30
                if report["exploration"] and not report["exploration"][-1].get("enabled", False):
                    terminal = next((item for item in reversed(report["exploration"])
                                     if not item.get("enabled", False) and
                                     item.get("state") not in ("goal_finished", "ready_disabled")),
                                    report["exploration"][-1])
                    report["ended_early"] = terminal.get("state", "exploration disabled")
                    break
                if report["exploration"] and report["exploration"][-1].get("state") in (
                        "no_reachable_frontiers", "map_stale", "map_tf_missing"):
                    report["ended_early"] = report["exploration"][-1]["state"]
                    break
        else:
            report["ended_early"] = "exploration did not enter started state"
    else:
        wait(args.seconds)
except KeyboardInterrupt:
    report["termination_reason"] = "keyboard_interrupt"
except Exception as exc:
    report["termination_reason"] = "observer_error"
    report["observer_error"] = str(exc)
    raise
finally:
    if run_started_monotonic is not None:
        report["elapsed_s"] = time.monotonic() - run_started_monotonic
        report["stop_initiated_s"] = report["elapsed_s"]
    report.setdefault("termination_reason", report.get("ended_early", "observer_duration_finished"))
    phase = "cleanup"
    if args.start:
        report["stop_response"] = call(explore, False)
        report["disable_response"] = call(gate, False)
        wait(1)
    if odom_positions:
        x, y = odom_positions[0]
        report["maximum_odom_displacement_m"] = max(((px-x)**2+(py-y)**2)**.5 for px, py in odom_positions)
    report["observer_elapsed_s"] = time.monotonic() - observer_started
    report["cmd_vel_publishers"] = [p.node_name for p in node.get_publishers_info_by_topic("/cmd_vel")]
    Path(args.output).write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({"event": "report_saved", "output": args.output,
                      "elapsed_s": report.get("elapsed_s"),
                      "termination_reason": report["termination_reason"]}), flush=True)
    node.destroy_node()
    rclpy.shutdown()
