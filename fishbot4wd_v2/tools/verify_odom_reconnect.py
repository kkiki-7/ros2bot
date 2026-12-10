"""On-robot regression check. Restarts the agent; never publishes cmd_vel."""
import argparse
import json
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray

parser = argparse.ArgumentParser()
parser.add_argument("--outage", type=float, nargs="*", default=[0, 8, 20])
parser.add_argument("--stable-seconds", type=float, default=60)
args = parser.parse_args()
rclpy.init()
node = Node("codex_odom_reconnect_check")
odom_times = []
wheels = []
frames = set()


def on_odom(msg):
    odom_times.append(time.monotonic())
    frames.add((msg.header.frame_id, msg.child_frame_id))


node.create_subscription(Odometry, "/odom", on_odom, qos_profile_sensor_data)
node.create_subscription(Float32MultiArray, "/wheel_speeds",
                         lambda msg: wheels.append((time.monotonic(), list(msg.data))),
                         qos_profile_sensor_data)


def spin_for(seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=min(0.1, max(0, end - time.monotonic())))


def wait_odom(timeout=30):
    n = len(odom_times)
    start = time.monotonic()
    while len(odom_times) == n and time.monotonic() - start < timeout:
        rclpy.spin_once(node, timeout_sec=0.1)
    return odom_times[-1] - start if len(odom_times) > n else None


def docker(*cmd):
    subprocess.run(["docker", *cmd, "micro_ros"], check=True, timeout=25,
                   stdout=subprocess.DEVNULL)


passed = True
try:
    baseline = wait_odom()
    print(json.dumps({"baseline_first_odom_s": baseline}), flush=True)
    if baseline is None:
        raise RuntimeError("No baseline odom; cannot test recovery")
    spin_for(3)
    for outage in args.outage:
        # Drain callbacks before stopping, so queued pre-stop frames cannot pass.
        if outage == 0:
            docker("restart")
        else:
            docker("stop", "-t", "1")
            spin_for(outage)
            docker("start")
        recovery_start = time.monotonic()
        # Discard queued DDS samples from before the synchronous Docker call.
        spin_for(1)
        observed = wait_odom()
        recovery = time.monotonic() - recovery_start if observed is not None else None
        if recovery is None:
            passed = False
        spin_for(2)
        sample_start = time.monotonic()
        spin_for(12)
        times = [t for t in odom_times if t >= sample_start]
        hz = (len(times)-1)/(times[-1]-times[0]) if len(times)>1 else 0
        passed &= recovery is not None and hz >= 18
        print(json.dumps({"outage_s": outage, "recovery_after_docker_s": recovery,
                          "odom_hz": hz, "frames": len(times)}), flush=True)
    start = time.monotonic()
    spin_for(args.stable_seconds)
    times = [t for t in odom_times if t >= start]
    hz = len(times)/args.stable_seconds
    gaps = [b-a for a,b in zip(times, times[1:])]
    buckets = [sum(start+i <= t < start+i+5 for t in times)/5
               for i in range(0, int(args.stable_seconds)-4, 5)]
    wheel_times = [t for t, _ in wheels if t >= start]
    passed &= hz >= 18 and all(value >= 18 for value in buckets)
    print(json.dumps({"stable_seconds": args.stable_seconds, "odom_hz": hz,
                      "max_gap_s": max(gaps, default=0), "five_second_hz": buckets,
                      "wheel_hz": len(wheel_times)/args.stable_seconds,
                      "frames": sorted(frames), "passed": passed}), flush=True)
finally:
    # Leave the agent running even if an interrupted test stopped it.
    docker("start")
    node.destroy_node()
    rclpy.shutdown()
raise SystemExit(0 if passed else 1)
