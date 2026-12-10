#!/usr/bin/env python3
"""Field check of heading estimates: /odom wz vs /imu gz vs EKF yaw.

OBSERVE ONLY. This script never publishes cmd_vel (nor anything else); the
turn must be done by hand (push the robot) or by a command the user confirmed
separately.

Phases
  1. STILL : robot at rest for --still-seconds (default 10). Reports yaw drift of
             every source over this window.
  2. TURN  : operator rotates the robot one full turn in place, then presses Enter
             (or --turn-timeout expires). Reports the integrated rotation of
             /odom wz, /imu gz, /odometry/filtered yaw and (optional) map->base_footprint yaw.
             Expected for a true 360 deg turn: about 6.283 rad / 360 deg.

Usage
  /usr/bin/python3 ~/fishbot4wd_v2/tools/verify_ekf_heading.py [--still-seconds 10]
      [--turn-timeout 120] [--no-tf] [--json out.json]

Integration uses receive time (not header stamps) because board stamps can be offset
over Wi-Fi; samples separated by more than --max-gap seconds are not integrated and are counted.
"""
import argparse
import json
import math
import sys
import threading
import time


def yaw_from_quat(x, y, z, w):
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class RateIntegrator:
    """Trapezoidal integral of an angular rate sampled at irregular receive times."""

    def __init__(self, max_gap=0.5):
        self.max_gap = max_gap
        self.total = 0.0
        self.gaps = 0
        self.count = 0
        self._t = None
        self._w = None

    def add(self, t, w):
        self.count += 1
        if self._t is not None:
            dt = t - self._t
            if 0.0 < dt <= self.max_gap:
                self.total += 0.5 * (w + self._w) * dt
            elif dt > self.max_gap:
                self.gaps += 1
        self._t, self._w = t, w


class YawUnwrapper:
    """Accumulates continuous yaw from wrapped samples; reports change since first sample."""

    def __init__(self):
        self.first = None
        self.last_raw = None
        self.unwrapped = 0.0
        self.count = 0

    def add(self, yaw):
        self.count += 1
        if self.first is None:
            self.first = yaw
            self.last_raw = yaw
            return
        delta = math.atan2(math.sin(yaw - self.last_raw), math.cos(yaw - self.last_raw))
        self.unwrapped += delta
        self.last_raw = yaw

    @property
    def total(self):
        return self.unwrapped


def snapshot(sources):
    return {name: obj.total for name, obj in sources.items()}


def delta(after, before):
    return {k: after[k] - before[k] for k in after}


def fmt(rad):
    return f"{rad:+.4f} rad ({math.degrees(rad):+8.2f} deg)"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--still-seconds", type=float, default=10.0)
    parser.add_argument("--turn-timeout", type=float, default=120.0)
    parser.add_argument("--max-gap", type=float, default=0.5)
    parser.add_argument("--no-tf", action="store_true", help="do not sample map->base_footprint")
    parser.add_argument("--json", help="write result as JSON to this path")
    args = parser.parse_args(argv)

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    rclpy.init()
    node = Node("fishbot_verify_ekf_heading")

    odom_wz = RateIntegrator(args.max_gap)
    imu_gz = RateIntegrator(args.max_gap)
    ekf_yaw = YawUnwrapper()
    map_yaw = YawUnwrapper()
    odom_yaw = YawUnwrapper()
    sources = {"odom_wz_integral": odom_wz, "imu_gz_integral": imu_gz,
               "odom_pose_yaw": odom_yaw, "ekf_yaw": ekf_yaw, "map_tf_yaw": map_yaw}

    def on_odom(msg):
        odom_wz.add(time.monotonic(), msg.twist.twist.angular.z)
        q = msg.pose.pose.orientation
        odom_yaw.add(yaw_from_quat(q.x, q.y, q.z, q.w))

    def on_imu(msg):
        imu_gz.add(time.monotonic(), msg.angular_velocity.z)

    def on_ekf(msg):
        q = msg.pose.pose.orientation
        ekf_yaw.add(yaw_from_quat(q.x, q.y, q.z, q.w))

    # Observation only: subscriptions are best_effort so they match any publisher.
    node.create_subscription(Odometry, "/odom", on_odom, qos_profile_sensor_data)
    node.create_subscription(Imu, "/imu", on_imu, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/odometry/filtered", on_ekf, qos_profile_sensor_data)

    if not args.no_tf:
        try:
            import tf2_ros
            buffer = tf2_ros.Buffer()
            tf2_ros.TransformListener(buffer, node)

            def sample_tf():
                try:
                    tf = buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
                except Exception:
                    return
                q = tf.transform.rotation
                map_yaw.add(yaw_from_quat(q.x, q.y, q.z, q.w))

            node.create_timer(0.1, sample_tf)
        except ImportError:
            node.get_logger().warn("tf2_ros unavailable; map->base_footprint skipped")

    stop = threading.Event()
    spin_thread = threading.Thread(target=lambda: _spin(rclpy, node, stop), daemon=True)
    spin_thread.start()

    result = {}
    try:
        print("Waiting 3 s for topics ...")
        time.sleep(3.0)
        missing = [n for n, o in (("/odom", odom_wz), ("/imu", imu_gz), ("/odometry/filtered", ekf_yaw))
                   if o.count == 0]
        if missing:
            print("WARNING: no data yet on " + ", ".join(missing) +
                  " (their rows will read 0 / n=0).")

        print(f"PHASE 1: keep the robot STILL for {args.still_seconds:.0f} s ...")
        before = snapshot(sources)
        time.sleep(args.still_seconds)
        still = delta(snapshot(sources), before)
        result["still"] = {"seconds": args.still_seconds, "yaw_drift_rad": still}
        for name, value in still.items():
            print(f"  still drift  {name:18s} {fmt(value)}")

        print("PHASE 2: rotate the robot ONE FULL TURN in place by hand, then press Enter "
              f"(timeout {args.turn_timeout:.0f} s). This script sends no motion commands.")
        before = snapshot(sources)
        t0 = time.monotonic()
        done = threading.Event()
        threading.Thread(target=lambda: (sys.stdin.readline(), done.set()), daemon=True).start()
        done.wait(timeout=args.turn_timeout)
        turn = delta(snapshot(sources), before)
        result["turn"] = {"seconds": time.monotonic() - t0, "rotation_rad": turn,
                          "samples": {k: v.count for k, v in sources.items()},
                          "gaps": {"odom_wz": odom_wz.gaps, "imu_gz": imu_gz.gaps}}
        print("RESULT (true rotation should be about +-6.2832 rad = 360 deg; sign follows REP-103, CCW positive):")
        for name, value in turn.items():
            print(f"  turn         {name:18s} {fmt(value)}  n={sources[name].count}")
        print(f"  gaps skipped (> {args.max_gap}s): odom_wz={odom_wz.gaps} imu_gz={imu_gz.gaps}")
        if odom_wz.count and imu_gz.count:
            print("  hint: imu and odom signs differing => check imu gz sign (URDF base_link_to_imu rpy); "
                  "odom far smaller than imu => wheel slip (expected).")
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()

    if args.json:
        with open(args.json, "w", encoding="utf-8") as handle:
            json.dump(result, handle, indent=2)
    return 0


def _spin(rclpy, node, stop):
    while not stop.is_set() and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.05)


if __name__ == "__main__":
    sys.exit(main())
