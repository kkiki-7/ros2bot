#!/usr/bin/env python3
"""只读实时监视：每 2 s 打印运控板 / 雷达板在线状态与 /odom、/scan 频率。

用法（VM 上）：/usr/bin/python3 link_monitor.py [--motion-ip 192.168.50.117] [--laser-ip 192.168.50.175]
Ctrl+C 退出。不发布任何话题，不会让小车运动。
"""
import argparse
import subprocess
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def ping(ip):
    return subprocess.run(["ping", "-c1", "-W1", ip], stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode == 0


def tcp_8889():
    out = subprocess.run(["ss", "-tn"], capture_output=True, text=True).stdout
    return any(":8889" in line and "ESTAB" in line for line in out.splitlines())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--motion-ip", default="192.168.50.117")
    ap.add_argument("--laser-ip", default="192.168.50.175")
    a = ap.parse_args()
    rclpy.init()
    node = rclpy.create_node("link_monitor_ro")
    odom, scan = deque(maxlen=200), deque(maxlen=200)
    node.create_subscription(Odometry, "/odom", lambda m: odom.append(time.monotonic()), qos_profile_sensor_data)
    node.create_subscription(LaserScan, "/scan", lambda m: scan.append(time.monotonic()), qos_profile_sensor_data)

    def hz(q, now):
        recent = [t for t in q if now - t <= 2.0]
        return len(recent) / 2.0

    print("时间      | 运控板 ping  /odom      | 雷达板 ping  TCP  /scan")
    next_print = time.monotonic() + 2.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now < next_print:
                continue
            next_print = now + 2.0
            o, s = hz(odom, now), hz(scan, now)
            m_up, l_up = ping(a.motion_ip), ping(a.laser_ip)
            ok = lambda b: "✅" if b else "❌"
            print(f"{time.strftime('%H:%M:%S')}  |   {ok(m_up)}      {o:5.1f} Hz {ok(o > 15)} |"
                  f"   {ok(l_up)}      {ok(tcp_8889())}  {s:5.1f} Hz {ok(s > 8)}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
