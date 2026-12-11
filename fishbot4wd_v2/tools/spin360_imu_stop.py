#!/usr/bin/env python3
"""受控原地转一圈：以 IMU 积分角度为闭环停止条件，同时记录 /odom wz、/imu gz、EKF yaw。

只在用户明确确认后的 L4 低速测试中使用。安全措施：
  - 角速度指令固定且很小（--wz，默认 0.35 rad/s，上限 0.5）；线速度恒为 0；
  - IMU 积分达到 --target-deg（默认 360）即停；
  - 总时长上限 --timeout（默认 60 s）；
  - 发指令 --stall-seconds（默认 4 s）后 IMU 仍几乎不转 -> 判“无进展”立即停（防编码器/电机异常时持续输出）；
  - /imu 超过 0.5 s 无数据 -> 立即停；
  - 任何退出路径（含 Ctrl-C、异常）都会连续发 1 s 的零速。
用法：
  python3 spin360_imu_stop.py [--wz 0.35] [--target-deg 360] [--timeout 60] [--json out.json]
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--wz", type=float, default=0.35)
    ap.add_argument("--target-deg", type=float, default=360.0)
    ap.add_argument("--timeout", type=float, default=60.0)
    ap.add_argument("--stall-seconds", type=float, default=4.0)
    ap.add_argument("--settle", type=float, default=3.0, help="停下后继续记录的秒数")
    ap.add_argument("--json")
    ap.add_argument("--raw", help="把三路原始时间序列写到这个 JSON 文件（诊断用）")
    ap.add_argument("--fixed-seconds", type=float, default=0.0,
                    help=">0 时不按 IMU 角度停车，固定发指令这么多秒（IMU 不可信时的诊断模式），"
                         "此时无进展判据改用 /odom 积分")
    a = ap.parse_args()
    if not 0.05 <= abs(a.wz) <= 0.5:
        raise SystemExit("--wz 必须在 0.05~0.5 rad/s 之间")

    rclpy.init()
    n = rclpy.create_node("spin360_imu_stop")
    pub = n.create_publisher(Twist, "/cmd_vel", 10)
    D = {"odom": [], "imu": [], "ekf": []}
    n.create_subscription(Odometry, "/odom", lambda m: D["odom"].append(
        (time.time(), m.twist.twist.angular.z)), qos_profile_sensor_data)
    n.create_subscription(Imu, "/imu", lambda m: D["imu"].append(
        (time.time(), m.angular_velocity.z, m.angular_velocity.x, m.angular_velocity.y,
         m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z)),
        qos_profile_sensor_data)
    n.create_subscription(Odometry, "/odometry/filtered", lambda m: D["ekf"].append(
        (time.time(), yaw_of(m.pose.pose.orientation))), 10)

    def spin(sec):
        e = time.time() + sec
        while time.time() < e:
            rclpy.spin_once(n, timeout_sec=0.02)

    def send(wz):
        t = Twist()
        t.angular.z = float(wz)
        pub.publish(t)

    def stop():
        e = time.time() + 1.0
        while time.time() < e:
            send(0.0)
            spin(0.05)

    reason = "unknown"
    t_cmd0 = t_cmd1 = None
    imu_ang = 0.0
    try:
        spin(3.0)  # 发现 + 记录静止基线
        if not D["imu"] or not D["odom"]:
            reason = "no_data_before_start"
            return
        target = math.radians(a.target_deg)

        def odom_progress():
            L = [p for p in D["odom"] if p[0] >= t_cmd0]
            s = 0.0
            for p, q in zip(L, L[1:]):
                if q[0] - p[0] <= 0.5:
                    s += 0.5 * (p[1] + q[1]) * (q[0] - p[0])
            return s
        last_i = len(D["imu"])
        t_cmd0 = time.time()
        last_imu_t = time.time()
        while True:
            send(a.wz)
            spin(0.05)
            now = time.time()
            new = D["imu"][max(last_i - 1, 0):]
            for p, q in zip(new, new[1:]):
                if q[0] - p[0] <= 0.5:
                    imu_ang += 0.5 * (p[1] + q[1]) * (q[0] - p[0])
            if len(D["imu"]) > last_i:
                last_imu_t = D["imu"][-1][0]
            last_i = len(D["imu"])
            if a.fixed_seconds > 0:
                if now - t_cmd0 >= a.fixed_seconds:
                    reason = "fixed_duration_done"
                    break
                if now - t_cmd0 > a.stall_seconds and abs(odom_progress()) < math.radians(10):
                    reason = "no_progress_odom"
                    break
                if now - last_imu_t > 0.5:
                    reason = "imu_timeout"
                    break
                continue
            if abs(imu_ang) >= target:
                reason = "target_reached"
                break
            if now - last_imu_t > 0.5:
                reason = "imu_timeout"
                break
            if now - t_cmd0 > a.stall_seconds and abs(odom_progress()) < math.radians(10):
                reason = "no_progress_odom"  # 轮子都不转：电机/编码器异常
                break
            if now - t_cmd0 > 2 * a.stall_seconds and abs(imu_ang) < math.radians(10):
                reason = "no_progress_imu"  # 轮子在转但车身不转（打滑）或 IMU 异常
                break
            if now - t_cmd0 > a.timeout:
                reason = "timeout"
                break
    except KeyboardInterrupt:
        reason = "interrupted"
    finally:
        stop()
        t_cmd1 = time.time()
        spin(a.settle)

        def integ(L):
            s = 0.0
            for p, q in zip(L, L[1:]):
                if q[0] - p[0] <= 0.5:
                    s += 0.5 * (p[1] + q[1]) * (q[0] - p[0])
            return s

        def unwrap(L):
            s = 0.0
            for p, q in zip(L, L[1:]):
                d = q[1] - p[1]
                s += (d + math.pi) % (2 * math.pi) - math.pi
            return s

        R = {"stop_reason": reason, "cmd_wz": a.wz,
             "cmd_seconds": (t_cmd1 - t_cmd0) if t_cmd0 else 0.0,
             "n": {k: len(v) for k, v in D.items()},
             "odom_deg": math.degrees(integ(D["odom"])),
             "imu_deg": math.degrees(integ(D["imu"])),
             "ekf_deg": math.degrees(unwrap(D["ekf"]))}
        if R["cmd_seconds"] > 0:
            R["imu_mean_rate"] = math.radians(R["imu_deg"]) / R["cmd_seconds"]
        print(json.dumps(R, ensure_ascii=False, indent=1))
        if a.raw:
            with open(a.raw, "w") as f:
                json.dump({"t_cmd0": t_cmd0, "t_cmd1": t_cmd1, **D}, f)
        if a.json:
            with open(a.json, "w") as f:
                json.dump(R, f, ensure_ascii=False, indent=1)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
