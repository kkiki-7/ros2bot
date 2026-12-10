#!/usr/bin/env python3
"""FishBot 离线仿真小车（仅用于实车断电时的软件在环演示/测试）。

替代真实运控板 + 雷达：
  订阅  /cmd_vel (Twist)              —— 通常来自 velocity_gate 或上位机遥控
  发布  /odom (Odometry, 20 Hz)        —— odom -> base_footprint
  发布  TF  map->odom(静态单位阵)、odom->base_footprint、base_footprint->base_link->laser_frame
  发布  /scan (LaserScan, 10 Hz)       —— 在 /map 上做射线投射模拟 X2K

⚠️ 实车上电、micro-ROS 有真实 /odom 时禁止运行，否则会出现两个 /odom 发布者。
运行：/usr/bin/python3 fishbot_offline_sim.py [--x 0 --y 0 --yaw 0]
"""
import argparse
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

LASER_X, LASER_Z = -0.090, 0.070      # 契约：base_link -> laser_frame
BASE_Z = 0.075                         # 契约：base_footprint -> base_link
SCAN_BEAMS, SCAN_MAX, SCAN_MIN = 360, 6.0, 0.08
CMD_TIMEOUT = 0.5


def quat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


class OfflineSim(Node):
    def __init__(self, x, y, yaw, auto_start):
        super().__init__("fishbot_offline_sim")
        self.x, self.y, self.yaw = x, y, yaw
        self.auto_start = auto_start
        self.vx = self.wz = 0.0
        self.cmd_time = 0.0
        self.grid = None
        self.last = time.monotonic()
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/odom", qos_profile_sensor_data)
        self.scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_subscription(
            OccupancyGrid, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.publish_static()
        self.create_timer(0.05, self.step)
        self.create_timer(0.1, self.publish_scan)
        angles = np.linspace(-math.pi, math.pi, SCAN_BEAMS, endpoint=False)
        self.beam_angles = angles
        self.samples = np.arange(SCAN_MIN, SCAN_MAX, 0.025)
        self.get_logger().warning("离线仿真小车已启动：请勿在实车上电时运行！")

    def publish_static(self):
        now = self.get_clock().now().to_msg()
        out = []
        for parent, child, x, z in (("map", "odom", 0.0, 0.0),
                                    ("base_footprint", "base_link", 0.0, BASE_Z),
                                    ("base_link", "laser_frame", LASER_X, LASER_Z)):
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.translation.x, t.transform.translation.z = x, z
            t.transform.rotation.w = 1.0
            out.append(t)
        self.static_tf.sendTransform(out)

    def on_map(self, msg):
        w, h = msg.info.width, msg.info.height
        data = np.frombuffer(bytes(msg.data.tobytes()), dtype=np.int8).reshape(h, w)
        self.grid = {"occ": data >= 65, "free": (data >= 0) & (data < 25), "w": w, "h": h,
                     "res": msg.info.resolution,
                     "ox": msg.info.origin.position.x, "oy": msg.info.origin.position.y}
        if self.auto_start:
            self.auto_start = False
            self.place_in_open_space()

    def place_in_open_space(self):
        """把起点挪到离 (x,y) 最近、四周 0.35 m 都是空闲的格子。"""
        g = self.grid
        r = int(math.ceil(0.35 / g["res"]))
        free = g["free"]
        ok = free.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    ok &= np.roll(np.roll(free, dy, axis=0), dx, axis=1)
        ys, xs = np.nonzero(ok)
        if len(xs) == 0:
            self.get_logger().error("地图上找不到足够空旷的起点")
            return
        wx = g["ox"] + (xs + 0.5) * g["res"]
        wy = g["oy"] + (ys + 0.5) * g["res"]
        i = int(np.argmin((wx - self.x) ** 2 + (wy - self.y) ** 2))
        self.x, self.y = float(wx[i]), float(wy[i])
        self.get_logger().info(f"仿真起点放在空旷处 ({self.x:.2f}, {self.y:.2f})")

    def on_cmd(self, msg):
        self.vx = max(-0.3, min(0.3, msg.linear.x))
        self.wz = max(-1.0, min(1.0, msg.angular.z))
        self.cmd_time = time.monotonic()

    def blocked(self, x, y):
        g = self.grid
        if g is None:
            return False
        for a in np.linspace(0, 2 * math.pi, 16, endpoint=False):
            px, py = x + 0.12 * math.cos(a), y + 0.12 * math.sin(a)
            mx = int((px - g["ox"]) / g["res"])
            my = int((py - g["oy"]) / g["res"])
            if 0 <= mx < g["w"] and 0 <= my < g["h"] and g["occ"][my, mx]:
                return True
        return False

    def step(self):
        now = time.monotonic()
        dt = min(0.1, now - self.last)
        self.last = now
        if now - self.cmd_time > CMD_TIMEOUT:
            self.vx = self.wz = 0.0
        yaw = self.yaw + self.wz * dt
        nx = self.x + self.vx * math.cos(yaw) * dt
        ny = self.y + self.vx * math.sin(yaw) * dt
        if self.blocked(nx, ny):
            nx, ny = self.x, self.y  # 仿真碰撞：不穿墙
        self.x, self.y, self.yaw = nx, ny, math.atan2(math.sin(yaw), math.cos(yaw))

        stamp = self.get_clock().now().to_msg()
        q = quat(self.yaw)
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id, t.child_frame_id = "odom", "base_footprint"
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        (t.transform.rotation.x, t.transform.rotation.y,
         t.transform.rotation.z, t.transform.rotation.w) = q
        self.tf.sendTransform(t)

        o = Odometry()
        o.header.stamp = stamp
        o.header.frame_id, o.child_frame_id = "odom", "base_footprint"
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        (o.pose.pose.orientation.x, o.pose.pose.orientation.y,
         o.pose.pose.orientation.z, o.pose.pose.orientation.w) = q
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.vx, self.wz
        self.odom_pub.publish(o)

    def publish_scan(self):
        g = self.grid
        if g is None:
            return
        lx = self.x + LASER_X * math.cos(self.yaw)
        ly = self.y + LASER_X * math.sin(self.yaw)
        ang = self.yaw + self.beam_angles
        px = lx + np.outer(np.cos(ang), self.samples)
        py = ly + np.outer(np.sin(ang), self.samples)
        mx = ((px - g["ox"]) / g["res"]).astype(int)
        my = ((py - g["oy"]) / g["res"]).astype(int)
        inside = (mx >= 0) & (mx < g["w"]) & (my >= 0) & (my < g["h"])
        hit = np.zeros_like(inside)
        hit[inside] = g["occ"][my[inside], mx[inside]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        ranges = np.where(first >= 0, self.samples[np.maximum(first, 0)], np.inf)
        ranges = ranges + np.where(np.isfinite(ranges), np.random.normal(0, 0.005, ranges.shape), 0)

        s = LaserScan()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = "laser_frame"
        s.angle_min, s.angle_max = -math.pi, math.pi - 2 * math.pi / SCAN_BEAMS
        s.angle_increment = 2 * math.pi / SCAN_BEAMS
        s.scan_time, s.time_increment = 0.1, 0.1 / SCAN_BEAMS
        s.range_min, s.range_max = SCAN_MIN, 8.0
        s.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--x", type=float, default=0.0)
    ap.add_argument("--y", type=float, default=0.0)
    ap.add_argument("--yaw", type=float, default=0.0)
    ap.add_argument("--no-auto-place", action="store_true", help="不自动挪到空旷起点")
    a = ap.parse_args()
    rclpy.init()
    node = OfflineSim(a.x, a.y, a.yaw, not a.no_auto_place)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
