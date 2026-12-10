"""Default-disabled bridge from Nav2 TwistStamped to firmware Twist."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException

from .safety import obstacle_reason, scan_points


class VelocityGate(Node):
    def __init__(self):
        super().__init__("fishbot_velocity_gate")
        self.declare_parameter("max_run_seconds", 20.0)
        fixed = ParameterDescriptor(read_only=True)
        self.declare_parameter("max_linear_speed", 0.07, fixed)
        self.declare_parameter("max_angular_speed", 0.25, fixed)
        self.max_linear_speed = self.get_parameter("max_linear_speed").value
        self.max_angular_speed = self.get_parameter("max_angular_speed").value
        if not (0 < self.max_linear_speed <= 0.15 and 0 < self.max_angular_speed <= 0.30):
            raise ValueError("supported limits: 0 < linear <= 0.15 m/s, 0 < angular <= 0.30 rad/s")
        self.enabled = False
        self.enabled_at = 0.0
        self.scan = None
        self.command = Twist()
        self.command_time = self.scan_time = self.odom_time = 0.0
        self.odom_stamp = None
        self.vx = self.wz = 0.0
        self.last_tick = time.monotonic()
        self.last_status = 0.0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status = self.create_publisher(String, "/autonomy/gate_status", 10)
        self.create_subscription(TwistStamped, "/autonomy/cmd_vel_raw", self.on_command, 1)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_service(SetBool, "/autonomy/enable_motion", self.on_enable)
        self.create_timer(0.05, self.tick)

    def on_command(self, message):
        age = (self.get_clock().now().nanoseconds -
               rclpy.time.Time.from_msg(message.header.stamp).nanoseconds) / 1e9
        cmd = message.twist
        if not (-0.1 <= age <= 0.3) or not all(math.isfinite(v) for v in
                                                              (cmd.linear.x, cmd.linear.y, cmd.angular.z)):
            self.command_time = 0
            return
        self.command = cmd
        self.command_time = time.monotonic()

    def on_scan(self, message):
        self.scan = message
        self.scan_time = time.monotonic()

    def on_odom(self, message):
        self.odom_time = time.monotonic()
        self.odom_stamp = message.header.stamp

    def health_reason(self):
        now = time.monotonic()
        if self.scan is None or now - self.scan_time > 0.4:
            return "scan_stale"
        if now - self.odom_time > 0.4:
            return "odom_stale"
        if self.odom_stamp is None:
            return "odom_stale"
        odom_age = (self.get_clock().now().nanoseconds -
                    rclpy.time.Time.from_msg(self.odom_stamp).nanoseconds) / 1e9
        if not (-0.1 <= odom_age < 0.5):
            return "odom_stamp_stale"
        age = (self.get_clock().now().nanoseconds -
               rclpy.time.Time.from_msg(self.scan.header.stamp).nanoseconds) / 1e9
        if not (-0.1 <= age < 0.5):
            return "scan_stamp_stale"
        try:
            tf = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            tf_age = (self.get_clock().now().nanoseconds -
                      rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds) / 1e9
            if not (-0.3 <= tf_age < 0.5):
                return "map_tf_stale"
        except TransformException:
            return "map_tf_missing"
        return ""

    def on_enable(self, request, response):
        if not request.data:
            self.enabled = False
            self.command_time = 0
            self.vx = self.wz = 0
            self.publisher.publish(Twist())
            response.success, response.message = True, "motion disabled"
            return response
        reason = self.health_reason()
        others = [info.node_name for info in self.get_publishers_info_by_topic("/cmd_vel")
                  if info.node_name != self.get_name()]
        if others:
            reason = f"other cmd_vel publishers: {others}"
        self.enabled = not reason
        self.enabled_at = time.monotonic()
        self.command_time = 0  # require a fresh command after enabling
        response.success = self.enabled
        response.message = reason or (f"motion enabled at max {self.max_linear_speed} m/s "
                                      f"and {self.max_angular_speed} rad/s")
        return response

    def tick(self):
        now = time.monotonic()
        dt = min(now-self.last_tick, 0.1)
        self.last_tick = now
        if self.enabled and now-self.enabled_at >= self.get_parameter("max_run_seconds").value:
            self.enabled = False
        reason = "disabled" if not self.enabled else self.health_reason()
        if not reason and now - self.command_time > 0.25:
            reason = "command_stale"
        vx, wz = 0.0, 0.0
        if not reason:
            vx = max(0.0, min(self.max_linear_speed, self.command.linear.x))
            wz = max(-self.max_angular_speed, min(self.max_angular_speed, self.command.angular.z))
            try:
                tf = self.buffer.lookup_transform("base_footprint", self.scan.header.frame_id,
                                                  rclpy.time.Time())
                q = tf.transform.rotation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                points = scan_points(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                                     self.scan.range_min, self.scan.range_max,
                                     (tf.transform.translation.x, tf.transform.translation.y, yaw))
                reason = obstacle_reason(points, self.command.linear.x, wz, self.vx, self.wz)
                if len(points) < 20:
                    reason = "insufficient_scan_returns"
            except TransformException:
                reason = "laser_tf_missing"
        output = Twist()
        if not reason:
            self.vx += max(-0.10*dt, min(0.10*dt, vx-self.vx))
            self.wz += max(-0.4*dt, min(0.4*dt, wz-self.wz))
            output.linear.x, output.angular.z = self.vx, self.wz
        else:
            self.vx = self.wz = 0.0
        self.publisher.publish(output)
        if now - self.last_status >= 1:
            self.status.publish(String(data=json.dumps({"enabled": self.enabled,
                                "stop_reason": reason, "vx": output.linear.x,
                                "wz": output.angular.z,
                                "max_linear_speed": self.max_linear_speed,
                                "max_angular_speed": self.max_angular_speed,
                                "health_reason": self.health_reason()})))
            self.last_status = now


def main():
    rclpy.init()
    node = VelocityGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for _ in range(5):
            node.publisher.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()
