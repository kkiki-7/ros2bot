#!/usr/bin/env python3
"""Add a usable twist covariance to rf2o laser odometry.

rf2o_laser_odometry publishes /odom_rf2o with all covariances equal to 0.
robot_localization reads that as "perfectly certain", so the EKF would follow the
scan-matcher blindly. This relay republishes the message unchanged (including the
scan-midpoint stamp) on /odom_rf2o_cov with explicit variances. Only vyaw is fused
(see fishbot_bringup/config/ekf.yaml odom1), the other entries are deliberately large.
"""
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy


class Rf2oCovRelay(Node):
    def __init__(self):
        super().__init__("rf2o_cov_relay")
        self.declare_parameter("input_topic", "/odom_rf2o")
        self.declare_parameter("output_topic", "/odom_rf2o_cov")
        # sigma = 0.05 rad/s by default; retune from the measured stationary noise.
        self.declare_parameter("yaw_rate_variance", 0.0025)
        self.declare_parameter("linear_variance", 1.0)   # vx/vy are not fused
        self.declare_parameter("pose_variance", 1.0e3)   # pose is not fused
        self.yaw_var = float(self.get_parameter("yaw_rate_variance").value)
        self.lin_var = float(self.get_parameter("linear_variance").value)
        self.pose_var = float(self.get_parameter("pose_variance").value)
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(
            Odometry, self.get_parameter("output_topic").value, qos)
        self.create_subscription(
            Odometry, self.get_parameter("input_topic").value, self.callback, qos)

    def callback(self, message: Odometry):
        pose = [0.0] * 36
        twist = [0.0] * 36
        for i in range(6):
            pose[i * 7] = self.pose_var
        twist[0] = self.lin_var
        twist[7] = self.lin_var
        twist[14] = 1.0e3
        twist[21] = 1.0e3
        twist[28] = 1.0e3
        twist[35] = self.yaw_var
        message.pose.covariance = pose
        message.twist.covariance = twist
        self.publisher.publish(message)


def main():
    rclpy.init()
    node = Rf2oCovRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
