#!/usr/bin/env python3
"""Publish odom -> base_footprint from the motion board's Odometry message."""
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self):
        super().__init__("fishbot_odom_tf_broadcaster")
        self.broadcaster = TransformBroadcaster(self)
        self.subscription = self.create_subscription(
            Odometry, "/odom", self.odom_callback, qos_profile_sensor_data
        )

    def odom_callback(self, message: Odometry):
        transform = TransformStamped()
        transform.header = message.header
        # The board timestamp can arrive late over Wi-Fi. Costmaps and SLAM
        # need the transform to be valid when the message is received, so
        # restamp this transport edge while retaining the odometry pose.
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = message.header.frame_id or "odom"
        transform.child_frame_id = message.child_frame_id or "base_footprint"
        transform.transform.translation.x = message.pose.pose.position.x
        transform.transform.translation.y = message.pose.pose.position.y
        transform.transform.translation.z = message.pose.pose.position.z
        transform.transform.rotation = message.pose.pose.orientation
        self.broadcaster.sendTransform(transform)


def main():
    rclpy.init()
    node = OdomTfBroadcaster()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
