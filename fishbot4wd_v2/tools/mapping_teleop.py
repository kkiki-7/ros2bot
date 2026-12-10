"""Terminal teleop: each key gives a short pulse; idle sends zero velocity."""
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


def main():
    if not sys.stdin.isatty():
        raise SystemExit("Run in an interactive VM terminal, not a background process")
    rclpy.init()
    node = Node("fishbot_mapping_teleop")
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)
    last_odom = [0.0]
    node.create_subscription(Odometry, "/odom",
                             lambda msg: last_odom.__setitem__(0, time.monotonic()),
                             qos_profile_sensor_data)
    saved = termios.tcgetattr(sys.stdin)
    command = Twist()
    deadline = 0.0
    print("W/S: forward/reverse (0.07 m/s); A/D: turn (0.25 rad/s)")
    print("Each key moves for up to 0.25 s; repeat keys to continue.")
    print("SPACE: stop; Q or Ctrl+C: stop and exit. Stop if scan/map direction disagrees.")
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0)
            ready, _, _ = select.select([sys.stdin], [], [], 0.05)
            if ready:
                key = sys.stdin.read(1).lower()
                command = Twist()
                if key in ("q", "\x03"):
                    break
                if key == "w": command.linear.x = 0.07
                if key == "s": command.linear.x = -0.07
                if key == "a": command.angular.z = 0.25
                if key == "d": command.angular.z = -0.25
                deadline = time.monotonic() + 0.25
            if time.monotonic() > deadline or time.monotonic() - last_odom[0] > 0.5:
                command = Twist()
            publisher.publish(command)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        for _ in range(10):
            publisher.publish(Twist())
            time.sleep(0.05)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
