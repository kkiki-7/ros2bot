from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_nodes(context):
    share = Path(get_package_share_directory("fishbot_description"))
    robot = ET.parse(share / "urdf" / "fishbot.urdf").getroot()
    laser_origin = robot.find("./joint[@name='base_link_to_laser_frame']/origin")
    x, y, z, yaw = [float(LaunchConfiguration(name).perform(context))
                    for name in ("laser_x", "laser_y", "laser_z", "laser_yaw")]
    # base_link is 0.075 m above ground; laser_z is measured from ground.
    laser_origin.set("xyz", f"{x} {y} {z - 0.075}")
    laser_origin.set("rpy", f"0 0 {yaw}")
    sim = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description": ET.tostring(robot, encoding="unicode"),
                         "use_sim_time": sim}],
            output="screen",
        ),
        Node(
            package="fishbot_description",
            executable="odom_tf_broadcaster.py",
            name="fishbot_odom_tf_broadcaster",
            parameters=[{"use_sim_time": sim}],
            output="screen",
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("laser_x", default_value="-0.09",
                              description="Laser forward offset from chassis centre (m)"),
        DeclareLaunchArgument("laser_y", default_value="0.0",
                              description="Laser left offset from chassis centre (m)"),
        DeclareLaunchArgument("laser_z", default_value="0.145",
                              description="Laser scan plane height above ground (m)"),
        DeclareLaunchArgument("laser_yaw", default_value="0.0",
                              description="Laser yaw relative to vehicle forward (rad)"),
        OpaqueFunction(function=launch_nodes),
    ])
