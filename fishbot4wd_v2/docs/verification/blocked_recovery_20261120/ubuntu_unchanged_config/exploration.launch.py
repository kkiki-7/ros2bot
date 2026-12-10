from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory("fishbot_autonomy"))
    params = str(share / "config" / "navigation.yaml")
    tree = str(share / "config" / "exploration_tree.xml")
    linear = ParameterValue(LaunchConfiguration("max_linear_speed"), value_type=float)
    angular = ParameterValue(LaunchConfiguration("max_angular_speed"), value_type=float)
    return LaunchDescription([
        DeclareLaunchArgument("max_run_seconds", default_value="20.0"),
        DeclareLaunchArgument("max_linear_speed", default_value="0.07"),
        DeclareLaunchArgument("max_angular_speed", default_value="0.25"),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             parameters=[params, {"FollowPath.desired_linear_vel": linear,
                                  "FollowPath.max_angular_vel": angular,
                                  "FollowPath.rotate_to_heading_angular_vel": angular}],
             remappings=[("cmd_vel","/autonomy/cmd_vel_raw")], output="screen"),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[params], output="screen"),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=[params,{"default_nav_to_pose_bt_xml":tree}], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_autonomy", parameters=[params], output="screen"),
        Node(package="fishbot_autonomy", executable="velocity_gate",
             parameters=[{"max_run_seconds":ParameterValue(LaunchConfiguration("max_run_seconds"),value_type=float),
                          "max_linear_speed": linear, "max_angular_speed": angular}],
             output="screen"),
        Node(package="fishbot_autonomy", executable="frontier_explorer",
             parameters=[{"max_run_seconds":ParameterValue(LaunchConfiguration("max_run_seconds"),value_type=float)}],
             output="screen"),
    ])
