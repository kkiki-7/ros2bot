from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def check_mapping_mode(context):
    import time
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    ros_context = rclpy.context.Context()
    rclpy.init(context=ros_context, args=[])
    probe = rclpy.create_node("fishbot_mapping_launch_guard", context=ros_context)
    executor = SingleThreadedExecutor(context=ros_context)
    executor.add_node(probe)
    try:
        deadline = time.monotonic()+1.5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.05)
        names = {name for name, _ in probe.get_node_names_and_namespaces()}
        conflicts = names.intersection({"slam_toolbox", "amcl", "map_server"})
        if conflicts:
            raise RuntimeError("existing mapping/localization nodes; refuse duplicate launch: "+str(sorted(conflicts)))
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=ros_context)
    return []


def generate_launch_description():
    share = Path(get_package_share_directory("fishbot_bringup"))
    description = Path(get_package_share_directory("fishbot_description"))
    slam = Path(get_package_share_directory("slam_toolbox"))
    return LaunchDescription([
        DeclareLaunchArgument("publish_description", default_value="true",
                              description="False if description/odom TF already runs"),
        DeclareLaunchArgument("use_ekf", default_value="false",
                              description="true: EKF replaces odom_tf_broadcaster (only effective with publish_description:=true)"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("laser_x", default_value="-0.09"),
        DeclareLaunchArgument("laser_y", default_value="0.0"),
        DeclareLaunchArgument("laser_z", default_value="0.145"),
        DeclareLaunchArgument("laser_yaw", default_value="0.0"),
        OpaqueFunction(function=check_mapping_mode),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(description / "launch" / "description.launch.py")),
            condition=IfCondition(LaunchConfiguration("publish_description")),
            launch_arguments={
                **{name: LaunchConfiguration(name) for name in
                   ("laser_x", "laser_y", "laser_z", "laser_yaw", "use_ekf")},
                "ekf_params_file": str(share / "config" / "ekf.yaml"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(slam / "launch" / "online_async_launch.py")),
            launch_arguments={"use_sim_time": "false", "autostart": "true",
                              "slam_params_file": str(share / "config" / "slam.yaml")}.items(),
        ),
        Node(package="rviz2", executable="rviz2", name="fishbot_mapping_rviz",
             arguments=["-d", str(share / "config" / "mapping.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz")), output="screen"),
    ])
