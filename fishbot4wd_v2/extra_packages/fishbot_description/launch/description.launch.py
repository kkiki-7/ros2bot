from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def select_odom_tf_nodes(use_ekf, sim, ekf_params_file):
    """Return the single publisher of odom -> base_footprint.

    use_ekf false: the legacy /odom forwarder. use_ekf true: robot_localization
    ekf_node (output /odometry/filtered, /odom is left untouched). The two are
    mutually exclusive so that the TF edge never has two publishers.
    """
    if use_ekf:
        return [Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[str(ekf_params_file), {"use_sim_time": sim}],
            output="screen",
        )]
    return [Node(
        package="fishbot_description",
        executable="odom_tf_broadcaster.py",
        name="fishbot_odom_tf_broadcaster",
        parameters=[{"use_sim_time": sim}],
        output="screen",
    )]


def select_laser_odom_nodes(use_laser_odom, sim):
    """rf2o laser odometry (+ covariance relay). Never publishes TF.

    rf2o only feeds the EKF a yaw-rate measurement on /odom_rf2o_cov. publish_tf
    must stay false: odom->base_footprint belongs to the EKF alone.
    """
    if not use_laser_odom:
        return []
    return [
        Node(
            package="rf2o_laser_odometry",
            executable="rf2o_laser_odometry_node",
            name="rf2o_laser_odometry",
            parameters=[{
                "laser_scan_topic": "/scan",
                "odom_topic": "/odom_rf2o",
                "publish_tf": False,
                "base_frame_id": "base_footprint",
                "odom_frame_id": "odom",
                "init_pose_from_topic": "",
                "freq": 20.0,
                "use_sim_time": sim,
            }],
            output="screen",
        ),
        Node(
            package="fishbot_description",
            executable="rf2o_cov_relay.py",
            name="rf2o_cov_relay",
            parameters=[{"use_sim_time": sim}],
            output="screen",
        ),
    ]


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
    use_ekf = LaunchConfiguration("use_ekf").perform(context).lower() == "true"
    laser_arg = LaunchConfiguration("use_laser_odom").perform(context).strip().lower()
    use_laser_odom = laser_arg == "true"  # rf2o 实测不可用，只在显式 true 时启动
    ekf_params = LaunchConfiguration("ekf_params_file").perform(context)
    if use_ekf and not ekf_params:
        # Resolved at run time only: fishbot_bringup depends on this package, so
        # a build-time dependency in the other direction would be circular.
        ekf_params = str(Path(get_package_share_directory("fishbot_bringup"))
                         / "config" / "ekf.yaml")
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[{"robot_description": ET.tostring(robot, encoding="unicode"),
                         "use_sim_time": sim}],
            output="screen",
        ),
    ] + select_odom_tf_nodes(use_ekf, sim, ekf_params) + select_laser_odom_nodes(use_laser_odom, sim)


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
        DeclareLaunchArgument("use_ekf", default_value="false",
                              description="true: robot_localization EKF publishes odom->base_footprint "
                                          "(odom_tf_broadcaster is not started)"),
        DeclareLaunchArgument("use_laser_odom", default_value="false",
                              description="true: start rf2o laser odometry (yaw-rate for the EKF). "
                                          "default false (2026-12-10 test: drift too large on X2K scans)"),
        DeclareLaunchArgument("ekf_params_file", default_value="",
                              description="EKF yaml; empty = fishbot_bringup/config/ekf.yaml"),
        OpaqueFunction(function=launch_nodes),
    ])
