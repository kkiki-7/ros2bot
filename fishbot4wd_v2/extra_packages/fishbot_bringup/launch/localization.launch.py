"""Static map localization/planning preview; optional existing gated navigation.

No SLAM, no initial-pose guess, no goal and no explorer enable call. Reject an
already running mapping/localization/navigation instance instead of duplicating.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from fishbot_bringup.map_validation import validate_map_yaml


def start(context):
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    import time
    map_file = Path(LaunchConfiguration('map').perform(context)).expanduser().resolve()
    # Reject invalid artifacts before creating a probe or any launch action.
    validate_map_yaml(map_file.parent, map_file)
    navigation = LaunchConfiguration('navigation').perform(context).lower()
    if navigation not in ('true', 'false'):
        raise RuntimeError('navigation must be true or false')
    start_planner = LaunchConfiguration('start_planner').perform(context).lower()
    if start_planner not in ('true', 'false'):
        raise RuntimeError('start_planner must be true or false')
    ros_context = rclpy.context.Context()
    rclpy.init(context=ros_context, args=[])
    probe = rclpy.create_node('fishbot_localization_launch_guard', context=ros_context)
    executor = SingleThreadedExecutor(context=ros_context)
    executor.add_node(probe)
    try:
        until = time.monotonic()+1.5
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=.05)
        names = {n for n, _ in probe.get_node_names_and_namespaces()}
        forbidden = {'slam_toolbox', 'amcl', 'map_server'}
        if navigation == 'true' or start_planner == 'true':
            forbidden.update({'planner_server', 'controller_server', 'bt_navigator'})
        if navigation == 'true':
            forbidden.update({'fishbot_frontier_explorer', 'fishbot_velocity_gate'})
        conflicts = names.intersection(forbidden)
        if conflicts:
            raise RuntimeError('existing mapping/navigation nodes; refuse duplicate launch: '+str(sorted(conflicts)))
    finally:
        executor.shutdown()
        probe.destroy_node()
        rclpy.shutdown(context=ros_context)
    share = Path(get_package_share_directory('fishbot_bringup'))
    params = str(share/'config'/'localization.yaml')
    # AMCL values use the installed Lyrical example as an initial software
    # baseline. Real alignment/quality are pending stationary hardware evidence.
    actions = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=[{'yaml_filename': str(map_file), 'use_sim_time': False}], output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl', parameters=[params], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization',
             parameters=[{'autostart': True, 'node_names': ['map_server', 'amcl'], 'bond_timeout': 4.0}], output='screen'),
    ]
    if navigation == 'true':
        autonomy = Path(get_package_share_directory('fishbot_autonomy'))
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(autonomy/'launch'/'exploration.launch.py')),
            launch_arguments={name: LaunchConfiguration(name) for name in
                              ('max_linear_speed', 'max_angular_speed', 'max_run_seconds')}.items()))
    elif start_planner == 'true':
        autonomy = Path(get_package_share_directory('fishbot_autonomy'))
        actions.extend([
            Node(package='nav2_planner', executable='planner_server', name='planner_server',
                 parameters=[str(autonomy/'config'/'navigation.yaml')], output='screen'),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='lifecycle_manager_static_planner',
                 parameters=[{'autostart': True, 'node_names': ['planner_server'], 'bond_timeout': 4.0}], output='screen'),
        ])
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to saved map YAML'),
        DeclareLaunchArgument('navigation', default_value='false', description='false: localization/planning only'),
        DeclareLaunchArgument(
            'start_planner',
            default_value='true',
            description='When navigation=false, false skips standalone planner_server for external Nav2 container',
        ),
        DeclareLaunchArgument('max_linear_speed', default_value='0.15'),
        DeclareLaunchArgument('max_angular_speed', default_value='0.25'),
        DeclareLaunchArgument('max_run_seconds', default_value='20.0'),
        OpaqueFunction(function=start),
    ])
