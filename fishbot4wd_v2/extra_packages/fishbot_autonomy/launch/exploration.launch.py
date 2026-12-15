import copy
import os
from pathlib import Path
import tempfile
import time

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.actions import SetLaunchConfiguration
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


_EXPLORATION_NODE_NAMES = frozenset({
    "controller_server",
    "planner_server",
    "bt_navigator",
    "lifecycle_manager_autonomy",
    "fishbot_velocity_gate",
    "fishbot_frontier_explorer",
    "filter_mask_server",
    "costmap_filter_info_server",
    "lifecycle_manager_keepout",
    "nav2_container",
})


def add_keepout_filters(config, keepout_mask):
    """Return a copy of the Nav2 params with the keepout filter on both costmaps.

    Empty keepout_mask -> the original object is returned untouched.
    """
    if not keepout_mask:
        return config
    new = copy.deepcopy(config)
    for outer in ("global_costmap", "local_costmap"):
        params = new[outer][outer]["ros__parameters"]
        params["filters"] = ["keepout_filter"]
        params["keepout_filter"] = {
            "plugin": "nav2_costmap_2d::KeepoutFilter",
            "enabled": True,
            "filter_info_topic": "/costmap_filter_info",
        }
    return new


def validate_keepout_mask(path):
    """Raise RuntimeError unless the mask yaml and the pgm it references exist."""
    yaml_path = Path(path).expanduser()
    if not yaml_path.is_file():
        raise RuntimeError("禁行区掩膜 yaml 不存在: %s；拒绝在没有禁行区的情况下启动" % yaml_path)
    try:
        with open(yaml_path, encoding="utf-8") as stream:
            info = yaml.safe_load(stream)
        image = info["image"]
    except Exception as exc:
        raise RuntimeError("禁行区掩膜 yaml 无法解析或缺少 image 字段: %s (%s)" % (yaml_path, exc))
    image_path = Path(str(image)).expanduser()
    if not image_path.is_absolute():
        image_path = yaml_path.parent / image_path
    if not image_path.is_file():
        raise RuntimeError("禁行区掩膜图像不存在: %s（由 %s 引用）；拒绝在没有禁行区的情况下启动"
                           % (image_path, yaml_path))
    return str(yaml_path), str(image_path)


def _remove_quietly(path):
    try:
        os.remove(path)
    except OSError:
        pass


NAV2_CONTAINER = "nav2_container"


def _use_composition(context):
    return LaunchConfiguration("use_composition").perform(context).strip().lower() in ("true", "1", "yes")


def _nav2_container(params, nav_params, tree, linear, angular):
    """组合模式：Nav2 三个服务器 + 生命周期管理装进一个容器进程（每个节点独立执行器线程）。
    与独立进程模式参数、节点名、重映射完全相同；禁行带节点由 _keepout_setup 加载进同一容器。"""
    from launch.conditions import IfCondition
    from launch_ros.actions import ComposableNodeContainer
    from launch_ros.descriptions import ComposableNode
    return ComposableNodeContainer(
        name=NAV2_CONTAINER, namespace="", package="rclcpp_components",
        executable="component_container_isolated", output="screen",
        condition=IfCondition(LaunchConfiguration("use_composition")),
        composable_node_descriptions=[
            ComposableNode(package="nav2_controller", plugin="nav2_controller::ControllerServer",
                           name="controller_server",
                           parameters=[nav_params, {"FollowPath.desired_linear_vel": linear,
                                                    "FollowPath.max_angular_vel": angular,
                                                    "FollowPath.rotate_to_heading_angular_vel": angular}],
                           remappings=[("cmd_vel", "/autonomy/cmd_vel_raw")]),
            ComposableNode(package="nav2_planner", plugin="nav2_planner::PlannerServer",
                           name="planner_server", parameters=[nav_params]),
            ComposableNode(package="nav2_bt_navigator", plugin="nav2_bt_navigator::BtNavigator",
                           name="bt_navigator", parameters=[params, {"default_nav_to_pose_bt_xml": tree}]),
            ComposableNode(package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
                           name="lifecycle_manager_autonomy", parameters=[params]),
        ])


def _keepout_setup(context, params_path):
    mask = LaunchConfiguration("keepout_mask").perform(context).strip()
    if not mask:
        return []  # identical to the pre-keepout behaviour: original yaml, no extra nodes
    mask = str(validate_keepout_mask(mask)[0])  # 用展开 ~ 后的路径，与校验一致
    with open(params_path, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    handle, tmp_path = tempfile.mkstemp(prefix="fishbot_nav_keepout_", suffix=".yaml")
    with os.fdopen(handle, "w", encoding="utf-8") as stream:
        yaml.safe_dump(add_keepout_filters(config, mask), stream)
    head = [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: _remove_quietly(tmp_path))),
        SetLaunchConfiguration("nav_params_file", tmp_path),
    ]
    mask_params = {"yaml_filename": mask, "topic_name": "/keepout_filter_mask", "frame_id": "map"}
    info_params = {"type": 0, "filter_info_topic": "/costmap_filter_info",
                   "mask_topic": "/keepout_filter_mask", "base": 0.0, "multiplier": 1.0}
    manager_params = {"autostart": True, "bond_timeout": 4.0,
                      "node_names": ["filter_mask_server", "costmap_filter_info_server"]}
    if _use_composition(context):
        # 2026-12-15 Pi 性能方案 P5：禁行带 3 个节点装进 Nav2 组合容器（节点名不变）
        from launch_ros.actions import LoadComposableNodes
        from launch_ros.descriptions import ComposableNode
        return head + [LoadComposableNodes(target_container="/" + NAV2_CONTAINER, composable_node_descriptions=[
            ComposableNode(package="nav2_map_server", plugin="nav2_map_server::MapServer",
                           name="filter_mask_server", parameters=[mask_params]),
            ComposableNode(package="nav2_map_server", plugin="nav2_map_server::CostmapFilterInfoServer",
                           name="costmap_filter_info_server", parameters=[info_params]),
            ComposableNode(package="nav2_lifecycle_manager", plugin="nav2_lifecycle_manager::LifecycleManager",
                           name="lifecycle_manager_keepout", parameters=[manager_params]),
        ])]
    return head + [
        Node(package="nav2_map_server", executable="map_server", name="filter_mask_server",
             parameters=[{"yaml_filename": mask, "topic_name": "/keepout_filter_mask",
                          "frame_id": "map"}], output="screen"),
        Node(package="nav2_map_server", executable="costmap_filter_info_server",
             name="costmap_filter_info_server",
             parameters=[{"type": 0, "filter_info_topic": "/costmap_filter_info",
                          "mask_topic": "/keepout_filter_mask",
                          "base": 0.0, "multiplier": 1.0}], output="screen"),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_keepout",
             parameters=[{"autostart": True, "bond_timeout": 4.0,
                          "node_names": ["filter_mask_server", "costmap_filter_info_server"]}],
             output="screen"),
    ]


def _guard_existing_nodes(_context):
    """Refuse a second autonomy graph before creating any launch nodes."""
    import rclpy

    from rclpy.executors import SingleThreadedExecutor

    ros_context = rclpy.context.Context()
    rclpy.init(context=ros_context, args=[])
    probe = None
    executor = None
    try:
        probe = rclpy.create_node("fishbot_exploration_preflight", context=ros_context)
        executor = SingleThreadedExecutor(context=ros_context)
        executor.add_node(probe)
        # Match the existing localization guard's discovery window. This is
        # best-effort discovery, not an atomic system-wide launch mutex.
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
        existing = {
            name for name, _namespace in probe.get_node_names_and_namespaces()
            if name in _EXPLORATION_NODE_NAMES
        }
    finally:
        if executor is not None:
            executor.shutdown()
        if probe is not None:
            probe.destroy_node()
        rclpy.shutdown(context=ros_context)
    if existing:
        names = ", ".join("/" + name for name in sorted(existing))
        raise RuntimeError(
            "Refusing exploration launch: duplicate autonomy nodes already active: " + names
        )
    return []


def generate_launch_description():
    share = Path(get_package_share_directory("fishbot_autonomy"))
    params = str(share / "config" / "navigation.yaml")
    tree = str(share / "config" / "exploration_tree.xml")
    with open(params, encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    default_linear = config["controller_server"]["ros__parameters"]["FollowPath"]["desired_linear_vel"]
    if type(default_linear) not in (int, float) or not 0 < default_linear <= 0.25:
        raise ValueError("YAML FollowPath.desired_linear_vel must be in (0, 0.25] m/s")
    linear = ParameterValue(LaunchConfiguration("max_linear_speed"), value_type=float)
    angular = ParameterValue(LaunchConfiguration("max_angular_speed"), value_type=float)
    # Falls back to the original yaml unless _keepout_setup overrides it.
    nav_params = LaunchConfiguration("nav_params_file", default=params)
    from launch.conditions import UnlessCondition
    separate = UnlessCondition(LaunchConfiguration("use_composition"))
    return LaunchDescription([
        DeclareLaunchArgument("max_run_seconds", default_value="20.0"),
        # YAML supplies the default; an explicit launch override updates both
        # the controller and gate together, including lower-speed trials.
        DeclareLaunchArgument("max_linear_speed", default_value=str(default_linear),
                              description="Defaults to YAML desired_linear_vel; gate supports <= 0.25 m/s"),
        DeclareLaunchArgument("max_angular_speed", default_value="0.25"),
        DeclareLaunchArgument("use_composition", default_value="false",
                              description="true: Nav2 与禁行带节点装进一个组合容器进程（省内存，2026-12-15 Pi 性能方案 P5）"),
        DeclareLaunchArgument("keepout_mask", default_value="",
                              description="Keepout mask map yaml; empty disables the keepout filter"),
        OpaqueFunction(function=_guard_existing_nodes),
        # Runs before the Nav2 nodes below; sets nav_params_file only when a mask is given.
        OpaqueFunction(function=_keepout_setup, args=[params]),
        Node(package="nav2_controller", executable="controller_server", name="controller_server",
             condition=separate,
             parameters=[nav_params, {"FollowPath.desired_linear_vel": linear,
                                  "FollowPath.max_angular_vel": angular,
                                  "FollowPath.rotate_to_heading_angular_vel": angular}],
             remappings=[("cmd_vel","/autonomy/cmd_vel_raw")], output="screen"),
        Node(package="nav2_planner", executable="planner_server", name="planner_server",
             parameters=[nav_params], output="screen", condition=separate),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
             parameters=[params,{"default_nav_to_pose_bt_xml":tree}], output="screen", condition=separate),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
             name="lifecycle_manager_autonomy", parameters=[params], output="screen", condition=separate),
        Node(package="fishbot_autonomy", executable="velocity_gate",
             parameters=[{"max_run_seconds":ParameterValue(LaunchConfiguration("max_run_seconds"),value_type=float),
                          "max_linear_speed": linear, "max_angular_speed": angular,
                          "keepout_mask": LaunchConfiguration("keepout_mask")}],
             output="screen"),
        Node(package="fishbot_autonomy", executable="frontier_explorer",
             parameters=[{"max_run_seconds":ParameterValue(LaunchConfiguration("max_run_seconds"),value_type=float)}],
             output="screen"),
        _nav2_container(params, nav_params, tree, linear, angular),
    ])
