"""Unit tests for the exploration duplicate-node guard without ROS runtime."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest import mock


_LAUNCH_REL = Path("fishbot_autonomy") / "launch" / "exploration.launch.py"
# 主机/VM 是仓库布局（extra_packages/）；Pi 部署后包在 ~/fishbot_ws/src/
LAUNCH_FILE = next((p for p in (Path(__file__).resolve().parents[1] / "extra_packages" / _LAUNCH_REL,
                                Path.home() / "fishbot_ws" / "src" / _LAUNCH_REL) if p.is_file()),
                   Path(__file__).resolve().parents[1] / "extra_packages" / _LAUNCH_REL)


def load_launch_module():
    launch = types.ModuleType("launch")
    launch.LaunchDescription = type("LaunchDescription", (), {})
    actions = types.ModuleType("launch.actions")
    actions.DeclareLaunchArgument = type("DeclareLaunchArgument", (), {})
    actions.OpaqueFunction = type("OpaqueFunction", (), {})
    actions.RegisterEventHandler = type("RegisterEventHandler", (), {})
    actions.SetLaunchConfiguration = type("SetLaunchConfiguration", (), {})
    event_handlers = types.ModuleType("launch.event_handlers")
    event_handlers.OnShutdown = type("OnShutdown", (), {})
    substitutions = types.ModuleType("launch.substitutions")
    substitutions.LaunchConfiguration = type("LaunchConfiguration", (), {})
    launch_ros = types.ModuleType("launch_ros")
    launch_ros_actions = types.ModuleType("launch_ros.actions")
    launch_ros_actions.Node = type("Node", (), {})
    launch_ros_params = types.ModuleType("launch_ros.parameter_descriptions")
    launch_ros_params.ParameterValue = type("ParameterValue", (), {})
    ament = types.ModuleType("ament_index_python")
    ament_packages = types.ModuleType("ament_index_python.packages")
    ament_packages.get_package_share_directory = lambda _name: "."
    yaml = types.ModuleType("yaml")
    yaml.safe_load = lambda _stream: {"controller_server": {"ros__parameters": {"FollowPath": {"desired_linear_vel": 0.25}}}}
    executors = types.ModuleType("rclpy.executors")
    class _Executor:
        def __init__(self, context=None):
            self.context = context
        def add_node(self, node):
            self.node = node
        def spin_once(self, timeout_sec):
            del timeout_sec
        def shutdown(self):
            pass
    executors.SingleThreadedExecutor = _Executor
    modules = {
        "launch": launch,
        "launch.actions": actions,
        "launch.substitutions": substitutions,
        "launch.event_handlers": event_handlers,
        "launch_ros": launch_ros,
        "launch_ros.actions": launch_ros_actions,
        "launch_ros.parameter_descriptions": launch_ros_params,
        "ament_index_python": ament,
        "ament_index_python.packages": ament_packages,
        "yaml": yaml,
        "rclpy.executors": executors,
    }
    with mock.patch.dict(sys.modules, modules):
        spec = importlib.util.spec_from_file_location("exploration_guard_under_test", LAUNCH_FILE)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    return module


class _FakeNode:
    names = []

    def get_node_names_and_namespaces(self):
        return [(name, "/") for name in self.names]

    def destroy_node(self):
        pass


class _FakeRclpy:
    def __init__(self, names):
        self.names = names
        self.initialized = False
        self.context = type("ContextModule", (), {"Context": lambda: object()})

    def ok(self):
        return self.initialized

    def init(self, args=None, context=None):
        del context
        self.initialized = True

    def create_node(self, _name, context=None):
        del context
        _FakeNode.names = self.names
        return _FakeNode()

    def spin_once(self, _node, timeout_sec):
        del timeout_sec

    def shutdown(self, context=None):
        del context
        self.initialized = False


class ExplorationGuardTests(unittest.TestCase):
    @staticmethod
    def modules(fake):
        executors = types.ModuleType("rclpy.executors")
        class _Executor:
            def __init__(self, context=None):
                self.context = context
            def add_node(self, node):
                self.node = node
            def spin_once(self, timeout_sec):
                del timeout_sec
            def shutdown(self):
                pass
        executors.SingleThreadedExecutor = _Executor
        return {"rclpy": fake, "rclpy.executors": executors}

    def test_allows_clean_graph(self):
        module = load_launch_module()
        fake = _FakeRclpy([])
        with mock.patch.dict(sys.modules, self.modules(fake)):
            self.assertEqual(module._guard_existing_nodes(None), [])

    def test_rejects_duplicate_gate(self):
        module = load_launch_module()
        fake = _FakeRclpy(["fishbot_velocity_gate"])
        with mock.patch.dict(sys.modules, self.modules(fake)):
            with self.assertRaisesRegex(RuntimeError, "duplicate autonomy nodes"):
                module._guard_existing_nodes(None)


if __name__ == "__main__":
    unittest.main()
