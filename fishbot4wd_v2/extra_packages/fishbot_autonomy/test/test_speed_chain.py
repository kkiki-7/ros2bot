"""Resolve actual launch defaults/overrides and gate limits without robot I/O.

Run in ROS_DOMAIN_ID=91, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST only.
"""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

if (os.environ.get("ROS_DOMAIN_ID") != "91"
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
    raise RuntimeError("Speed-chain tests require loopback-only ROS domain 91")

import rclpy
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from fishbot_autonomy.velocity_gate import VelocityGate
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "fishbot_speed_chain_launch", PACKAGE / "launch" / "exploration.launch.py")
launch_module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch_module)


class SpeedChainTests(unittest.TestCase):
    def resolve(self, override=None, share=PACKAGE):
        with mock.patch.object(launch_module, "get_package_share_directory", return_value=str(share)):
            description = launch_module.generate_launch_description()
        context = LaunchContext()
        if override is not None:
            context.launch_configurations["max_linear_speed"] = str(override)
        resolved = []
        for action in description.entities:
            if isinstance(action, DeclareLaunchArgument):
                action.execute(context)
            elif isinstance(action, Node):
                resolved.append(evaluate_parameters(context, action._Node__parameters))
        # Inspect launch substitutions only: never execute a Node action.
        return resolved[0][-1]["FollowPath.desired_linear_vel"], resolved[4][-1]["max_linear_speed"]

    def test_default_uses_yaml_for_both_controller_and_gate(self):
        self.assertEqual(self.resolve(), (0.25, 0.25))

    def test_lower_launch_override_keeps_both_limits_equal(self):
        for value in (0.07, 0.15):
            with self.subTest(value=value):
                self.assertEqual(self.resolve(value), (value, value))

    def test_subsequent_yaml_change_is_not_masked_by_an_old_default(self):
        with tempfile.TemporaryDirectory() as directory:
            share = Path(directory)
            (share / "config").mkdir()
            (share / "config" / "navigation.yaml").write_text(yaml.safe_dump({
                "controller_server": {"ros__parameters": {"FollowPath": {"desired_linear_vel": 0.12}}}}))
            self.assertEqual(self.resolve(share=share), (0.12, 0.12))

    def test_unsupported_yaml_fails_before_node_actions_are_returned(self):
        for value in (0, -0.1, 0.251, float("nan"), float("inf"), True, "0.25"):
            with self.subTest(value=value), tempfile.TemporaryDirectory() as directory:
                share = Path(directory)
                (share / "config").mkdir()
                (share / "config" / "navigation.yaml").write_text(yaml.safe_dump({
                    "controller_server": {"ros__parameters": {"FollowPath": {"desired_linear_vel": value}}}}))
                with self.assertRaises(ValueError):
                    self.resolve(share=share)

    def test_gate_accepts_025_starts_disabled_and_keeps_limit_read_only(self):
        rclpy.init(args=[])
        gate = None
        try:
            gate = VelocityGate()
            self.assertEqual(gate.max_linear_speed, 0.25)
            self.assertFalse(gate.enabled)
            self.assertTrue(gate.describe_parameter("max_linear_speed").read_only)
        finally:
            if gate is not None:
                gate.destroy_node()
            rclpy.shutdown()

    def test_gate_rejects_above_supported_maximum(self):
        rclpy.init(args=["--ros-args", "-p", "max_linear_speed:=0.251"])
        gate = VelocityGate.__new__(VelocityGate)
        try:
            with self.assertRaisesRegex(ValueError, "linear <= 0.25"):
                gate.__init__()
        finally:
            gate.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
