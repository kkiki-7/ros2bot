"""use_ekf must select exactly one publisher of odom->base_footprint.

Pure checks on description.launch.py; skipped when ROS launch libraries are absent
(same approach as fishbot_autonomy/test/test_keepout.py for host machines without ROS).
"""
import importlib.util
from pathlib import Path
import unittest

import pytest

pytest.importorskip("launch")
pytest.importorskip("launch_ros")
pytest.importorskip("ament_index_python")

PACKAGE = Path(__file__).resolve().parents[1]
BRINGUP = PACKAGE.parent / "fishbot_bringup"


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _executables(nodes):
    return [n.node_executable for n in nodes]


class UseEkfSelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = _load(PACKAGE / "launch" / "description.launch.py", "description_launch")

    def test_default_off_keeps_broadcaster_only(self):
        nodes = self.module.select_odom_tf_nodes(False, False, "unused.yaml")
        self.assertEqual(len(nodes), 1)
        self.assertEqual(_executables(nodes), ["odom_tf_broadcaster.py"])

    def test_on_uses_ekf_only(self):
        nodes = self.module.select_odom_tf_nodes(True, False, "ekf.yaml")
        self.assertEqual(len(nodes), 1)
        self.assertEqual(_executables(nodes), ["ekf_node"])

    def test_exclusive_for_both_values(self):
        for flag in (True, False):
            names = _executables(self.module.select_odom_tf_nodes(flag, False, "ekf.yaml"))
            self.assertEqual(("ekf_node" in names) + ("odom_tf_broadcaster.py" in names), 1)

    def test_launch_arguments_declared_with_safe_default(self):
        description = self.module.generate_launch_description()
        defaults = {e.name: e.default_value[0].text for e in description.entities
                    if e.__class__.__name__ == "DeclareLaunchArgument"}
        self.assertEqual(defaults["use_ekf"], "false")
        mapping = (BRINGUP / "launch" / "mapping.launch.py").read_text(encoding="utf-8")
        self.assertIn('DeclareLaunchArgument("use_ekf", default_value="false"', mapping)


class LaserOdomSelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = _load(PACKAGE / "launch" / "description.launch.py", "description_launch_laser")

    def test_off_starts_nothing(self):
        self.assertEqual(self.module.select_laser_odom_nodes(False, False), [])

    def test_on_starts_rf2o_and_relay_without_tf(self):
        nodes = self.module.select_laser_odom_nodes(True, False)
        self.assertEqual(_executables(nodes), ["rf2o_laser_odometry_node", "rf2o_cov_relay.py"])
        text = (PACKAGE / "launch" / "description.launch.py").read_text(encoding="utf-8")
        # rf2o must never compete with the EKF for odom -> base_footprint.
        self.assertIn('"publish_tf": False', text)
        self.assertNotIn('"publish_tf": True', text)
        self.assertIn('"odom_topic": "/odom_rf2o"', text)
        self.assertIn('"base_frame_id": "base_footprint"', text)
        self.assertIn('"init_pose_from_topic": ""', text)

    def test_use_laser_odom_defaults_off(self):
        description = self.module.generate_launch_description()
        defaults = {e.name: e.default_value[0].text for e in description.entities
                    if e.__class__.__name__ == "DeclareLaunchArgument"}
        self.assertEqual(defaults["use_laser_odom"], "false")
        self.assertEqual(defaults["use_ekf"], "false")
        text = (PACKAGE / "launch" / "description.launch.py").read_text(encoding="utf-8")
        self.assertIn('use_laser_odom = laser_arg == "true"', text)

    def test_default_off_launch_is_unchanged(self):
        # use_ekf=false and use_laser_odom unset: only the legacy broadcaster, no rf2o.
        self.assertEqual(_executables(self.module.select_odom_tf_nodes(False, False, "x.yaml")),
                         ["odom_tf_broadcaster.py"])
        self.assertEqual(self.module.select_laser_odom_nodes(False, False), [])


class EkfYamlTests(unittest.TestCase):
    def test_yaml_contract(self):
        yaml = pytest.importorskip("yaml")
        data = yaml.safe_load((BRINGUP / "config" / "ekf.yaml").read_text(encoding="utf-8"))
        p = data["ekf_filter_node"]["ros__parameters"]
        self.assertEqual((p["world_frame"], p["odom_frame"], p["base_link_frame"], p["map_frame"]),
                         ("odom", "odom", "base_footprint", "map"))
        self.assertTrue(p["two_d_mode"] and p["publish_tf"])
        self.assertEqual(p["frequency"], 30.0)
        names = ["x", "y", "z", "roll", "pitch", "yaw", "vx", "vy", "vz", "vroll", "vpitch", "vyaw",
                 "ax", "ay", "az"]
        odom = {n for n, f in zip(names, p["odom0_config"]) if f}
        self.assertEqual(odom, {"vx", "vy", "vyaw"})
        # rf2o is not fused by default (field test 2026-12-10: large drift); the gyro is.
        self.assertNotIn("odom1", p)
        self.assertEqual(p["imu0"], "/imu")
        imu = {n for n, f in zip(names, p["imu0_config"]) if f}
        self.assertEqual(imu, {"vyaw"})
        self.assertFalse(p["odom0_differential"])
        self.assertEqual(len(p["process_noise_covariance"]), 225)
        self.assertEqual(len(p["initial_estimate_covariance"]), 225)


if __name__ == "__main__":
    unittest.main()
