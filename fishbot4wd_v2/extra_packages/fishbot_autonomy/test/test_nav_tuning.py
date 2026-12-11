"""2026-12-11 路径规划优化的参数契约（纯 YAML 检查，无需 ROS 运行时）。"""
from pathlib import Path
import unittest

import pytest

yaml = pytest.importorskip("yaml")
CONFIG = Path(__file__).resolve().parents[1] / "config" / "navigation.yaml"


class NavTuningTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.d = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))

    def test_planner_is_theta_star_without_unknown(self):
        g = self.d["planner_server"]["ros__parameters"]["GridBased"]
        self.assertEqual(g["plugin"], "nav2_theta_star_planner::ThetaStarPlanner")
        self.assertFalse(g["allow_unknown"])  # 不许穿未知区（台阶/禁行带安全）
        self.assertGreater(g["w_traversal_cost"], 0.0)

    def test_goal_checker_and_approach_speed(self):
        c = self.d["controller_server"]["ros__parameters"]
        self.assertLessEqual(c["general_goal_checker"]["xy_goal_tolerance"], 0.10)
        f = c["FollowPath"]
        # 末段最低速度必须高于电机死区（0.02 实测会停在容差边上）
        self.assertGreaterEqual(f["min_approach_linear_velocity"], 0.04)
        self.assertTrue(f["use_collision_detection"])
        self.assertFalse(f["allow_reversing"])  # 倒车按设计禁用

    def test_inflation_global_wider_local_unchanged(self):
        g = self.d["global_costmap"]["global_costmap"]["ros__parameters"]["inflation_layer"]
        lo = self.d["local_costmap"]["local_costmap"]["ros__parameters"]["inflation_layer"]
        self.assertEqual((g["inflation_radius"], g["cost_scaling_factor"]), (0.55, 3.0))
        self.assertEqual((lo["inflation_radius"], lo["cost_scaling_factor"]), (0.35, 4.0))


if __name__ == "__main__":
    unittest.main()
