"""Keepout mask generation and launch-yaml rewrite tests (no ROS graph, no robot I/O)."""
import copy
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1]


def _find_tool():
    candidates = []
    env = os.environ.get("FISHBOT_TOOLS")
    if env:
        candidates.append(Path(env))
    candidates.append(PACKAGE.parents[1] / "tools")
    candidates.append(Path.home() / "fishbot4wd_v2" / "tools")
    for directory in candidates:
        path = directory / "make_keepout_mask.py"
        if path.exists():
            return path
    return candidates[-1] / "make_keepout_mask.py"


TOOL = _find_tool()


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


@unittest.skipUnless(TOOL.exists(), "tools/make_keepout_mask.py not found next to package")
class MaskTests(unittest.TestCase):
    def setUp(self):
        self.tool = _load("make_keepout_mask_under_test", TOOL)
        self.tmp = tempfile.TemporaryDirectory()
        self.dir = Path(self.tmp.name)
        # 100 x 80 cells, 0.1 m, origin (-2, -3)
        base = np.full((80, 100), 254, dtype=np.uint8)
        self.tool.write_pgm(str(self.dir / "m.pgm"), base)
        (self.dir / "m.yaml").write_text(
            "image: m.pgm\nresolution: 0.1\norigin: [-2.0, -3.0, 0.0]\nnegate: 0\n"
            "occupied_thresh: 0.65\nfree_thresh: 0.196\n")

    def tearDown(self):
        self.tmp.cleanup()

    def run_tool(self, *extra):
        out = str(self.dir / "k")
        self.assertEqual(self.tool.main(["--map", str(self.dir / "m.yaml"), "--out", out, *extra]), 0)
        return self.tool.read_pgm(out + ".pgm"), out

    @staticmethod
    def cell(x, y, res=0.1, origin=(-2.0, -3.0), height=80):
        col = int((x - origin[0]) // res)
        row = height - 1 - int((y - origin[1]) // res)
        return row, col

    def test_rotated_rect_lands_in_correct_cells(self):
        # frame at (0,0) facing +90deg: forward = +y, left = -x
        mask, out = self.run_tool("--rect-local", "0", "0", "90", "1.0", "2.0", "-0.5", "0.5")
        self.assertEqual(mask.shape, (80, 100))
        # inside: forward 1.5 (y=1.5), left 0.2 (x=-0.2)
        self.assertEqual(mask[self.cell(-0.2, 1.5)], 0)
        self.assertEqual(mask[self.cell(0.3, 1.5)], 0)
        # outside: too near, too far, too far left/right, unrotated misplacement
        self.assertEqual(mask[self.cell(0.0, 0.55)], 254)
        self.assertEqual(mask[self.cell(0.0, 2.35)], 254)
        self.assertEqual(mask[self.cell(-0.9, 1.5)], 254)
        self.assertEqual(mask[self.cell(1.5, 0.0)], 254)
        # area ~ 1.0 x 1.0 m = 100 cells
        self.assertAlmostEqual(int((mask == 0).sum()), 100, delta=20)
        self.assertEqual(set(np.unique(mask)), {0, 254})

    def test_size_origin_and_yaml_preserved(self):
        mask, out = self.run_tool("--rect-local", "0", "0", "0", "0.5", "1.0", "-0.5", "0.5")
        info = yaml.safe_load((self.dir / "k.yaml").read_text())
        self.assertEqual(info["image"], "k.pgm")
        self.assertEqual(info["resolution"], 0.1)
        self.assertEqual(info["origin"], [-2.0, -3.0, 0.0])
        self.assertEqual(info["mode"], "trinary")
        self.assertEqual(info["occupied_thresh"], 0.65)
        self.assertEqual(info["free_thresh"], 0.196)
        self.assertEqual(info["negate"], 0)
        self.assertEqual(mask.shape, (80, 100))

    def test_multiple_rects_polygon_and_preview(self):
        preview = self.dir / "p.png"
        mask, _ = self.run_tool(
            "--rect-local", "0", "0", "0", "0.5", "1.0", "-0.2", "0.2",
            "--rect-local", "0", "0", "180", "0.5", "1.0", "-0.2", "0.2",
            "--polygon", "1,1", "1.5,1", "1.5,1.5", "1,1.5",
            "--preview", str(preview))
        self.assertEqual(mask[self.cell(0.75, 0.0)], 0)
        self.assertEqual(mask[self.cell(-0.75, 0.0)], 0)
        self.assertEqual(mask[self.cell(1.25, 1.25)], 0)
        self.assertEqual(mask[self.cell(0.0, 0.0)], 254)
        self.assertEqual(preview.read_bytes()[:8], b"\x89PNG\r\n\x1a\n")


class LaunchYamlTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            cls.launch = _load("fishbot_keepout_launch", PACKAGE / "launch" / "exploration.launch.py")
        except ImportError as exc:  # no ROS python environment on this machine
            raise unittest.SkipTest("ROS launch libs unavailable: %s" % exc)
        with open(PACKAGE / "config" / "navigation.yaml", encoding="utf-8") as stream:
            cls.config = yaml.safe_load(stream)

    def test_empty_mask_does_not_modify_config(self):
        before = copy.deepcopy(self.config)
        result = self.launch.add_keepout_filters(self.config, "")
        self.assertIs(result, self.config)
        self.assertEqual(self.config, before)

    def test_mask_adds_filter_to_both_costmaps_without_mutating_input(self):
        before = copy.deepcopy(self.config)
        new = self.launch.add_keepout_filters(self.config, "/tmp/k.yaml")
        self.assertEqual(self.config, before)
        for outer in ("global_costmap", "local_costmap"):
            params = new[outer][outer]["ros__parameters"]
            self.assertEqual(params["filters"], ["keepout_filter"])
            self.assertEqual(params["keepout_filter"], {
                "plugin": "nav2_costmap_2d::KeepoutFilter", "enabled": True,
                "filter_info_topic": "/costmap_filter_info"})
        new["global_costmap"]["global_costmap"]["ros__parameters"].pop("filters")
        new["global_costmap"]["global_costmap"]["ros__parameters"].pop("keepout_filter")
        new["local_costmap"]["local_costmap"]["ros__parameters"].pop("filters")
        new["local_costmap"]["local_costmap"]["ros__parameters"].pop("keepout_filter")
        self.assertEqual(new, before)

    def test_validate_keepout_mask(self):
        with tempfile.TemporaryDirectory() as directory:
            d = Path(directory)
            with self.assertRaisesRegex(RuntimeError, "yaml 不存在"):
                self.launch.validate_keepout_mask(str(d / "none.yaml"))
            (d / "k.yaml").write_text("image: k.pgm\nresolution: 0.05\norigin: [0,0,0]\n")
            with self.assertRaisesRegex(RuntimeError, "图像不存在"):
                self.launch.validate_keepout_mask(str(d / "k.yaml"))
            (d / "k.pgm").write_bytes(b"P5\n1 1\n255\n\xfe")
            yaml_path, image_path = self.launch.validate_keepout_mask(str(d / "k.yaml"))
            self.assertEqual(Path(image_path), d / "k.pgm")
            (d / "bad.yaml").write_text("resolution: 0.05\n")
            with self.assertRaisesRegex(RuntimeError, "image"):
                self.launch.validate_keepout_mask(str(d / "bad.yaml"))

    def test_new_nodes_are_in_duplicate_guard(self):
        for name in ("filter_mask_server", "costmap_filter_info_server", "lifecycle_manager_keepout"):
            self.assertIn(name, self.launch._EXPLORATION_NODE_NAMES)

    def test_rpp_stop_then_turn_params(self):
        rpp = self.config["controller_server"]["ros__parameters"]["FollowPath"]
        self.assertEqual(rpp["rotate_to_heading_min_angle"], 0.6)
        self.assertIs(rpp["use_regulated_linear_velocity_scaling"], True)
        self.assertEqual(rpp["regulated_linear_scaling_min_radius"], 0.6)
        self.assertEqual(rpp["regulated_linear_scaling_min_speed"], 0.03)


if __name__ == "__main__":
    unittest.main()
