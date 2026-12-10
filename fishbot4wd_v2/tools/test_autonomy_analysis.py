"""Offline regression tests: no ROS imports, services, or motor commands."""
import ast
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

from analyze_autonomy_run import analyze


def gate(t, reason="", phase="run"):
    return dict(t_s=t, phase=phase, stop_reason=reason,
                health_reason="", enabled=not bool(reason))


def cmd(t, vx=0.25, wz=0.0, phase="run"):
    return dict(t_s=t, linear_x=vx, angular_z=wz, phase=phase)


def fixture():
    return dict(max_run_seconds=10, elapsed_s=10.5,
                maximum_odom_displacement_m=1.2, nonzero_command_count=3,
                gate=[gate(None, "disabled", "preflight")],
                gate_samples=[gate(None, "disabled", "preflight"), gate(1),
                              gate(2), gate(3), gate(4), gate(5), gate(6),
                              gate(7), gate(8), gate(9.8, "disabled"),
                              gate(10.5, "disabled", "cleanup")],
                cmd_vel_samples=[cmd(1, 0.02), cmd(3, 0.23), cmd(4, 0.24),
                                 cmd(9.8, 0), cmd(10.5, 0, phase="cleanup")])


class AnalysisTests(unittest.TestCase):
    def run_analysis(self, data, **kwargs):
        output = io.StringIO()
        with redirect_stdout(output):
            result = analyze(data, **kwargs)
        return result, output.getvalue()

    def test_stable_median_and_timeout_exclude_preflight_cleanup(self):
        result, _ = self.run_analysis(fixture(), target_speed=0.25)
        self.assertAlmostEqual(result["stable_cmd_vel_median"], 0.235)
        self.assertEqual(result["stable_sample_count"], 2)
        self.assertEqual(result["timeout_stop_count"], 1)
        self.assertEqual(result["abnormal_stop_count"], 0)
        self.assertEqual(result["speed_verdict"], "样本不足，速度结论不可确认")

    # **【修补】** 点4：验证0/29/30个样本的边界及足量样本的原速度判据。
    def test_insufficient_sample_threshold_has_priority_over_speed(self):
        for count in (0, 29):
            for speed in (0.15, 0.25):
                with self.subTest(count=count, speed=speed):
                    data = fixture()
                    data["cmd_vel_samples"] = [cmd(3 + i * .01, speed) for i in range(count)]
                    result, messages = self.run_analysis(data, target_speed=0.25)
                    self.assertEqual(result["stable_sample_count"], count)
                    self.assertFalse(result["stable_sample_sufficient"])
                    self.assertEqual(result["speed_verdict"], "样本不足，速度结论不可确认")
                    self.assertIn("/autonomy/gate_status", messages)
                    self.assertIn("0.8 Hz", messages)

    def test_30_samples_enable_original_speed_thresholds(self):
        for speed, expected in ((0.19, "未达标"), (0.21, "边界结果"),
                                (0.22, "达标"), (0.25, "达标")):
            with self.subTest(speed=speed):
                data = fixture()
                data["cmd_vel_samples"] = [cmd(3 + i * .01, speed) for i in range(30)]
                result, _ = self.run_analysis(data, target_speed=0.25)
                self.assertEqual(result["stable_sample_count"], 30)
                self.assertTrue(result["stable_sample_sufficient"])
                self.assertTrue(result["speed_verdict"].startswith(expected))

    def test_turns_and_obstacle_intervals_are_excluded(self):
        data = fixture()
        data["gate_samples"].insert(5, gate(3.5, "obstacle_in_front_envelope"))
        data["cmd_vel_samples"] += [cmd(3.6, 0), cmd(4.5, 0.1, 0.2)]
        result, _ = self.run_analysis(data)
        self.assertEqual(result["stable_sample_count"], 2)
        self.assertEqual(result["abnormal_stop_count"], 1)

    def test_reason_switch_does_not_double_count_a_stop(self):
        data = fixture()
        data["gate_samples"] = [gate(2), gate(3, "scan_stale"),
                                gate(4, "odom_stale"), gate(5), gate(9.8, "disabled")]
        result, _ = self.run_analysis(data)
        self.assertEqual(result["abnormal_stop_count"], 1)
        self.assertEqual(result["gate_reason_switch_count"], 1)
        self.assertEqual(set(result["abnormal_stop_reasons"]), {"scan_stale", "odom_stale"})

    def test_early_stop_is_not_misclassified_as_timeout(self):
        data = fixture()
        data.update(elapsed_s=6, gate_samples=[gate(2), gate(5.5, "disabled")])
        result, _ = self.run_analysis(data)
        self.assertEqual(result["timeout_stop_count"], 0)
        self.assertEqual(result["abnormal_stop_count"], 1)

    def test_late_health_fault_is_not_hidden_by_timeout_tail(self):
        data = fixture()
        data["gate_samples"] = [gate(2), gate(9.8, "scan_stale")]
        result, _ = self.run_analysis(data)
        self.assertEqual(result["abnormal_stop_count"], 1)
        self.assertEqual(result["timeout_stop_count"], 0)

    def test_keyboard_stop_at_deadline_is_not_normal_timeout(self):
        data = fixture()
        data["termination_reason"] = "keyboard_interrupt"
        result, _ = self.run_analysis(data)
        self.assertEqual(result["timeout_stop_count"], 0)

    def test_user_service_stop_in_final_second_is_not_normal_timeout(self):
        data = fixture()
        data["termination_reason"] = "stopped_by_user"
        result, _ = self.run_analysis(data)
        self.assertEqual(result["timeout_stop_count"], 0)
        self.assertEqual(result["abnormal_stop_count"], 1)

    def test_legacy_untimed_report_is_not_reported_as_success(self):
        data = dict(gate=[dict(stop_reason="disabled")],
                    maximum_odom_displacement_m=1, nonzero_command_count=2)
        result, messages = self.run_analysis(data)
        self.assertIsNone(result["abnormal_stop_count"])
        self.assertIsNone(result["stable_cmd_vel_median"])
        self.assertIn("实际可用字段", messages)

    def test_aliases_are_announced_and_used(self):
        data = fixture()
        data["max_odom_displacement_m"] = data.pop("maximum_odom_displacement_m")
        data["cmd_samples"] = data.pop("cmd_vel_samples")
        data["cmd_samples"][1]["vx"] = data["cmd_samples"][1].pop("linear_x")
        result, messages = self.run_analysis(data)
        self.assertEqual(result["maximum_odom_displacement_m"], 1.2)
        self.assertAlmostEqual(result["stable_cmd_vel_median"], 0.235)
        self.assertIn("字段名已按实际 JSON 调整", messages)

    def test_missing_reason_does_not_mean_gate_clear(self):
        data = fixture()
        data["gate_samples"] = [dict(t_s=2, enabled=True, health_reason="")]
        result, messages = self.run_analysis(data)
        self.assertEqual(result["stable_sample_count"], 0)
        self.assertIn("stop_reason", messages)

    def test_stale_gate_does_not_certify_stable_speed(self):
        data = fixture()
        data["gate_samples"] = [gate(0)]
        result, _ = self.run_analysis(data)
        self.assertEqual(result["stable_sample_count"], 0)

    def test_low_speed_baseline_is_not_judged_by_025_criterion(self):
        result, _ = self.run_analysis(fixture(), target_speed=0.15)
        self.assertNotIn("speed_verdict", result)

    def test_run_metrics_use_run_samples(self):
        data = fixture()
        data["map_samples"] = [dict(t_s=2, known_cells=10, resolution=.1),
                               dict(t_s=8, known_cells=30, resolution=.1)]
        data["odom_samples"] = [dict(t_s=2, x=0, y=0), dict(t_s=8, x=3, y=4),
                                dict(t_s=None, phase="preflight", x=100, y=100)]
        result, _ = self.run_analysis(data)
        self.assertAlmostEqual(result["known_area_delta_m2"], 0.2)
        self.assertEqual(result["run_maximum_odom_displacement_m"], 5)

    def test_explicit_timeout_can_confirm_a_missed_gate_status(self):
        data = fixture()
        data.update(termination_reason="time_budget_finished", gate_samples=[gate(2)])
        result, _ = self.run_analysis(data)
        self.assertEqual(result["timeout_stop_count"], 1)


class ObserverCallbackTests(unittest.TestCase):
    def setUp(self):
        # Execute only pure sampling callbacks, never the script's ROS startup.
        source = Path(__file__).with_name("observe_autonomy.py").read_text(encoding="utf-8")
        tree = ast.parse(source)
        names = {"sample_time", "timed", "command", "status_json", "gate_status"}
        functions = [item for item in tree.body if isinstance(item, ast.FunctionDef)
                     and item.name in names]
        self.context = dict(time=SimpleNamespace(monotonic=lambda: 105.0), json=json,
                            run_started_monotonic=None, phase="preflight",
                            report=dict(command_count=0, nonzero_command_count=0,
                                        cmd_vel_samples=[], gate=[], gate_samples=[],
                                        status_errors=[]))
        exec(compile(ast.Module(body=functions, type_ignores=[]), "callbacks", "exec"), self.context)

    def test_passive_samples_are_not_run_samples(self):
        message = SimpleNamespace(linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0))
        self.context["command"](message)
        sample = self.context["report"]["cmd_vel_samples"][0]
        self.assertEqual(sample["phase"], "preflight")
        self.assertIsNone(sample["t_s"])

    def test_run_and_cleanup_have_shared_origin(self):
        self.context.update(run_started_monotonic=100, phase="run")
        self.assertEqual(self.context["sample_time"](), (5, "run"))
        self.context["phase"] = "cleanup"
        self.assertEqual(self.context["sample_time"](), (5, "cleanup"))

    def test_non_object_status_is_logged_without_poisoning_gate(self):
        for payload in ("broken JSON", "[]", "null"):
            self.context["gate_status"](SimpleNamespace(data=payload))
        self.assertEqual(len(self.context["report"]["status_errors"]), 3)
        self.assertEqual(self.context["report"]["gate"], [])


if __name__ == "__main__":
    unittest.main()
