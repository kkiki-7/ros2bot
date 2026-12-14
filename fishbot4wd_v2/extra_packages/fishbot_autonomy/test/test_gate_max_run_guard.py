"""门控锁死后 max_run_seconds 高于默认值（控制台崩溃遗留 600 s）时自动复位。需 ROS_DOMAIN_ID=91。"""
from unittest.mock import patch

from rclpy.parameter import Parameter

from test_gate_recovery import gate, service  # noqa: F401

MONO = 'fishbot_autonomy.velocity_gate.time.monotonic'


def tick_at(g, t):
    with patch(MONO, return_value=t):
        g.tick()


def value(g):
    return g.get_parameter('max_run_seconds').value


def test_raised_limit_is_restored_after_grace_while_disabled(gate):
    t0 = 5000.0
    gate.set_parameters([Parameter('max_run_seconds', Parameter.Type.DOUBLE, 600.0)])
    tick_at(gate, t0)
    tick_at(gate, t0 + 5.0)
    assert value(gate) == 600.0           # 宽限期内不动（给“先调高再放行”留间隙）
    tick_at(gate, t0 + 11.0)
    assert value(gate) == gate.default_max_run == 20.0


def test_raised_limit_untouched_while_enabled(gate):
    gate.set_parameters([Parameter('max_run_seconds', Parameter.Type.DOUBLE, 600.0)])
    assert service(gate.on_enable, True).success
    start = gate.enabled_at
    tick_at(gate, start + 1.0)
    tick_at(gate, start + 30.0)
    assert gate.enabled and value(gate) == 600.0
