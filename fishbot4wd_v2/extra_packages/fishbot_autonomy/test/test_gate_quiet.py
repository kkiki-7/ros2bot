"""门控锁死后让出 /cmd_vel：只在锁死后 0.5 s 内发零速刹车，之后不再发布，避免与手动遥控交替发布。"""
from unittest.mock import patch

from test_gate_recovery import gate, service, command  # noqa: F401  复用同一夹具（需 ROS_DOMAIN_ID=91）

MONO = 'fishbot_autonomy.velocity_gate.time.monotonic'


def tick_at(g, t):
    with patch(MONO, return_value=t):
        g.tick()


def test_disabled_gate_goes_quiet_after_brake_window(gate):
    t0 = 1000.0
    gate.disabled_since = t0
    gate.publisher.publish.reset_mock()
    tick_at(gate, t0 + 0.1)            # 刹车窗口内：发零速
    assert gate.publisher.publish.call_count == 1
    assert gate.publisher.publish.call_args.args[0].angular.z == 0.0
    tick_at(gate, t0 + 0.6)            # 窗口过后：不再占用 /cmd_vel
    tick_at(gate, t0 + 5.0)
    assert gate.publisher.publish.call_count == 1


def test_enabled_gate_keeps_publishing_and_relocks_with_brake(gate):
    assert service(gate.on_enable, True).success
    start = gate.enabled_at
    command(gate)
    gate.publisher.publish.reset_mock()
    tick_at(gate, start + 0.05)
    tick_at(gate, start + 0.10)
    assert gate.publisher.publish.call_count == 2   # 启用期间每拍都发
    assert gate.disabled_since is None
    # 时限到 → 当拍锁死，并在随后 0.5 s 内继续发零速刹车
    tick_at(gate, start + 21.0)
    assert not gate.enabled
    tick_at(gate, start + 21.3)
    assert gate.publisher.publish.call_count == 4
    assert gate.publisher.publish.call_args.args[0].linear.x == 0.0
    tick_at(gate, start + 21.6)
    assert gate.publisher.publish.call_count == 4


def test_fault_lock_still_brakes(gate):
    t0 = 2000.0
    assert service(gate.on_enable, True).success
    gate.disabled_since = None
    gate.fault_reason = 'test_fault'
    gate.enabled = False
    gate.publisher.publish.reset_mock()
    tick_at(gate, t0)
    assert gate.publisher.publish.call_count == 1
    assert gate.publisher.publish.call_args.args[0].linear.x == 0.0
