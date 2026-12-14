"""门控运行时监督：禁行带节点消失即锁死并拒绝放行；导航放宽时限期间控制台消失即锁死并复位时限。"""
from rclpy.parameter import Parameter

from test_gate_recovery import gate, service, command  # noqa: F401  复用夹具（需 ROS_DOMAIN_ID=91）

KEEP = {"filter_mask_server", "costmap_filter_info_server"}
CONSOLE = "fishbot_web_console"


def test_keepout_nodes_missing_locks_and_refuses_enable(gate):
    gate.keepout_required = True
    assert service(gate.on_enable, True).success
    gate.supervise(now=1.0, names=set())          # 第 1 次缺失：防抖，不动作
    assert gate.enabled
    gate.supervise(now=2.0, names=set())          # 连续第 2 次：锁死
    assert not gate.enabled
    assert gate.publisher.publish.call_args.args[0].linear.x == 0.0
    result = service(gate.on_enable, True)
    assert not result.success and "keepout" in result.message
    gate.supervise(now=3.0, names=set(KEEP))      # 节点恢复后才允许重新放行
    assert gate.keepout_reason == ""
    assert service(gate.on_enable, True).success


def test_keepout_not_required_without_mask(gate):
    gate.keepout_required = False
    assert service(gate.on_enable, True).success
    for t in range(5):
        gate.supervise(now=float(t), names=set())
    assert gate.enabled


def test_console_loss_during_raised_budget_locks_and_restores_default(gate):
    gate.keepout_required = False
    gate.set_parameters([Parameter("max_run_seconds", Parameter.Type.DOUBLE, 600.0)])
    assert service(gate.on_enable, True).success
    gate.supervise(now=10.0, names={CONSOLE})
    gate.supervise(now=11.0, names=set())          # 控制台消失开始计时
    gate.supervise(now=12.5, names=set())
    assert gate.enabled
    gate.supervise(now=14.1, names=set())          # 超过 3 s：锁死
    assert not gate.enabled
    assert gate.get_parameter("max_run_seconds").value == gate.default_max_run


def test_console_absent_is_fine_with_default_budget(gate):
    gate.keepout_required = False
    assert service(gate.on_enable, True).success   # 默认时限（探索器等不依赖控制台的用法）
    for t in range(10):
        gate.supervise(now=float(t), names=set())
    assert gate.enabled
