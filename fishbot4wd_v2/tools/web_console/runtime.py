"""ROS 2 执行器选择与监管、心跳看门狗、出站地址探测与启动门控复位。"""
import os
import socket
import time

from rclpy.executors import SingleThreadedExecutor

from web_console.config import (
    GATE_DEFAULT_MAX_RUN_S,
    GATE_RESET_THRESHOLD_S,
    HEARTBEAT_FATAL_S,
    SPIN_MAX_CONSECUTIVE_FAILURES,
    SPIN_RESTART_INTERVAL_S,
    SPIN_STABLE_RESET_S,
)

try:
    from fishbot_autonomy.executor_select import make_executor
except ImportError:  # 未 source 含 fishbot_autonomy 的工作空间：退回单线程执行器
    def make_executor():
        print("[console] 找不到 fishbot_autonomy.executor_select，使用 SingleThreadedExecutor", flush=True)
        return SingleThreadedExecutor()


def guess_host():
    """取出站网卡地址用于日志里的访问链接（UDP connect 不发包）。"""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("10.255.255.255", 1))
            return s.getsockname()[0]
    except OSError:
        return socket.gethostname()


def supervised_spin(executor, log, stop_event, max_failures=SPIN_MAX_CONSECUTIVE_FAILURES,
                    interval=SPIN_RESTART_INTERVAL_S, stable_s=SPIN_STABLE_RESET_S,
                    exit_fn=os._exit, sleep=time.sleep, clock=time.monotonic):
    """executor.spin 监管：异常/意外返回 -> 记录并重启；连续失败超限则退出进程。
    绝不允许出现“HTTP 还活着但 ROS 回调全死”（急停、遥控看门狗都依赖执行器）。"""
    failures = 0
    while not stop_event.is_set():
        started = clock()
        try:
            executor.spin()
            if stop_event.is_set():
                return
            err = "executor.spin() 意外返回"
        except BaseException as exc:  # noqa: BLE001 含 ExternalShutdownException
            if stop_event.is_set():
                return
            err = f"executor.spin() 异常：{exc!r}"
        if clock() - started >= stable_s:
            failures = 0
        failures += 1
        log.error(f"{err}（连续第 {failures}/{max_failures} 次）")
        if failures >= max_failures:
            log.fatal("ROS 执行器反复失败，进程退出以便运维发现")
            exit_fn(1)
            return
        sleep(interval)


def heartbeat_watchdog(node, log, stop_event, fatal_s=HEARTBEAT_FATAL_S, period=1.0,
                       exit_fn=os._exit, clock=time.monotonic):
    """心跳长时间不更新（spin 卡死而非抛异常）同样退出进程。"""
    while not stop_event.wait(period):
        if clock() - node.ros_heartbeat > fatal_s:
            log.fatal(f"ROS 执行器心跳停滞超过 {fatal_s:.0f} s，进程退出")
            exit_fn(1)
            return


def reset_gate_max_run_on_startup(node, wait_s=30.0):
    """控制台启动后：门控时限若 > 阈值（上次崩溃遗留的 600 s 兜底值），复位为默认值。
    在独立线程里运行（要等服务可用，且依赖执行器处理响应）。"""
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        if node.gate_get_cli.wait_for_service(timeout_sec=1.0):
            break
    else:
        node.get_logger().info("启动复位：门控参数服务不可用，跳过")
        return False
    cur = node.get_gate_max_run()
    if cur is None or cur <= GATE_RESET_THRESHOLD_S:
        return False
    with node.lock:
        owns = node.nav_owns_gate
        gate_on = node.gate.get("enabled", False)
    if owns or gate_on:  # 门控正在运行（可能是有意长时限的探索），不动
        node.get_logger().warning(f"门控 max_run_seconds={cur:.0f}s 偏高，但门控正在运行，启动复位跳过")
        return False
    ok = node.set_gate_max_run(GATE_DEFAULT_MAX_RUN_S)
    node.get_logger().warning(
        f"启动复位：门控 max_run_seconds {cur:.0f}s -> {GATE_DEFAULT_MAX_RUN_S:.0f}s，{'成功' if ok else '失败'}")
    return ok
