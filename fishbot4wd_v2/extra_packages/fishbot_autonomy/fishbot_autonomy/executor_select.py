"""执行器选择：默认优先 EventsExecutor（树莓派上 CPU 低得多），可用环境变量退回单线程执行器。

rclpy 默认的 SingleThreadedExecutor 每处理一个回调都要重建等待集，在 Pi 4B 上开销很大；
rclpy.experimental.EventsExecutor（Lyrical）改为事件驱动。

FISHBOT_EXECUTOR=single  强制 SingleThreadedExecutor
其它/未设置             尝试 EventsExecutor，导入或构造失败则回退并打日志
"""
import logging
import os

from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor

ENV_NAME = "FISHBOT_EXECUTOR"
_log = logging.getLogger("fishbot.executor_select")


def make_executor(env=None, context=None, log=None):
    """返回执行器实例（EventsExecutor 或 SingleThreadedExecutor）。"""
    env = os.environ if env is None else env
    log = log or _log
    kwargs = {} if context is None else {"context": context}
    if (env.get(ENV_NAME) or "").strip().lower() == "single":
        return SingleThreadedExecutor(**kwargs)
    try:
        from rclpy.experimental import EventsExecutor
        ex = EventsExecutor(**kwargs)
        log.info("使用 EventsExecutor")
        return ex
    except Exception as exc:  # noqa: BLE001 导入/构造失败都回退
        log.warning(f"EventsExecutor 不可用（{exc!r}），回退 SingleThreadedExecutor")
        return SingleThreadedExecutor(**kwargs)


def spin_node(node, executor=None):
    """把 node 加入执行器并阻塞 spin，直到 context 关闭；返回所用执行器（供收尾 spin_once）。
    Ctrl+C 的 KeyboardInterrupt 原样抛给调用方（与 rclpy.spin 一致）。"""
    executor = make_executor() if executor is None else executor
    executor.add_node(node)
    try:
        executor.spin()
    except ExternalShutdownException:
        pass
    finally:
        try:
            executor.remove_node(node)
        except Exception:  # noqa: BLE001
            pass
    return executor
