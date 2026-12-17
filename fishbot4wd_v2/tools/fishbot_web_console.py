#!/usr/bin/env python3
"""FishBot Web 上位机入口：启动 ROS 2 控制台节点与 HTTP 服务，并保留模块兼容导出。"""
import signal
import sys
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import rclpy  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from web_console.config import *  # noqa: E402,F401,F403
from web_console.geometry import compute_scan_world, grid_bytes, path_turn_deg, yaw_of  # noqa: E402,F401
from web_console.http_api import HTML_PAGE, make_handler  # noqa: E402,F401
from web_console.node import FishbotWebConsole  # noqa: E402,F401
from web_console.runtime import guess_host, heartbeat_watchdog, make_executor, reset_gate_max_run_on_startup, supervised_spin  # noqa: E402,F401
from web_console.security import load_console_token, token_ok  # noqa: E402,F401


def main():
    # 不让 rclpy 接管 Ctrl+C：交给 KeyboardInterrupt 走 estop() 后统一退出。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FishbotWebConsole()
    token = load_console_token()
    executor = make_executor()
    executor.add_node(node)
    stop_event = threading.Event()
    for target, args, name in (
        (supervised_spin, (executor, node.get_logger(), stop_event), "ros_spin"),
        (heartbeat_watchdog, (node, node.get_logger(), stop_event), "ros_heartbeat_watchdog"),
        (reset_gate_max_run_on_startup, (node,), "gate_max_run_reset"),
    ):
        threading.Thread(target=target, args=args, daemon=True, name=name).start()
    def on_term(*_): raise KeyboardInterrupt  # kill/systemd 停止时同样走 estop 收尾
    signal.signal(signal.SIGTERM, on_term)
    server = ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), make_handler(node, token))
    node.get_logger().info(f"控制台：http://{guess_host()}:{HTTP_PORT}/?t={token}"
                           f"（口令也保存在 {TOKEN_FILE}；其它网卡地址把主机部分换掉即可）")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        node.estop()
        time.sleep(0.2)
        server.server_close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
