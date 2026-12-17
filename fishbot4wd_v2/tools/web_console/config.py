"""FishBot Web 控制台配置常量与门控拒绝原因中文映射。"""
import os
from pathlib import Path

HTTP_PORT = int(os.environ.get("FISHBOT_CONSOLE_PORT", "8080"))
SCAN_WORLD_DECIMALS = 2       # 激光点世界坐标保留位数（厘米）
TELEOP_MAX_VX = 0.25          # m/s，与契约 velocity_gate 硬边界一致
TELEOP_MAX_WZ = 0.65          # rad/s
TELEOP_WATCHDOG_S = 0.4
PLAN_MAX_POINTS = 400
# 点选导航以“到达目标”为结束条件；门控单次放行时长只作兜底（Nav2 卡住、上位机掉线时最终锁死）。
# 放行前临时把 velocity_gate 的 max_run_seconds 调到此值，导航结束锁死门控后恢复原值，
# 自主探索的每轮时长不受影响。
NAV_GATE_BACKSTOP_S = 600.0
GATE_NODE = "/fishbot_velocity_gate"
# 门控 max_run_seconds 的默认值（与 exploration.launch.py 的 max_run_seconds 默认一致）。
# 控制台启动时若发现门控时限 > GATE_RESET_THRESHOLD_S（上次导航崩溃遗留的 600 s），复位为默认值。
GATE_DEFAULT_MAX_RUN_S = 20.0
GATE_RESET_THRESHOLD_S = 60.0
KEEPOUT_NODES = ("filter_mask_server", "costmap_filter_info_server")
KEEPOUT_DENY_MSG = "禁行带未生效，拒绝导航"
NAV_GOAL_BUSY_MSG = "已有导航目标正在提交，请稍后再试"
# --- 重定位（/initialpose）参数约束与标准 2D 协方差
INITIALPOSE_MAX_ABS_XY = 1000.0    # m，防止异常超大坐标
INITIALPOSE_MAX_ABS_YAW = 100.0    # rad，防止异常超大偏航角
INITIALPOSE_COV_XY = 0.25          # x/y 方差 (0.5 m)^2
INITIALPOSE_COV_YAW = 0.0685       # yaw 方差 (~15 deg)^2
INITIALPOSE_NOT_LOCKED_PREFIX = "当前非锁死状态，禁止重定位"
# --- 鉴权 / HTTP 限制
TOKEN_HEADER = "X-Fishbot-Token"
TOKEN_FILE = Path.home() / ".fishbot" / "console_token"
MAX_BODY_BYTES = 4096
BODY_READ_TIMEOUT_S = 5.0
# --- ROS 执行器监管
ROS_ALIVE_MAX_AGE_S = 2.0          # 心跳超过该时间视为 ROS 已断开
SPIN_MAX_CONSECUTIVE_FAILURES = 5
SPIN_RESTART_INTERVAL_S = 0.5
SPIN_STABLE_RESET_S = 10.0         # 连续稳定运行超过该时间则清零失败计数
HEARTBEAT_FATAL_S = 15.0           # 心跳停滞超过该时间（spin 卡死）直接退出进程
TRAIL_MAX_POINTS = 500

# 门控拒绝原因 -> 中文提示，帮助用户判断下一步
GATE_REASON_ZH = {
    "scan_stale": "雷达数据断流（/scan 超过 0.4 s 未更新）",
    "odom_stale": "里程计断流（/odom 超过 0.4 s 未更新，检查小车电源）",
    "odom_invalid": "里程计数据无效",
    "odom_stamp_stale": "里程计时间戳过旧",
    "scan_stamp_stale": "雷达时间戳过旧",
    "map_tf_stale": "map->base_footprint 变换过旧（SLAM 未更新）",
    "map_tf_missing": "缺少 map->base_footprint 变换（SLAM 未运行？）",
    "service_unavailable": "找不到 /autonomy/enable_motion（请先启动 exploration.launch.py）",
    "timeout": "门控服务响应超时",
}


def zh_reason(msg):
    if not msg:
        return ""
    for key, text in GATE_REASON_ZH.items():
        if msg.startswith(key):
            return f"{text} [{msg}]"
    if msg.startswith("other cmd_vel publishers"):
        return f"还有其他程序在发布 /cmd_vel，门控拒绝放行 [{msg}]"
    return msg


__all__ = [
    "HTTP_PORT", "SCAN_WORLD_DECIMALS", "TELEOP_MAX_VX", "TELEOP_MAX_WZ", "TELEOP_WATCHDOG_S",
    "PLAN_MAX_POINTS", "NAV_GATE_BACKSTOP_S", "GATE_NODE", "GATE_DEFAULT_MAX_RUN_S",
    "GATE_RESET_THRESHOLD_S", "KEEPOUT_NODES", "KEEPOUT_DENY_MSG", "NAV_GOAL_BUSY_MSG",
    "INITIALPOSE_MAX_ABS_XY", "INITIALPOSE_MAX_ABS_YAW", "INITIALPOSE_COV_XY",
    "INITIALPOSE_COV_YAW", "INITIALPOSE_NOT_LOCKED_PREFIX", "TOKEN_HEADER", "TOKEN_FILE",
    "MAX_BODY_BYTES", "BODY_READ_TIMEOUT_S", "ROS_ALIVE_MAX_AGE_S",
    "SPIN_MAX_CONSECUTIVE_FAILURES", "SPIN_RESTART_INTERVAL_S", "SPIN_STABLE_RESET_S",
    "HEARTBEAT_FATAL_S", "TRAIL_MAX_POINTS", "GATE_REASON_ZH", "zh_reason",
]
