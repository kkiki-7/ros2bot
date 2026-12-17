#!/usr/bin/env python3
"""FishBot Web 上位机 v2：实时地图(类 RViz2) + 点选路径规划导航 + 安全遥控.

运行（Ubuntu VM 上）：
    source /opt/ros/lyrical/setup.bash
    export ROS_DOMAIN_ID=0
    /usr/bin/python3 ~/fishbot4wd_v2/tools/fishbot_web_console.py
启动日志会打印“控制台：http://<主机>:8080/?t=<口令>”，浏览器必须用这个带口令的链接打开
（口令也保存在 ~/.fishbot/console_token，权限 0600；可用环境变量 FISHBOT_CONSOLE_TOKEN 指定）。

三种模式（同一时刻只有一个能控制小车）：
  locked  锁定观图：不发布 /cmd_vel，只看图。
  teleop  手动遥控：动态创建 /cmd_vel 发布者，0.4 s 看门狗；进入时自动锁死自主导航。
  nav     点选导航：上位机不发布 /cmd_vel；向 velocity_gate 申请放行后给 Nav2
          发送 NavigateToPose，速度仍经 Nav2 -> /autonomy/cmd_vel_raw -> velocity_gate
          的限幅与激光包络保护。导航结束/取消/急停都会重新锁死门控。
"""
import base64
import hmac
import json
import math
import os
import secrets
import signal
import socket
import subprocess
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Odometry
from nav_msgs.msg import Path as NavPath
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from fishbot_autonomy.executor_select import make_executor
except ImportError:  # 未 source 含 fishbot_autonomy 的工作空间：退回单线程执行器
    def make_executor():
        print("[console] 找不到 fishbot_autonomy.executor_select，使用 SingleThreadedExecutor", flush=True)
        return SingleThreadedExecutor()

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


def compute_scan_world(scan, lx, ly, lyaw, decimals=SCAN_WORLD_DECIMALS):
    """LaserScan -> 世界系 [[x, y], ...]（numpy 向量化；无效/超量程点丢弃）。"""
    r = np.asarray(scan.ranges, dtype=np.float64)
    idx = np.nonzero(np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max))[0]
    if idx.size == 0:
        return []
    r = r[idx]
    a = lyaw + scan.angle_min + idx * scan.angle_increment
    pts = np.empty((idx.size, 2), dtype=np.float64)
    pts[:, 0] = lx + r * np.cos(a)
    pts[:, 1] = ly + r * np.sin(a)
    return np.round(pts, decimals).tolist()


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def grid_bytes(data):
    """OccupancyGrid.data -> bytes（int8 补码）；兼容 array 与 list。"""
    try:
        return data.tobytes()
    except AttributeError:
        return bytes((v & 0xFF) for v in data)


def zh_reason(msg):
    if not msg:
        return ""
    for key, text in GATE_REASON_ZH.items():
        if msg.startswith(key):
            return f"{text} [{msg}]"
    if msg.startswith("other cmd_vel publishers"):
        return f"还有其他程序在发布 /cmd_vel，门控拒绝放行 [{msg}]"
    return msg


def token_ok(provided, expected):
    """恒定时间比较口令；任何一方为空都拒绝。"""
    if not provided or not expected:
        return False
    try:
        return hmac.compare_digest(str(provided).encode("utf-8"), str(expected).encode("utf-8"))
    except Exception:  # noqa: BLE001
        return False


def load_console_token(path=None, env=None):
    """FISHBOT_CONSOLE_TOKEN 优先；否则沿用 ~/.fishbot/console_token 里已有的口令（重启不变，
    用户只需记一次链接）；都没有才随机生成。始终以 0600 写回。要换口令：删掉该文件再重启控制台。"""
    path = Path(path) if path is not None else TOKEN_FILE
    env = os.environ if env is None else env
    token = (env.get("FISHBOT_CONSOLE_TOKEN") or "").strip()
    if not token:
        try:
            old = path.read_text(encoding="utf-8").strip()
        except OSError:
            old = ""
        token = old if len(old) >= 16 and old.isascii() else secrets.token_urlsafe(16)
    path.parent.mkdir(parents=True, exist_ok=True)
    fd = os.open(str(path), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        f.write(token + "\n")
    try:
        os.chmod(str(path), 0o600)  # 文件已存在时 os.open 的 mode 不生效
    except OSError:
        pass
    return token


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


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>FishBot 上位机 · 地图 / 导航 / 遥控</title>
<style>
  :root {
    --bg: #0f172a; --panel: #1e293b; --border: #334155; --text: #f1f5f9;
    --muted: #94a3b8; --accent: #38bdf8; --green: #22c55e; --red: #ef4444;
    --amber: #f59e0b; --violet: #a78bfa;
  }
  * { box-sizing: border-box; user-select: none; }
  body { margin: 0; background: var(--bg); color: var(--text);
    font-family: "Segoe UI", "Microsoft YaHei", sans-serif; display: flex; height: 100vh; overflow: hidden; }
  .map-pane { flex: 1; position: relative; background: #111827; }
  .map-toolbar { position: absolute; top: 12px; left: 12px; right: 12px; display: flex;
    justify-content: space-between; align-items: flex-start; pointer-events: none; z-index: 10; gap: 8px; }
  .group { display: flex; gap: 6px; flex-wrap: wrap; pointer-events: auto; }
  .badge { background: rgba(15,23,42,.85); border: 1px solid var(--border); padding: 6px 10px;
    border-radius: 8px; font-size: 12px; }
  .btn-mini { background: rgba(30,41,59,.92); color: var(--text); border: 1px solid var(--border);
    border-radius: 8px; padding: 6px 10px; font-size: 12px; cursor: pointer; }
  .btn-mini:hover { border-color: var(--accent); }
  .btn-mini.on { border-color: var(--accent); background: rgba(56,189,248,.2); }
  .layers { position: absolute; left: 12px; bottom: 12px; z-index: 10; display: flex; gap: 6px; flex-wrap: wrap; }
  .layers label { background: rgba(15,23,42,.85); border: 1px solid var(--border); border-radius: 8px;
    padding: 5px 9px; font-size: 12px; cursor: pointer; display: flex; align-items: center; gap: 5px; }
  .legend { position: absolute; right: 12px; bottom: 12px; z-index: 10; font-size: 11px; color: var(--muted);
    background: rgba(15,23,42,.85); border: 1px solid var(--border); border-radius: 8px; padding: 6px 10px; line-height: 1.6; }
  .sw { display: inline-block; width: 10px; height: 10px; border-radius: 2px; margin-right: 4px; vertical-align: -1px; }
  .tool-hint { position: absolute; top: 56px; left: 50%; transform: translateX(-50%); z-index: 10;
    background: rgba(167,139,250,.18); border: 1px solid var(--violet); color: #ddd6fe; border-radius: 8px;
    padding: 6px 12px; font-size: 12px; display: none; }
  .tool-hint.reloc { background: rgba(56,189,248,.18); border-color: var(--accent); color: #bae6fd; }
  canvas { width: 100%; height: 100%; display: block; cursor: grab; }
  canvas.goal-tool { cursor: crosshair; }
  .side-pane { width: 350px; background: var(--panel); border-left: 1px solid var(--border); padding: 14px;
    display: flex; flex-direction: column; gap: 12px; overflow-y: auto; }
  h2 { margin: 0; font-size: 16px; display: flex; align-items: center; justify-content: space-between; }
  .card { background: rgba(15,23,42,.55); border: 1px solid var(--border); border-radius: 10px; padding: 10px 12px; }
  .card-title { font-size: 12px; color: var(--muted); margin-bottom: 8px; font-weight: 600; }
  .mode-row { display: grid; grid-template-columns: 1fr 1fr; gap: 6px; }
  .mode-btn { padding: 9px 4px; border-radius: 8px; border: 1px solid var(--border); background: #0f172a;
    color: var(--muted); font-size: 12px; font-weight: 600; cursor: pointer; }
  .mode-btn.on-locked { background: rgba(245,158,11,.18); border-color: var(--amber); color: #fde68a; }
  .mode-btn.on-reloc { background: rgba(56,189,248,.2); border-color: var(--accent); color: #bae6fd; }
  .mode-btn.on-teleop { background: rgba(34,197,94,.18); border-color: var(--green); color: #bbf7d0; }
  .mode-btn.on-nav { background: rgba(167,139,250,.2); border-color: var(--violet); color: #ddd6fe; }
  .estop { width: 100%; padding: 12px; border-radius: 10px; border: 2px solid #fca5a5; background: var(--red);
    color: #fff; font-size: 15px; font-weight: 700; cursor: pointer; }
  .estop:active { transform: scale(.98); }
  .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-bottom: 10px; }
  .pad-btn { padding: 12px 4px; border-radius: 8px; border: 1px solid var(--border); background: #0f172a;
    color: var(--text); font-size: 13px; font-weight: 600; cursor: pointer; touch-action: none; }
  .pad-btn:hover { border-color: var(--accent); }
  .pad-btn.held { background: rgba(56,189,248,.25); border-color: var(--accent); }
  .pad-btn:disabled { opacity: .4; cursor: not-allowed; }
  .slider-row { display: flex; flex-direction: column; gap: 4px; margin-bottom: 8px; font-size: 12px; }
  .slider-head { display: flex; justify-content: space-between; }
  input[type="range"] { width: 100%; accent-color: var(--accent); }
  .kv-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 6px 10px; font-size: 12px; }
  .kv-item { display: flex; justify-content: space-between; gap: 6px; }
  .kv-k { color: var(--muted); white-space: nowrap; }
  .kv-v { font-family: Consolas, monospace; text-align: right; }
  .action-btn { width: 100%; padding: 9px; border-radius: 8px; border: 1px solid var(--border); background: #0ea5e9;
    color: #fff; font-weight: 600; font-size: 13px; cursor: pointer; }
  .action-btn:hover { filter: brightness(1.1); }
  .action-btn.violet { background: #7c3aed; }
  .action-btn.gray { background: #475569; }
  .btn-row { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; }
  .nav-state { font-size: 13px; font-weight: 700; margin-bottom: 6px; }
  .msg { font-size: 12px; color: var(--muted); line-height: 1.45; margin-top: 6px; word-break: break-all; }
  .msg.ok { color: #7dd3fc; }
  .msg.err { color: #fca5a5; }
  .hint { font-size: 11px; color: var(--muted); line-height: 1.5; }
  code { color: #7dd3fc; }
</style>
</head>
<body>
  <div class="map-pane">
    <div class="map-toolbar">
      <div class="group">
        <div class="badge" id="mapBadge">地图加载中...</div>
        <div class="badge" id="streamBadge">Odom -- Hz | Scan -- Hz</div>
        <div class="badge" id="cursorBadge">光标 --</div>
        <div class="badge" id="rosBadge" style="display:none;background:#b91c1c;border-color:#fca5a5;color:#fff;font-weight:700">与 ROS 断开</div>
      </div>
      <div class="group">
        <button class="btn-mini" id="toolRelocBtn" onclick="toggleRelocTool()">📍 重定位 (R)</button>
        <button class="btn-mini" id="toolGoalBtn" onclick="toggleGoalTool()">🎯 设置导航目标 (G)</button>
        <button class="btn-mini on" id="followBtn" onclick="centerOnRobot()">📌 跟随小车</button>
        <button class="btn-mini" onclick="fitMap()">🗺️ 全图</button>
      </div>
    </div>
    <div id="authBanner" style="display:none;position:absolute;top:96px;left:50%;transform:translateX(-50%);z-index:20;background:#b91c1c;color:#fff;border-radius:8px;padding:8px 14px;font-size:13px;font-weight:700;">请用带口令的链接打开（http://主机:8080/?t=口令；口令见控制台日志或 ~/.fishbot/console_token），当前口令缺失或无效</div>
    <div class="tool-hint" id="toolHint">在地图上<b>按下</b>选择目标点，<b>拖动</b>设定朝向，松开即下发（Esc 取消）</div>
    <canvas id="mapCanvas"></canvas>
    <div class="layers">
      <label><input type="checkbox" id="lyMap" checked>地图</label>
      <label><input type="checkbox" id="lyCost">代价地图</label>
      <label><input type="checkbox" id="lyScan" checked>激光</label>
      <label><input type="checkbox" id="lyPlan" checked>规划路径</label>
      <label><input type="checkbox" id="lyTrail" checked>轨迹</label>
      <label><input type="checkbox" id="lyGrid" checked>1 m 网格</label>
    </div>
    <div class="legend">
      <span class="sw" style="background:#f1f5f9"></span>空闲
      <span class="sw" style="background:#0b1120;border:1px solid #475569"></span>障碍
      <span class="sw" style="background:#334155"></span>未知<br/>
      <span class="sw" style="background:#ef4444"></span>激光
      <span class="sw" style="background:#22c55e"></span>规划路径
      <span class="sw" style="background:#38bdf8"></span>轨迹
      <span class="sw" style="background:#a78bfa"></span>目标
    </div>
  </div>

  <div class="side-pane">
    <h2><span>🤖 FishBot 上位机</span><span style="font-size:12px" id="modeTag">--</span></h2>

    <div class="card">
      <div class="card-title">控制模式（同一时刻只有一种模式能驱动小车）</div>
      <div class="mode-row">
        <button id="btnLocked" class="mode-btn" onclick="setMode('locked')">🔒 锁定观图</button>
        <button id="btnReloc" class="mode-btn" onclick="enterRelocTool()">📍 重定位</button>
        <button id="btnNav" class="mode-btn" onclick="enterNavTool()">🧭 点选导航</button>
        <button id="btnTeleop" class="mode-btn" onclick="setMode('teleop')">🕹️ 手动遥控</button>
      </div>
      <div class="msg" id="relocMsg" style="display:none;"></div>
    </div>

    <button class="estop" onclick="sendEstop()">🛑 急停（空格键）· 取消导航并锁死</button>

    <div class="card">
      <div class="card-title">🧭 路径规划导航（Nav2 NavigateToPose）</div>
      <div class="nav-state" id="navState">空闲</div>
      <div class="kv-grid">
        <div class="kv-item"><span class="kv-k">目标:</span><span class="kv-v" id="navGoal">--</span></div>
        <div class="kv-item"><span class="kv-k">剩余距离:</span><span class="kv-v" id="navDist">--</span></div>
        <div class="kv-item"><span class="kv-k">路径长度:</span><span class="kv-v" id="planLen">--</span></div>
        <div class="kv-item"><span class="kv-k">已用时:</span><span class="kv-v" id="navTime">--</span></div>
        <div class="kv-item"><span class="kv-k">恢复次数:</span><span class="kv-v" id="navRec">--</span></div>
        <div class="kv-item"><span class="kv-k">门控:</span><span class="kv-v" id="gateState">--</span></div>
      </div>
      <div class="msg" id="navMsg"></div>
      <div class="btn-row" style="margin-top:8px;">
        <button class="action-btn violet" onclick="enterNavTool()">🎯 选目标</button>
        <button class="action-btn gray" onclick="cancelNav()">⏹ 取消导航</button>
      </div>
    </div>

    <div class="card">
      <div class="card-title">🕹️ 遥控方向盘（按住移动 · 松手即停）</div>
      <div class="dpad">
        <button class="pad-btn" data-vx="1" data-wz="1" id="btnQ">↖ Q</button>
        <button class="pad-btn" data-vx="1" data-wz="0" id="btnW">▲ W 前进</button>
        <button class="pad-btn" data-vx="1" data-wz="-1" id="btnE">↗ E</button>
        <button class="pad-btn" data-vx="0" data-wz="1" id="btnA">↺ A 左转</button>
        <button class="pad-btn" id="btnStop">⏹ 停</button>
        <button class="pad-btn" data-vx="0" data-wz="-1" id="btnD">↻ D 右转</button>
        <div></div>
        <button class="pad-btn" data-vx="-1" data-wz="0" id="btnS">▼ S 后退</button>
        <div></div>
      </div>
      <div class="slider-row">
        <div class="slider-head"><span>线速度</span><span id="linVal">0.12 m/s</span></div>
        <input type="range" id="linSlider" min="0.05" max="0.25" step="0.01" value="0.12" oninput="updateSliders()" />
      </div>
      <div class="slider-row" style="margin-bottom:0;">
        <div class="slider-head"><span>角速度</span><span id="angVal">0.45 rad/s</span></div>
        <input type="range" id="angSlider" min="0.20" max="0.65" step="0.05" value="0.45" oninput="updateSliders()" />
      </div>
    </div>

    <div class="card">
      <div class="card-title">📡 实时遥测</div>
      <div class="kv-grid">
        <div class="kv-item"><span class="kv-k">X:</span><span class="kv-v" id="poseX">--</span></div>
        <div class="kv-item"><span class="kv-k">Y:</span><span class="kv-v" id="poseY">--</span></div>
        <div class="kv-item"><span class="kv-k">Yaw:</span><span class="kv-v" id="poseYaw">--</span></div>
        <div class="kv-item"><span class="kv-k">门控原因:</span><span class="kv-v" id="gateReason">--</span></div>
        <div class="kv-item"><span class="kv-k">实测 vx:</span><span class="kv-v" id="odomVx">--</span></div>
        <div class="kv-item"><span class="kv-k">实测 wz:</span><span class="kv-v" id="odomWz">--</span></div>
      </div>
    </div>

    <div class="card">
      <div class="btn-row">
        <button class="action-btn" onclick="saveMap()">💾 保存地图</button>
        <button class="action-btn gray" onclick="clearTrail()">🧹 清除轨迹</button>
      </div>
      <div class="hint" id="saveStatus" style="margin-top:6px;">地图保存到 VM：~/fishbot_maps/</div>
    </div>

    <div class="hint">
      地图：滚轮缩放、左键拖动平移。<b>R</b> 进入重定位，<b>G</b> 进入选目标，<b>Esc</b> 退出。<br/>
      遥控：<b>W/A/S/D</b> 或方向键，<b>Q/E</b> 弧线，<b>空格</b>急停。<br/>
      导航需 VM 上已运行 <code>mapping.launch.py</code> 与 <code>exploration.launch.py</code>；
      导航时速度由 <code>velocity_gate</code> 限幅保护，到达目标即停车并锁死门控；单次放行另有 10 分钟兜底时限（导航期间临时放宽，结束后恢复）。
    </div>
  </div>

<script>
const $ = (id) => document.getElementById(id);
// ---------- 口令：?t= 写入 localStorage，所有 /api 请求统一走 api() 带 X-Fishbot-Token ----------
const TOKEN_KEY = 'fishbot_console_token';
let memToken = '';
(function () {
  const t = new URLSearchParams(location.search).get('t');
  if (t) {
    memToken = t;
    try { localStorage.setItem(TOKEN_KEY, t); } catch (e) {}
    try { history.replaceState(null, '', location.pathname); } catch (e) {}
  }
})();
function getToken() { try { return localStorage.getItem(TOKEN_KEY) || memToken; } catch (e) { return memToken; } }
async function api(url, opts) {
  opts = opts || {};
  const headers = Object.assign({}, opts.headers || {}, { 'X-Fishbot-Token': getToken() });
  const res = await fetch(url, Object.assign({}, opts, { headers }));
  $('authBanner').style.display = res.status === 403 ? 'block' : 'none';
  return res;
}
if (!getToken()) $('authBanner').style.display = 'block';
const canvas = $('mapCanvas');
const ctx = canvas.getContext('2d');
let mapData = null, mapImg = document.createElement('canvas');
let costData = null, costImg = document.createElement('canvas');
let live = null;
let cam = { x: 0, y: 0, zoom: 60, follow: true };
let dragging = false, dragStart = { x: 0, y: 0 };
let mode = 'locked';
let mapTool = null, goalDraft = null;  // mapTool: null | 'goal' | 'reloc'; goalDraft: {x,y,yaw,sx,sy,kind}
let heldInput = { vx: 0, wz: 0 };
const activeKeys = new Set();

function updateSliders() {
  $('linVal').textContent = Number($('linSlider').value).toFixed(2) + ' m/s';
  $('angVal').textContent = Number($('angSlider').value).toFixed(2) + ' rad/s';
}
function resizeCanvas() { canvas.width = canvas.clientWidth; canvas.height = canvas.clientHeight; }
window.addEventListener('resize', resizeCanvas); resizeCanvas();

function w2s(wx, wy) { return [canvas.width / 2 + (wx - cam.x) * cam.zoom, canvas.height / 2 - (wy - cam.y) * cam.zoom]; }
function s2w(sx, sy) { return [cam.x + (sx - canvas.width / 2) / cam.zoom, cam.y - (sy - canvas.height / 2) / cam.zoom]; }
function evPos(e) { const r = canvas.getBoundingClientRect(); return [e.clientX - r.left, e.clientY - r.top]; }

// ---------- 视图交互 ----------
canvas.addEventListener('wheel', (e) => {
  e.preventDefault();
  const [sx, sy] = evPos(e);
  const [wx, wy] = s2w(sx, sy);
  cam.zoom = Math.max(8, Math.min(400, cam.zoom * (e.deltaY < 0 ? 1.15 : 0.87)));
  if (!cam.follow) {  // 以光标为中心缩放
    cam.x = wx - (sx - canvas.width / 2) / cam.zoom;
    cam.y = wy + (sy - canvas.height / 2) / cam.zoom;
  }
}, { passive: false });
canvas.addEventListener('mousedown', (e) => {
  const [sx, sy] = evPos(e);
  if (mapTool && e.button === 0) {
    const [wx, wy] = s2w(sx, sy);
    goalDraft = { x: wx, y: wy, yaw: null, sx, sy, kind: mapTool };
    return;
  }
  dragging = true; setFollow(false); dragStart = { x: e.clientX, y: e.clientY };
});
window.addEventListener('mousemove', (e) => {
  if (e.target === canvas) {
    const [wx, wy] = s2w(...evPos(e));
    $('cursorBadge').textContent = `光标 (${wx.toFixed(2)}, ${wy.toFixed(2)}) m`;
  }
  if (goalDraft) {
    const [sx, sy] = evPos(e);
    if (Math.hypot(sx - goalDraft.sx, sy - goalDraft.sy) > 8) {
      const [wx, wy] = s2w(sx, sy);
      goalDraft.yaw = Math.atan2(wy - goalDraft.y, wx - goalDraft.x);
    }
    return;
  }
  if (!dragging) return;
  cam.x -= (e.clientX - dragStart.x) / cam.zoom;
  cam.y += (e.clientY - dragStart.y) / cam.zoom;
  dragStart = { x: e.clientX, y: e.clientY };
});
window.addEventListener('mouseup', () => {
  dragging = false;
  if (goalDraft) {
    const g = goalDraft; goalDraft = null;
    let yaw = g.yaw;
    if (g.kind === 'reloc') {
      if (yaw === null) {  // 没拖动：沿用当前位姿朝向或 0
        yaw = (live && live.robot) ? live.robot.yaw : 0;
      }
      sendInitialPose(g.x, g.y, yaw);
      setMapTool(null);
    } else {
      if (yaw === null) {  // 没拖动：朝向 = 从小车指向目标
        yaw = (live && live.robot) ? Math.atan2(g.y - live.robot.y, g.x - live.robot.x) : 0;
      }
      sendGoal(g.x, g.y, yaw);
      setMapTool(null);
    }
  }
});
function setFollow(on) { cam.follow = on; $('followBtn').classList.toggle('on', on); }
function centerOnRobot() { setFollow(true); if (live && live.robot) { cam.x = live.robot.x; cam.y = live.robot.y; } }
function fitMap() {
  if (!mapData) return;
  setFollow(false);
  const w = mapData.width * mapData.resolution, h = mapData.height * mapData.resolution;
  cam.x = mapData.origin[0] + w / 2; cam.y = mapData.origin[1] + h / 2;
  cam.zoom = Math.max(8, Math.min(400, 0.92 * Math.min(canvas.width / w, canvas.height / h)));
}
function setMapTool(tool) {
  mapTool = tool || null; goalDraft = null;
  canvas.classList.toggle('goal-tool', !!mapTool);
  const hint = $('toolHint');
  if (mapTool === 'reloc') {
    hint.innerHTML = '在地图上<b>按下</b>指定小车位置，<b>拖动</b>拉出车头朝向，松手发送初始位姿（Esc 取消）';
    hint.className = 'tool-hint reloc';
    hint.style.display = 'block';
  } else if (mapTool === 'goal') {
    hint.innerHTML = '在地图上<b>按下</b>选择目标点，<b>拖动</b>设定朝向，松开即下发（Esc 取消）';
    hint.className = 'tool-hint';
    hint.style.display = 'block';
  } else {
    hint.style.display = 'none';
  }
  $('toolGoalBtn').classList.toggle('on', mapTool === 'goal');
  $('toolRelocBtn').classList.toggle('on', mapTool === 'reloc');
  updateModeUI();
}
function setGoalTool(on) { setMapTool(on ? 'goal' : null); }
function toggleGoalTool() { if (mapTool === 'goal') setMapTool(null); else enterNavTool(); }
function toggleRelocTool() { if (mapTool === 'reloc') setMapTool(null); else enterRelocTool(); }
async function enterNavTool() {
  if (mode === 'teleop') await setMode('locked');
  setMapTool('goal');
}
async function enterRelocTool() {
  if (mode !== 'locked') await setMode('locked');
  setMapTool('reloc');
}

// ---------- 数据获取 ----------
function b64ToInt8(b64) {
  const bin = atob(b64); const arr = new Int8Array(bin.length);
  for (let i = 0; i < bin.length; i++) { const v = bin.charCodeAt(i); arr[i] = v > 127 ? v - 256 : v; }
  return arr;
}
function paintGrid(d, target, colorFn) {
  target.width = d.width; target.height = d.height;
  const g = target.getContext('2d');
  const img = g.createImageData(d.width, d.height);
  const cells = b64ToInt8(d.cells_b64);
  for (let y = 0; y < d.height; y++) {
    const py = d.height - 1 - y;  // ROS 网格 y 向上，canvas y 向下
    for (let x = 0; x < d.width; x++) {
      const c = colorFn(cells[y * d.width + x]);
      const p = (py * d.width + x) * 4;
      img.data[p] = c[0]; img.data[p + 1] = c[1]; img.data[p + 2] = c[2]; img.data[p + 3] = c[3];
    }
  }
  g.putImageData(img, 0, 0);
}
const mapColor = (v) => v < 0 ? [51, 65, 85, 255] : (v >= 65 ? [11, 17, 32, 255] : (v > 25 ? [148, 163, 184, 255] : [241, 245, 249, 255]));
function costColor(v) {   // 类 RViz costmap 配色
  if (v <= 0) return [0, 0, 0, 0];
  if (v >= 100) return [236, 72, 153, 210];   // 致命
  if (v >= 99) return [34, 211, 238, 190];    // 内切
  const t = v / 98;
  return [Math.round(60 + 195 * t), Math.round(80 * (1 - t)), Math.round(255 * (1 - t)), Math.round(60 + 110 * t)];
}
let firstMap = true;
let mapSeq = -1, costSeq = -1, bootId = '';  // 已绘制的版本号；-1 表示还没有
// 控制台进程重启（boot_id 变化）：丢弃旧 seq，立即重拉地图和代价地图
function checkBoot(d) {
  if (!d.boot_id || d.boot_id === bootId) return false;
  const first = bootId === '';
  bootId = d.boot_id; mapSeq = -1; costSeq = -1;
  if (first) return false;   // 首次获知 boot_id，本次响应已是完整数据，直接使用
  fetchMap(); fetchCost();
  return true;
}
async function fetchMap() {
  try {
    const d = await (await api('/api/map?since=' + mapSeq + '&boot=' + bootId)).json();
    if (checkBoot(d)) return;
    if (!d.has_map) { $('mapBadge').textContent = '等待 /map（SLAM 未运行？）'; return; }
    if (d.unchanged) return;
    mapSeq = d.seq;
    mapData = d; paintGrid(d, mapImg, mapColor);
    $('mapBadge').textContent = `地图 ${d.width}×${d.height} · ${(d.width * d.resolution).toFixed(1)}×${(d.height * d.resolution).toFixed(1)} m · 已知 ${d.known_cells} 格`;
    if (firstMap && !(live && live.robot)) { fitMap(); }
    firstMap = false;
  } catch (e) {}
}
async function fetchCost() {
  if (!$('lyCost').checked) return;
  try {
    const d = await (await api('/api/costmap?since=' + costSeq + '&boot=' + bootId)).json();
    if (checkBoot(d)) return;
    if (!d.has_map) { costData = null; costSeq = -1; return; }
    if (d.unchanged) return;
    costSeq = d.seq;
    costData = d; paintGrid(d, costImg, costColor);
  } catch (e) {}
}
// ---------- 机器人位姿插值（两次 live 之间线性插值，yaw 取最短弧） ----------
let robotInterp = null;  // {from:{x,y,yaw}, to:{x,y,yaw}, t0, dur}
function angDiff(a, b) { let d = b - a; while (d > Math.PI) d -= 2 * Math.PI; while (d < -Math.PI) d += 2 * Math.PI; return d; }
function currentRobotPose(now) {
  const s = robotInterp; if (!s) return null;
  const k = Math.max(0, Math.min(1, (now - s.t0) / s.dur));
  return { x: s.from.x + (s.to.x - s.from.x) * k, y: s.from.y + (s.to.y - s.from.y) * k,
           yaw: s.from.yaw + angDiff(s.from.yaw, s.to.yaw) * k };
}
function updateRobotTarget(r) {
  const now = performance.now();
  if (!robotInterp) { robotInterp = { from: { x: r.x, y: r.y, yaw: r.yaw }, to: { x: r.x, y: r.y, yaw: r.yaw }, t0: now, dur: 100 }; return; }
  const cur = currentRobotPose(now);
  const dur = Math.max(60, Math.min(250, now - robotInterp.t0));  // 以实际到达间隔作插值时长
  robotInterp = { from: cur, to: { x: r.x, y: r.y, yaw: r.yaw }, t0: now, dur };
}
const NAV_ZH = { idle: '空闲', sending: '⏳ 正在下发目标…', active: '🚗 导航中', succeeded: '✅ 已到达目标',
  failed: '❌ 导航失败', canceled: '⏹ 已取消', rejected: '⛔ 被拒绝' };
async function fetchLive() {
  try {
    const r = await api('/api/live');
    if (!r.ok) { $('streamBadge').textContent = r.status === 403 ? '⛔ 口令无效' : '⚠️ 上位机错误 ' + r.status; return; }
    live = await r.json();
  } catch (e) { $('streamBadge').textContent = '⚠️ 与上位机断开'; return; }
  $('rosBadge').style.display = live.ros_alive === false ? '' : 'none';
  mode = live.mode; updateModeUI();
  $('streamBadge').textContent = `Odom ${live.odom_hz.toFixed(1)} Hz | Scan ${live.scan_hz.toFixed(1)} Hz`;
  if (live.robot) {
    updateRobotTarget(live.robot);
    $('poseX').textContent = live.robot.x.toFixed(3);
    $('poseY').textContent = live.robot.y.toFixed(3);
    $('poseYaw').textContent = (live.robot.yaw * 180 / Math.PI).toFixed(1) + '°';
  } else { robotInterp = null; }
  $('odomVx').textContent = live.odom_vx.toFixed(3);
  $('odomWz').textContent = live.odom_wz.toFixed(3);
  const g = live.gate || {};
  $('gateState').textContent = g.enabled ? '已放行' : '锁死';
  $('gateState').style.color = g.enabled ? '#4ade80' : '#fbbf24';
  $('gateReason').textContent = g.stop_reason || g.fault_reason || (g.known ? '无' : '无门控');
  const n = live.nav;
  $('navState').textContent = NAV_ZH[n.state] || n.state;
  $('navGoal').textContent = n.goal ? `(${n.goal.x.toFixed(2)}, ${n.goal.y.toFixed(2)})` : '--';
  $('navDist').textContent = n.distance_remaining != null ? n.distance_remaining.toFixed(2) + ' m' : '--';
  $('navTime').textContent = n.elapsed != null ? n.elapsed.toFixed(0) + ' s' : '--';
  $('navRec').textContent = n.recoveries != null ? n.recoveries : '--';
  $('planLen').textContent = live.plan_length ? live.plan_length.toFixed(2) + ' m' : '--';
  $('navMsg').textContent = n.message || '';
  $('navMsg').className = 'msg' + (['failed', 'rejected'].includes(n.state) ? ' err' : '');
}

// ---------- 绘制 ----------
function drawArrow(x, y, yaw, len, color, width) {
  const [sx, sy] = w2s(x, y);
  ctx.save(); ctx.translate(sx, sy); ctx.rotate(-yaw);
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = width;
  ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(len, 0); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(len + 6, 0); ctx.lineTo(len - 6, -7); ctx.lineTo(len - 6, 7); ctx.closePath(); ctx.fill();
  ctx.restore();
}
function drawPolyline(pts, color, width, dash) {
  if (!pts || pts.length < 2) return;
  ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.lineJoin = 'round';
  if (dash) ctx.setLineDash(dash);
  ctx.beginPath();
  pts.forEach((p, i) => { const [sx, sy] = w2s(p[0], p[1]); i ? ctx.lineTo(sx, sy) : ctx.moveTo(sx, sy); });
  ctx.stroke(); ctx.restore();
}
function drawGridLines() {
  const [x0, y1] = s2w(0, 0), [x1, y0] = s2w(canvas.width, canvas.height);
  ctx.save(); ctx.strokeStyle = 'rgba(148,163,184,0.12)'; ctx.lineWidth = 1; ctx.beginPath();
  for (let x = Math.floor(x0); x <= x1; x++) { const [sx] = w2s(x, 0); ctx.moveTo(sx, 0); ctx.lineTo(sx, canvas.height); }
  for (let y = Math.floor(y0); y <= y1; y++) { const [, sy] = w2s(0, y); ctx.moveTo(0, sy); ctx.lineTo(canvas.width, sy); }
  ctx.stroke();
  const [ox, oy] = w2s(0, 0);  // map 原点坐标轴
  ctx.lineWidth = 2;
  ctx.strokeStyle = 'rgba(239,68,68,.8)'; ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ox + 0.5 * cam.zoom, oy); ctx.stroke();
  ctx.strokeStyle = 'rgba(34,197,94,.8)'; ctx.beginPath(); ctx.moveTo(ox, oy); ctx.lineTo(ox, oy - 0.5 * cam.zoom); ctx.stroke();
  ctx.restore();
}
function drawGridImage(d, img) {
  const [sx, syTop] = w2s(d.origin[0], d.origin[1] + d.height * d.resolution);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(img, sx, syTop, d.width * d.resolution * cam.zoom, d.height * d.resolution * cam.zoom);
}
function drawRobot(r) {
  const [rx, ry] = w2s(r.x, r.y);
  const z = cam.zoom, L = 0.28 * z, W = 0.185 * z;
  ctx.save(); ctx.translate(rx, ry); ctx.rotate(-r.yaw);
  ctx.fillStyle = '#0f172a';  // 四个轮子
  for (const [wx, wy] of [[0.09, 0.1], [0.09, -0.1], [-0.09, 0.1], [-0.09, -0.1]]) {
    ctx.fillRect(wx * z - 0.03 * z, -wy * z - 0.012 * z, 0.06 * z, 0.024 * z);
  }
  ctx.fillStyle = 'rgba(37,99,235,.88)'; ctx.strokeStyle = '#93c5fd'; ctx.lineWidth = 2;
  ctx.fillRect(-L / 2, -W / 2, L, W); ctx.strokeRect(-L / 2, -W / 2, L, W);
  ctx.fillStyle = '#f59e0b'; ctx.beginPath(); ctx.arc(-0.09 * z, 0, 0.03 * z, 0, Math.PI * 2); ctx.fill();  // 雷达
  ctx.restore();
  drawArrow(r.x, r.y, r.yaw, Math.max(18, 0.22 * z), '#fde047', 3);
}
function draw() {
  const rp = currentRobotPose(performance.now());
  if (rp && cam.follow) { cam.x = rp.x; cam.y = rp.y; }
  ctx.fillStyle = '#0f172a'; ctx.fillRect(0, 0, canvas.width, canvas.height);
  if (mapData && $('lyMap').checked) drawGridImage(mapData, mapImg);
  if (costData && $('lyCost').checked) drawGridImage(costData, costImg);
  if ($('lyGrid').checked) drawGridLines();
  if (live) {
    if ($('lyTrail').checked) drawPolyline(live.trail, 'rgba(56,189,248,.85)', 2, [5, 4]);
    if ($('lyPlan').checked) drawPolyline(live.plan, '#22c55e', 3);
    if ($('lyScan').checked && live.scan_world) {
      ctx.fillStyle = '#ef4444';
      for (const p of live.scan_world) { const [px, py] = w2s(p[0], p[1]); ctx.fillRect(px - 2, py - 2, 4, 4); }
    }
    const n = live.nav;
    if (n && n.goal && ['sending', 'active'].includes(n.state)) {
      const [gx, gy] = w2s(n.goal.x, n.goal.y);
      ctx.strokeStyle = '#a78bfa'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(gx, gy, Math.max(8, 0.15 * cam.zoom), 0, Math.PI * 2); ctx.stroke();
      drawArrow(n.goal.x, n.goal.y, n.goal.yaw, Math.max(22, 0.3 * cam.zoom), '#a78bfa', 3);
    }
    if (live.robot) drawRobot(rp || live.robot);
  }
  if (goalDraft) {
    const yaw = goalDraft.yaw === null ? 0 : goalDraft.yaw;
    if (goalDraft.kind === 'reloc') {
      const [rx, ry] = w2s(goalDraft.x, goalDraft.y);
      ctx.strokeStyle = '#38bdf8'; ctx.lineWidth = 2;
      ctx.beginPath(); ctx.arc(rx, ry, Math.max(8, 0.15 * cam.zoom), 0, Math.PI * 2); ctx.stroke();
      drawArrow(goalDraft.x, goalDraft.y, yaw, Math.max(22, 0.3 * cam.zoom), '#38bdf8', 3);
    } else {
      drawArrow(goalDraft.x, goalDraft.y, yaw, Math.max(22, 0.3 * cam.zoom), 'rgba(221,214,254,.95)', 3);
    }
  }
  requestAnimationFrame(draw);
}
requestAnimationFrame(draw);
setInterval(fetchMap, 400); setInterval(fetchCost, 500); setInterval(fetchLive, 100);
$('lyCost').addEventListener('change', () => { costSeq = -1; fetchCost(); });
fetchMap(); fetchLive();

// ---------- 模式 / 导航 ----------
function updateModeUI() {
  const shown = mapTool === 'goal' ? 'nav' : (mapTool === 'reloc' ? 'reloc' : mode);
  $('btnLocked').className = 'mode-btn' + (shown === 'locked' ? ' on-locked' : '');
  $('btnReloc').className = 'mode-btn' + (shown === 'reloc' ? ' on-reloc' : '');
  $('btnNav').className = 'mode-btn' + (shown === 'nav' ? ' on-nav' : '');
  $('btnTeleop').className = 'mode-btn' + (shown === 'teleop' ? ' on-teleop' : '');
  const tag = $('modeTag');
  if (mapTool === 'reloc' && mode === 'locked') {
    tag.textContent = '📍 重定位（安全锁定）'; tag.style.color = '#38bdf8';
  } else {
    const map = { locked: ['🔒 安全锁定', '#fbbf24'], teleop: ['🕹️ 遥控中', '#4ade80'], nav: ['🧭 导航中', '#c4b5fd'] };
    [tag.textContent, tag.style.color] = map[mode] || ['--', '#94a3b8'];
  }
  document.querySelectorAll('.pad-btn').forEach(b => b.disabled = mode !== 'teleop');
}
async function post(url, body) {
  const res = await api(url, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body || {}) });
  return res.json();
}
async function setMode(m) {
  heldInput = { vx: 0, wz: 0 }; activeKeys.clear();
  setMapTool(null);
  try { const d = await post('/api/mode', { mode: m }); mode = d.mode || 'locked'; if (d.message) $('navMsg').textContent = d.message;
    $('navMsg').className = 'msg' + (d.ok === false || d.error ? ' err' : ''); } catch (e) {}
  updateModeUI();
}
async function sendInitialPose(x, y, yaw) {
  const el = $('relocMsg');
  el.style.display = 'block';
  el.className = 'msg';
  el.textContent = `⏳ 正在发送初始位姿 (${x.toFixed(2)}, ${y.toFixed(2)}, ${(yaw * 180 / Math.PI).toFixed(0)}°)…`;
  try {
    const d = await post('/api/initialpose', { x, y, yaw });
    if (d.ok) {
      el.className = 'msg ok';
      el.textContent = `✅ 已发送初始位姿 (${x.toFixed(2)}, ${y.toFixed(2)}, ${(yaw * 180 / Math.PI).toFixed(0)}°)，请观察红色激光点是否与地图墙体对齐`;
    } else {
      el.className = 'msg err';
      el.textContent = '❌ 重定位失败：' + (d.error || '未知错误');
    }
  } catch (e) {
    el.className = 'msg err';
    el.textContent = '❌ 重定位请求失败';
  }
}
async function sendGoal(x, y, yaw) {
  $('navState').textContent = NAV_ZH.sending;
  $('navMsg').textContent = `下发目标 (${x.toFixed(2)}, ${y.toFixed(2)}, ${(yaw * 180 / Math.PI).toFixed(0)}°)…`;
  try {
    const d = await post('/api/nav_goal', { x, y, yaw });
    if (!d.ok) { $('navMsg').textContent = '❌ ' + d.error; $('navMsg').className = 'msg err'; }
  } catch (e) { $('navMsg').textContent = '❌ 请求失败'; }
}
async function cancelNav() { try { await post('/api/nav_cancel'); } catch (e) {} }
async function sendEstop() {
  heldInput = { vx: 0, wz: 0 }; activeKeys.clear(); setMapTool(null);
  document.querySelectorAll('.pad-btn').forEach(b => b.classList.remove('held'));
  try { await post('/api/estop'); } catch (e) {}
  mode = 'locked'; updateModeUI();
}
function clearTrail() { post('/api/clear_trail').catch(() => {}); }

// ---------- 遥控 ----------
async function sendZero() {
  heldInput = { vx: 0, wz: 0 };
  if (mode !== 'teleop') return;
  post('/api/cmd', { vx: 0, wz: 0 }).catch(() => {});
}
function sendCurrentCmd() {
  if (mode !== 'teleop' || (heldInput.vx === 0 && heldInput.wz === 0)) return;
  const lin = Number($('linSlider').value), ang = Number($('angSlider').value);
  post('/api/cmd', { vx: heldInput.vx * lin, wz: heldInput.wz * ang }).catch(() => {});
}
setInterval(sendCurrentCmd, 100);
$('btnStop').addEventListener('click', sendZero);
document.querySelectorAll('.pad-btn[data-vx]').forEach(btn => {
  const start = (e) => { e.preventDefault(); if (mode !== 'teleop') return;
    heldInput = { vx: Number(btn.dataset.vx), wz: Number(btn.dataset.wz) }; btn.classList.add('held'); sendCurrentCmd(); };
  const end = () => { if (!btn.classList.contains('held')) return; btn.classList.remove('held'); sendZero(); };
  btn.addEventListener('pointerdown', start);
  ['pointerup', 'pointerleave', 'pointercancel'].forEach(t => btn.addEventListener(t, end));
});
const keyMap = {
  KeyW: { vx: 1, wz: 0, id: 'btnW' }, ArrowUp: { vx: 1, wz: 0, id: 'btnW' },
  KeyS: { vx: -1, wz: 0, id: 'btnS' }, ArrowDown: { vx: -1, wz: 0, id: 'btnS' },
  KeyA: { vx: 0, wz: 1, id: 'btnA' }, ArrowLeft: { vx: 0, wz: 1, id: 'btnA' },
  KeyD: { vx: 0, wz: -1, id: 'btnD' }, ArrowRight: { vx: 0, wz: -1, id: 'btnD' },
  KeyQ: { vx: 1, wz: 1, id: 'btnQ' }, KeyE: { vx: 1, wz: -1, id: 'btnE' },
};
function recomputeKeys() {
  let vx = 0, wz = 0;
  document.querySelectorAll('.pad-btn').forEach(b => b.classList.remove('held'));
  for (const k of activeKeys) { const m = keyMap[k]; if (m) { vx += m.vx; wz += m.wz; $(m.id).classList.add('held'); } }
  heldInput = { vx: Math.max(-1, Math.min(1, vx)), wz: Math.max(-1, Math.min(1, wz)) };
  if (heldInput.vx === 0 && heldInput.wz === 0) sendZero(); else sendCurrentCmd();
}
window.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); sendEstop(); return; }
  if (e.code === 'Escape') { setMapTool(null); return; }
  if (e.code === 'KeyR' && mode !== 'teleop') { enterRelocTool(); return; }
  if (e.code === 'KeyG' && mode !== 'teleop') { enterNavTool(); return; }
  if (mode !== 'teleop') return;
  if (keyMap[e.code] && !activeKeys.has(e.code)) { e.preventDefault(); activeKeys.add(e.code); recomputeKeys(); }
});
window.addEventListener('keyup', (e) => { if (activeKeys.has(e.code)) { activeKeys.delete(e.code); recomputeKeys(); } });
window.addEventListener('blur', () => { activeKeys.clear(); sendZero(); });

async function saveMap() {
  const el = $('saveStatus'); el.textContent = '正在保存地图...';
  try { const d = await post('/api/save_map'); el.textContent = d.ok ? ('✅ 已保存: ' + d.path) : ('❌ 失败: ' + d.error); }
  catch (e) { el.textContent = '❌ 请求失败'; }
}
updateSliders(); updateModeUI();
</script>
</body>
</html>
"""


class FishbotWebConsole(Node):
    _scan_cache = None  # (scan, (lx, ly, lyaw), points)；单实例，类属性即默认值
    _scan_cache_lock = threading.Lock()

    def __init__(self):
        super().__init__("fishbot_web_console")
        self.lock = threading.RLock()
        # cmd_pub 的创建 / publish / 销毁全部在 pub_lock 内完成；加锁顺序固定为 pub_lock -> lock。
        # 不要在持有 pub_lock 时做任何会阻塞等待执行器的调用（服务调用等），否则会卡死 teleop_tick。
        self.pub_lock = threading.RLock()
        self._nav_goal_lock = threading.Lock()
        self.estop_epoch = 0
        self.ros_heartbeat = time.monotonic()  # 执行器线程心跳（见 _heartbeat 定时器）
        self.keepout_info_time = None          # 收到 /costmap_filter_info 的时间；None 表示从未收到
        self.mode = "locked"
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = 0.0

        self.latest_map = None
        self.latest_map_raw = b""
        self.latest_map_b64 = ""
        self.latest_map_known = 0
        self.boot_id = f"{time.time_ns():x}"  # 进程启动标识，重启后浏览器据此丢弃旧 seq
        self.map_seq = 0   # /map 每收到一帧 +1，供 /api/map?since= 增量判断
        self.cost_seq = 0  # costmap 内容或几何变化时 +1
        self.latest_cost_raw = b""
        self.latest_cost = None
        self.latest_scan = None
        self.odom_times = deque(maxlen=200)
        self.scan_times = deque(maxlen=100)
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.gate = {"known": False, "enabled": False}

        self.plan = []
        self.plan_length = 0.0
        self.plan_time = 0.0
        self.trail = deque(maxlen=TRAIL_MAX_POINTS)

        # 导航状态：idle/sending/active/succeeded/failed/canceled/rejected
        self.nav = {"state": "idle", "goal": None, "message": "", "distance_remaining": None,
                    "recoveries": None, "started": None, "finished": None}
        self.nav_handle = None
        self.nav_seq = 0
        self.nav_owns_gate = False
        self.nav_stats = None  # 本次导航的统计（成绩单），finish_nav 时汇总
        self.nav_report = None  # 上一次导航的成绩单
        self.nav_log_path = Path.home() / "fishbot_maps" / "nav_runs.jsonl"

        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cmd_pub = None
        self.initialpose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.explore_cli = self.create_client(SetBool, "/autonomy/explore")
        self.gate_cli = self.create_client(SetBool, "/autonomy/enable_motion")
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.gate_get_cli = self.create_client(GetParameters, GATE_NODE + "/get_parameters")
        self.gate_set_cli = self.create_client(SetParameters, GATE_NODE + "/set_parameters")
        self.gate_saved_max_run = None  # 导航期间放宽前的原值；None 表示未放宽
        self.keepout_state_clis = {n: self.create_client(GetState, f"/{n}/get_state") for n in KEEPOUT_NODES}

        self.create_subscription(
            OccupancyGrid, "/map", self.on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        # 代价地图 always_send_full_costmap=true，会周期性全量重发，VOLATILE 即可兼容
        self.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self.on_costmap,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        # BEST_EFFORT 订阅可兼容 RELIABLE / BEST_EFFORT 两种发布者
        self.create_subscription(NavPath, "/plan", self.on_plan,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, "/autonomy/gate_status", self.on_gate, 10)
        # nav2 的 costmap_filter_info_server 以 transient_local 发布，订阅端必须同样 transient_local 才收得到
        self.create_subscription(
            CostmapFilterInfo, "/costmap_filter_info", self.on_filter_info,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(0.05, self.teleop_tick)
        self.create_timer(0.5, self._heartbeat)
        self.create_timer(0.2, self.trail_tick)

    # ------------------------------------------------------------------ 订阅回调
    def _heartbeat(self):
        self.ros_heartbeat = time.monotonic()

    def on_filter_info(self, _msg):
        with self.lock:
            self.keepout_info_time = time.monotonic()

    def on_map(self, msg):
        raw = grid_bytes(msg.data)
        known = len(raw) - raw.count(b"\xff")
        with self.lock:
            self.latest_map = {
                "width": int(msg.info.width),
                "height": int(msg.info.height),
                "resolution": float(msg.info.resolution),
                "origin": [float(msg.info.origin.position.x), float(msg.info.origin.position.y),
                           float(yaw_of(msg.info.origin.orientation))],
            }
            self.latest_map_raw = raw
            self.latest_map_b64 = base64.b64encode(raw).decode("ascii")
            self.latest_map_known = known
            self.map_seq += 1

    def on_costmap(self, msg):
        raw = grid_bytes(msg.data)
        with self.lock:
            # costmap 会周期性全量重发；内容、尺寸、原点都没变时不增加版本号
            geom = (int(msg.info.width), int(msg.info.height), float(msg.info.resolution),
                    float(msg.info.origin.position.x), float(msg.info.origin.position.y))
            if raw == self.latest_cost_raw and self.latest_cost is not None \
                    and geom == getattr(self, "_cost_geom", None):
                return
            self._cost_geom = geom
            self.latest_cost_raw = raw
            self.cost_seq += 1
            self.latest_cost = {
                "has_map": True,
                "width": int(msg.info.width),
                "height": int(msg.info.height),
                "resolution": float(msg.info.resolution),
                "origin": [float(msg.info.origin.position.x), float(msg.info.origin.position.y), 0.0],
                "cells_b64": base64.b64encode(raw).decode("ascii"),
            }

    def on_plan(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        length = sum(math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
                     for i in range(1, len(pts)))
        step = max(1, len(pts) // PLAN_MAX_POINTS)
        thin = pts[::step]
        if pts and thin[-1] != pts[-1]:
            thin.append(pts[-1])
        with self.lock:
            self.plan = [[round(x, 3), round(y, 3)] for x, y in thin]
            self.plan_length = length
            self.plan_time = time.monotonic()
            st = self.nav_stats
            if st is not None and pts:
                st["plans"] += 1
                if st["first_plan_len"] is None:
                    st["first_plan_len"] = length
                    st["first_plan_turn"] = path_turn_deg(pts)
                    st["straight"] = math.hypot(pts[-1][0] - pts[0][0], pts[-1][1] - pts[0][1])

    def on_scan(self, msg):
        with self.lock:
            self.latest_scan = msg
            self.scan_times.append(time.monotonic())

    def on_odom(self, msg):
        with self.lock:
            self.odom_vx = float(msg.twist.twist.linear.x)
            self.odom_wz = float(msg.twist.twist.angular.z)
            self.odom_times.append(time.monotonic())

    def on_gate(self, msg):
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        lost_gate = False
        with self.lock:
            was_enabled = self.gate.get("enabled", False)
            self.gate = {"known": True, "time": time.monotonic(), **d}
            # 我们放行的门控被关闭（超时预算用尽 / 故障 / 他人关闭）→ 取消 Nav2 目标，避免空转
            if (self.nav_owns_gate and was_enabled and not d.get("enabled", False)
                    and self.nav["state"] == "active"):
                lost_gate = True
        if lost_gate:
            why = d.get("fault_reason") or d.get("stop_reason") or "disabled"
            self.get_logger().warning(f"velocity_gate 已关闭（{why}），取消导航目标")
            self.finish_nav("failed", f"门控已关闭，导航中止：{zh_reason(why)}")

    def robot_pose(self):
        try:
            tf = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except TransformException:
            return None
        t = tf.transform
        return {"x": float(t.translation.x), "y": float(t.translation.y), "yaw": yaw_of(t.rotation)}

    def trail_tick(self):
        r = self.robot_pose()
        if r is None:
            return
        with self.lock:
            st = self.nav_stats
            if st is not None and self.nav["state"] in ("sending", "active"):
                if st["last"] is not None:
                    st["travel"] += math.hypot(r["x"] - st["last"][0], r["y"] - st["last"][1])
                st["last"] = (r["x"], r["y"])
                if abs(self.odom_wz) > 0.03 and abs(self.odom_vx) < 0.01:
                    st["spin_s"] += 0.2  # 定时器周期 0.2 s
            if not self.trail or math.hypot(r["x"] - self.trail[-1][0], r["y"] - self.trail[-1][1]) >= 0.04:
                self.trail.append([round(r["x"], 3), round(r["y"], 3)])

    # ------------------------------------------------------------------ 服务工具
    def call_setbool(self, client, data, timeout=3.0):
        """在 HTTP 线程里同步调用 SetBool（执行器在另一个线程 spin）。"""
        if not client.wait_for_service(timeout_sec=1.0):
            return False, "service_unavailable"
        future = client.call_async(SetBool.Request(data=data))
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            return False, "timeout"
        result = future.result()
        return bool(result.success), str(result.message)

    def _wait_future(self, future, timeout=3.0):
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        return future.result() if done.wait(timeout) else None

    def get_gate_max_run(self):
        if not self.gate_get_cli.wait_for_service(timeout_sec=1.0):
            return None
        res = self._wait_future(self.gate_get_cli.call_async(GetParameters.Request(names=["max_run_seconds"])))
        if res is None or not res.values or res.values[0].type != ParameterType.PARAMETER_DOUBLE:
            return None
        return float(res.values[0].double_value)

    def set_gate_max_run(self, seconds, wait=True):
        if not self.gate_set_cli.service_is_ready() and not self.gate_set_cli.wait_for_service(timeout_sec=1.0):
            return False
        param = Parameter(name="max_run_seconds",
                          value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(seconds)))
        future = self.gate_set_cli.call_async(SetParameters.Request(parameters=[param]))
        if not wait:
            return True
        res = self._wait_future(future)
        return bool(res and res.results and res.results[0].successful)

    def restore_gate_max_run(self):
        with self.lock:
            saved, self.gate_saved_max_run = self.gate_saved_max_run, None
        if saved is not None:
            if not self.set_gate_max_run(saved, wait=False):
                self.get_logger().error(f"恢复门控 max_run_seconds={saved} 失败，请手动 ros2 param set")

    def disable_gate_async(self):
        if self.gate_cli.service_is_ready():
            self.gate_cli.call_async(SetBool.Request(data=False))

    def disable_autonomy(self):
        if self.explore_cli.service_is_ready():
            self.explore_cli.call_async(SetBool.Request(data=False))
        self.disable_gate_async()

    # ------------------------------------------------------------------ 遥控
    def ensure_gate_locked(self):
        """同步确认门控已锁死：/autonomy/enable_motion(false) 成功，或 gate_status 新鲜且 enabled=false。"""
        if self.explore_cli.service_is_ready():
            self.explore_cli.call_async(SetBool.Request(data=False))
        ok, msg = self.call_setbool(self.gate_cli, False, timeout=2.0)
        if ok:
            return True, ""
        with self.lock:
            g = dict(self.gate)
        fresh = bool(g.get("known")) and time.monotonic() - g.get("time", 0.0) < 3.0
        if fresh and g.get("enabled", True) is False:
            return True, ""
        return False, f"无法确认自主导航门控已锁死（{zh_reason(msg)}）"

    def set_mode(self, mode):
        mode = "teleop" if mode == "teleop" else "locked"
        msg = ""
        with self.lock:
            nav_active = self.nav["state"] in ("sending", "active")
        if nav_active:
            self.finish_nav("canceled", "切换模式，导航已取消")
            msg = "导航已取消"
        if mode == "teleop":
            with self.lock:
                epoch = self.estop_epoch
            # 阻塞的服务调用必须在 pub_lock 之外做，避免卡住执行器线程里的 teleop_tick
            locked, why = self.ensure_gate_locked()
            if not locked:
                with self.lock:
                    self.mode = "locked"
                    self.cmd_vx = self.cmd_wz = 0.0
                self.release_cmd_pub()
                self.get_logger().warning(f"拒绝进入遥控：{why}")
                return (msg + "；" if msg else "") + f"拒绝进入遥控：{why}"
            with self.pub_lock:
                with self.lock:
                    if self.estop_epoch != epoch:  # 确认期间用户按了急停
                        return (msg + "；" if msg else "") + "期间触发了急停，未进入遥控"
                    self.mode = "teleop"
                    self.cmd_vx = self.cmd_wz = 0.0
                if self.cmd_pub is None:
                    self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
            return msg
        with self.lock:
            self.mode = "locked"
            self.cmd_vx = self.cmd_wz = 0.0
        self.release_cmd_pub()
        return msg

    def release_cmd_pub(self):
        with self.pub_lock:
            if self.cmd_pub is not None:
                for _ in range(3):
                    self.cmd_pub.publish(Twist())
                self.destroy_publisher(self.cmd_pub)
                self.cmd_pub = None

    def set_cmd(self, vx, wz):
        vx = max(-TELEOP_MAX_VX, min(TELEOP_MAX_VX, float(vx)))
        wz = max(-TELEOP_MAX_WZ, min(TELEOP_MAX_WZ, float(wz)))
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return
        with self.lock:
            if self.mode != "teleop":
                return
            self.cmd_vx, self.cmd_wz = vx, wz
            self.last_cmd_time = time.monotonic()

    def teleop_tick(self):
        # publish 与 release_cmd_pub（销毁发布者）互斥，防止对已销毁的发布者 publish
        with self.pub_lock:
            with self.lock:
                if self.mode != "teleop" or self.cmd_pub is None:
                    return
                if time.monotonic() - self.last_cmd_time > TELEOP_WATCHDOG_S:
                    self.cmd_vx = self.cmd_wz = 0.0
                msg = Twist()
                msg.linear.x, msg.angular.z = self.cmd_vx, self.cmd_wz
            self.cmd_pub.publish(msg)

    def estop(self):
        with self.lock:
            self.estop_epoch += 1
            nav_active = self.nav["state"] in ("sending", "active")
        if nav_active:
            self.finish_nav("canceled", "急停：导航已取消")
        with self.lock:
            self.mode = "locked"
            self.cmd_vx = self.cmd_wz = 0.0
        self.disable_autonomy()
        self.release_cmd_pub()

    # ------------------------------------------------------------------ 重定位（AMCL /initialpose）
    def send_initial_pose(self, x, y, yaw=0.0):
        """发布 /initialpose 供 AMCL 重定位；绝不改动门控状态、不发 /cmd_vel、不启用运动。"""
        with self.lock:
            cur_mode = self.mode
            gate_enabled = bool(self.gate.get("enabled", False))
        if cur_mode != "locked" or gate_enabled:
            reasons = []
            if cur_mode != "locked":
                reasons.append(f"当前模式为 {cur_mode}")
            if gate_enabled:
                reasons.append("门控已放行（enabled=True）")
            return False, f"{INITIALPOSE_NOT_LOCKED_PREFIX}（{'，'.join(reasons)}），请先切回锁定模式并确保门控锁死", None
        if x is None or y is None or yaw is None or any(isinstance(v, bool) for v in (x, y, yaw)):
            return False, "初始位姿参数无效（需提供有限数值 x, y, yaw）", None
        try:
            x, y, yaw = float(x), float(y), float(yaw)
        except (TypeError, ValueError):
            return False, "初始位姿参数无效（需提供有限数值 x, y, yaw）", None
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            return False, "初始位姿参数无效（不能为 NaN 或 Inf）", None
        if abs(x) > INITIALPOSE_MAX_ABS_XY or abs(y) > INITIALPOSE_MAX_ABS_XY or abs(yaw) > INITIALPOSE_MAX_ABS_YAW:
            return False, "初始位姿超出合理范围", None
        pub = getattr(self, "initialpose_pub", None)
        if pub is None:
            return False, "/initialpose 发布者未初始化", None

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = 0.0
        msg.pose.pose.orientation.y = 0.0
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = INITIALPOSE_COV_XY
        cov[7] = INITIALPOSE_COV_XY
        cov[35] = INITIALPOSE_COV_YAW
        msg.pose.covariance = cov
        pub.publish(msg)
        self.get_logger().info(f"已发布 /initialpose: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}")
        return True, "", {"x": x, "y": y, "yaw": yaw}

    # ------------------------------------------------------------------ 导航
    def map_cell_value(self, x, y):
        with self.lock:
            m, raw = self.latest_map, self.latest_map_raw
            if m is None:
                return None
            mx = int(math.floor((x - m["origin"][0]) / m["resolution"]))
            my = int(math.floor((y - m["origin"][1]) / m["resolution"]))
            if not (0 <= mx < m["width"] and 0 <= my < m["height"]):
                return None
            v = raw[my * m["width"] + mx]
            return v - 256 if v > 127 else v

    def keepout_ready(self):
        """禁行带在位检查：收到过 /costmap_filter_info，且两个 keepout 节点的生命周期都是 active。"""
        with self.lock:
            received = self.keepout_info_time is not None
        if not received:
            return False, "未收到 /costmap_filter_info"
        for name, cli in self.keepout_state_clis.items():
            if not cli.wait_for_service(timeout_sec=1.0):
                return False, f"{name} 服务不可用"
            res = self._wait_future(cli.call_async(GetState.Request()), timeout=2.0)
            if res is None:
                return False, f"{name} 状态查询超时"
            if res.current_state.id != LifecycleState.PRIMARY_STATE_ACTIVE:
                return False, f"{name} 未激活（{res.current_state.label}）"
        return True, ""

    def send_nav_goal(self, x, y, yaw):
        if not self._nav_goal_lock.acquire(blocking=False):
            self.get_logger().warning("并发导航目标请求被拒绝（429）：已有导航目标正在提交")
            return False, NAV_GOAL_BUSY_MSG
        try:
            x, y, yaw = float(x), float(y), float(yaw)
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                return False, "目标坐标无效"
            cell = self.map_cell_value(x, y)
            if cell is None:
                return False, "目标在地图范围之外"
            if cell < 0:
                return False, "目标在未知区域（灰色），请点在已探明的白色空闲区"
            if cell >= 50:
                return False, "目标落在障碍物上，请换一个白色空闲点"

            kept, why = self.keepout_ready()
            if not kept:
                self.get_logger().warning(f"{KEEPOUT_DENY_MSG}：{why}")
                return False, f"{KEEPOUT_DENY_MSG}（{why}）"

            with self.lock:
                gate_on = self.gate.get("enabled", False)
                owns = self.nav_owns_gate
            if gate_on and not owns:
                return False, "门控已被自主探索等其他程序放行，请先停止探索或按急停后再点选导航"

            # 1) 退出遥控，确保 /cmd_vel 只剩 velocity_gate 一个发布者
            was_teleop = False
            with self.lock:
                if self.mode == "teleop":
                    self.mode = "locked"
                    self.cmd_vx = self.cmd_wz = 0.0
                    was_teleop = True
            if was_teleop:
                self.release_cmd_pub()
                time.sleep(0.3)  # 等 DDS 注销发布者，否则门控会报 other cmd_vel publishers

            if not self.nav_client.wait_for_server(timeout_sec=1.5):
                return False, "找不到 Nav2 /navigate_to_pose（请先在 VM 启动 exploration.launch.py）"

            # 2) 申请门控放行（已由本上位机放行时直接换目标，Nav2 会自动抢占旧目标）
            if not owns:
                # 以“到达目标”为结束条件：放行前把门控时限放宽为兜底值，结束时恢复
                prev = self.get_gate_max_run()
                if prev is None:
                    return False, "读不到门控 max_run_seconds，未放行（门控节点未启动？）"
                if prev < NAV_GATE_BACKSTOP_S:
                    if not self.set_gate_max_run(NAV_GATE_BACKSTOP_S):
                        return False, "无法放宽门控时限，未放行"
                    with self.lock:
                        self.gate_saved_max_run = prev
                ok, msg = self.call_setbool(self.gate_cli, True)
                if not ok:
                    self.restore_gate_max_run()
                    return False, "门控拒绝放行：" + zh_reason(msg)
                with self.lock:
                    self.nav_owns_gate = True

            planner = self.planner_name()  # HTTP 线程里同步读，避免在执行器回调里阻塞

            # 3) 下发 NavigateToPose
            goal = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z = math.sin(yaw / 2.0)
            pose.pose.orientation.w = math.cos(yaw / 2.0)
            goal.pose = pose

            with self.lock:
                self.nav_seq += 1
                seq = self.nav_seq
                self.mode = "nav"
                self.nav = {"state": "sending", "goal": {"x": x, "y": y, "yaw": yaw}, "message": "",
                            "distance_remaining": None, "recoveries": 0,
                            "started": time.monotonic(), "finished": None, "report": None}
                self.plan = []
                self.plan_length = 0.0
                self.nav_stats = {"start": self.robot_pose(), "first_plan_len": None, "first_plan_turn": None,
                                  "straight": None, "plans": 0, "travel": 0.0, "spin_s": 0.0, "last": None,
                                  "planner": planner}

            accepted = threading.Event()
            holder = {}

            def on_sent(future):
                try:
                    holder["handle"] = future.result()
                except Exception as exc:  # noqa: BLE001
                    holder["error"] = exc
                    self.get_logger().error(f"发送导航目标回调异常：{exc!r}")
                finally:
                    accepted.set()

            send_future = self.nav_client.send_goal_async(
                goal, feedback_callback=lambda fb, s=seq: self.on_nav_feedback(s, fb))
            send_future.add_done_callback(on_sent)
            if not accepted.wait(3.0) or holder.get("handle") is None or not holder["handle"].accepted:
                if "error" in holder:
                    err_msg = f"发送导航目标失败：{holder['error']}"
                    self.finish_nav("failed", err_msg, seq=seq)
                    return False, err_msg
                self.finish_nav("rejected", "Nav2 拒绝了该目标（bt_navigator 未激活？）", seq=seq)
                return False, "Nav2 拒绝了该目标"
            handle = holder["handle"]
            with self.lock:
                if seq != self.nav_seq:  # 期间被急停/取消
                    handle.cancel_goal_async()
                    return False, "目标已被取消"
                self.nav_handle = handle
                self.nav["state"] = "active"
                self.nav["message"] = "Nav2 已接受目标，正在规划并跟随路径"
            handle.get_result_async().add_done_callback(lambda f, s=seq: self.on_nav_result(s, f))
            return True, ""
        finally:
            self._nav_goal_lock.release()

    def on_nav_feedback(self, seq, feedback_msg):
        fb = feedback_msg.feedback
        with self.lock:
            if seq != self.nav_seq or self.nav["state"] not in ("sending", "active"):
                return
            self.nav["distance_remaining"] = float(fb.distance_remaining)
            self.nav["recoveries"] = int(fb.number_of_recoveries)

    def on_nav_result(self, seq, future):
        status = future.result().status
        with self.lock:
            if seq != self.nav_seq:  # 旧目标被新目标抢占，忽略
                return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.finish_nav("succeeded", "已到达目标点，门控已重新锁死", seq=seq, cancel=False)
        elif status == GoalStatus.STATUS_CANCELED:
            self.finish_nav("canceled", "导航被取消，门控已重新锁死", seq=seq, cancel=False)
        else:
            reason = ""
            with self.lock:
                if self.gate.get("stop_reason"):
                    reason = "；最近门控原因：" + zh_reason(self.gate["stop_reason"])
            self.finish_nav("failed", f"Nav2 导航失败（状态码 {status}，可能无可行路径或进度超时）{reason}",
                            seq=seq, cancel=False)

    def finish_nav(self, state, message, seq=None, cancel=True):
        """统一收尾：取消目标、锁死门控、回到 locked 模式。"""
        with self.lock:
            if seq is not None and seq != self.nav_seq:
                return
            self.nav_seq += 1  # 让在途回调全部失效
            handle, self.nav_handle = self.nav_handle, None
            owns, self.nav_owns_gate = self.nav_owns_gate, False
            self.nav["state"] = state
            self.nav["message"] = message
            self.nav["finished"] = time.monotonic()
            if self.mode == "nav":
                self.mode = "locked"
            st, self.nav_stats = self.nav_stats, None
            goal = self.nav.get("goal")
            started = self.nav.get("started")
        # 安全动作优先：先取消目标、锁死门控、恢复时限，成绩单放最后且绝不允许抛出
        if cancel and handle is not None:
            handle.cancel_goal_async()
        if owns:
            self.disable_gate_async()
        self.restore_gate_max_run()
        try:
            report = self.make_nav_report(state, st, goal, started)
        except Exception as e:  # noqa: BLE001 统计失败不影响导航收尾
            self.get_logger().warning(f"生成导航成绩单失败：{e!r}")
            report = None
        if report is not None:
            with self.lock:
                self.nav_report = report
                self.nav["report"] = report
                self.nav["message"] = message + "｜" + report["text"]

    def make_nav_report(self, state, st, goal, started):
        """导航成绩单：到达误差、用时、规划路径长度/弯折度、实际行驶、原地转向用时。"""
        if st is None or goal is None:
            return None
        end = self.robot_pose()
        rep = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "state": state,
               "planner": st.get("planner"), "goal": goal, "start": st["start"], "end": end,
               "elapsed_s": round(time.monotonic() - started, 1) if started else None,
               "plan_len_m": None if st["first_plan_len"] is None else round(st["first_plan_len"], 3),
               "straight_m": None if st["straight"] is None else round(st["straight"], 3),
               "plan_turn_deg": None if st["first_plan_turn"] is None else round(st["first_plan_turn"], 1),
               "replans": st["plans"], "travel_m": round(st["travel"], 3), "spin_s": round(st["spin_s"], 1)}
        if end is not None:
            rep["error_m"] = round(math.hypot(goal["x"] - end["x"], goal["y"] - end["y"]), 3)
        parts = []
        if rep.get("error_m") is not None:
            parts.append(f"到达误差 {rep['error_m'] * 100:.1f} cm")
        if rep["elapsed_s"] is not None:
            parts.append(f"用时 {rep['elapsed_s']:.0f} s")
        if rep["plan_len_m"] is not None:
            parts.append(f"规划路径 {rep['plan_len_m']:.2f} m（直线 {rep['straight_m']:.2f} m，弯折 {rep['plan_turn_deg']:.0f}°）")
        parts.append(f"实际行驶 {rep['travel_m']:.2f} m，原地转向 {rep['spin_s']:.0f} s")
        rep["text"] = "，".join(parts)
        try:
            self.nav_log_path.parent.mkdir(parents=True, exist_ok=True)
            with open(self.nav_log_path, "a", encoding="utf-8") as f:
                f.write(json.dumps(rep, ensure_ascii=False) + "\n")
        except OSError as e:
            self.get_logger().warning(f"写导航成绩单失败：{e}")
        return rep

    def planner_name(self):
        """从规划器参数读插件名（缓存），用于成绩单标注优化前/后。只能在 HTTP 线程调用。"""
        if getattr(self, "_planner_name", None):
            return self._planner_name
        cli = getattr(self, "_planner_get_cli", None)
        if cli is None:
            cli = self._planner_get_cli = self.create_client(GetParameters, "/planner_server/get_parameters")
        if not cli.wait_for_service(timeout_sec=0.5):
            return None
        fut = cli.call_async(GetParameters.Request(names=["GridBased.plugin"]))
        done = threading.Event()
        fut.add_done_callback(lambda _f: done.set())
        if done.wait(1.0) and fut.result() is not None and fut.result().values:
            self._planner_name = fut.result().values[0].string_value
        return getattr(self, "_planner_name", None)

    def cancel_nav(self):
        with self.lock:
            nav_active = self.nav["state"] in ("sending", "active")
        if nav_active:
            self.finish_nav("canceled", "已手动取消导航，门控已重新锁死")
        return True

    # ------------------------------------------------------------------ HTTP 载荷
    def get_map_payload(self, since=None, boot=None):
        with self.lock:
            if self.latest_map is None:
                return {"has_map": False, "boot_id": self.boot_id}
            if since is not None and since == self.map_seq and boot == self.boot_id:
                return {"has_map": True, "unchanged": True, "seq": self.map_seq, "boot_id": self.boot_id}
            return {"has_map": True, "seq": self.map_seq, "boot_id": self.boot_id, **self.latest_map,
                    "known_cells": self.latest_map_known, "cells_b64": self.latest_map_b64}

    def get_cost_payload(self, since=None, boot=None):
        with self.lock:
            if self.latest_cost is None:
                return {"has_map": False, "boot_id": self.boot_id}
            if since is not None and since == self.cost_seq and boot == self.boot_id:
                return {"has_map": True, "unchanged": True, "seq": self.cost_seq, "boot_id": self.boot_id}
            return {**self.latest_cost, "seq": self.cost_seq, "boot_id": self.boot_id}

    def scan_world_cached(self, scan, lx, ly, lyaw):
        """同一帧 scan（同一对象）且激光 TF 未变时只算一次，多个网页标签共用。"""
        key = (lx, ly, lyaw)
        with self._scan_cache_lock:
            c = self._scan_cache
            if c is not None and c[0] is scan and c[1] == key:
                return c[2]
        pts = compute_scan_world(scan, lx, ly, lyaw)
        with self._scan_cache_lock:
            self._scan_cache = (scan, key, pts)  # 持有 scan 引用，保证 `is` 比较不会因 id 复用误判
        return pts

    def get_live_payload(self):
        now = time.monotonic()
        robot = self.robot_pose()
        scan_world = []
        with self.lock:
            scan = self.latest_scan
        if robot is not None and scan is not None:
            try:
                tf = self.buffer.lookup_transform("map", scan.header.frame_id, rclpy.time.Time())
                lyaw = yaw_of(tf.transform.rotation)
                lx, ly = float(tf.transform.translation.x), float(tf.transform.translation.y)
                scan_world = self.scan_world_cached(scan, lx, ly, lyaw)
            except TransformException:
                pass

        def hz(times):
            if len(times) < 2 or now - times[-1] > 1.5:
                return 0.0
            recent = [t for t in times if now - t <= 3.0]
            if len(recent) < 2:
                return 0.0
            return (len(recent) - 1) / max(0.1, recent[-1] - recent[0])

        with self.lock:
            nav = dict(self.nav)
            end = nav["finished"] or now
            nav["elapsed"] = (end - nav["started"]) if nav["started"] else None
            nav.pop("started", None)
            nav.pop("finished", None)
            gate = dict(self.gate)
            if gate.get("known") and now - gate.get("time", 0) > 3.0:
                gate = {"known": False, "enabled": False, "stop_reason": "门控状态超时（velocity_gate 未运行？）"}
            gate.pop("time", None)
            # 导航结束 10 s 后不再显示旧路径
            plan_fresh = nav["state"] in ("sending", "active") or now - self.plan_time < 10.0
            return {
                "mode": self.mode,
                "ros_alive": now - self.ros_heartbeat < ROS_ALIVE_MAX_AGE_S,
                "robot": robot,
                "scan_world": scan_world,
                "odom_hz": hz(self.odom_times),
                "scan_hz": hz(self.scan_times),
                "odom_vx": self.odom_vx,
                "odom_wz": self.odom_wz,
                "gate": gate,
                "gate_enabled": bool(gate.get("enabled", False)),
                "nav": nav,
                "plan": self.plan if plan_fresh else [],
                "plan_length": self.plan_length if plan_fresh else 0.0,
                "trail": list(self.trail),
            }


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


def path_turn_deg(pts, step=0.10):
    """路径弯折度：按 step 米重采样后，相邻线段航向变化绝对值之和（度）。
    楼梯状折线数值大，顺滑路径数值小；直线约为 0。"""
    if len(pts) < 2:
        return 0.0
    res = [pts[0]]
    acc = 0.0
    for a, b in zip(pts, pts[1:]):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if acc >= step:
            res.append(b)
            acc = 0.0
    if res[-1] != pts[-1]:
        res.append(pts[-1])
    total = 0.0
    prev = None
    for a, b in zip(res, res[1:]):
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        if prev is not None:
            total += abs((h - prev + math.pi) % (2 * math.pi) - math.pi)
        prev = h
    return math.degrees(total)


def make_handler(node, token):
    class Handler(BaseHTTPRequestHandler):
        # HTTP/1.1 长连接：所有响应（含 send_error）都带 Content-Length。
        # timeout 同时是读请求体超时和 keep-alive 空闲超时（空闲连接最多挂 5 s；现有单测要求 <= 5 s）。
        protocol_version = "HTTP/1.1"
        timeout = BODY_READ_TIMEOUT_S

        def log_message(self, format, *args):
            return

        def send_json(self, obj, status=HTTPStatus.OK):
            body = json.dumps(obj, ensure_ascii=False, separators=(",", ":")).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            if int(status) >= 400:
                # 出错时请求体可能没读完，复用连接会把残留字节当成下一个请求：直接关连接
                self.send_header("Connection", "close")
                self.close_connection = True
            self.end_headers()
            self.wfile.write(body)

        def authorized(self):
            return token_ok(self.headers.get(TOKEN_HEADER, ""), token)

        def read_json(self):
            length = self._body_len
            raw = self.rfile.read(length) if length > 0 else b"{}"
            data = json.loads(raw.decode("utf-8") or "{}")
            if not isinstance(data, dict):
                raise ValueError("请求体必须是 JSON 对象")
            return data

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path
            if path == "/":
                # 页面本身不含敏感数据，无口令也返回（页面里提示用带口令的链接）
                body = HTML_PAGE.encode("utf-8")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
                return
            if path.startswith("/api/") and not self.authorized():
                self.send_json({"ok": False, "error": "forbidden：口令缺失或无效"}, HTTPStatus.FORBIDDEN)
                return
            since = None
            boot = None
            try:
                qs = parse_qs(parsed.query)
                boot = qs.get("boot", [None])[0]
                if "since" in qs:
                    since = int(qs["since"][0])
            except (ValueError, IndexError):
                since = None
            if path == "/api/map":
                self.send_json(node.get_map_payload(since, boot))
            elif path == "/api/costmap":
                self.send_json(node.get_cost_payload(since, boot))
            elif path == "/api/live":
                self.send_json(node.get_live_payload())
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            # 1) 口令  2) Content-Type（挡掉 no-cors text/plain 简单请求）  3) 长度上限
            if not self.authorized():
                self.send_json({"ok": False, "error": "forbidden：口令缺失或无效"}, HTTPStatus.FORBIDDEN)
                return
            ctype = (self.headers.get("Content-Type") or "").strip().lower()
            if not ctype.startswith("application/json"):
                self.send_json({"ok": False, "error": "Content-Type 必须是 application/json"},
                               HTTPStatus.UNSUPPORTED_MEDIA_TYPE)
                return
            length_hdr = self.headers.get("Content-Length")
            if length_hdr is None:
                self.send_json({"ok": False, "error": "缺少 Content-Length"}, HTTPStatus.LENGTH_REQUIRED)
                return
            try:
                self._body_len = int(length_hdr)
            except ValueError:
                self.send_json({"ok": False, "error": "Content-Length 无效"}, HTTPStatus.BAD_REQUEST)
                return
            if self._body_len < 0:
                self.send_json({"ok": False, "error": "Content-Length 无效"}, HTTPStatus.BAD_REQUEST)
                return
            if self._body_len > MAX_BODY_BYTES:
                self.send_json({"ok": False, "error": f"请求体超过 {MAX_BODY_BYTES} 字节"},
                               HTTPStatus.REQUEST_ENTITY_TOO_LARGE)
                return
            try:
                if self.path == "/api/mode":
                    d = self.read_json()
                    requested = "teleop" if d.get("mode") == "teleop" else "locked"
                    message = node.set_mode(d.get("mode", "locked"))
                    lock = getattr(node, "lock", None)
                    if hasattr(lock, "__enter__"):
                        with lock:
                            cur_mode = node.mode
                    else:
                        cur_mode = node.mode
                    self.send_json({"mode": cur_mode, "message": message, "ok": cur_mode == requested})
                elif self.path == "/api/cmd":
                    d = self.read_json()
                    node.set_cmd(d.get("vx", 0.0), d.get("wz", 0.0))
                    self.send_json({"ok": True})
                elif self.path == "/api/estop":
                    self.read_json()
                    node.estop()
                    self.send_json({"ok": True, "mode": "locked"})
                elif self.path == "/api/nav_goal":
                    d = self.read_json()
                    ok, err = node.send_nav_goal(d.get("x"), d.get("y"), d.get("yaw", 0.0))
                    status = HTTPStatus.TOO_MANY_REQUESTS if (not ok and err == NAV_GOAL_BUSY_MSG) else HTTPStatus.OK
                    self.send_json({"ok": ok, "error": err}, status)
                elif self.path == "/api/initialpose":
                    d = self.read_json()
                    ok, err, pose = node.send_initial_pose(d.get("x"), d.get("y"), d.get("yaw", 0.0))
                    if ok:
                        self.send_json({"ok": True, "pose": pose})
                    else:
                        status = (HTTPStatus.CONFLICT
                                  if err.startswith(INITIALPOSE_NOT_LOCKED_PREFIX)
                                  else HTTPStatus.BAD_REQUEST)
                        self.send_json({"ok": False, "error": err}, status)
                elif self.path == "/api/nav_cancel":
                    self.read_json()
                    node.cancel_nav()
                    self.send_json({"ok": True})
                elif self.path == "/api/clear_trail":
                    self.read_json()
                    with node.lock:
                        node.trail.clear()
                    self.send_json({"ok": True})
                elif self.path == "/api/save_map":
                    self.read_json()
                    maps_dir = Path.home() / "fishbot_maps"
                    maps_dir.mkdir(parents=True, exist_ok=True)
                    target = str(maps_dir / time.strftime("room_%Y%m%d_%H%M%S"))
                    cmd = (
                        "source /opt/ros/lyrical/setup.bash && export ROS_DOMAIN_ID=0 && "
                        f"/opt/ros/lyrical/lib/nav2_map_server/map_saver_cli -f '{target}' "
                        "--ros-args -p save_map_timeout:=10.0"
                    )
                    proc = subprocess.run(["bash", "-c", cmd], capture_output=True, text=True, timeout=15)
                    if proc.returncode == 0:
                        self.send_json({"ok": True, "path": target + ".yaml"})
                    else:
                        self.send_json({"ok": False, "error": proc.stderr[-200:] or "save failed"})
                else:
                    self.send_error(HTTPStatus.NOT_FOUND)
            except socket.timeout:
                self.send_json({"ok": False, "error": "读取请求体超时"}, HTTPStatus.REQUEST_TIMEOUT)
            except Exception as exc:  # noqa: BLE001 - 给前端返回可读错误
                self.send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)

    return Handler


def main():
    # 不让 rclpy 接管 Ctrl+C：否则 ROS 通信先被关掉、HTTP 服务却还活着（僵尸进程占 8080）。
    # 交给下面的 KeyboardInterrupt 处理，走 estop() 后再统一退出。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = FishbotWebConsole()
    token = load_console_token()
    executor = make_executor()
    executor.add_node(node)
    stop_event = threading.Event()
    threading.Thread(target=supervised_spin, args=(executor, node.get_logger(), stop_event),
                     daemon=True, name="ros_spin").start()
    threading.Thread(target=heartbeat_watchdog, args=(node, node.get_logger(), stop_event),
                     daemon=True, name="ros_heartbeat_watchdog").start()
    threading.Thread(target=reset_gate_max_run_on_startup, args=(node,), daemon=True,
                     name="gate_max_run_reset").start()

    def on_term(*_):
        raise KeyboardInterrupt  # kill/systemd 停止时同样走 estop 收尾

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
