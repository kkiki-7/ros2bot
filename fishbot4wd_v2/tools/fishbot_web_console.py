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
import json
import math
import signal
import socket
import subprocess
import sys
import threading
import time
from collections import deque
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TOOLS_DIR)

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rclpy.action import ActionClient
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

from web_console import geometry
from web_console.config import *  # noqa: F401,F403
from web_console.geometry import compute_scan_world, grid_bytes, path_turn_deg, yaw_of  # noqa: F401
from web_console.runtime import (guess_host, heartbeat_watchdog, make_executor,  # noqa: F401
                                 reset_gate_max_run_on_startup, supervised_spin)
from web_console.security import load_console_token, token_ok  # noqa: F401

HTML_PAGE = (Path(__file__).resolve().parent / "web_console" / "static" / "index.html").read_text(encoding="utf-8")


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
        pts = geometry.compute_scan_world(scan, lx, ly, lyaw)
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
