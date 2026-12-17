"""FishBot Web 控制台 ROS 2 节点：订阅回调、门控服务、遥控与 HTTP 载荷组装。"""
import base64
import json
import math
import threading
import time
from collections import deque
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener

from web_console import geometry
from web_console.config import (
    GATE_NODE, KEEPOUT_NODES, PLAN_MAX_POINTS, ROS_ALIVE_MAX_AGE_S,
    TELEOP_MAX_VX, TELEOP_MAX_WZ, TELEOP_WATCHDOG_S, TRAIL_MAX_POINTS, zh_reason,
)
from web_console.nav import NavGoalMixin


class FishbotWebConsole(NavGoalMixin, Node):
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
        raw = geometry.grid_bytes(msg.data)
        known = len(raw) - raw.count(b"\xff")
        with self.lock:
            self.latest_map = {
                "width": int(msg.info.width),
                "height": int(msg.info.height),
                "resolution": float(msg.info.resolution),
                "origin": [float(msg.info.origin.position.x), float(msg.info.origin.position.y),
                           float(geometry.yaw_of(msg.info.origin.orientation))],
            }
            self.latest_map_raw = raw
            self.latest_map_b64 = base64.b64encode(raw).decode("ascii")
            self.latest_map_known = known
            self.map_seq += 1

    def on_costmap(self, msg):
        raw = geometry.grid_bytes(msg.data)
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
                    st["first_plan_turn"] = geometry.path_turn_deg(pts)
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
        return {"x": float(t.translation.x), "y": float(t.translation.y), "yaw": geometry.yaw_of(t.rotation)}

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
                lyaw = geometry.yaw_of(tf.transform.rotation)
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
