"""Select frontier goals; require an explicit service call before navigation."""
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException

from .executor_select import make_executor, spin_node
from .frontiers import find_frontiers
from .recovery import ObstaclePersistence, prefer_other_direction


def _add_blacklist_entry(node, x, y, now=None):
    """记录黑名单目标点及其写入时间戳，兼容仅含 blacklist 的测试替身对象。"""
    node.blacklist.append((x, y))
    if hasattr(node, "blacklist_times"):
        node.blacklist_times.append(time.monotonic() if now is None else now)


def _count_known_cells(grid):
    """使用 numpy 快速统计地图已知格数（>= 0），避免在树莓派上慢速 Python 循环。"""
    if grid is None:
        return 0
    data = getattr(grid, "data", None)
    if data is None or len(data) == 0:
        return 0
    return int(np.count_nonzero(np.asarray(data) >= 0))


def _prune_blacklist_entries(node, now):
    """移除超过 TTL 的黑名单记录，避免临时被遮挡的前沿永久失效。"""
    times = getattr(node, "blacklist_times", None)
    if times is None or len(times) != len(node.blacklist):
        return
    ttl = getattr(node, "blacklist_ttl_seconds", 600.0)
    kept_points = []
    kept_times = []
    for point, ts in zip(node.blacklist, times):
        if now - ts < ttl:
            kept_points.append(point)
            kept_times.append(ts)
    node.blacklist = kept_points
    node.blacklist_times = kept_times


class FrontierExplorer(Node):
    def __init__(self):
        super().__init__("fishbot_frontier_explorer")
        self.declare_parameter("max_run_seconds", 20.0)
        self.declare_parameter("goal_timeout_seconds", 45.0)
        # 2026-12-10 长方形电子围栏：只在围栏内选前沿目标（默认关闭，由守护按起点位姿设置）
        self.declare_parameter("fence_enabled", False)
        for key in ("x", "y", "yaw", "forward", "back", "left", "right"):
            self.declare_parameter("fence_" + key, 0.0)
        # 2026-12-11 空旷模式：>0 时只往离障碍至少这么远的开阔区域探索（m），0 关闭；运行时可 ros2 param set
        self.declare_parameter("open_space_clearance", 0.0)
        fixed = ParameterDescriptor(read_only=True)
        self.declare_parameter("obstacle_retry_seconds", 3.0, fixed)
        self.declare_parameter("max_recovery_attempts", 8, fixed)
        self.obstacle_retry_seconds = self.get_parameter("obstacle_retry_seconds").value
        self.max_recovery_attempts = self.get_parameter("max_recovery_attempts").value
        if not (1.0 <= self.obstacle_retry_seconds <= 10.0 and 0 <= self.max_recovery_attempts <= 20):
            raise ValueError("retry delay must be 1..10 s; recovery attempts must be 0..20 consecutive")
        self.enabled = False
        self.grid = None
        self.map_time = 0
        self.started = 0
        self.goal_started = 0
        self.goal_handle = None
        self.cancel_pending = False
        self.cancel_started = 0.0
        self.pending = False
        self.start_pending = False
        self.blacklist = []
        self.blacklist_times = []
        self.blacklist_ttl_seconds = 600.0
        self.blacklist_radius = 0.75
        self.min_goal_map_gain = 30
        self.goal_start_known_cells = None
        self.stuck_timeout_seconds = 15.0
        self.stuck_radius_m = 0.20
        self.stuck_ref_pose = None
        self.stuck_ref_time = 0.0
        self.max_empty_frontier_retries = 3
        self.empty_frontier_retry_delay = 2.0
        self.progress_reset_distance = 0.30
        self.last_progress_pose = None
        self.empty_frontier_retries = 0
        self.empty_retry_until = 0.0
        self.current_goal = None
        self.candidates = []
        self.frontier_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="frontier-search")
        self.selection_future = None
        self.selection_started = 0.0
        self.obstacle = ObstaclePersistence()
        self.gate_status = None
        self.gate_status_time = 0.0
        self.awaiting_gate_enabled = False
        self.recovery_stage = ""
        self.recovery_started = 0.0
        self.recovery_held_at = 0.0
        self.recovery_attempts = 0
        self.recovery_reason = ""
        self.recovery_generation = 0
        self.recovery_escaped = False
        self.recovery_escape_seen = False
        self.recovery_trigger_stop_reason = ""
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.action = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.gate = self.create_client(SetBool, "/autonomy/enable_motion")
        self.hold = self.create_client(SetBool, "/autonomy/hold_motion")
        self.escape = self.create_client(SetBool, "/autonomy/escape_motion")
        self.status_pub = self.create_publisher(String, "/autonomy/exploration_status", 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(SetBool, "/autonomy/explore", self.on_enable)
        self.create_subscription(String, "/autonomy/gate_status", self.on_gate_status, 10)
        self.create_timer(0.5, self.tick)

    def on_map(self, message):
        self.grid = message
        self.map_time = time.monotonic()

    def on_gate_status(self, message):
        try:
            status = json.loads(message.data)
            if (not isinstance(status, dict) or type(status.get("enabled")) is not bool
                    or not isinstance(status.get("stop_reason"), str)
                    or not isinstance(status.get("health_reason"), str)):
                raise ValueError("invalid gate status")
        except (TypeError, ValueError):
            self.obstacle.reset()
            return
        self.gate_status = status
        self.gate_status_time = time.monotonic()
        self.obstacle.update(self.gate_status_time, status)
        if self.enabled and not self.awaiting_gate_enabled and status.get("fault_reason"):
            self.stop(status["fault_reason"])

    def report(self, state, **kwargs):
        self.status_pub.publish(String(data=json.dumps({"state": state, "enabled": self.enabled,
                                                       "candidate_count": len(self.candidates),
                                                       "recovery_stage": self.recovery_stage,
                                                       "recovery_attempts": self.recovery_attempts,
                                                       "recovery_reason": self.recovery_reason, **kwargs})))

    def stop(self, reason):
        self.enabled = self.start_pending = False
        self.recovery_stage = ""
        self.recovery_escaped = False
        self.recovery_escape_seen = False
        self.recovery_generation += 1
        self.stuck_ref_pose = None
        self.stuck_ref_time = 0.0
        self.goal_start_known_cells = None
        self.obstacle.reset()
        if self.selection_future is not None:
            self.selection_future.cancel()
            self.selection_future = None
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
        if self.gate.service_is_ready():
            self.gate.call_async(SetBool.Request(data=False))
        self.report(reason)

    def on_enable(self, request, response):
        if not request.data:
            self.stop("stopped_by_user")
            response.success, response.message = True, "stopping exploration and motion"
            return response
        if self.enabled or self.start_pending or self.pending or self.goal_handle is not None:
            response.success, response.message = False, "already running or previous goal still cancelling"
            return response
        if self.grid is None or time.monotonic()-self.map_time > 5:
            response.success, response.message = False, "no fresh map"
            return response
        if (not self.action.server_is_ready() or not self.gate.service_is_ready()
                or not self.hold.service_is_ready()):
            response.success, response.message = False, "navigation, motion gate or recovery hold unavailable"
            return response
        if self.gate_status is None or time.monotonic()-self.gate_status_time > 2.5:
            response.success, response.message = False, "no fresh motion gate status"
            return response
        self.recovery_attempts = 0
        self.recovery_stage = self.recovery_reason = ""
        self.last_progress_pose = None
        self.empty_frontier_retries = 0
        self.empty_retry_until = 0.0
        self.stuck_ref_pose = None
        self.stuck_ref_time = 0.0
        self.goal_start_known_cells = None
        _prune_blacklist_entries(self, time.monotonic())
        self.obstacle.reset()
        self.start_pending = True
        future = self.gate.call_async(SetBool.Request(data=True))
        future.add_done_callback(self.gate_enabled)
        response.success, response.message = True, "start requested; check /autonomy/exploration_status"
        return response

    def gate_enabled(self, future):
        try:
            result = future.result()
            if self.start_pending and result.success:
                self.enabled = True
                self.started = time.monotonic()
                self.awaiting_gate_enabled = True
                self.report("started")
            else:
                self.stop("motion_gate_refused_start")
        except Exception as exc:
            self.stop("motion_gate_error")
            self.get_logger().error(str(exc))
        finally:
            self.start_pending = False

    def pose(self):
        tf = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
        return tf.transform.translation.x, tf.transform.translation.y

    def open_clearance(self):
        """空旷模式离障阈值（m）；非法值（负数/过大）按 0 关闭处理。"""
        v = float(self.get_parameter("open_space_clearance").value)
        return v if 0.0 < v <= 1.5 else 0.0

    def fence(self):
        """长方形电子围栏（map 系，运行时可 ros2 param set）；fence_enabled=false 时返回 None。"""
        p = lambda name: self.get_parameter(name).value
        if not p("fence_enabled"):
            return None
        return tuple(float(p("fence_" + k)) for k in ("x", "y", "yaw", "forward", "back", "left", "right"))

    def robot_yaw(self):
        """当前车头朝向（map 系）；取不到时返回 None，前沿评分退回旧的纯距离模式。"""
        try:
            q = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform.rotation
        except Exception:
            return None
        return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))

    def begin_recovery(self, reason):
        if not self.enabled or self.recovery_stage:
            return
        if self.recovery_attempts >= self.max_recovery_attempts:
            self.stop("recovery_attempts_exhausted")
            return
        if not self.hold.service_is_ready():
            self.stop("recovery_hold_unavailable")
            return
        self.recovery_attempts += 1
        self.recovery_generation += 1
        generation = self.recovery_generation
        self.recovery_reason = reason
        self.recovery_escaped = False
        self.recovery_escape_seen = False
        gate_status = getattr(self, "gate_status", None)
        self.recovery_trigger_stop_reason = gate_status.get("stop_reason", "") if isinstance(gate_status, dict) else ""
        self.recovery_stage = "holding"
        self.recovery_started = time.monotonic()
        self.stuck_ref_pose = None
        self.stuck_ref_time = 0.0
        self.obstacle.reset()
        self.hold.call_async(SetBool.Request(data=True)).add_done_callback(
            lambda future: self.recovery_held(future, generation))
        self.report("recovery_holding")

    def recovery_held(self, future, generation):
        if (not self.enabled or self.recovery_stage != "holding"
                or generation != self.recovery_generation):
            return
        try:
            if not future.result().success:
                self.stop("recovery_hold_refused")
                return
        except Exception as exc:
            self.get_logger().error(str(exc))
            self.stop("recovery_hold_error")
            return
        self.recovery_held_at = time.monotonic()
        if self.goal_handle is None:
            self.recovery_stage = "selecting"
        else:
            self.recovery_stage = "cancelling"
            self.cancel_pending = True
            self.cancel_started = time.monotonic()
            self.goal_handle.cancel_goal_async()
            self.report("recovery_cancelling")

    def recovery_released(self, future, generation):
        if (not self.enabled or self.recovery_stage != "releasing"
                or generation != self.recovery_generation):
            return
        try:
            if not future.result().success:
                self.stop("recovery_release_refused")
                return
        except Exception as exc:
            self.get_logger().error(str(exc))
            self.stop("recovery_release_error")
            return
        self.recovery_stage = ""
        self.send_current_goal()

    def recovery_escape_started(self, future, generation):
        """受控直线脱困服务启动回调；若服务拒绝或异常，平滑降级回常规重选。"""
        if (not self.enabled or self.recovery_stage != "escape_requesting"
                or generation != self.recovery_generation):
            return
        try:
            if future.result().success:
                self.recovery_stage = "escaping"
                self.recovery_started = time.monotonic()
                self.recovery_escape_seen = False
                self.report("recovery_escaping")
                return
        except Exception as exc:
            self.get_logger().warning(f"Escape motion request failed: {exc}")
        self.recovery_escaped = True
        self.recovery_stage = "selecting"
        self.recovery_held_at = time.monotonic()

    def tick(self):
        if self.enabled and time.monotonic()-self.started > self.get_parameter("max_run_seconds").value:
            self.stop("time_budget_finished")
            return
        if self.grid is None or time.monotonic()-self.map_time > 5:
            if self.enabled:
                self.stop("map_stale")
            return
        if not self.enabled:
            self.report("ready_disabled", next_goal=self.candidates[0] if self.candidates else None)
            return
        if self.gate_status is None or time.monotonic()-self.gate_status_time > 2.5:
            self.stop("gate_status_stale")
            return
        if self.awaiting_gate_enabled:
            if self.gate_status["enabled"] and self.gate_status_time >= self.started:
                self.awaiting_gate_enabled = False
            elif time.monotonic()-self.started < 2.5:
                return  # Wait for the first status after the enable acknowledgement.
        if self.gate_status.get("fault_reason"):
            self.stop(self.gate_status["fault_reason"])
            return
        if not self.gate_status["enabled"]:
            self.stop("motion_gate_disabled")
            return
        try:
            position = self.pose()
        except TransformException as exc:
            self.get_logger().warning(f"Stopping exploration: map transform unavailable: {exc}")
            self.stop("map_tf_missing")
            return
        last_pose = getattr(self, "last_progress_pose", None)
        if last_pose is None:
            self.last_progress_pose = position
        elif math.hypot(position[0] - last_pose[0], position[1] - last_pose[1]) >= getattr(self, "progress_reset_distance", 0.30):
            self.last_progress_pose = position
            if self.recovery_attempts > 0:
                self.recovery_attempts = 0
        if self.recovery_stage in ("holding", "releasing"):
            if time.monotonic()-self.recovery_started > 3.0:
                self.stop("recovery_service_timeout")
            return
        if self.recovery_stage == "escape_requesting":
            if time.monotonic()-self.recovery_started > 3.0:
                self.recovery_escaped = True
                self.recovery_stage = "selecting"
                self.recovery_held_at = time.monotonic()
            return
        if self.recovery_stage == "escaping":
            now = time.monotonic()
            escaping_active = bool(self.gate_status.get("escaping", False))
            if escaping_active:
                self.recovery_escape_seen = True
            elapsed = now - self.recovery_started
            if (self.recovery_escape_seen and not escaping_active) or (not self.recovery_escape_seen and elapsed > 1.2) or elapsed > 4.0:
                self.recovery_escaped = True
                self.recovery_stage = "selecting"
                self.recovery_held_at = now
                self.report("recovery_escaped")
            return
        if self.recovery_stage == "cancelling":
            if time.monotonic()-self.cancel_started > 5.0:
                self.stop("goal_cancel_timeout")
            return
        if self.recovery_stage == "selecting":
            need_escape = (
                self.recovery_reason == "stuck_in_place"
                or (self.recovery_reason == "obstacle_persistent"
                    and (getattr(self, "recovery_trigger_stop_reason", "") == "obstacle_in_turn_envelope"
                         or self.recovery_attempts >= 2))
            )
            if need_escape and not getattr(self, "recovery_escaped", True):
                escape_client = getattr(self, "escape", None)
                if escape_client is not None and escape_client.service_is_ready():
                    self.recovery_stage = "escape_requesting"
                    self.recovery_started = time.monotonic()
                    generation = self.recovery_generation
                    escape_client.call_async(SetBool.Request(data=True)).add_done_callback(
                        lambda future: self.recovery_escape_started(future, generation))
                    return
                self.recovery_escaped = True
            if time.monotonic()-self.recovery_held_at < .6:
                return  # Allow fresh zero-velocity odometry to confirm the stop.
        # Frontier selection is needed only between goals. Recomputing it while
        # Nav2 drives blocks this node's TF/action callbacks on larger maps.
        if self.enabled and (self.goal_handle is not None or self.pending):
            if (self.goal_handle is not None and
                    self.obstacle.ready(time.monotonic(), self.obstacle_retry_seconds)):
                self.begin_recovery("obstacle_persistent")
                return
            if self.goal_handle is not None and not self.recovery_stage and not self.cancel_pending:
                now = time.monotonic()
                ref_pose = getattr(self, "stuck_ref_pose", None)
                if ref_pose is None:
                    self.stuck_ref_pose = position
                    self.stuck_ref_time = now
                elif math.hypot(position[0] - ref_pose[0], position[1] - ref_pose[1]) >= getattr(self, "stuck_radius_m", 0.20):
                    self.stuck_ref_pose = position
                    self.stuck_ref_time = now
                elif now - getattr(self, "stuck_ref_time", now) >= getattr(self, "stuck_timeout_seconds", 15.0):
                    if self.current_goal is not None:
                        _add_blacklist_entry(self, self.current_goal["x"], self.current_goal["y"], now=now)
                    _add_blacklist_entry(self, position[0], position[1], now=now)
                    self.stuck_ref_pose = None
                    self.stuck_ref_time = 0.0
                    self.begin_recovery("stuck_in_place")
                    return
            if time.monotonic()-self.goal_started > self.get_parameter("goal_timeout_seconds").value:
                if self.goal_handle is None:
                    self.stop("goal_response_timeout")
                elif not self.cancel_pending:
                    # Wait for the cancelled action's result before choosing
                    # another goal. The overall run timer keeps counting.
                    self.begin_recovery("goal_timeout")
                elif time.monotonic()-self.cancel_started > 5.0:
                    self.stop("goal_cancel_timeout")
            return
        if self.selection_future is not None:
            if not self.selection_future.done():
                if time.monotonic()-self.selection_started > 10.0:
                    self.stop("frontier_search_timeout")
                return
            try:
                self.candidates = self.selection_future.result()
            except Exception as exc:
                self.selection_future = None
                self.get_logger().error(f"Frontier search failed: {exc}")
                self.stop("frontier_search_error")
                return
            self.selection_future = None
        else:
            now = time.monotonic()
            if now < getattr(self, "empty_retry_until", 0.0):
                return
            _prune_blacklist_entries(self, now)
            grid = self.grid
            q = grid.info.origin.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
            self.selection_started = now
            self.selection_future = self.frontier_worker.submit(
                find_frontiers, grid.data, grid.info.width, grid.info.height,
                grid.info.resolution,
                (grid.info.origin.position.x, grid.info.origin.position.y, yaw),
                position, tuple(self.blacklist), getattr(self, "robot_yaw", lambda: None)(),
                getattr(self, "fence", lambda: None)(),
                getattr(self, "open_clearance", lambda: 0.0)(),
                getattr(self, "blacklist_radius", 0.75))
            self.report("selecting_frontiers")
            return
        if not self.candidates:
            retries = getattr(self, "empty_frontier_retries", 0) + 1
            max_retries = getattr(self, "max_empty_frontier_retries", 3)
            if retries <= max_retries:
                self.empty_frontier_retries = retries
                self.blacklist = []
                if hasattr(self, "blacklist_times"):
                    self.blacklist_times = []
                self.empty_retry_until = time.monotonic() + getattr(self, "empty_frontier_retry_delay", 2.0)
                self.report("no_frontiers_retrying", retry=retries)
                return
            self.stop("no_reachable_frontiers")
            return
        self.empty_frontier_retries = 0
        self.empty_retry_until = 0.0
        if self.recovery_stage == "selecting":
            self.candidates = prefer_other_direction(self.candidates, position, self.current_goal)
            self.current_goal = self.candidates[0]
            self.recovery_stage = "releasing"
            self.recovery_started = time.monotonic()
            generation = self.recovery_generation
            self.hold.call_async(SetBool.Request(data=False)).add_done_callback(
                lambda future: self.recovery_released(future, generation))
            self.report("recovery_reselected", goal=self.current_goal)
            return
        self.current_goal = self.candidates[0]

        self.send_current_goal()

    def send_current_goal(self):
        self.obstacle.reset()
        self.stuck_ref_pose = None
        self.stuck_ref_time = 0.0
        grid = getattr(self, "grid", None)
        self.goal_start_known_cells = _count_known_cells(grid) if grid is not None else None
        target = PoseStamped()
        target.header.frame_id = "map"
        target.header.stamp = self.get_clock().now().to_msg()
        target.pose.position.x = self.current_goal["x"]
        target.pose.position.y = self.current_goal["y"]
        target.pose.orientation.z = math.sin(self.current_goal["yaw"]/2)
        target.pose.orientation.w = math.cos(self.current_goal["yaw"]/2)
        self.pending = True
        self.goal_started = time.monotonic()
        self.action.send_goal_async(NavigateToPose.Goal(pose=target)).add_done_callback(self.goal_sent)
        self.report("navigating", goal=self.current_goal)

    def goal_sent(self, future):
        self.pending = False
        try:
            handle = future.result()
        except Exception as exc:
            self.stop("goal_send_error")
            self.get_logger().error(str(exc))
            return
        if not handle.accepted:
            _add_blacklist_entry(self, self.current_goal["x"], self.current_goal["y"])
            self.report("goal_rejected")
            self.begin_recovery("goal_rejected")
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.goal_finished)
        if not self.enabled:
            handle.cancel_goal_async()

    def goal_finished(self, future):
        self.goal_handle = None
        self.cancel_pending = False
        self.stuck_ref_pose = None
        self.stuck_ref_time = 0.0
        try:
            status = future.result().status
        except Exception as exc:
            self.goal_start_known_cells = None
            self.stop("goal_result_error")
            self.get_logger().error(str(exc))
            return
        if self.enabled and self.current_goal is not None:
            goal_point = (self.current_goal["x"], self.current_goal["y"])
            if status != GoalStatus.STATUS_SUCCEEDED or self.recovery_stage:
                if not (self.recovery_reason == "stuck_in_place" and goal_point in self.blacklist):
                    _add_blacklist_entry(self, goal_point[0], goal_point[1])
            else:
                start_known = getattr(self, "goal_start_known_cells", None)
                grid = getattr(self, "grid", None)
                if start_known is not None and grid is not None:
                    gain = _count_known_cells(grid) - start_known
                    if gain < getattr(self, "min_goal_map_gain", 30):
                        _add_blacklist_entry(self, goal_point[0], goal_point[1])
        self.goal_start_known_cells = None
        self.report("goal_finished", result_status=status)
        if self.enabled:
            if not self.recovery_stage and status == GoalStatus.STATUS_SUCCEEDED:
                self.recovery_attempts = 0
            elif self.recovery_stage == "cancelling":
                self.recovery_stage = "selecting"
            elif not self.recovery_stage and status != GoalStatus.STATUS_SUCCEEDED:
                self.begin_recovery("navigation_failed")


def main():
    rclpy.init()
    node = FrontierExplorer()
    executor = make_executor()
    try:
        spin_node(node, executor)
    except KeyboardInterrupt:
        pass
    finally:
        try:  # 信号已关闭 context 时，通知门控/取消目标会抛 RCLError；门控自身会因指令过期停车
            node.stop("node_shutdown")
        except Exception:  # noqa: BLE001
            pass
        node.frontier_worker.shutdown(wait=False)
        deadline = time.monotonic()+0.5
        try:  # 2026-12-15 QA M2：收尾 spin 只为把取消请求发出去，出错也不能跳过清理
            if rclpy.ok():
                executor.add_node(node)
            while time.monotonic()<deadline and rclpy.ok():
                executor.spin_once(timeout_sec=0.05)
        except Exception:  # noqa: BLE001
            pass
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
