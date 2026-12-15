"""Default-disabled bridge from Nav2 TwistStamped to firmware Twist."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener, TransformException

from .executor_select import make_executor, spin_node
from .safety import escape_direction, obstacle_reason, rear_obstacle_reason, scan_points
from .recovery import MotionWatchdog


class VelocityGate(Node):
    def __init__(self):
        super().__init__("fishbot_velocity_gate")
        self.declare_parameter("max_run_seconds", 20.0)
        # 启动值即“默认时限”。上位机导航会临时调高；若上位机崩溃没来得及恢复，门控锁死后自动复位。
        self.default_max_run = float(self.get_parameter("max_run_seconds").value)
        self.max_run_raised_since = None
        self.max_run_reset_after = 10.0   # 锁死且时限高于默认值持续多久后复位（给“先调高再放行”留间隙）
        # 运行时监督（1 Hz）：
        #  ① keepout_mask 非空时，禁行带两个节点必须一直在 ROS 图里；消失即锁死并拒绝放行（防台阶跌落）
        #  ② 时限被上位机调高（导航放宽）期间，网页控制台必须在；消失超过 3 s 即锁死并恢复默认时限
        self.declare_parameter("keepout_mask", "")
        self.keepout_required = bool(str(self.get_parameter("keepout_mask").value).strip())
        self.keepout_nodes = ("filter_mask_server", "costmap_filter_info_server")
        self.supervisor_node = "fishbot_web_console"
        self.supervisor_grace = 3.0
        self.supervisor_missing_since = None
        self.keepout_missing_count = 0
        self.keepout_reason = ""
        fixed = ParameterDescriptor(read_only=True)
        self.declare_parameter("max_linear_speed", 0.25, fixed)
        self.declare_parameter("max_angular_speed", 0.25, fixed)
        self.max_linear_speed = self.get_parameter("max_linear_speed").value
        self.max_angular_speed = self.get_parameter("max_angular_speed").value
        if not (0 < self.max_linear_speed <= 0.25 and 0 < self.max_angular_speed <= 0.65):
            raise ValueError("supported limits: 0 < linear <= 0.25 m/s, 0 < angular <= 0.65 rad/s")
        self.enabled = False
        self.paused = False
        self.escaping = False
        self.escape_dir = 0
        self.escape_started = 0.0
        self.escape_start_pose = None
        self.escape_speed = min(0.08, self.max_linear_speed)
        self.escape_max_distance = 0.20
        self.escape_max_seconds = 3.0
        self.hold_started = 0.0
        self.still_since = None
        self.fault_reason = ""
        self.command_after_ns = 0
        self.odom_pose = None
        self.watchdog = MotionWatchdog()
        self.enabled_at = 0.0
        self.scan = None
        self.command = Twist()
        self.command_time = self.scan_time = self.odom_time = 0.0
        self.odom_stamp = None
        self.vx = self.wz = 0.0
        self.last_tick = time.monotonic()
        self.last_status = 0.0
        # 锁死（disabled）后只在前 0.5 s 持续发零速度刹车，之后不再占用 /cmd_vel，
        # 否则会与网页控制台的手动遥控交替发布（实测 41 Hz = 门控 20 Hz 零速 + 遥控 20 Hz），
        # 原地转向被零速冲掉。停发后由运控板固件的指令超时保证停车。
        self.disabled_quiet_after = 0.5
        self.disabled_since = time.monotonic()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status = self.create_publisher(String, "/autonomy/gate_status", 10)
        self.create_subscription(TwistStamped, "/autonomy/cmd_vel_raw", self.on_command, 1)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_service(SetBool, "/autonomy/enable_motion", self.on_enable)
        self.create_service(SetBool, "/autonomy/hold_motion", self.on_hold)
        self.create_service(SetBool, "/autonomy/escape_motion", self.on_escape)
        self.create_timer(0.05, self.tick)
        self.create_timer(1.0, self.supervise)

    def on_command(self, message):
        if self.paused or rclpy.time.Time.from_msg(message.header.stamp).nanoseconds <= self.command_after_ns:
            return
        age = (self.get_clock().now().nanoseconds -
               rclpy.time.Time.from_msg(message.header.stamp).nanoseconds) / 1e9
        cmd = message.twist
        if not (-0.1 <= age <= 0.3) or not all(math.isfinite(v) for v in
                                                              (cmd.linear.x, cmd.linear.y, cmd.angular.z)):
            self.command_time = 0
            return
        self.command = cmd
        self.command_time = time.monotonic()

    def on_scan(self, message):
        self.scan = message
        self.scan_time = time.monotonic()

    def on_odom(self, message):
        self.odom_time = time.monotonic()
        self.odom_stamp = message.header.stamp
        p, q = message.pose.pose.position, message.pose.pose.orientation
        vx, wz = message.twist.twist.linear.x, message.twist.twist.angular.z
        values = (p.x, p.y, q.x, q.y, q.z, q.w, vx, wz)
        self.odom_pose = ((p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y),
                                             1-2*(q.y*q.y+q.z*q.z)))
                          if all(math.isfinite(v) for v in values) else None)
        if self.paused and self.odom_pose is not None and abs(vx) < .01 and abs(wz) < .03:
            if self.still_since is None:
                self.still_since = self.odom_time
        else:
            self.still_since = None

    def health_reason(self):
        if self.keepout_reason:
            return self.keepout_reason
        now = time.monotonic()
        if self.scan is None or now - self.scan_time > 0.4:
            return "scan_stale"
        if now - self.odom_time > 0.4:
            return "odom_stale"
        if self.odom_stamp is None:
            return "odom_stale"
        if self.odom_pose is None:
            return "odom_invalid"
        odom_age = (self.get_clock().now().nanoseconds -
                    rclpy.time.Time.from_msg(self.odom_stamp).nanoseconds) / 1e9
        if not (-0.1 <= odom_age < 0.5):
            return "odom_stamp_stale"
        age = (self.get_clock().now().nanoseconds -
               rclpy.time.Time.from_msg(self.scan.header.stamp).nanoseconds) / 1e9
        if not (-0.1 <= age < 0.5):
            return "scan_stamp_stale"
        try:
            tf = self.buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
            tf_age = (self.get_clock().now().nanoseconds -
                      rclpy.time.Time.from_msg(tf.header.stamp).nanoseconds) / 1e9
            if not (-0.3 <= tf_age < 0.5):
                return "map_tf_stale"
        except TransformException:
            return "map_tf_missing"
        return ""

    def on_enable(self, request, response):
        if not request.data:
            self.enabled = False
            self.paused = False
            self.escaping = False
            self.escape_dir = 0
            self.escape_start_pose = None
            self.watchdog.reset()
            self.command_time = 0
            self.vx = self.wz = 0.0
            self.publisher.publish(Twist())
            response.success, response.message = True, "motion disabled"
            return response
        if self.enabled:
            response.success, response.message = False, "already enabled; run budget is not restarted"
            return response
        reason = self.keepout_reason or self.health_reason()   # 禁行带缺失显式拒绝，不依赖健康检查实现
        others = [info.node_name for info in self.get_publishers_info_by_topic("/cmd_vel")
                  if info.node_name != self.get_name()]
        if others:
            reason = f"other cmd_vel publishers: {others}"
        self.enabled = not reason
        self.paused = False
        self.escaping = False
        self.escape_dir = 0
        self.escape_start_pose = None
        self.watchdog.reset()
        if self.enabled:
            self.fault_reason = ""
        self.command_after_ns = self.get_clock().now().nanoseconds
        self.enabled_at = time.monotonic()
        self.command_time = 0  # require a fresh command after enabling
        response.success = self.enabled
        response.message = reason or (f"motion enabled at max {self.max_linear_speed} m/s "
                                      f"and {self.max_angular_speed} rad/s")
        return response

    def on_hold(self, request, response):
        # A recovery pause does not disable/re-enable or restart the run timer.
        reason = ""
        if not request.data:
            reason = (self.fault_reason or ("motion disabled" if not self.enabled else "")
                      or self.health_reason())
            if time.monotonic()-self.enabled_at >= self.get_parameter("max_run_seconds").value:
                reason = "time_budget_finished"
            if not reason and self.paused and (
                    time.monotonic()-self.hold_started < .5 or self.still_since is None
                    or time.monotonic()-self.still_since < .3):
                reason = "motion_not_settled"
        if reason:
            response.success, response.message = False, reason
            return response
        self.paused = request.data
        self.escaping = False
        self.escape_dir = 0
        self.escape_start_pose = None
        if self.paused:
            self.hold_started = time.monotonic()
            self.still_since = None
        self.command_time = 0
        self.command_after_ns = self.get_clock().now().nanoseconds
        self.vx = self.wz = 0.0
        self.watchdog.reset()
        self.publisher.publish(Twist())
        response.success = True
        response.message = "motion held" if self.paused else "hold released; fresh command required"
        return response

    def on_escape(self, request, response):
        """受控短距直线脱困服务：仅在门控启用且健康时允许按激光包络低速直线脱困。"""
        if not request.data:
            self.escaping = False
            self.escape_dir = 0
            self.escape_start_pose = None
            self.vx = self.wz = 0.0
            self.watchdog.reset()
            self.publisher.publish(Twist())
            response.success, response.message = True, "escape stopped"
            return response
        reason = self.fault_reason or ("motion disabled" if not self.enabled else "") or self.health_reason()
        if not reason and time.monotonic() - self.enabled_at >= self.get_parameter("max_run_seconds").value:
            reason = "time_budget_finished"
        if reason:
            response.success, response.message = False, reason
            return response
        self.escaping = True
        self.paused = True
        self.escape_dir = 0
        self.escape_started = time.monotonic()
        self.escape_start_pose = self.odom_pose
        self.hold_started = self.escape_started
        self.still_since = None
        self.vx = self.wz = 0.0
        self.watchdog.reset()
        response.success, response.message = True, "escape motion started"
        return response

    def guard_max_run(self, now):
        """门控锁死期间 max_run_seconds 若长期高于默认值（控制台崩溃遗留），自动恢复默认值。"""
        if self.enabled:
            self.max_run_raised_since = None
            return
        value = float(self.get_parameter("max_run_seconds").value)
        if value <= self.default_max_run + 1e-9:
            self.max_run_raised_since = None
            return
        if self.max_run_raised_since is None:
            self.max_run_raised_since = now
            return
        if now - self.max_run_raised_since < self.max_run_reset_after:
            return
        self.max_run_raised_since = None
        try:
            results = self.set_parameters([Parameter("max_run_seconds", Parameter.Type.DOUBLE,
                                                     self.default_max_run)])
            ok = all(r.successful for r in results)
        except Exception as exc:  # noqa: BLE001 复位失败不能影响停车逻辑
            ok = False
            self.get_logger().error(f"复位 max_run_seconds 异常：{exc!r}")
        if ok:
            self.get_logger().warning(
                f"门控已锁死但 max_run_seconds={value:.0f}s 高于默认 {self.default_max_run:.0f}s，已自动恢复默认值")
        else:
            self.get_logger().error("复位 max_run_seconds 失败")

    def lock_motion(self, why):
        """监督触发的锁死：与关闭放行服务同样的清理，并立即发零速刹车。"""
        self.enabled = False
        self.paused = False
        self.escaping = False
        self.escape_dir = 0
        self.escape_start_pose = None
        self.watchdog.reset()
        self.command_time = 0
        self.vx = self.wz = 0.0
        self.publisher.publish(Twist())
        self.get_logger().error(f"门控监督锁死：{why}")

    def supervise(self, now=None, names=None):
        now = time.monotonic() if now is None else now
        if names is None:
            try:
                names = set(self.get_node_names())
            except Exception:  # noqa: BLE001 图查询失败不能影响停车逻辑；保持现状
                return
        if self.keepout_required:
            missing = [n for n in self.keepout_nodes if n not in names]
            # 连续 2 次（约 2 s）都缺才判定，避免图发现抖动误报
            self.keepout_missing_count = self.keepout_missing_count + 1 if missing else 0
            if self.keepout_missing_count >= 2:
                if not self.keepout_reason:
                    self.keepout_reason = "keepout_nodes_missing"
                    if self.enabled or self.escaping:
                        self.lock_motion(f"禁行带节点缺失 {missing}")
            elif not missing:
                self.keepout_reason = ""
        raised = float(self.get_parameter("max_run_seconds").value) > self.default_max_run + 1e-9
        if self.enabled and raised and self.supervisor_node not in names:
            if self.supervisor_missing_since is None:
                self.supervisor_missing_since = now
            elif now - self.supervisor_missing_since >= self.supervisor_grace:
                self.supervisor_missing_since = None
                self.lock_motion("导航放宽时限期间网页控制台消失")
                try:
                    self.set_parameters([Parameter("max_run_seconds", Parameter.Type.DOUBLE,
                                                   self.default_max_run)])
                except Exception:  # noqa: BLE001
                    pass
        else:
            self.supervisor_missing_since = None

    def tick(self):
        now = time.monotonic()
        dt = min(now-self.last_tick, 0.1)
        self.last_tick = now
        if self.enabled and now-self.enabled_at >= self.get_parameter("max_run_seconds").value:
            self.enabled = False
        self.guard_max_run(now)
        reason = self.fault_reason or ("disabled" if not self.enabled else self.health_reason())
        vx, wz = 0.0, 0.0
        if not reason and self.escaping:
            if now - self.escape_started >= self.escape_max_seconds:
                self.escaping = False
                self.escape_dir = 0
                self.hold_started = now
                self.still_since = None
                reason = "recovery_hold"
            elif (self.escape_start_pose is not None and self.odom_pose is not None and
                  math.hypot(self.odom_pose[0] - self.escape_start_pose[0],
                             self.odom_pose[1] - self.escape_start_pose[1]) >= self.escape_max_distance):
                self.escaping = False
                self.escape_dir = 0
                self.hold_started = now
                self.still_since = None
                reason = "recovery_hold"
            else:
                try:
                    tf = self.buffer.lookup_transform("base_footprint", self.scan.header.frame_id,
                                                      rclpy.time.Time())
                    q = tf.transform.rotation
                    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    points = scan_points(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                                         self.scan.range_min, self.scan.range_max,
                                         (tf.transform.translation.x, tf.transform.translation.y, yaw))
                    if len(points) < 20:
                        reason = "insufficient_scan_returns"
                    else:
                        if self.escape_dir == 0:
                            self.escape_dir = escape_direction(points, self.escape_speed)
                        if self.escape_dir == 0:
                            reason = "escape_blocked"
                        elif self.escape_dir < 0:
                            reason = rear_obstacle_reason(points, self.escape_speed, self.vx)
                        else:
                            reason = obstacle_reason(points, self.escape_speed, 0.0, max(0.0, self.vx), 0.0)
                    if not reason:
                        vx = self.escape_dir * self.escape_speed
                        wz = 0.0
                    else:
                        self.escaping = False
                        self.escape_dir = 0
                        self.hold_started = now
                        self.still_since = None
                except TransformException:
                    reason = "laser_tf_missing"
                    self.escaping = False
                    self.escape_dir = 0
                    self.hold_started = now
                    self.still_since = None
        else:
            if not reason and self.paused:
                reason = "recovery_hold"
            if not reason and now - self.command_time > 0.25:
                reason = "command_stale"
            if not reason:
                vx = max(0.0, min(self.max_linear_speed, self.command.linear.x))
                wz = max(-self.max_angular_speed, min(self.max_angular_speed, self.command.angular.z))
                try:
                    tf = self.buffer.lookup_transform("base_footprint", self.scan.header.frame_id,
                                                      rclpy.time.Time())
                    q = tf.transform.rotation
                    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                    points = scan_points(self.scan.ranges, self.scan.angle_min, self.scan.angle_increment,
                                         self.scan.range_min, self.scan.range_max,
                                         (tf.transform.translation.x, tf.transform.translation.y, yaw))
                    reason = obstacle_reason(points, self.command.linear.x, wz, self.vx, self.wz)
                    if len(points) < 20:
                        reason = "insufficient_scan_returns"
                except TransformException:
                    reason = "laser_tf_missing"
        output = Twist()
        if not reason:
            self.vx += max(-0.10*dt, min(0.10*dt, vx-self.vx))
            self.wz += max(-0.4*dt, min(0.4*dt, wz-self.wz))
            reason = self.watchdog.update(now, self.odom_pose, self.vx, self.wz)
            if reason:
                self.fault_reason = reason
                self.enabled = False
                self.escaping = False
                self.escape_dir = 0
                self.vx = self.wz = 0.0
            else:
                output.linear.x, output.angular.z = self.vx, self.wz
        else:
            self.vx = self.wz = 0.0
            self.watchdog.reset()
        if self.enabled or self.escaping:
            self.disabled_since = None
        elif self.disabled_since is None:
            self.disabled_since = now
        if self.disabled_since is None or now - self.disabled_since < self.disabled_quiet_after:
            self.publisher.publish(output)
        if now - self.last_status >= 1:
            self.status.publish(String(data=json.dumps({"enabled": self.enabled,
                                "stop_reason": reason, "vx": output.linear.x,
                                "wz": output.angular.z,
                                "max_linear_speed": self.max_linear_speed,
                                "max_angular_speed": self.max_angular_speed,
                                "paused": self.paused, "escaping": self.escaping,
                                "fault_reason": self.fault_reason,
                                "health_reason": self.health_reason()})))
            self.last_status = now


def main():
    rclpy.init()
    node = VelocityGate()
    executor = make_executor()
    try:
        spin_node(node, executor)
    except KeyboardInterrupt:
        pass
    finally:
        # 2026-12-15 QA M1：收到信号时 context 可能已关闭，publish 会抛异常；
        # 零速尽力而为（固件另有 500 ms 指令超时停车），但清理必须走完
        for _ in range(5):
            try:
                node.publisher.publish(Twist())
            except Exception:  # noqa: BLE001
                break
            time.sleep(0.05)
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
