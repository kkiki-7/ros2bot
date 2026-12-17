"""导航目标下发、AMCL 重定位、禁行带门禁与导航成绩单 Mixin。

依赖宿主属性：lock, _nav_goal_lock, mode, cmd_vx, cmd_wz, latest_map, latest_map_raw, keepout_info_time,
keepout_state_clis, gate, gate_cli, gate_saved_max_run, nav, nav_client, nav_handle, nav_seq, nav_owns_gate,
nav_stats, nav_report, nav_log_path, plan, plan_length, initialpose_pub（缓存 _planner_name, _planner_get_cli）。
依赖宿主方法：get_logger, get_clock, create_client, _wait_future, call_setbool, get_gate_max_run,
set_gate_max_run, restore_gate_max_run, disable_gate_async, release_cmd_pub, robot_pose。
"""
import json
import math
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from lifecycle_msgs.msg import State as LifecycleState
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.srv import GetParameters

from web_console.config import (
    INITIALPOSE_COV_XY, INITIALPOSE_COV_YAW, INITIALPOSE_MAX_ABS_XY, INITIALPOSE_MAX_ABS_YAW,
    INITIALPOSE_NOT_LOCKED_PREFIX, KEEPOUT_DENY_MSG, NAV_GATE_BACKSTOP_S, NAV_GOAL_BUSY_MSG, zh_reason,
)


class NavGoalMixin:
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
