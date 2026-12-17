#!/usr/bin/env python3
"""长时间全局自主建图守护：一轮接一轮调用 /autonomy/explore，直到空间探完或遇到故障。

用法（VM 上，导航栈与 SLAM 已启动、门控锁死且健康）：
    nohup /usr/bin/python3 explore_supervisor.py [--max-hours 2] > ~/explore_supervisor.log 2>&1 &
停止（任何时候，安全）：
    pkill -TERM -f explore_supervisor.py     # 会先发 explore=false 再存图退出（后台进程忽略 SIGINT，必须用 TERM）

每轮流程：
  预检（门控未开、health/fault 为空、SLAM active、VM 负载不高）→ explore=true →
  每秒记录状态 → 本轮结束后按结束原因分类：
    正常   time_budget_finished / motion_gate_disabled（门控到时关闭）→ 继续
    完成   no_reachable_frontiers 连续 2 轮，或连续 3 轮地图增长 <1% → 存图退出
    暂态   map_stale / gate_status_stale / frontier_search_timeout / goal_response_timeout
           → 冷却 20 s 后重试，连续 3 次则退出
    受阻   recovery_attempts_exhausted → 冷却后换目标重试，连续 2 次后第 3 次按致命处理
    致命   门控 fault_reason 非空、map_tf_missing、*_error、
           *_refused 等 → 立即停止并存图退出，等人工排查
  每 3 轮及退出时：map_saver 存 pgm/yaml + slam_toolbox 序列化位姿图，并生成优化平面图。
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from nav_msgs.msg import OccupancyGrid
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool

# 轮次在 120 s 到时被门控关闭，此刻探索器可能停在任意“进行中”状态，均视为正常结束
NORMAL = {"time_budget_finished", "motion_gate_disabled", "ready_disabled", "goal_finished",
          "navigating", "selecting_frontiers", "started", "no_frontiers_retrying",
          "recovery_reselected", "recovery_escaped", "goal_rejected"}
COMPLETE = {"no_reachable_frontiers"}
TRANSIENT = {"map_stale", "gate_status_stale", "frontier_search_timeout", "goal_response_timeout",
             "goal_cancel_timeout"}
MAPS = Path.home() / "fishbot4wd_v2" / "maps"
BEAUTIFY = Path.home() / "fishbot4wd_v2" / "tools" / "map_beautify.py"


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


class Supervisor:
    def __init__(self, args):
        self.args = args
        self.fence = None
        self.node = rclpy.create_node("explore_supervisor")
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self.node)
        self.gate, self.expl, self.map = None, None, None
        self.gate_t = self.expl_t = 0.0
        self.node.create_subscription(String, "/autonomy/gate_status", self._gate, 10)
        self.node.create_subscription(String, "/autonomy/exploration_status", self._expl, 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), qos)
        self.cli = self.node.create_client(SetBool, "/autonomy/explore")
        self.gate_cli = self.node.create_client(SetBool, "/autonomy/enable_motion")
        self.stamp = time.strftime("%Y%m%d_%H%M")

    def _parse_json_msg(self, name, m):
        try:
            data = json.loads(m.data)
            if not isinstance(data, dict):
                raise ValueError(f"expected dict, got {type(data).__name__}")
            return data
        except (json.JSONDecodeError, TypeError, ValueError) as exc:
            log(f"忽略异常 {name} JSON：{exc}")
            return None

    def _gate(self, m):
        data = self._parse_json_msg("gate_status", m)
        if data is not None:
            self.gate, self.gate_t = data, time.monotonic()

    def _expl(self, m):
        data = self._parse_json_msg("exploration_status", m)
        if data is not None:
            self.expl, self.expl_t = data, time.monotonic()

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def explore(self, on):
        if not self.cli.wait_for_service(timeout_sec=5):
            return False, "explore service unavailable"
        fut = self.cli.call_async(SetBool.Request(data=on))
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5)
        r = fut.result()
        return (r.success, r.message) if r else (False, "timeout")

    def gate_off(self):
        if self.gate_cli.wait_for_service(timeout_sec=2):
            fut = self.gate_cli.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(self.node, fut, timeout_sec=3)

    def known(self):
        m = self.map
        return int(np.count_nonzero(np.asarray(m.data, dtype=np.int8) != -1)) if m else 0

    def pose(self):
        try:
            t = self.buf.lookup_transform("map", "base_footprint", rclpy.time.Time()).transform
            q = t.rotation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            return t.translation.x, t.translation.y, yaw
        except Exception:
            return None

    def setup_fence(self):
        """以当前位姿为原点、车头为 +x 设长方形围栏，写入探索器参数并回读确认。"""
        f = self.args.fence
        if not f:
            self.fence = None
            return True
        for _ in range(20):
            p = self.pose()
            if p:
                break
            self.spin(0.5)
        else:
            log("取不到起点位姿，无法设置围栏")
            return False
        self.fence = (p[0], p[1], p[2], *f)
        vals = dict(zip(("x", "y", "yaw", "forward", "back", "left", "right"), self.fence))
        for k, v in vals.items():
            subprocess.run(["ros2", "param", "set", "/fishbot_frontier_explorer", f"fence_{k}", f"{float(v)}"],
                           capture_output=True, text=True, timeout=20)
        subprocess.run(["ros2", "param", "set", "/fishbot_frontier_explorer", "fence_enabled", "true"],
                       capture_output=True, text=True, timeout=20)
        r = subprocess.run(["ros2", "param", "get", "/fishbot_frontier_explorer", "fence_enabled"],
                           capture_output=True, text=True, timeout=20)
        ok = "True" in r.stdout
        log(f"围栏 {'已生效' if ok else '设置失败'}：起点 ({p[0]:+.2f},{p[1]:+.2f}) 朝向 {math.degrees(p[2]):+.0f}°，"
            f"前 {f[0]} / 后 {f[1]} / 左 {f[2]} / 右 {f[3]} m")
        return ok

    def fence_local(self, p):
        cx, cy, cyaw = self.fence[:3]
        c, s = math.cos(cyaw), math.sin(cyaw)
        dx, dy = p[0] - cx, p[1] - cy
        return c*dx + s*dy, -s*dx + c*dy

    def fence_breach(self, p):
        """车体位置超出围栏 + 余量即判越界（看门狗，独立于探索器的目标过滤）。"""
        if not self.fence or not p:
            return ""
        lx, ly = self.fence_local(p)
        fwd, back, left, right = self.fence[3:]
        m = self.args.fence_margin
        if lx > fwd + m:
            return f"forward {lx:.2f}m"
        if lx < -(back + m):
            return f"back {-lx:.2f}m"
        if ly > left + m:
            return f"left {ly:.2f}m"
        if ly < -(right + m):
            return f"right {-ly:.2f}m"
        return ""

    def precheck(self):
        g = self.gate
        if g is None or time.monotonic() - self.gate_t > 2.5:
            return "gate_status_missing"
        if g.get("enabled"):
            return "gate_already_enabled"
        if g.get("health_reason") or g.get("fault_reason"):
            return f"gate_unhealthy:{g.get('health_reason')}/{g.get('fault_reason')}"
        if self.map is None:
            return "no_map"
        return ""

    def wait_load(self):
        for _ in range(60):  # 最多等 5 分钟
            load = os.getloadavg()[0]
            if load <= self.args.max_load:
                return True
            log(f"VM 负载 {load:.1f} > {self.args.max_load}，等待降温…")
            self.spin(5)
        return False

    def run_round(self, idx):
        ok, msg = self.explore(True)
        log(f"第 {idx} 轮 explore=true -> {ok} {msg}")
        if not ok:
            return "start_refused:" + msg
        t0, last_print, end_state = time.monotonic(), 0.0, None
        limit = self.args.round_seconds + 30
        try:
            while time.monotonic() - t0 < limit:
                self.spin(0.5)
                g, e = self.gate or {}, self.expl or {}
                if g.get("fault_reason"):
                    end_state = "gate_fault:" + g["fault_reason"]
                    break
                breach = self.fence_breach(self.pose())
                if breach:
                    self.explore(False)
                    self.gate_off()
                    end_state = "fence_breach:" + breach
                    log(f"!! 越出围栏 {breach}，已立即停车")
                    break
                if time.monotonic() - last_print >= self.args.print_every:
                    last_print = time.monotonic()
                    p = self.pose()
                    ps = f"({p[0]:+.2f},{p[1]:+.2f})" if p else "None"
                    if p and self.fence:
                        lx, ly = self.fence_local(p)
                        ps += f" 围栏系(前{lx:+.2f},左{ly:+.2f})"
                    log(f"  t={time.monotonic()-t0:4.0f}s pose={ps} gate={'ON' if g.get('enabled') else 'off'} "
                        f"vx={g.get('vx', 0):+.2f} wz={g.get('wz', 0):+.2f} {e.get('state')} "
                        f"cand={e.get('candidate_count')} rec={e.get('recovery_stage')!r} load={os.getloadavg()[0]:.1f}")
                if time.monotonic() - t0 > 4 and not e.get("enabled") and not g.get("enabled"):
                    end_state = e.get("state") or "unknown"
                    break
            else:
                end_state = "supervisor_round_timeout"
        finally:
            self.explore(False)
            self.spin(2)
        return end_state

    def save(self, tag):
        base = MAPS / f"global_{self.stamp}_{tag}"
        r = subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(base),
                            "--ros-args", "-p", "save_map_timeout:=10.0"],
                           capture_output=True, text=True, timeout=40)
        ok_map = Path(f"{base}.yaml").exists()
        subprocess.run(["ros2", "service", "call", "/slam_toolbox/serialize_map",
                        "slam_toolbox/srv/SerializePoseGraph", f"{{filename: '{base}_posegraph'}}"],
                       capture_output=True, text=True, timeout=40)
        if ok_map and BEAUTIFY.exists():
            subprocess.run(["/usr/bin/python3", str(BEAUTIFY), f"{base}.yaml"],
                           capture_output=True, text=True, timeout=60)
        log(f"存图 {base}.yaml -> {'ok' if ok_map else 'FAILED ' + r.stderr[-200:]}")

    def main(self):
        self.spin(3)
        if not self.setup_fence():
            log("守护结束：fence_setup_failed")
            return "fence_setup_failed"
        t_start = time.monotonic()
        rounds, no_frontier, transient, stagnant, blocked = 0, 0, 0, 0, 0
        history = [self.known()]
        log(f"守护启动：已知格 {history[0]}，每轮 {self.args.round_seconds:.0f}s，上限 {self.args.max_hours} h")
        reason = "max_hours_reached"
        while time.monotonic() - t_start < self.args.max_hours * 3600:
            if not self.wait_load():
                reason = "vm_load_too_high"
                break
            pc = self.precheck()
            if pc:
                transient += 1
                log(f"预检未通过：{pc}（连续 {transient} 次）")
                if transient >= 3:
                    reason = "precheck_failed:" + pc
                    break
                self.spin(10)
                continue
            rounds += 1
            state = self.run_round(rounds)
            known = self.known()
            history.append(known)
            growth = (known - history[-2]) / max(1, history[-2])
            log(f"第 {rounds} 轮结束：{state}；已知格 {history[-2]}→{known}（+{growth*100:.1f}%）"
                f"，累计 {(time.monotonic()-t_start)/60:.1f} min")
            if state in NORMAL:
                transient = blocked = 0
            elif state in COMPLETE:
                no_frontier += 1
                if no_frontier >= 2:
                    reason = "exploration_complete"
                    break
                self.spin(5)
                continue
            elif state == "recovery_attempts_exhausted" and blocked < 2:
                # 受阻 8 次：门控全程有避障，车未接触障碍；新一轮会清空黑名单、按新评分换目标。
                # 连续 2 次仍受阻则按致命处理，等人工排查。
                blocked += 1
                log(f"本轮受阻耗尽恢复次数，冷却 {self.args.cooldown:.0f}s 后换目标重试（连续 {blocked} 次）")
                self.spin(self.args.cooldown)
                continue
            elif state in TRANSIENT or state.startswith("start_refused") or state == "supervisor_round_timeout":
                transient += 1
                if transient >= 3:
                    reason = f"transient_failures:{state}"
                    break
                log(f"暂态问题，冷却 {self.args.cooldown:.0f}s 后重试（连续 {transient} 次）")
                self.spin(self.args.cooldown)
                continue
            else:
                reason = f"fatal:{state}"
                break
            no_frontier = 0
            stagnant = stagnant + 1 if growth < 0.01 else 0
            if stagnant >= 3:
                reason = "map_growth_stalled"
                break
            if rounds % 3 == 0:
                self.save(f"r{rounds:02d}")
            self.spin(3)
        log(f"守护结束：{reason}；共 {rounds} 轮，已知格 {history[0]}→{self.known()}，"
            f"用时 {(time.monotonic()-t_start)/60:.1f} min")
        self.explore(False)
        self.save("final")
        return reason


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--max-hours", type=float, default=2.0)
    ap.add_argument("--round-seconds", type=float, default=120.0, help="仅用于监控超时，实际以门控 max_run_seconds 为准")
    ap.add_argument("--cooldown", type=float, default=20.0)
    ap.add_argument("--max-load", type=float, default=6.0)
    ap.add_argument("--print-every", type=float, default=10.0)
    ap.add_argument("--fence", type=float, nargs=4, metavar=("FWD", "BACK", "LEFT", "RIGHT"),
                    help="以启动时位姿为原点的长方形围栏（m），如 --fence 1.5 3 2.5 2.5")
    ap.add_argument("--fence-margin", type=float, default=0.3, help="车体越过围栏多少米即停车")
    args = ap.parse_args()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    sup = Supervisor(args)

    def on_term(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, on_term)
    try:
        sup.main()
    except KeyboardInterrupt:
        log("收到停止信号，关闭探索")
        sup.explore(False)
        sup.spin(1)
        sup.save("stopped")
    finally:
        sup.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
