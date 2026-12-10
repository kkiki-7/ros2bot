#!/usr/bin/env python3
"""Offline statistics for observe_autonomy.py JSON; never imports ROS."""
import argparse
from bisect import bisect_right
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median


# **【修补】** 点4：稳定样本少于30时只展示统计量，不下速度达标结论。
MIN_STABLE_SAMPLES = 30


def numeric(value):
    try:
        result = float(value) if not isinstance(value, bool) else math.nan
    except (TypeError, ValueError, OverflowError):
        return None
    return result if math.isfinite(result) else None


class Fields:
    def __init__(self):
        self.notices = set()

    def get(self, obj, name, *aliases, scope="JSON"):
        for key in (name,) + aliases:
            if key in obj:
                if key != name:
                    self.notice((scope, name, key),
                                f"字段名已按实际 JSON 调整：{scope}.{name} -> {key}")
                return obj[key]
        self.notice((scope, name), f"字段 {scope}.{name} 不存在，实际可用字段：{sorted(obj)}")
        return None

    def notice(self, key, message):
        if key not in self.notices:
            print(message)
            self.notices.add(key)


def objects(value):
    return [item for item in value if isinstance(item, dict)] if isinstance(value, list) else []


def probe(data):
    print("JSON 顶层 keys:", sorted(data))
    print("gate 列表首元素 keys:",
          sorted(data["gate"][0]) if isinstance(data.get("gate"), list)
          and data["gate"] and isinstance(data["gate"][0], dict) else "不存在或为空")
    for key in ("gate_samples", "cmd_vel_samples"):
        rows = objects(data.get(key))
        print(f"{key} 首元素 keys:", sorted(rows[0]) if rows else "不存在或为空")


def timed_rows(value, fields, scope):
    rows = []
    for item in objects(value):
        t = numeric(fields.get(item, "t_s", "elapsed_s", "time_s", scope=scope))
        if t is not None and item.get("phase", "run") == "run":
            rows.append((t, item))
    return sorted(rows, key=lambda row: row[0])


def analyze(data, target_speed=None, timeout_tail=1.0):
    f = Fields()
    result = {}
    for name, aliases in (
        ("maximum_odom_displacement_m", ("max_odom_displacement_m", "odom_displacement_m")),
        ("nonzero_command_count", ("nonzero_commands", "nonzero_cmd_count")),
        ("elapsed_s", ("run_elapsed_s",)),
        ("max_run_seconds", ("run_limit_seconds",)),
    ):
        result[name] = numeric(f.get(data, name, *aliases))
    limit, elapsed = result["max_run_seconds"], result["elapsed_s"]
    if limit is not None and limit <= 0:
        limit = None
    cutoff = max(0.0, limit - timeout_tail) if limit is not None else math.inf
    terminal = data.get("termination_reason", data.get("ended_early", ""))
    reached = elapsed is not None and elapsed >= cutoff and terminal in (
        "", "time_budget_finished", "observer_duration_finished")

    gates = timed_rows(f.get(data, "gate_samples", "gate", scope="JSON"), f, "gate[]")
    valid_gates = []
    for t, row in gates:
        reason = f.get(row, "stop_reason", "reason", scope="gate[]")
        enabled = f.get(row, "enabled", "motion_enabled", scope="gate[]")
        health = f.get(row, "health_reason", scope="gate[]")
        if isinstance(reason, str):
            valid_gates.append((t, reason, enabled, health))

    # One event = one continuous blocked interval; changing reason is a switch.
    events, event, switches, previous = [], None, 0, ""
    for t, reason, enabled, health in valid_gates:
        if reason == "disabled" and t < 2:
            continue  # enable request can precede the first enabled status
        if reason != previous and reason and previous:
            switches += 1
        previous = reason
        if not reason:
            event = None
        else:
            if event is None:
                event = {"t_s": t, "reasons": set()}
                events.append(event)
            event["reasons"].add(reason)
    timeout_reasons = {"disabled", "time_budget_finished", "max_run_seconds", "timeout"}
    normal, abnormal = [], []
    for event in events:
        is_timeout = reached and event["t_s"] >= cutoff and event["reasons"] <= timeout_reasons
        (normal if is_timeout else abnormal).append(event)
    if not normal and terminal == "time_budget_finished" and reached:
        normal.append({"t_s": elapsed, "reasons": {"time_budget_finished"}})
        print("正常超时：由探索器 time_budget_finished 终止事件确认")
    reliable_stops = bool(valid_gates) and limit is not None and elapsed is not None
    result.update(
        timeout_stop_count=len(normal) if reliable_stops or normal else None,
        abnormal_stop_count=len(abnormal) if reliable_stops else None,
        abnormal_stop_reasons=dict(Counter(r for e in abnormal for r in sorted(e["reasons"])))
        if reliable_stops else None,
        gate_reason_switch_count=switches if reliable_stops else None,
    )
    if not reliable_stops:
        print("停车统计不可确认：缺少运行时间、时限或带时间戳的 gate 原因；旧日志不推算超时")
    print("停车次数按连续 gate 原因段计数；gate 约 1 Hz，短于采样间隔的停车可能漏记")

    commands = timed_rows(f.get(data, "cmd_vel_samples", "cmd_samples"), f, "cmd_vel[]")
    gate_times = [item[0] for item in valid_gates]
    stable, zeros, zero_begin, zero_last = [], 0, None, None
    for t, row in commands:
        vx = numeric(f.get(row, "linear_x", "vx", scope="cmd_vel[]"))
        wz = numeric(f.get(row, "angular_z", "wz", scope="cmd_vel[]"))
        if vx is None or wz is None or t < 2 or t >= cutoff:
            continue
        if abs(vx) < 0.0001 and abs(wz) < 0.0001:
            if zero_last is None or t - zero_last > 0.5:
                if zero_begin is not None and zero_last - zero_begin >= 0.5:
                    zeros += 1
                zero_begin = t
            zero_last = t
        else:
            if zero_begin is not None and zero_last - zero_begin >= 0.5:
                zeros += 1
            zero_begin = zero_last = None
        index = bisect_right(gate_times, t) - 1
        if index < 0 or abs(wz) > 0.05:
            continue
        gt, reason, enabled, health = valid_gates[index]
        # Missing/stale/blocked gate data cannot establish a stable segment.
        if t - gt <= 1.5 and reason == "" and enabled is True and health == "":
            stable.append(vx)
    if zero_begin is not None and zero_last - zero_begin >= 0.5:
        zeros += 1
    result.update(
        cmd_zero_segment_count=zeros if commands else None,
        stable_cmd_vel_median=median(stable) if stable else None,
        stable_cmd_vel_min=min(stable) if stable else None,
        stable_cmd_vel_max=max(stable) if stable else None,
        stable_sample_count=len(stable),
    )
    # **【修补】** 点4：字段始终输出；低速或高速的小样本均不能直接判定。
    result["stable_sample_sufficient"] = len(stable) >= MIN_STABLE_SAMPLES
    if not result["stable_sample_sufficient"]:
        result["stable_sample_note"] = (
            f"样本不足，速度结论不可确认：stable_sample_count={len(stable)} < "
            f"{MIN_STABLE_SAMPLES}；先运行 ros2 topic hz /autonomy/gate_status，"
            "若 < 0.8 Hz 先排查状态发布/接收；补足稳定样本后再判读速度")
        print(result["stable_sample_note"])
    else:
        result["stable_sample_note"] = "稳定样本数达到30；可按目标速度判据判读"
    if target_speed == 0.25:
        value = result["stable_cmd_vel_median"]
        result["speed_verdict"] = (
            # **【修补】** 点4：此分支优先于0.22/0.20中位数阈值。
            "样本不足，速度结论不可确认" if not result["stable_sample_sufficient"] else
            "达标 >= 0.22 m/s" if value >= 0.22 else
            "未达标 < 0.20 m/s，进入第6节排查" if value < 0.20 else
            "边界结果 0.20–<0.22 m/s，检查门控和障碍保护")

    speed_limits = data.get("speed_limit_samples")
    result["speed_limit_message_count"] = (
        len(objects(speed_limits)) if isinstance(speed_limits, list) else None)

    maps = timed_rows(data.get("map_samples"), f, "map_samples[]")
    if len(maps) >= 2:
        areas = []
        for t, row in maps:
            known = numeric(f.get(row, "known_cells", scope="map_samples[]"))
            res = numeric(f.get(row, "resolution", scope="map_samples[]"))
            if known is not None and res is not None and res > 0:
                areas.append(known * res * res)
        if len(areas) >= 2:
            result["known_area_delta_m2"] = areas[-1] - areas[0]
    odom = timed_rows(data.get("odom_samples"), f, "odom_samples[]")
    positions = []
    for t, row in odom:
        x = numeric(f.get(row, "x", scope="odom_samples[]"))
        y = numeric(f.get(row, "y", scope="odom_samples[]"))
        if x is not None and y is not None:
            positions.append((x, y))
    if positions:
        x0, y0 = positions[0]
        result["run_maximum_odom_displacement_m"] = max(
            math.hypot(x - x0, y - y0) for x, y in positions)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--probe", required=True, type=Path)
    parser.add_argument("--probe-only", action="store_true")
    parser.add_argument("--target-speed", type=float, default=None)
    parser.add_argument("--timeout-tail", type=float, default=1.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout_tail) or args.timeout_tail < 0:
        parser.error("--timeout-tail 必须为非负有限秒数")
    try:
        data = json.loads(args.probe.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        parser.error(f"无法读取 JSON：{exc}")
    if not isinstance(data, dict):
        parser.error("JSON 顶层必须为对象")
    probe(data)
    if not args.probe_only:
        print(json.dumps(analyze(data, args.target_speed, args.timeout_tail),
                         indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
