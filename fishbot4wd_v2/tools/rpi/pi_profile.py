#!/usr/bin/env python3
"""树莓派整机资源画像（2026-12-15 性能方案）：按组件统计 CPU（单核百分比）与内存。

用法：python3 pi_profile.py [秒数=60] [--json 输出文件]
只读 /proc，不需要 root，不影响运行中的程序。优化前后在相同条件下各跑一次对比。
"""
import json
import os
import sys
import time

TICK = os.sysconf("SC_CLK_TCK")
PAGE = os.sysconf("SC_PAGE_SIZE")

# (组件名, 命令行里包含的关键字)；从上到下第一个命中为准
GROUPS = [
    ("雷达驱动", "ydlidar_node"),
    ("网页控制台", "fishbot_web_console"),
    ("运动门控", "velocity_gate"),
    ("自主探索", "frontier_explorer"),
    ("SLAM", "slam_toolbox"),
    ("EKF", "ekf_node"),
    ("robot_state_publisher", "robot_state_publisher"),
    ("Nav2 组合容器", "component_container"),
    ("Nav2 控制器", "controller_server"),
    ("Nav2 规划器", "planner_server"),
    ("Nav2 行为树", "bt_navigator"),
    ("禁行带/生命周期", "map_server"),
    ("禁行带/生命周期", "costmap_filter_info_server"),
    ("禁行带/生命周期", "lifecycle_manager"),
    ("micro-ROS agent", "micro_ros_agent"),
    ("docker 守护", "dockerd"),
    ("docker 守护", "containerd"),
    ("ros2 launch 进程", "ros2 launch"),
    ("ros2 守护(daemon)", "ros2-daemon"),
    ("ros2 守护(daemon)", "_ros2_daemon"),
]


def snapshot():
    procs = {}
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmd = f.read().replace(b"\0", b" ").decode(errors="replace").strip()
            with open(f"/proc/{pid}/stat") as f:
                stat = f.read()
            fields = stat[stat.rfind(")") + 2:].split()
            cpu = int(fields[11]) + int(fields[12])  # utime + stime
            start = int(fields[19])
            with open(f"/proc/{pid}/statm") as f:
                rss = int(f.read().split()[1]) * PAGE
        except (OSError, IndexError, ValueError):
            continue
        if not cmd:
            continue
        procs[(int(pid), start)] = (cmd, cpu, rss)
    return procs


def group_of(cmd):
    for name, key in GROUPS:
        if key in cmd:
            return name
    return None


def cpu_total():
    with open("/proc/stat") as f:
        vals = [int(v) for v in f.readline().split()[1:]]
    idle = vals[3] + vals[4]
    return sum(vals), idle


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    seconds = float(args[0]) if args else 60.0
    out = sys.argv[sys.argv.index("--json") + 1] if "--json" in sys.argv else None
    a, (t0, i0), w0 = snapshot(), cpu_total(), time.monotonic()
    time.sleep(seconds)
    b, (t1, i1), w1 = snapshot(), cpu_total(), time.monotonic()
    wall = w1 - w0
    rows = {}
    other_cpu = 0.0
    for key, (cmd, cpu, rss) in b.items():
        if key not in a:
            continue
        pct = (cpu - a[key][1]) / TICK / wall * 100
        g = group_of(cmd)
        if g is None:
            other_cpu += pct
            continue
        r = rows.setdefault(g, {"cpu": 0.0, "rss_mb": 0.0, "procs": 0})
        r["cpu"] += pct
        r["rss_mb"] += rss / 1048576
        r["procs"] += 1
    with open("/proc/loadavg") as f:
        load = f.read().split()[:3]
    mem = {}
    with open("/proc/meminfo") as f:
        for line in f:
            k, v = line.split(":")
            mem[k] = int(v.split()[0]) // 1024
    total_cpu = (1 - (i1 - i0) / max(1, t1 - t0)) * 100
    print(f"采样 {wall:.0f} s；整机 CPU {total_cpu:.1f}%（4 核合计 100%）；负载 {' '.join(load)}；"
          f"已用内存 {mem['MemTotal'] - mem['MemAvailable']} MB / 可用 {mem['MemAvailable']} MB")
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            print(f"温度 {int(f.read()) / 1000:.1f} °C")
    except OSError:
        pass
    print(f"{'组件':<22}{'CPU(单核%)':>11}{'内存MB':>9}{'进程数':>7}")
    for name, r in sorted(rows.items(), key=lambda kv: -kv[1]["cpu"]):
        print(f"{name:<22}{r['cpu']:>11.1f}{r['rss_mb']:>9.0f}{r['procs']:>7}")
    print(f"{'其它进程':<22}{other_cpu:>11.1f}")
    if out:
        with open(out, "w", encoding="utf-8") as f:
            json.dump({"seconds": wall, "total_cpu": total_cpu, "load": load,
                       "mem_used_mb": mem["MemTotal"] - mem["MemAvailable"],
                       "mem_available_mb": mem["MemAvailable"], "groups": rows,
                       "other_cpu": other_cpu}, f, ensure_ascii=False, indent=1)
        print(f"已写入 {out}")


if __name__ == "__main__":
    main()
