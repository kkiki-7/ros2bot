#!/usr/bin/env python3
"""基准：get_live_payload 里 720 点激光 -> 世界坐标，旧逐点循环 vs 新 numpy 向量化（微秒）。

用法：PYTHONPATH=<fishbot_web_console.py 所在目录> python3 bench_live_payload.py
（直接复制两种算法，不依赖 ROS，可在任意机器上跑）。
"""
import math
import statistics
import time
import types

import numpy as np

N = 720
RUNS = 200


def make_scan():
    ranges = [0.5 + 0.01 * (i % 400) for i in range(N)]
    ranges[3] = float("inf")
    ranges[10] = float("nan")
    return types.SimpleNamespace(ranges=ranges, range_min=0.1, range_max=8.0,
                                 angle_min=-math.pi, angle_increment=2 * math.pi / N)


def old_loop(scan, lx, ly, lyaw):
    out = []
    for i in range(len(scan.ranges)):
        r = scan.ranges[i]
        if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            a = lyaw + scan.angle_min + i * scan.angle_increment
            out.append([round(lx + r * math.cos(a), 3), round(ly + r * math.sin(a), 3)])
    return out


def new_numpy(scan, lx, ly, lyaw):
    r = np.asarray(scan.ranges, dtype=np.float64)
    idx = np.nonzero(np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max))[0]
    if idx.size == 0:
        return []
    r = r[idx]
    a = lyaw + scan.angle_min + idx * scan.angle_increment
    pts = np.empty((idx.size, 2), dtype=np.float64)
    pts[:, 0] = lx + r * np.cos(a)
    pts[:, 1] = ly + r * np.sin(a)
    return np.round(pts, 2).tolist()


def bench(fn, scan):
    fn(scan, 1.0, 2.0, 0.3)  # 预热
    t = []
    for _ in range(RUNS):
        t0 = time.perf_counter()
        fn(scan, 1.0, 2.0, 0.3)
        t.append((time.perf_counter() - t0) * 1e6)
    return t


def main():
    scan = make_scan()
    for name, fn in (("旧逐点循环", old_loop), ("新 numpy 向量化", new_numpy)):
        t = bench(fn, scan)
        print(f"{name}: 每次耗时(us) 中位 {statistics.median(t):.1f}  平均 {statistics.mean(t):.1f}  "
              f"最小 {min(t):.1f}  最大 {max(t):.1f}  (n={RUNS}, {N} 点)")
    print("前 10 次(us) 旧:", [f"{x:.0f}" for x in bench(old_loop, scan)[:10]])
    print("前 10 次(us) 新:", [f"{x:.0f}" for x in bench(new_numpy, scan)[:10]])


if __name__ == "__main__":
    main()
