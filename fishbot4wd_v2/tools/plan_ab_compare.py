#!/usr/bin/env python3
"""全局路径规划离线 A/B 对比（不动车）。

只调用 /compute_path_to_pose（use_start=True，起点由本脚本指定），不发任何速度指令，
门控保持锁死即可运行。用法：
  1) 首次：python3 plan_ab_compare.py --pairs pairs.json --make-pairs 12 --out navfn.json
     （从 /global_costmap/costmap 的低代价区按固定随机种子挑起终点对，存到 pairs.json）
  2) 切换规划器后：python3 plan_ab_compare.py --pairs pairs.json --out smac.json
  3) 对比：python3 plan_ab_compare.py --report navfn.json smac.json
指标（每条路径）：
  len_m        路径长度
  turn_deg     弯折度：按 0.10 m 重采样后相邻线段航向变化绝对值之和（楼梯状折线大、顺滑路径小）
  max_step_deg 单步最大航向突变
  min_clear_m  路径点到最近障碍（/map 占据格）的最小距离
  mean_clear_m 平均离障距离
  plan_ms      规划耗时
"""
import argparse
import json
import math
import random
import statistics
import sys
import time

import numpy as np


def turn_stats(pts, step=0.10):
    if len(pts) < 2:
        return 0.0, 0.0
    res, acc = [pts[0]], 0.0
    for a, b in zip(pts, pts[1:]):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if acc >= step:
            res.append(b)
            acc = 0.0
    if res[-1] != pts[-1]:
        res.append(pts[-1])
    total, mx, prev = 0.0, 0.0, None
    for a, b in zip(res, res[1:]):
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        if prev is not None:
            d = abs((h - prev + math.pi) % (2 * math.pi) - math.pi)
            total += d
            mx = max(mx, d)
        prev = h
    return math.degrees(total), math.degrees(mx)


def report(files):
    runs = [json.load(open(f, encoding="utf-8")) for f in files]
    keys = ["len_m", "turn_deg", "max_step_deg", "min_clear_m", "mean_clear_m", "plan_ms"]
    zh = {"len_m": "路径长度 m", "turn_deg": "弯折度 °", "max_step_deg": "最大单步转折 °",
          "min_clear_m": "最小离墙 m", "mean_clear_m": "平均离墙 m", "plan_ms": "规划耗时 ms"}
    print("对比组：" + "  vs  ".join(f"{r['planner']}（{len(r['results'])} 条）" for r in runs))
    ok_idx = [i for i in range(len(runs[0]["results"]))
              if all(r["results"][i].get("ok") for r in runs)]
    print(f"双方都规划成功的起终点对：{len(ok_idx)} / {len(runs[0]['results'])}")
    for r in runs:
        fails = sum(1 for x in r["results"] if not x.get("ok"))
        print(f"  {r['planner']} 失败 {fails} 条")
    print(f"{'指标（均值）':<16}" + "".join(f"{r['planner'].split('::')[-1]:>22}" for r in runs))
    for k in keys:
        vals = [statistics.mean(r["results"][i][k] for i in ok_idx) if ok_idx else float("nan")
                for r in runs]
        print(f"{zh[k]:<16}" + "".join(f"{v:>22.3f}" for v in vals))
    print("逐条（长度 m / 弯折 ° / 最小离墙 m）：")
    for i in ok_idx:
        print(f"  #{i:02d} " + " | ".join(
            f"{r['results'][i]['len_m']:.2f}/{r['results'][i]['turn_deg']:.0f}/{r['results'][i]['min_clear_m']:.2f}"
            for r in runs))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pairs")
    ap.add_argument("--make-pairs", type=int, default=0)
    ap.add_argument("--out")
    ap.add_argument("--seed", type=int, default=20261211)
    ap.add_argument("--report", nargs="+")
    ap.add_argument("--ns", default="", help="旁路规划器命名空间，如 /ab（默认用在线的 /planner_server）")
    a = ap.parse_args()
    if a.report:
        report(a.report)
        return

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from nav_msgs.msg import OccupancyGrid
    from rcl_interfaces.srv import GetParameters
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    rclpy.init()
    n = rclpy.create_node("plan_ab_compare")
    store = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    n.create_subscription(OccupancyGrid, "/map", lambda m: store.__setitem__("map", m), latched)
    n.create_subscription(OccupancyGrid, "/global_costmap/costmap",
                          lambda m: store.__setitem__("cost", m), QoSProfile(depth=1))
    t0 = time.time()
    while time.time() - t0 < 15 and not ("map" in store and "cost" in store):
        rclpy.spin_once(n, timeout_sec=0.1)
    if "map" not in store or "cost" not in store:
        sys.exit("15 s 内没收到 /map 或 /global_costmap/costmap")

    m = store["map"]
    W, H, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    grid = np.array(m.data, dtype=np.int16).reshape(H, W)
    oi, oj = np.nonzero(grid >= 50)  # 占据格（未知区按非障碍处理）
    occ = np.stack([ox + (oj + 0.5) * res, oy + (oi + 0.5) * res], axis=1)

    def clearance(x, y):
        if not len(occ):
            return 99.0
        return float(np.sqrt(((occ - (x, y)) ** 2).sum(axis=1)).min())

    if a.make_pairs:
        c = store["cost"]
        cw, ch, cr = c.info.width, c.info.height, c.info.resolution
        cox, coy = c.info.origin.position.x, c.info.origin.position.y
        cost = np.array(c.data, dtype=np.int16).reshape(ch, cw)
        free = [(cox + (j + 0.5) * cr, coy + (i + 0.5) * cr)
                for i, j in zip(*np.nonzero((cost >= 0) & (cost < 30)))]
        free = [p for p in free if clearance(*p) >= 0.30]
        rnd = random.Random(a.seed)
        pairs = []
        while len(pairs) < a.make_pairs and free:
            s, g = rnd.choice(free), rnd.choice(free)
            if math.hypot(g[0] - s[0], g[1] - s[1]) >= 1.5:
                pairs.append({"start": s, "goal": g})
        json.dump(pairs, open(a.pairs, "w"), indent=1)
        print(f"生成 {len(pairs)} 对起终点 -> {a.pairs}")
    pairs = json.load(open(a.pairs))

    pc = n.create_client(GetParameters, a.ns + "/planner_server/get_parameters")
    planner = "unknown"
    if pc.wait_for_service(timeout_sec=3):
        f = pc.call_async(GetParameters.Request(names=["GridBased.plugin"]))
        rclpy.spin_until_future_complete(n, f, timeout_sec=3)
        if f.result() and f.result().values:
            planner = f.result().values[0].string_value

    ac = ActionClient(n, ComputePathToPose, a.ns + "/compute_path_to_pose")
    if not ac.wait_for_server(timeout_sec=5):
        sys.exit("找不到 /compute_path_to_pose")

    def pose(x, y):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.w = 1.0
        return p

    results = []
    for k, pr in enumerate(pairs):
        g = ComputePathToPose.Goal()
        g.start, g.goal = pose(*pr["start"]), pose(*pr["goal"])
        g.use_start, g.planner_id = True, "GridBased"
        fut = ac.send_goal_async(g)
        rclpy.spin_until_future_complete(n, fut, timeout_sec=5)
        h = fut.result()
        if h is None or not h.accepted:
            results.append({"ok": False, "why": "rejected"})
            continue
        rf = h.get_result_async()
        rclpy.spin_until_future_complete(n, rf, timeout_sec=10)
        r = rf.result()
        pts = [(p.pose.position.x, p.pose.position.y) for p in r.result.path.poses] if r else []
        if len(pts) < 2:
            results.append({"ok": False, "why": f"status {getattr(r, 'status', None)}"})
            continue
        L = sum(math.hypot(b[0] - a_[0], b[1] - a_[1]) for a_, b in zip(pts, pts[1:]))
        td, mx = turn_stats(pts)
        cl = [clearance(*p) for p in pts]
        pt = r.result.planning_time
        results.append({"ok": True, "len_m": L, "turn_deg": td, "max_step_deg": mx,
                        "min_clear_m": min(cl), "mean_clear_m": statistics.mean(cl),
                        "plan_ms": pt.sec * 1000 + pt.nanosec / 1e6, "n": len(pts), "path": pts})
        print(f"#{k:02d} {L:.2f} m 弯折 {td:.0f}° 最小离墙 {min(cl):.2f} m")
    json.dump({"planner": planner, "results": results}, open(a.out, "w"), indent=0)
    print(f"规划器 {planner}：完成 {sum(x['ok'] for x in results)}/{len(results)} -> {a.out}")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
