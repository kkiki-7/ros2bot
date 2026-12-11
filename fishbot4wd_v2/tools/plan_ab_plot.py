#!/usr/bin/env python3
"""把 plan_ab_compare.py 的结果画到地图上（PIL，不依赖 matplotlib）。

用法：python3 plan_ab_plot.py out.png a.json b.json [c.json] [--pairs 0,1,3]
底图：/map（白=空闲 黑=障碍 灰=未知），/global_costmap/costmap 的致命区（含禁行带）淡红、膨胀区淡黄。
每个结果文件一种颜色；起点绿点、终点紫点。
"""
import argparse
import json
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from PIL import Image, ImageDraw
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

COLORS = [(220, 38, 38), (37, 99, 235), (22, 163, 74), (217, 119, 6)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("out")
    ap.add_argument("files", nargs="+")
    ap.add_argument("--pairs", default="")
    ap.add_argument("--scale", type=int, default=6)
    a = ap.parse_args()
    runs = [json.load(open(f, encoding="utf-8")) for f in a.files]
    pick = [int(x) for x in a.pairs.split(",") if x != ""]

    rclpy.init()
    n = rclpy.create_node("plan_ab_plot")
    S = {}
    n.create_subscription(OccupancyGrid, "/map", lambda m: S.__setitem__("map", m),
                          QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                     reliability=ReliabilityPolicy.RELIABLE))
    n.create_subscription(OccupancyGrid, "/global_costmap/costmap", lambda m: S.__setitem__("cost", m),
                          QoSProfile(depth=1))
    t = time.time()
    while time.time() - t < 15 and not ("map" in S and "cost" in S):
        rclpy.spin_once(n, timeout_sec=0.1)
    m, c = S["map"], S["cost"]
    W, H, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    g = np.array(m.data, dtype=np.int16).reshape(H, W)
    img = np.full((H, W, 3), 160, np.uint8)
    img[(g >= 0) & (g < 50)] = (255, 255, 255)
    img[g >= 50] = (20, 20, 20)
    cg = np.array(c.data, dtype=np.int16).reshape(c.info.height, c.info.width)
    cres, cox, coy = c.info.resolution, c.info.origin.position.x, c.info.origin.position.y
    for i, j in zip(*np.nonzero(cg > 0)):
        mi = int((coy + (i + 0.5) * cres - oy) / res)
        mj = int((cox + (j + 0.5) * cres - ox) / res)
        if 0 <= mi < H and 0 <= mj < W and (img[mi, mj] == 255).all():
            img[mi, mj] = (255, 200, 200) if cg[i, j] >= 253 else (255, 243, 205)
    known = np.argwhere(g >= 0)
    (i0, j0), (i1, j1) = known.min(0) - 10, known.max(0) + 10
    i0, j0 = max(i0, 0), max(j0, 0)
    crop = img[i0:i1, j0:j1][::-1]  # 地图 y 向上
    s = a.scale
    im = Image.fromarray(crop).resize((crop.shape[1] * s, crop.shape[0] * s), Image.NEAREST)
    d = ImageDraw.Draw(im)
    ch = crop.shape[0]

    def px(x, y):
        return ((x - ox) / res - j0) * s, (ch - ((y - oy) / res - i0)) * s

    idx = pick or range(len(runs[0]["results"]))
    for k, r in enumerate(runs):
        for i in idx:
            rr = r["results"][i]
            if rr.get("ok"):
                d.line([px(*p) for p in rr["path"]], fill=COLORS[k % 4], width=3)
    for i in idx:
        p0 = runs[0]["results"][i]
        if p0.get("ok"):
            sx, sy = px(*p0["path"][0])
            gx, gy = px(*p0["path"][-1])
            d.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], fill=(22, 163, 74))
            d.ellipse([gx - 6, gy - 6, gx + 6, gy + 6], fill=(147, 51, 234))
            d.text((gx + 8, gy - 6), f"#{i}", fill=(0, 0, 0))
    y = 4
    for k, r in enumerate(runs):
        d.rectangle([4, y, 24, y + 10], fill=COLORS[k % 4])
        d.text((30, y - 1), r["planner"].split("::")[-1] + f"  ({a.files[k]})", fill=(0, 0, 0))
        y += 16
    im.save(a.out)
    print("saved", a.out, im.size)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
