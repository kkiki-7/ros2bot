#!/usr/bin/env python3
"""把 slam_toolbox 存下的“点云感”栅格图优化成干净的二维平面图（纯离线，不碰 ROS 话题）。

用法（VM 上，需 numpy + opencv）：
    /usr/bin/python3 map_beautify.py ~/fishbot4wd_v2/maps/explore_raw_XXXX.yaml [--out-prefix 输出前缀]

输出：
    <prefix>_clean.pgm/.yaml  —— 同坐标系的干净导航图，可直接给 Nav2 / map_server 用
    <prefix>_floorplan.png    —— 墙体矢量化 + 主方向摆正的二维平面图（只看图用，坐标已旋转）
    <prefix>_compare.png      —— 原图 / 干净图 / 平面图 三联对比

算法流水线：
 1. 去噪：删掉面积小于 min_blob 的孤立障碍团（激光稀疏点、人腿、毛刺）。
 2. 墙体修补：小核闭运算把断续的墙点连成线，再把重影墙合并为统一厚度。
 3. 自由区整理：开运算切掉边缘细长“射线扇”，只保留与机器人起点连通的主自由区；
    把被墙/自由区包围的小块未知空洞填成自由。
 4. 平面图：Hough 直线拟合墙体，估计建筑主方向并旋转摆正，把近似水平/竖直的线段吸附为正交，
    在白底上画成等宽墙线，叠加浅色地面。
"""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np
import yaml

FREE, UNKNOWN, OCC = 254, 205, 0


def load(yaml_path):
    meta = yaml.safe_load(Path(yaml_path).read_text(encoding="utf-8"))
    img_path = Path(yaml_path).parent / meta["image"]
    img = cv2.imread(str(img_path), cv2.IMREAD_UNCHANGED)
    if img is None:
        raise SystemExit(f"读不到地图图片 {img_path}")
    occ = img < 50
    free = img > 230
    return meta, img, occ, free


def remove_small(mask, min_area):
    n, lab, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
    keep = np.zeros(n, bool)
    keep[1:] = stats[1:, cv2.CC_STAT_AREA] >= min_area
    return keep[lab]


def kernel(size):
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (size, size))


def skeleton(mask):
    """Zhang-Suen 细化（numpy 向量化）；有 opencv-contrib 时直接用 ximgproc。"""
    m = mask.astype(np.uint8)
    if hasattr(cv2, "ximgproc"):
        return cv2.ximgproc.thinning(m * 255) > 0
    img = np.pad(m, 1)
    while True:
        changed = False
        for step in (0, 1):
            P = [np.roll(np.roll(img, -dy, 0), -dx, 1) for dy, dx in
                 ((-1, 0), (-1, 1), (0, 1), (1, 1), (1, 0), (1, -1), (0, -1), (-1, -1))]
            p2, p3, p4, p5, p6, p7, p8, p9 = P
            B = sum(P)
            seq = P + [p2]
            A = sum(((seq[i] == 0) & (seq[i + 1] == 1)).astype(np.uint8) for i in range(8))
            if step == 0:
                c = (p2 * p4 * p6 == 0) & (p4 * p6 * p8 == 0)
            else:
                c = (p2 * p4 * p8 == 0) & (p2 * p6 * p8 == 0)
            rm = (img == 1) & (B >= 2) & (B <= 6) & (A == 1) & c
            if rm.any():
                img[rm] = 0
                changed = True
        if not changed:
            return img[1:-1, 1:-1].astype(bool)


def merge_segments(segs, ang_tol_deg, dist_tol, gap_tol, min_len):
    """把角度相近、平行距离近、首尾相接/重叠的线段聚成一条（投影到拟合方向取端点）。"""
    if segs is None:
        return []
    segs = [tuple(map(float, s)) for s in segs[:, 0]]
    ang_tol = math.radians(ang_tol_deg)

    def info(s):
        x1, y1, x2, y2 = s
        a = math.atan2(y2 - y1, x2 - x1) % math.pi
        return a, math.hypot(x2 - x1, y2 - y1)

    changed = True
    while changed:
        changed = False
        segs.sort(key=lambda s: -info(s)[1])
        out = []
        used = [False] * len(segs)
        for i, s in enumerate(segs):
            if used[i]:
                continue
            group = [s]
            used[i] = True
            a0, _ = info(s)
            d = np.array([math.cos(a0), math.sin(a0)])
            nrm = np.array([-d[1], d[0]])
            p0 = np.array(s[:2])
            t_lo = min(0.0, float(np.dot(np.array(s[2:]) - p0, d)))
            t_hi = max(0.0, float(np.dot(np.array(s[2:]) - p0, d)))
            for j in range(i + 1, len(segs)):
                if used[j]:
                    continue
                a1, _ = info(segs[j])
                da = abs(a1 - a0)
                if min(da, math.pi - da) > ang_tol:
                    continue
                q1, q2 = np.array(segs[j][:2]) - p0, np.array(segs[j][2:]) - p0
                if max(abs(np.dot(q1, nrm)), abs(np.dot(q2, nrm))) > dist_tol:
                    continue
                u1, u2 = sorted((float(np.dot(q1, d)), float(np.dot(q2, d))))
                if u1 > t_hi + gap_tol or u2 < t_lo - gap_tol:
                    continue
                group.append(segs[j])
                used[j] = True
                t_lo, t_hi = min(t_lo, u1), max(t_hi, u2)
                changed = True
            if len(group) == 1:
                out.append(s)
                continue
            pts = np.array([[g[0], g[1]] for g in group] + [[g[2], g[3]] for g in group])
            w = np.array([info(g)[1] for g in group] * 2) + 1e-6
            c = (pts * w[:, None]).sum(0) / w.sum()
            cov = np.cov((pts - c).T, aweights=w)
            vals, vecs = np.linalg.eigh(cov)
            dirv = vecs[:, np.argmax(vals)]
            t = (pts - c) @ dirv
            a, b = c + dirv * t.min(), c + dirv * t.max()
            out.append((a[0], a[1], b[0], b[1]))
        segs = out
    return [s for s in segs if math.hypot(s[2] - s[0], s[3] - s[1]) >= min_len]


def clean_grid(occ, free, origin_px, args):
    # 1) 去噪
    occ_c = remove_small(occ, args.min_blob)
    # 2) 墙体修补：闭运算连断点，再去掉闭运算后仍很小的碎块
    occ_c = cv2.morphologyEx(occ_c.astype(np.uint8), cv2.MORPH_CLOSE, kernel(args.wall_close)).astype(bool)
    occ_c = remove_small(occ_c, args.min_blob * 2)
    # 统一墙厚：Zhang-Suen 细化成单像素中心线，再膨胀到固定厚度（重影墙在闭运算后合并成一条骨架）
    occ_c = cv2.dilate(skeleton(occ_c).astype(np.uint8), kernel(args.wall_thick)).astype(bool)

    # 3) 自由区：开运算切掉射线扇，保留与起点连通的主区域
    free_o = cv2.morphologyEx(free.astype(np.uint8), cv2.MORPH_OPEN, kernel(args.ray_open)).astype(bool)
    free_o &= ~occ_c
    n, lab = cv2.connectedComponents(free_o.astype(np.uint8), connectivity=4)
    ox, oy = origin_px
    seed = 0
    if 0 <= oy < lab.shape[0] and 0 <= ox < lab.shape[1]:
        seed = lab[oy, ox]
    if seed == 0:  # 起点不在自由区：取最大连通块
        areas = np.bincount(lab.ravel())
        areas[0] = 0
        seed = int(np.argmax(areas))
    main_free = lab == seed
    # 开运算会把墙根附近一圈自由也吃掉，这里把原自由中贴着主区域的部分补回来
    grow = cv2.dilate(main_free.astype(np.uint8), kernel(args.ray_open)).astype(bool)
    main_free |= free & grow & ~occ_c
    # 填小块未知空洞：被（自由∪墙）包围、面积不大的未知区设为自由
    known = (main_free | occ_c).astype(np.uint8)
    region = cv2.morphologyEx(known, cv2.MORPH_CLOSE, kernel(args.hole_close)).astype(bool)
    holes = region & ~main_free & ~occ_c
    holes = holes & ~remove_small(holes, args.max_hole)  # 只填小洞，大块未知保留为未知
    main_free |= holes
    # 只保留与主自由区相邻的墙（远处孤立的墙段多半是射线扇末端的杂点）
    near = cv2.dilate(main_free.astype(np.uint8), kernel(7)).astype(bool)
    n, lab = cv2.connectedComponents(occ_c.astype(np.uint8), connectivity=8)
    touched = np.unique(lab[near & occ_c])
    occ_c = np.isin(lab, touched[touched > 0])

    out = np.full(occ.shape, UNKNOWN, np.uint8)
    out[main_free] = FREE
    out[occ_c] = OCC
    return out


def dominant_angle(lines):
    """以线段长度为权，求 90° 周期下的主方向（弧度，-45°~45°）。"""
    if lines is None or not len(lines):
        return 0.0
    acc = np.zeros(2)
    for x1, y1, x2, y2 in lines[:, 0]:
        ang = math.atan2(y2 - y1, x2 - x1)
        w = math.hypot(x2 - x1, y2 - y1)
        acc += w * np.array([math.cos(4 * ang), math.sin(4 * ang)])
    return math.atan2(acc[1], acc[0]) / 4


def floorplan(clean, scale, args):
    occ = (clean == OCC).astype(np.uint8) * 255
    free = (clean == FREE).astype(np.uint8) * 255
    lines = cv2.HoughLinesP(occ, 1, np.pi / 180, threshold=args.hough_votes,
                            minLineLength=args.min_line, maxLineGap=args.line_gap)
    theta = dominant_angle(lines)
    h, w = clean.shape
    big = max(h, w) * 2
    pad_y, pad_x = (big - h) // 2, (big - w) // 2
    center = (big / 2, big / 2)
    rot = cv2.getRotationMatrix2D(center, math.degrees(theta), 1.0)

    def warp(mask):
        canvas = np.zeros((big, big), np.uint8)
        canvas[pad_y:pad_y + h, pad_x:pad_x + w] = mask
        return cv2.warpAffine(canvas, rot, (big, big), flags=cv2.INTER_NEAREST)

    free_r, occ_r = warp(free), warp(occ)
    ys, xs = np.nonzero(free_r | occ_r)
    y0, y1, x0, x1 = ys.min() - 4, ys.max() + 5, xs.min() - 4, xs.max() + 5
    free_r, occ_r = free_r[y0:y1, x0:x1], occ_r[y0:y1, x0:x1]
    # 摆正后在墙骨架上拟合直线，合并重复线段，再把接近水平/竖直的吸附为正交
    skel = (skeleton(occ_r > 0) * 255).astype(np.uint8)
    raw = cv2.HoughLinesP(skel, 1, np.pi / 180, threshold=args.hough_votes,
                          minLineLength=args.min_line, maxLineGap=args.line_gap)
    segs = merge_segments(raw, args.merge_deg, args.merge_dist, args.merge_gap, args.min_line)
    covered = np.zeros_like(occ_r)
    for x1, y1, x2, y2 in segs:
        cv2.line(covered, (int(round(x1)), int(round(y1))), (int(round(x2)), int(round(y2))), 255, 5)
    H, W = occ_r.shape
    S = scale
    img = np.full((H * S, W * S, 3), 255, np.uint8)
    floor = cv2.resize(cv2.morphologyEx(free_r, cv2.MORPH_CLOSE, kernel(5)), (W * S, H * S),
                       interpolation=cv2.INTER_LINEAR)
    floor_c = (226, 238, 245)  # BGR 浅暖色地面
    img[floor > 127] = floor_c
    # 网格：每 1 m（画在地面之上，淡色）
    cell = int(round(S / args.resolution))
    grid_c = (215, 222, 228)
    for gx in range(0, W * S, cell):
        img[:, gx][floor[:, gx] > 127] = grid_c
    for gy in range(0, H * S, cell):
        img[gy, :][floor[gy, :] > 127] = grid_c
    # 未被直线覆盖的残余墙骨架（弧形墙、家具轮廓）用细灰线画
    resid = cv2.dilate(skel & ~covered, kernel(2))
    resid = cv2.resize(resid, (W * S, H * S), interpolation=cv2.INTER_NEAREST)
    img[cv2.dilate(resid, kernel(max(3, S // 2))) > 0] = (90, 90, 90)
    snap = math.radians(args.snap_deg)
    if segs:
        for x1, y1, x2, y2 in segs:
            ang = math.atan2(y2 - y1, x2 - x1)
            if abs(math.sin(ang)) < math.sin(snap):  # 近水平
                ym = (y1 + y2) // 2
                y1 = y2 = ym
            elif abs(math.cos(ang)) < math.sin(snap):  # 近竖直
                xm = (x1 + x2) // 2
                x1 = x2 = xm
            cv2.line(img, (int(x1 * S + S // 2), int(y1 * S + S // 2)),
                     (int(x2 * S + S // 2), int(y2 * S + S // 2)), (35, 35, 35),
                     max(3, S), cv2.LINE_AA)
    img = cv2.flip(img, 0)  # 图片 y 轴向下，翻转成“北朝上”的常规视角
    # 比例尺（翻转后再画，文字才是正的）
    cv2.line(img, (20, H * S - 20), (20 + cell, H * S - 20), (0, 0, 0), 3)
    cv2.putText(img, "1 m", (20, H * S - 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
    return img, math.degrees(theta), f"{0 if raw is None else len(raw)}→{len(segs)}"


def wall_position(occ_band_hist, lo, hi):
    """在 [lo, hi) 区间里找墙：取障碍投影最强的位置。"""
    lo, hi = max(0, lo), min(len(occ_band_hist), hi)
    if hi <= lo:
        return None
    return lo + int(np.argmax(occ_band_hist[lo:hi]))


def rect_map(clean, args):
    """长方形模式：按墙体主方向摆正 → 以墙线定出房间长方形 → 四面墙拉直 → 裁剪。
    返回 (rect_grid[行=y 向上], 旋转角°, 宽 m, 高 m)。rect_grid 是独立的新地图坐标系。"""
    res = args.resolution
    occ = (clean == OCC).astype(np.uint8) * 255
    skel = (skeleton(occ > 0) * 255).astype(np.uint8)
    lines = cv2.HoughLinesP(skel, 1, np.pi / 180, threshold=args.hough_votes,
                            minLineLength=args.min_line, maxLineGap=args.line_gap)
    theta = dominant_angle(lines)
    h, w = clean.shape
    big = int(math.hypot(h, w)) + 20
    canvas = np.full((big, big), UNKNOWN, np.uint8)
    py, px = (big - h) // 2, (big - w) // 2
    canvas[py:py + h, px:px + w] = clean
    rot = cv2.getRotationMatrix2D((big / 2, big / 2), math.degrees(theta), 1.0)
    g = cv2.warpAffine(canvas, rot, (big, big), flags=cv2.INTER_NEAREST, borderValue=UNKNOWN)

    free = g == FREE
    occ_r = g == OCC
    ys, xs = np.nonzero(free)
    # 自由区的稳健外包（去掉 2% 射线尖刺），再在其两侧 ±band 内找最强墙线作为长方形边
    x0, x1 = np.percentile(xs, [2, 98]).astype(int)
    y0, y1 = np.percentile(ys, [2, 98]).astype(int)
    band = int(round(args.rect_band / res))
    colh, rowh = occ_r.sum(0), occ_r.sum(1)
    L = wall_position(colh, x0 - band, x0 + band) or x0
    R = wall_position(colh, x1 - band, x1 + band) or x1
    B = wall_position(rowh, y0 - band, y0 + band) or y0
    T = wall_position(rowh, y1 - band, y1 + band) or y1

    out = np.full(g.shape, UNKNOWN, np.uint8)
    inner = np.zeros(g.shape, bool)
    inner[B + 1:T, L + 1:R] = True
    out[inner & free] = FREE
    # 长方形内的小块未知空洞（射线缝、家具阴影边）填成自由；大块未知（家具下方）保留
    holes = inner & ~free & ~occ_r
    holes &= ~remove_small(holes, args.rect_max_hole)
    out[holes] = FREE
    # 室内障碍（家具）：去掉贴着外墙 2 格内的毛刺，其余保留
    keep = occ_r & inner
    keep[B + 1:B + 3, :] = keep[T - 2:T, :] = False
    keep[:, L + 1:L + 3] = keep[:, R - 2:R] = False
    out[keep] = OCC
    # 四面直墙（厚 2 格）
    t = 2
    out[B - t + 1:B + 1, L - t + 1:R + t] = OCC
    out[T:T + t, L - t + 1:R + t] = OCC
    out[B - t + 1:T + t, L - t + 1:L + 1] = OCC
    out[B - t + 1:T + t, R:R + t] = OCC
    m = 4
    out = out[B - t - m:T + t + m, L - t - m:R + t + m]
    return out, math.degrees(theta), (R - L) * res, (T - B) * res


def render_rect(grid, args, width_m, height_m):
    S = args.scale
    H, W = grid.shape
    img = np.full((H * S, W * S, 3), 255, np.uint8)
    big = cv2.resize(grid, (W * S, H * S), interpolation=cv2.INTER_NEAREST)
    img[big == FREE] = (226, 238, 245)
    img[big == UNKNOWN] = (235, 235, 235)
    cell = int(round(S / args.resolution))
    for gx in range(0, W * S, cell):
        col = img[:, gx]
        col[big[:, gx] == FREE] = (210, 220, 228)
    for gy in range(0, H * S, cell):
        row = img[gy, :]
        row[big[gy, :] == FREE] = (210, 220, 228)
    img[big == OCC] = (40, 40, 40)
    img = cv2.flip(img, 0)
    pad = 60
    img = cv2.copyMakeBorder(img, pad, pad, pad, pad, cv2.BORDER_CONSTANT, value=(255, 255, 255))
    Hh, Ww = img.shape[:2]
    cv2.putText(img, f"{width_m:.2f} m", (Ww // 2 - 50, pad - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
    txt = np.full((40, 160, 3), 255, np.uint8)
    cv2.putText(txt, f"{height_m:.2f} m", (5, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 2, cv2.LINE_AA)
    txt = cv2.rotate(txt, cv2.ROTATE_90_COUNTERCLOCKWISE)
    y = Hh // 2 - 80
    img[y:y + 160, 8:48] = np.minimum(img[y:y + 160, 8:48], txt)
    cv2.line(img, (pad, Hh - 25), (pad + cell, Hh - 25), (0, 0, 0), 3)
    cv2.putText(img, "1 m", (pad + cell + 10, Hh - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2, cv2.LINE_AA)
    return img


def to_view(grid, scale):
    v = cv2.resize(grid, None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
    return cv2.cvtColor(v, cv2.COLOR_GRAY2BGR)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("yaml")
    ap.add_argument("--out-prefix")
    ap.add_argument("--min-blob", type=int, default=4, help="小于此格数的障碍团视为噪点")
    ap.add_argument("--wall-close", type=int, default=5)
    ap.add_argument("--wall-thick", type=int, default=3)
    ap.add_argument("--ray-open", type=int, default=5, help="切射线扇的开运算核（格）")
    ap.add_argument("--hole-close", type=int, default=9)
    ap.add_argument("--max-hole", type=int, default=60, help="小于此格数的未知空洞填为自由")
    ap.add_argument("--hough-votes", type=int, default=10)
    ap.add_argument("--min-line", type=int, default=6)
    ap.add_argument("--line-gap", type=int, default=6)
    ap.add_argument("--snap-deg", type=float, default=8.0)
    ap.add_argument("--merge-deg", type=float, default=6.0, help="合并线段的角度容差")
    ap.add_argument("--merge-dist", type=float, default=4.0, help="合并线段的平行距离容差（格）")
    ap.add_argument("--merge-gap", type=float, default=10.0, help="合并线段的首尾间隙容差（格）")
    ap.add_argument("--scale", type=int, default=6, help="平面图每格像素")
    ap.add_argument("--rect", action="store_true", help="长方形模式：摆正、以墙定边、四墙拉直并裁剪")
    ap.add_argument("--rect-band", type=float, default=0.6, help="在自由区外包 ±该距离(m) 内找墙")
    ap.add_argument("--rect-max-hole", type=int, default=400, help="长方形内小于此格数的未知空洞填为自由")
    args = ap.parse_args()

    meta, img, occ, free = load(args.yaml)
    args.resolution = float(meta["resolution"])
    ox, oy = meta["origin"][0], meta["origin"][1]
    h = img.shape[0]
    # pgm 第 0 行是地图最上方（y 最大）。先翻成“行号 = y 格”的栅格坐标处理，最后再翻回去保存。
    occ, free = occ[::-1], free[::-1]
    start_px = (int(round(-ox / args.resolution)), int(round(-oy / args.resolution)))
    clean = clean_grid(occ, free, start_px, args)

    prefix = Path(args.out_prefix) if args.out_prefix else Path(args.yaml).with_suffix("")
    prefix = Path(str(prefix).replace("_raw", ""))
    pgm = Path(f"{prefix}_clean.pgm")
    cv2.imwrite(str(pgm), clean[::-1])
    meta_out = dict(meta, image=pgm.name)
    Path(f"{prefix}_clean.yaml").write_text(yaml.safe_dump(meta_out, sort_keys=False), encoding="utf-8")

    plan, theta, nseg = floorplan(clean, args.scale, args)
    cv2.imwrite(f"{prefix}_floorplan.png", plan)

    s = 3
    a, b = to_view(img, s), to_view(clean[::-1], s)
    c = cv2.resize(plan, (int(plan.shape[1] * a.shape[0] / plan.shape[0]), a.shape[0]))
    gap = np.full((a.shape[0], 12, 3), 255, np.uint8)
    cmp_img = np.hstack([a, gap, b, gap, c])
    for x, t in ((10, "raw"), (a.shape[1] + 22, "clean (Nav2)"), (a.shape[1] * 2 + 34, "floor plan")):
        cv2.putText(cmp_img, t, (x, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 200), 2, cv2.LINE_AA)
    cv2.imwrite(f"{prefix}_compare.png", cmp_img)

    if args.rect:
        rect, rdeg, wm, hm = rect_map(clean, args)
        rpgm = Path(f"{prefix}_rect.pgm")
        cv2.imwrite(str(rpgm), rect[::-1])
        rmeta = dict(meta, image=rpgm.name, origin=[0.0, 0.0, 0.0])  # 独立坐标系：左下角为原点
        Path(f"{prefix}_rect.yaml").write_text(yaml.safe_dump(rmeta, sort_keys=False), encoding="utf-8")
        cv2.imwrite(f"{prefix}_rect.png", render_rect(rect, args, wm, hm))
        print(f"长方形：旋转 {rdeg:+.1f}°，房间 {wm:.2f} m × {hm:.2f} m → {rpgm}、{prefix}_rect.png")

    def stats(g):
        return {"free": int((g == FREE).sum()), "occ": int((g == OCC).sum()),
                "occ_blobs": int(cv2.connectedComponents((g == OCC).astype(np.uint8), connectivity=8)[0] - 1)}
    print("原图 ", stats(np.where(occ, OCC, np.where(free, FREE, UNKNOWN))))
    print("优化后", stats(clean))
    print(f"主方向旋转 {theta:+.1f}°，墙线 Hough 原始→合并后 {nseg} 条")
    print("输出：", pgm, f"{prefix}_clean.yaml", f"{prefix}_floorplan.png", f"{prefix}_compare.png")


if __name__ == "__main__":
    main()
