"""Find reachable free-space goals near mapped/unknown boundaries."""
from collections import deque
import math

import numpy as np


def inflate(mask, radius):
    """Euclidean disk dilation, with no wraparound at map edges."""
    height, width = mask.shape
    result = np.zeros_like(mask)
    limit = int(math.ceil(radius))
    for dy in range(-limit, limit+1):
        for dx in range(-limit, limit+1):
            if dx*dx+dy*dy > radius*radius:
                continue
            ys, ye = max(0,dy), min(height,height+dy)
            xs, xe = max(0,dx), min(width,width+dx)
            if ys < ye and xs < xe:
                result[ys:ye,xs:xe] |= mask[ys-dy:ye-dy,xs-dx:xe-dx]
    return result


def components(mask):
    remaining = set(map(tuple, np.argwhere(mask)))
    while remaining:
        seed = remaining.pop()
        cluster = [seed]
        queue = deque([seed])
        while queue:
            y,x = queue.popleft()
            for dy in (-1,0,1):
                for dx in (-1,0,1):
                    point = (y+dy,x+dx)
                    if point in remaining:
                        remaining.remove(point)
                        cluster.append(point)
                        queue.append(point)
        yield np.asarray(cluster)


# 2026-12-10 效用改进（只在传入 robot_yaw 时启用，旧调用与旧测试行为不变）：
# score(越小越好) = 原路径/距离代价 + HEADING_WEIGHT·|转向角| − min(GAIN_WEIGHT·信息增益, GAIN_CAP)
# 参考 González-Baños & Latombe 效用 U=G·e^{-λC} 与带转向惩罚的加性形式 U=γG−αd−β|Δθ|。
# 实测本车原地转速约 0.11 rad/s、直行 0.12 m/s：转 1 rad ≈ 走 1.1 m，取 0.6 m/rad 偏保守。
HEADING_WEIGHT = 0.6     # m / rad
GAIN_RADIUS = 1.5        # m，目标点周围统计未知格的半窗口（近似雷达在该点能新看到的区域）
GAIN_WEIGHT = 0.15       # m / m²
GAIN_CAP = 1.0           # m，信息增益最多抵消 1 m 代价，避免为大块未知区长途奔袭
GOAL_CLEARANCE = 0.35    # m，目标点到最近障碍的最小距离（路径本身仍按 0.235 m 膨胀）
OPEN_GOAL_EXTRA = 0.15   # m，空旷模式下目标点比通行要求再多留的离障距离


def unknown_area(unknown, x, y, resolution, radius=GAIN_RADIUS):
    """目标格 (x, y) 周围 (2r)² 方窗内未知区面积（m²），切片求和。"""
    r = max(1, int(round(radius / resolution)))
    h, w = unknown.shape
    y0, y1, x0, x1 = max(0, y-r), min(h, y+r+1), max(0, x-r), min(w, x+r+1)
    return float(unknown[y0:y1, x0:x1].sum()) * resolution * resolution


def inside_fence(x, y, fence):
    """长方形电子围栏：fence=(cx, cy, cyaw, forward, back, left, right)，以起点位姿为原点，
    车头方向为 +x。forward/back/left/right 均为正的距离（m）。x、y 可为 numpy 数组。"""
    cx, cy, cyaw, fwd, back, left, right = fence
    c, s = math.cos(cyaw), math.sin(cyaw)
    dx, dy = np.asarray(x) - cx, np.asarray(y) - cy
    lx, ly = c*dx + s*dy, -s*dx + c*dy
    return (lx <= fwd) & (lx >= -back) & (ly <= left) & (ly >= -right)


def find_frontiers(data, width, height, resolution, origin, robot, blacklist=(), robot_yaw=None,
                   fence=None, open_clearance=0.0, blacklist_radius=0.35):
    """open_clearance>0 为“空旷模式”（2026-12-11）：可达性只沿离障碍 ≥ open_clearance 的格子扩展，
    目标点离障碍 ≥ open_clearance+OPEN_GOAL_EXTRA。窄缝、桌椅间、杂物堆附近的前沿既不会被选为目标，
    也不会成为通往目标的必经路线。0 表示关闭，行为与旧版完全一致。"""
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    free = (grid >= 0) & (grid <= 20)
    unknown = grid < 0
    # Obstacles plus map boundary are inflated to fit the physical robot.
    occupied = grid >= 50
    safe = free & ~inflate(occupied,0.235/resolution) & ~inflate(~free,0.18/resolution)
    if open_clearance > 0:
        safe &= ~inflate(occupied, open_clearance/resolution)
    border = max(1,int(math.ceil(0.18/resolution)))
    safe[:border,:] = safe[-border:,:] = False
    safe[:,:border] = safe[:,-border:] = False
    ox, oy, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = robot[0]-ox, robot[1]-oy
    rx, ry = int(math.floor((c*dx+s*dy)/resolution)), int(math.floor((-s*dx+c*dy)/resolution))
    if not (0 <= rx < width and 0 <= ry < height):
        return []
    if not safe[ry, rx]:
        nearby = np.argwhere(safe)
        if not len(nearby):
            return []
        squared = (nearby[:, 0]-ry)**2 + (nearby[:, 1]-rx)**2
        iy, ix = nearby[int(np.argmin(squared))]
        if math.hypot(ix-rx, iy-ry)*resolution > 0.35:
            return []
        rx, ry = int(ix), int(iy)
    reachable = np.zeros_like(free)
    cost = np.full(grid.shape, np.inf)
    queue = deque([(rx, ry)])
    reachable[ry, rx] = True
    cost[ry, rx] = 0
    while queue:
        x, y = queue.popleft()
        for nx, ny in ((x-1,y), (x+1,y), (x,y-1), (x,y+1)):
            if 0 <= nx < width and 0 <= ny < height and safe[ny,nx] and not reachable[ny,nx]:
                reachable[ny,nx] = True
                cost[ny,nx] = cost[y,x]+resolution
                queue.append((nx,ny))
    frontier = free & inflate(unknown,1)
    # 新模式下目标点离障碍至少 GOAL_CLEARANCE：路径可经过 0.235 m 安全区，
    # 但终点不放在杂物缝里，避免 RPP 反复“collision ahead”耗尽恢复次数。
    goal_ok = ~inflate(occupied, GOAL_CLEARANCE/resolution) if robot_yaw is not None else True
    if open_clearance > 0:
        goal_ok = goal_ok & ~inflate(occupied, (open_clearance+OPEN_GOAL_EXTRA)/resolution)
    reach_r = 0.6 / resolution
    reach_r2, pad = reach_r * reach_r, int(math.ceil(reach_r))
    base_valid = reachable & (cost >= 0.25) & goal_ok
    goals = []
    for cells in components(frontier):
        size = len(cells)
        if size < 5:
            continue
        cy_all, cx_all = cells[:, 0], cells[:, 1]
        y0, y1 = max(0, int(cy_all.min()) - pad), min(height, int(cy_all.max()) + pad + 1)
        x0, x1 = max(0, int(cx_all.min()) - pad), min(width, int(cx_all.max()) + pad + 1)
        ys, xs = np.nonzero(base_valid[y0:y1, x0:x1])
        if not len(xs):
            continue
        ys, xs = ys + y0, xs + x0
        mx, my = (xs+0.5)*resolution, (ys+0.5)*resolution
        world_x, world_y = ox+c*mx-s*my, oy+s*mx+c*my
        # Manhattan path length can exceed 25 cm while the actual goal lies
        # inside the controller's 15 cm tolerance. Require real displacement.
        eligible = np.hypot(world_x-robot[0], world_y-robot[1]) >= 0.35
        for bx, by in blacklist:
            eligible &= np.hypot(world_x-bx, world_y-by) >= blacklist_radius
        if fence is not None:
            eligible &= inside_fence(world_x, world_y, fence)
        ys, xs = ys[eligible], xs[eligible]
        if not len(xs):
            continue
        min_sq = np.full(len(xs), np.iinfo(np.int64).max, dtype=np.int64)
        step = max(1, 2_000_000 // len(xs))
        for i in range(0, size, step):
            d2 = (ys[:, None] - cy_all[i:i+step])**2 + (xs[:, None] - cx_all[i:i+step])**2
            np.minimum(min_sq, d2.min(axis=1), out=min_sq)
        in_reach = min_sq <= reach_r2
        ys, xs, min_sq = ys[in_reach], xs[in_reach], min_sq[in_reach]
        if not len(xs):
            continue
        distances = np.sqrt(min_sq) * resolution
        scores = cost[ys,xs] + 2*distances
        selected = int(np.argmin(scores))
        x, y = int(xs[selected]), int(ys[selected])
        mx, my = (x+0.5)*resolution, (y+0.5)*resolution
        wx, wy = ox+c*mx-s*my, oy+s*mx+c*my
        # A 360-degree scanner does not need a final spin toward a centroid.
        heading = math.atan2(wy-robot[1], wx-robot[0])
        score = float(scores[selected])-min(size*resolution,2.0)*0.3
        goal = {"x": float(wx), "y": float(wy), "yaw": heading,
                "path_distance": float(cost[y,x]), "frontier_cells": size}
        if robot_yaw is not None:
            turn = abs(math.atan2(math.sin(heading-robot_yaw), math.cos(heading-robot_yaw)))
            gain = unknown_area(unknown, x, y, resolution)
            score += HEADING_WEIGHT*turn - min(GAIN_WEIGHT*gain, GAIN_CAP)
            goal["turn"] = turn
            goal["gain_m2"] = gain
        goal["score"] = score
        goals.append(goal)
    return sorted(goals, key=lambda goal: goal["score"])
