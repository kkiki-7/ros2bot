"""坐标变换、栅格字节化与路径几何计算纯函数。"""
import math

import numpy as np

from web_console.config import SCAN_WORLD_DECIMALS


def compute_scan_world(scan, lx, ly, lyaw, decimals=SCAN_WORLD_DECIMALS):
    """LaserScan -> 世界系 [[x, y], ...]（numpy 向量化；无效/超量程点丢弃）。"""
    r = np.asarray(scan.ranges, dtype=np.float64)
    idx = np.nonzero(np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max))[0]
    if idx.size == 0:
        return []
    r = r[idx]
    a = lyaw + scan.angle_min + idx * scan.angle_increment
    pts = np.empty((idx.size, 2), dtype=np.float64)
    pts[:, 0] = lx + r * np.cos(a)
    pts[:, 1] = ly + r * np.sin(a)
    return np.round(pts, decimals).tolist()


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def grid_bytes(data):
    """OccupancyGrid.data -> bytes（int8 补码）；兼容 array 与 list。"""
    try:
        return data.tobytes()
    except AttributeError:
        return bytes((v & 0xFF) for v in data)


def path_turn_deg(pts, step=0.10):
    """路径弯折度：按 step 米重采样后，相邻线段航向变化绝对值之和（度）。
    楼梯状折线数值大，顺滑路径数值小；直线约为 0。"""
    if len(pts) < 2:
        return 0.0
    res = [pts[0]]
    acc = 0.0
    for a, b in zip(pts, pts[1:]):
        acc += math.hypot(b[0] - a[0], b[1] - a[1])
        if acc >= step:
            res.append(b)
            acc = 0.0
    if res[-1] != pts[-1]:
        res.append(pts[-1])
    total = 0.0
    prev = None
    for a, b in zip(res, res[1:]):
        h = math.atan2(b[1] - a[1], b[0] - a[0])
        if prev is not None:
            total += abs((h - prev + math.pi) % (2 * math.pi) - math.pi)
        prev = h
    return math.degrees(total)
