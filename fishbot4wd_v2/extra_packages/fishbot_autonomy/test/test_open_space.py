"""空旷模式（open_clearance）：窄缝里的前沿不选、不穿窄缝；关闭时与旧版一致。"""
import numpy as np

from fishbot_autonomy.frontiers import find_frontiers

RES = 0.05


def _room():
    # 8 m x 4 m：左半边开阔房间，右侧通过 0.7 m 宽窄缝连到未知区；上方开阔区直接接未知区
    g = np.zeros((80, 160), dtype=np.int16)  # y, x
    g[:, :] = -1
    g[10:70, 10:90] = 0            # 开阔房间 4 m x 3 m
    g[10:70, 90] = 100             # 右墙
    g[33:47, 90] = 0               # 墙上 0.7 m 窄缝
    g[33:47, 91:130] = 0           # 窄通道（只有 0.7 m 宽）
    g[32, 91:130] = 100
    g[47, 91:130] = 100
    g[69, 10:90] = 100             # 上墙
    g[69, 30:70] = 0               # 上墙 2 m 宽开口，外面是未知区（开阔前沿）
    g[9, 10:91] = 100              # 下墙
    g[10:70, 9] = 100              # 左墙
    return g


def _goals(g, clearance):
    return find_frontiers(g.flatten().tolist(), g.shape[1], g.shape[0], RES, (0.0, 0.0, 0.0),
                          (2.5, 2.0), robot_yaw=0.0, open_clearance=clearance)


def test_off_keeps_narrow_frontier():
    goals = _goals(_room(), 0.0)
    assert any(goal["x"] > 4.6 for goal in goals)  # 旧行为：窄通道里的前沿可选


def test_open_mode_skips_narrow_and_keeps_open():
    goals = _goals(_room(), 0.40)
    assert goals, "开阔开口处的前沿必须保留"
    assert all(goal["x"] < 4.5 for goal in goals)   # 不进窄通道
    assert any(goal["y"] > 2.9 for goal in goals)   # 选上方开阔开口


def test_open_goal_clearance():
    g = _room()
    occ = np.argwhere(g >= 50)
    for goal in _goals(g, 0.40):
        d = np.min(np.hypot((occ[:, 1] + 0.5) * RES - goal["x"], (occ[:, 0] + 0.5) * RES - goal["y"]))
        assert d >= 0.55 - RES
