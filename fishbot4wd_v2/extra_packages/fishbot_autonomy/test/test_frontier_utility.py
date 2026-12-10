"""2026-12-10 前沿效用改进：转向惩罚 + 信息增益 + 目标离障间距（只在传入 robot_yaw 时生效）。"""
import math

import numpy as np

from fishbot_autonomy.frontiers import find_frontiers


def corridor():
    """东西向 1 m 宽走廊，两端都通向未知区，机器人在正中间 (3.0, 1.0)。"""
    grid = np.full((40, 120), -1, dtype=np.int16)
    grid[10:30, 20:100] = 0
    grid[9, 20:100] = 100
    grid[30, 20:100] = 100
    return grid


def test_without_yaw_behaviour_is_unchanged():
    goals = find_frontiers(corridor().ravel(), 120, 40, 0.05, (0, 0, 0), (3.0, 1.0))
    assert len(goals) == 2
    assert all("turn" not in g for g in goals)


def test_heading_penalty_prefers_frontier_in_front():
    data = corridor().ravel()
    facing_east = find_frontiers(data, 120, 40, 0.05, (0, 0, 0), (3.0, 1.0), robot_yaw=0.0)
    facing_west = find_frontiers(data, 120, 40, 0.05, (0, 0, 0), (3.0, 1.0), robot_yaw=math.pi)
    assert facing_east[0]["x"] > 3.0
    assert facing_west[0]["x"] < 3.0
    assert facing_east[0]["turn"] < 0.5


def test_goals_keep_clearance_from_clutter():
    grid = corridor()
    grid[17:23, 90:92] = 100   # 东端出口附近一堆杂物
    goals = find_frontiers(grid.ravel(), 120, 40, 0.05, (0, 0, 0), (3.0, 1.0), robot_yaw=0.0)
    assert goals
    ys, xs = np.nonzero(grid >= 50)
    for g in goals:
        gx, gy = int(g["x"] / 0.05), int(g["y"] / 0.05)
        assert np.min(np.hypot(xs - gx, ys - gy)) * 0.05 >= 0.35 - 0.05


def test_information_gain_prefers_larger_unknown_area():
    grid = corridor()
    grid[:, 100:] = 0          # 东端外侧大部分已知，只剩一条窄缝未知
    grid[19:21, 100:104] = -1
    grid[9, 100:] = 100
    grid[30, 100:] = 100
    goals = find_frontiers(grid.ravel(), 120, 40, 0.05, (0, 0, 0), (3.0, 1.0),
                           robot_yaw=math.pi / 2)  # 朝北：两端转向代价相同
    assert goals[0]["x"] < 3.0  # 西端未知区大得多
    assert goals[0]["gain_m2"] > goals[-1]["gain_m2"]


def test_fence_keeps_goals_inside_rectangle():
    """起点 (3.0,1.0) 朝东：向前只允许 1.0 m，东端前沿（约 x=4.95）必须被围栏排除。"""
    from fishbot_autonomy.frontiers import inside_fence
    fence = (3.0, 1.0, 0.0, 1.0, 3.0, 2.0, 2.0)
    goals = find_frontiers(corridor().ravel(), 120, 40, 0.05, (0, 0, 0), (3.0, 1.0),
                           robot_yaw=0.0, fence=fence)
    assert goals
    for g in goals:
        assert inside_fence(g["x"], g["y"], fence)
        assert g["x"] < 3.0  # 只剩西端（车后方 3 m 内）的前沿


def test_fence_rotated_frame():
    from fishbot_autonomy.frontiers import inside_fence
    fence = (0.0, 0.0, math.pi / 2, 1.5, 3.0, 2.5, 2.5)  # 起点朝北
    assert inside_fence(0.0, 1.4, fence) and not inside_fence(0.0, 1.6, fence)
    assert inside_fence(0.0, -2.9, fence) and not inside_fence(0.0, -3.1, fence)
    assert inside_fence(-2.4, 0.0, fence) and not inside_fence(-2.6, 0.0, fence)
