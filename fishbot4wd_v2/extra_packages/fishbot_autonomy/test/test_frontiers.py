import math

import numpy as np

from fishbot_autonomy.frontiers import find_frontiers, inflate


def scene():
    grid = np.full((60,80), -1, dtype=np.int16)
    grid[10:50,10:50] = 0
    grid[10,10:50] = 100
    grid[49,10:50] = 100
    grid[10:50,10] = 100
    return grid


def test_goals_stay_inside_known_free_and_clear_of_obstacles():
    grid = scene()
    goals = find_frontiers(grid.ravel(),80,60,0.05,(0,0,0),(1.5,1.5))
    assert goals
    for goal in goals:
        x,y = int(goal["x"]/.05),int(goal["y"]/.05)
        assert grid[y,x] == 0
        assert not inflate(grid>=50,0.235/.05)[y,x]
        assert math.hypot(goal["x"]-1.5,goal["y"]-1.5) >= .35


def test_sealed_room_has_no_frontiers():
    grid = scene()
    grid[10:50,49] = 100
    assert not find_frontiers(grid.ravel(),80,60,.05,(0,0,0),(1.5,1.5))


def test_map_rotation_and_goal_blacklist():
    grid = scene()
    unrotated = find_frontiers(grid.ravel(),80,60,.05,(0,0,0),(1.5,1.5))
    rotated = find_frontiers(grid.ravel(),80,60,.05,(3,0,math.pi/2),(1.5,1.5))
    assert unrotated and rotated
    assert abs(rotated[0]["x"]-(3-unrotated[0]["y"])) < 1e-6
    assert abs(rotated[0]["y"]-unrotated[0]["x"]) < 1e-6
    blacklisted = [(g["x"],g["y"]) for g in unrotated]
    alternatives = find_frontiers(grid.ravel(),80,60,.05,(0,0,0),(1.5,1.5),blacklisted)
    assert all(math.hypot(g["x"]-bx,g["y"]-by) >= .35
               for g in alternatives for bx,by in blacklisted)


def test_robot_near_inflated_edge_within_035_still_finds_frontiers():
    grid = scene()
    # In scene(), row 10 is wall; safe zone starts around y = 10*0.05 + 0.25 = 0.75 m.
    # Place robot at y = 0.53 m (~0.22 m from safe, > old 0.20 m cutoff but <= 0.35 m).
    goals = find_frontiers(grid.ravel(), 80, 60, 0.05, (0, 0, 0), (1.5, 0.53))
    assert goals


def test_blacklist_radius_075_masks_nearby_frontiers():
    grid = scene()
    baseline = find_frontiers(grid.ravel(), 80, 60, 0.05, (0, 0, 0), (1.5, 1.5))
    assert baseline
    bl = [(baseline[0]["x"], baseline[0]["y"])]
    wider = find_frontiers(
        grid.ravel(), 80, 60, 0.05, (0, 0, 0), (1.5, 1.5),
        blacklist=bl, blacklist_radius=0.75,
    )
    assert all(
        math.hypot(g["x"] - bx, g["y"] - by) >= 0.75
        for g in wider for bx, by in bl
    )
