"""Unit tests for the A* core (no ROS runtime required)."""

import math

import numpy as np
import pytest

from tb3_astar_nav.astar import (PlannerConfig, astar_path, build_cost_grid,
                                 resample_path, smooth_path)
from tb3_astar_nav.grid_map import GridMap


def make_grid(occupancy, resolution=0.1):
    return GridMap(np.asarray(occupancy, dtype=np.int8), resolution,
                   (0.0, 0.0, 0.0))


def test_straight_path_in_empty_grid():
    grid = make_grid(np.zeros((20, 20)))
    cost, _ = build_cost_grid(grid, PlannerConfig(robot_radius=0.0,
                                                  safety_margin=0.0,
                                                  inflation_radius=0.0))
    path = astar_path(cost, (0, 0), (9, 9), PlannerConfig())
    assert path is not None
    assert path[0] == (0, 0)
    assert path[-1] == (9, 9)
    assert len(path) == 10  # pure diagonal, 9 moves


def test_path_detours_around_wall():
    occupancy = np.zeros((21, 21), dtype=np.int8)
    occupancy[0:16, 10] = 100  # wall with a gap near the bottom
    grid = make_grid(occupancy)
    config = PlannerConfig(robot_radius=0.05, safety_margin=0.0,
                           inflation_radius=0.1)
    cost, _ = build_cost_grid(grid, config)
    path = astar_path(cost, (2, 2), (18, 2), config)
    assert path is not None
    assert all(occupancy[r, c] != 100 for r, c in path)
    assert any(r > 15 for r, _ in path)  # it used the gap


def test_goal_inside_obstacle_has_no_path():
    occupancy = np.zeros((10, 10), dtype=np.int8)
    occupancy[5, 5] = 100
    grid = make_grid(occupancy)
    config = PlannerConfig(robot_radius=0.0, safety_margin=0.0,
                           inflation_radius=0.0)
    cost, _ = build_cost_grid(grid, config)
    assert astar_path(cost, (0, 0), (5, 5), config) is None


def test_inflation_blocks_cells_close_to_walls():
    occupancy = np.zeros((20, 20), dtype=np.int8)
    occupancy[:, 10] = 100
    grid = make_grid(occupancy, resolution=0.05)
    config = PlannerConfig(robot_radius=0.10, safety_margin=0.02,
                           inflation_radius=0.25)
    cost, _ = build_cost_grid(grid, config)
    # Two cells (0.10 m) away from the wall must be lethal: 0.12 m radius.
    assert not np.isfinite(cost[5, 8])
    # Ten cells (0.50 m) away stays reachable.
    assert np.isfinite(cost[5, 0])


def test_smoothed_path_keeps_clearance():
    occupancy = np.zeros((40, 40), dtype=np.int8)
    occupancy[0:30, 20] = 100
    grid = make_grid(occupancy, resolution=0.05)
    config = PlannerConfig(robot_radius=0.10, safety_margin=0.02,
                           inflation_radius=0.25)
    cost, _ = build_cost_grid(grid, config)
    lethal = ~np.isfinite(cost)
    cells = astar_path(cost, (5, 5), (35, 35), config)
    points = [grid.grid_to_world(r, c) for r, c in cells]
    path = resample_path(smooth_path(points, lethal, grid), spacing=0.05)
    for x, y in path:
        row, col = grid.world_to_grid(x, y)
        assert not lethal[row, col]


def test_resample_spacing():
    points = [(0.0, 0.0), (1.0, 0.0)]
    sampled = resample_path(points, spacing=0.1)
    assert math.isclose(sampled[0][0], 0.0)
    assert math.isclose(sampled[-1][0], 1.0)
    for a, b in zip(sampled, sampled[1:]):
        assert math.dist(a, b) <= 0.1001
