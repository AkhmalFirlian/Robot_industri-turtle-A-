#!/usr/bin/env python3
"""Offline A* preview / sanity check (no ROS required).

Examples
--------
    python3 tools/plan_preview.py --goal 1.0 1.0
    python3 tools/plan_preview.py --goal 1 1 --goal -1 2 --save /tmp/preview.png
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'tb3_astar_nav'))

from tb3_astar_nav.astar import (PlannerConfig, astar_path, build_cost_grid,
                                 resample_path, smooth_path)
from tb3_astar_nav.grid_map import GridMap


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', default=str(
        ROOT / 'src/tb3_astar_nav/maps/turtlebot3_world.yaml'))
    parser.add_argument('--start', nargs=2, type=float, default=[-2.0, -0.5])
    parser.add_argument('--goal', nargs=2, type=float, action='append',
                        default=None)
    parser.add_argument('--save', default='')
    parser.add_argument('--robot-radius', type=float, default=0.105)
    parser.add_argument('--inflation', type=float, default=0.32)
    parser.add_argument('--allow-unknown', action='store_true')
    args = parser.parse_args()

    if not args.goal:
        args.goal = [[1.0, 1.0]]

    grid = GridMap.from_yaml(args.map)
    config = PlannerConfig(robot_radius=args.robot_radius,
                           inflation_radius=args.inflation,
                           allow_unknown=args.allow_unknown)
    cost, blocked = build_cost_grid(grid, config)

    start_world = (args.start[0], args.start[1])
    start = grid.world_to_grid(*start_world)
    print(f'map {grid.width}x{grid.height} @ {grid.resolution} m/cell, '
          f'origin {grid.origin}')
    print(f'start {start_world} -> cell {start}, '
          f'occupancy {grid.occupancy[start]}')
    if not np.isfinite(cost[start]):
        print('ERROR: start cell is blocked / inflated')
        return 1

    overlay = None
    if args.save:
        # Draw straight on the image orientation (row 0 = top).
        overlay = np.full_like(grid.occupancy, 128, dtype=np.uint8)
        overlay[grid.occupancy == 0] = 250
        overlay[grid.occupancy >= 65] = 0

    total_length = 0.0
    for index, goal_world in enumerate(args.goal, start=1):
        goal = grid.world_to_grid(*goal_world)
        print(f'goal {index} {goal_world} -> cell {goal}, '
              f'occupancy {grid.occupancy[goal]}')
        if not grid.in_bounds(*goal):
            print('ERROR: goal outside map')
            return 1
        if not np.isfinite(cost[goal]):
            print('ERROR: goal cell is blocked / inflated')
            return 1
        cells = astar_path(cost, start, goal, config)
        if cells is None:
            print('ERROR: no path found')
            return 1
        points = [grid.grid_to_world(r, c) for r, c in cells]
        points[0] = start_world
        points[-1] = tuple(goal_world)
        points = resample_path(smooth_path(points, ~np.isfinite(cost), grid))
        length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        total_length += length
        print(f'  path: {len(cells)} cells, {len(points)} points, '
              f'{length:.2f} m')

        if overlay is not None:
            for x, y in points:
                row, col = grid.world_to_grid(x, y)
                for dr in range(-1, 2):
                    for dc in range(-1, 2):
                        rr, cc = row + dr, col + dc
                        if 0 <= rr < grid.height and 0 <= cc < grid.width:
                            overlay[rr, cc] = 100
            row, col = grid.world_to_grid(*goal_world)
            overlay[max(0, row - 2):row + 3, max(0, col - 2):col + 3] = 60
        start = goal
        start_world = (goal_world[0], goal_world[1])

    print(f'total path length: {total_length:.2f} m')

    if overlay is not None:
        try:
            import cv2
            row, col = grid.world_to_grid(*args.start)
            overlay[max(0, row - 2):row + 3,
                    max(0, col - 2):col + 3] = 20
            cv2.imwrite(args.save, overlay)
            print(f'preview saved to {args.save}')
        except ImportError:
            print('install python3-opencv to save a preview image')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
