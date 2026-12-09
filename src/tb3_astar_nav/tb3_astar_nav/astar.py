"""A* global planner on an occupancy grid.

The cost grid is built once per map: lethal cells (occupied / unknown when
unknown space is disallowed) become ``inf``, cells within the inflation
radius get an extra penalty that grows close to obstacles, everything else
costs 1.0.  A* is 8-connected, forbids diagonal corner cutting and uses the
octile distance as heuristic.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np

try:  # scipy is available on the course image, numpy fallback otherwise
    from scipy.ndimage import distance_transform_edt as _edt
except ImportError:  # pragma: no cover
    _edt = None

SQRT2 = math.sqrt(2.0)

NEIGHBOURS = (
    (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
    (-1, -1, SQRT2), (-1, 1, SQRT2), (1, -1, SQRT2), (1, 1, SQRT2),
)


@dataclass
class PlannerConfig:
    """Planner tuning, all lengths in metres."""

    robot_radius: float = 0.105      # TurtleBot3 Burger footprint radius
    safety_margin: float = 0.02      # extra clearance on top of the radius
    inflation_radius: float = 0.32   # soft cost ring around obstacles
    obstacle_penalty: float = 8.0    # cost weight inside the soft ring
    occupied_threshold: int = 65     # occupancy >= threshold is lethal
    allow_unknown: bool = False      # treat unknown cells as obstacles
    allow_diagonal: bool = True
    max_expansions: int = 400_000


def _distance_to_obstacles(blocked: np.ndarray, resolution: float) -> np.ndarray:
    """Euclidean distance (metres) from every cell to the nearest obstacle."""
    if not blocked.any():
        return np.full(blocked.shape, np.inf, dtype=np.float32)
    if _edt is not None:
        return (_edt(~blocked) * resolution).astype(np.float32)
    # Fallback: iterative dilation, adequate for small maps.
    distance = np.where(blocked, 0.0, np.inf)
    ring = blocked.copy()
    step = 0
    while ring.any() and step < max(blocked.shape):
        step += 1
        grown = ring.copy()
        grown[1:, :] |= ring[:-1, :]
        grown[:-1, :] |= ring[1:, :]
        grown[:, 1:] |= ring[:, :-1]
        grown[:, :-1] |= ring[:, 1:]
        new = grown & ~ring
        distance[new] = step * resolution
        ring = grown
    return distance


def build_cost_grid(grid_map, config: PlannerConfig) -> tuple[np.ndarray, np.ndarray]:
    """Return ``(cost, blocked)``; ``cost`` is ``inf`` on lethal cells."""
    occupancy = grid_map.occupancy
    blocked = occupancy >= config.occupied_threshold
    if not config.allow_unknown:
        blocked |= occupancy < 0

    distance = _distance_to_obstacles(blocked, grid_map.resolution)
    hard_radius = max(config.robot_radius + config.safety_margin,
                      grid_map.resolution)
    soft_radius = max(config.inflation_radius, hard_radius + grid_map.resolution)

    cost = np.ones(occupancy.shape, dtype=np.float32)
    ring = (~blocked) & (distance < soft_radius)
    if ring.any():
        ratio = (soft_radius - distance[ring]) / (soft_radius - hard_radius)
        cost[ring] += config.obstacle_penalty * np.clip(ratio, 0.0, 1.0)
    cost[blocked] = np.inf
    cost[distance < hard_radius - 1e-6] = np.inf
    return cost, blocked


def _octile(dr: int, dc: int) -> float:
    a, b = abs(dr), abs(dc)
    return (a + b) + (SQRT2 - 2.0) * min(a, b)


def astar_path(cost: np.ndarray, start: tuple[int, int],
               goal: tuple[int, int],
               config: PlannerConfig) -> list[tuple[int, int]] | None:
    """Plan from ``start`` to ``goal`` (row, col). Returns cells or ``None``."""
    height, width = cost.shape
    sr, sc = start
    gr, gc = goal
    if not (0 <= sr < height and 0 <= sc < width):
        return None
    if not (0 <= gr < height and 0 <= gc < width):
        return None
    if not np.isfinite(cost[sr, sc]) or not np.isfinite(cost[gr, gc]):
        return None

    offsets = NEIGHBOURS if config.allow_diagonal else NEIGHBOURS[:4]

    g_score = {start: 0.0}
    parent: dict[tuple[int, int], tuple[int, int]] = {}
    closed = np.zeros((height, width), dtype=bool)
    heap: list[tuple[float, float, tuple[int, int]]] = [
        (_octile(sr - gr, sc - gc), 0.0, start)]
    expansions = 0

    while heap:
        _, g_cur, current = heapq.heappop(heap)
        if closed[current]:
            continue
        if current == goal:
            path = [current]
            while current in parent:
                current = parent[current]
                path.append(current)
            path.reverse()
            return path
        closed[current] = True
        expansions += 1
        if expansions > config.max_expansions:
            return None

        cr, cc = current
        for dr, dc, step in offsets:
            nr, nc = cr + dr, cc + dc
            if not (0 <= nr < height and 0 <= nc < width):
                continue
            if closed[nr, nc]:
                continue
            cell_cost = cost[nr, nc]
            if not np.isfinite(cell_cost):
                continue
            if dr and dc:  # no corner cutting
                if not (np.isfinite(cost[cr, nc]) and np.isfinite(cost[nr, cc])):
                    continue
            tentative = g_cur + step * float(cell_cost)
            if tentative < g_score.get((nr, nc), math.inf) - 1e-9:
                g_score[(nr, nc)] = tentative
                parent[(nr, nc)] = current
                priority = tentative + _octile(nr - gr, nc - gc)
                heapq.heappush(heap, (priority, tentative, (nr, nc)))
    return None


def _line_of_sight(start: tuple[float, float], end: tuple[float, float],
                   blocked: np.ndarray, grid_map, step: float = 0.02) -> bool:
    distance = math.hypot(end[0] - start[0], end[1] - start[1])
    samples = max(2, int(distance / step))
    for i in range(samples + 1):
        ratio = i / samples
        x = start[0] + (end[0] - start[0]) * ratio
        y = start[1] + (end[1] - start[1]) * ratio
        row, col = grid_map.world_to_grid(x, y)
        if not grid_map.in_bounds(row, col) or blocked[row, col]:
            return False
    return True


def smooth_path(points: list[tuple[float, float]], blocked: np.ndarray,
                grid_map) -> list[tuple[float, float]]:
    """String-pulling: remove points while line of sight is collision free."""
    if len(points) < 3:
        return list(points)
    result = [points[0]]
    anchor = 0
    while anchor < len(points) - 1:
        best = anchor + 1
        for candidate in range(len(points) - 1, anchor, -1):
            if _line_of_sight(points[anchor], points[candidate], blocked, grid_map):
                best = candidate
                break
        result.append(points[best])
        anchor = best
    return result


def resample_path(points: list[tuple[float, float]],
                  spacing: float = 0.05) -> list[tuple[float, float]]:
    """Insert intermediate points so consecutive points are ~``spacing`` apart."""
    if len(points) < 2:
        return list(points)
    result = [points[0]]
    for start, end in zip(points, points[1:]):
        segment = math.hypot(end[0] - start[0], end[1] - start[1])
        steps = max(1, int(math.ceil(segment / spacing)))
        for i in range(1, steps + 1):
            ratio = i / steps
            result.append((start[0] + (end[0] - start[0]) * ratio,
                           start[1] + (end[1] - start[1]) * ratio))
    return result
