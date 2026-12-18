"""Coverage planning on an occupancy grid, with no ROS dependency so it can be tested and simulated.

Pipeline: occupancy grid -> coarse grid of robot-sized cells -> cells reachable from the robot ->
wavefront coverage order. When the sweep gets boxed in, the robot travels to the nearest
unvisited cell *through free space* (breadth-first search), so it follows corridors and doors
instead of jumping through walls. Every step of the returned path moves to a 4-neighbour.
"""

from __future__ import annotations

from collections import deque

import numpy as np

FREE_MAX = 25  # occupancy values 0..25 count as free; -1 (unknown) and anything above count as blocked
STEPS = ((1, 0), (-1, 0), (0, 1), (0, -1))


def _dilate(mask: np.ndarray, radius: int) -> np.ndarray:
    """Square dilation by `radius` pixels with numpy only."""
    if radius <= 0:
        return mask.copy()
    out = mask.copy()
    padded = np.pad(mask, radius, constant_values=True)
    h, w = mask.shape
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            out |= padded[radius + dr : radius + dr + h, radius + dc : radius + dc + w]
    return out


def coarse_free(
    occupancy: np.ndarray, resolution: float, cell_size: float = 0.4, robot_radius: float = 0.2
) -> np.ndarray:
    """Free coarse cells: the robot centred on the cell touches no obstacle and no unknown space.

    `occupancy` is the OccupancyGrid data reshaped to (height, width), row 0 at the map origin.
    """
    blocked = (occupancy < 0) | (occupancy > FREE_MAX)
    blocked = _dilate(blocked, int(np.ceil(robot_radius / resolution)))
    k = max(1, int(round(cell_size / resolution)))
    rows, cols = occupancy.shape[0] // k, occupancy.shape[1] // k
    centres = blocked[k // 2 : rows * k : k, k // 2 : cols * k : k]
    return ~centres


def bfs(free: np.ndarray, start: tuple[int, int]) -> np.ndarray:
    """Steps from `start` to every free cell through free cells; -1 where unreachable."""
    dist = np.full(free.shape, -1, dtype=int)
    if not free[start]:
        return dist
    dist[start] = 0
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        for dr, dc in STEPS:
            n = (r + dr, c + dc)
            if 0 <= n[0] < free.shape[0] and 0 <= n[1] < free.shape[1] and free[n] and dist[n] < 0:
                dist[n] = dist[r, c] + 1
                queue.append(n)
    return dist


def _path_to_nearest(free: np.ndarray, start: tuple[int, int], todo: np.ndarray) -> list[tuple[int, int]]:
    """Shortest 4-connected path from `start` to the closest cell with `todo` set (start excluded)."""
    parent = {start: None}
    queue = deque([start])
    while queue:
        cell = queue.popleft()
        if cell != start and todo[cell]:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1][1:]
        r, c = cell
        for dr, dc in STEPS:
            n = (r + dr, c + dc)
            if 0 <= n[0] < free.shape[0] and 0 <= n[1] < free.shape[1] and free[n] and n not in parent:
                parent[n] = cell
                queue.append(n)
    return []


def plan_coverage(free: np.ndarray, start: tuple[int, int]) -> list[tuple[int, int]]:
    """Cell sequence that visits every cell reachable from `start`, moving one 4-neighbour per step.

    Wavefront order: from the current cell go to the unvisited neighbour farthest from the start,
    which sweeps the far end of each region first and finishes near the start. Boxed in, travel
    to the nearest unvisited cell along free space.
    """
    if not free[start]:
        raise ValueError(f"start cell {start} is not free")
    dist = bfs(free, start)
    todo = dist >= 0
    todo[start] = False
    path, current = [start], start
    while todo.any():
        r, c = current
        options = [
            (dist[r + dr, c + dc], -dr, -dc, (r + dr, c + dc))
            for dr, dc in STEPS
            if 0 <= r + dr < free.shape[0] and 0 <= c + dc < free.shape[1] and todo[r + dr, c + dc]
        ]
        steps = [max(options)[-1]] if options else _path_to_nearest(free, current, todo)
        for cell in steps:
            todo[cell] = False
            path.append(cell)
        current = path[-1]
    return path


def compress(path: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """Keep only the cells where the direction changes, plus both ends (fewer navigation goals)."""
    if len(path) < 3:
        return list(path)
    keep = [path[0]]
    for prev, cell, nxt in zip(path, path[1:], path[2:]):
        if (cell[0] - prev[0], cell[1] - prev[1]) != (nxt[0] - cell[0], nxt[1] - cell[1]):
            keep.append(cell)
    keep.append(path[-1])
    return keep


def coverage_stats(free: np.ndarray, start: tuple[int, int], path: list[tuple[int, int]]) -> dict:
    reachable = bfs(free, start) >= 0
    visited = np.zeros_like(reachable)
    for cell in path:
        visited[cell] = True
    covered = int((visited & reachable).sum())
    return {
        "free_cells": int(free.sum()),
        "reachable_cells": int(reachable.sum()),
        "covered_cells": covered,
        "coverage": covered / max(1, int(reachable.sum())),
        "steps": len(path) - 1,
        "revisits": len(path) - len(set(path)),
        "waypoints": len(compress(path)),
    }


def cell_to_world(cell: tuple[int, int], origin_xy: tuple[float, float], cell_size: float) -> tuple[float, float]:
    """Centre of a coarse cell in map coordinates (row -> y, column -> x)."""
    return origin_xy[0] + (cell[1] + 0.5) * cell_size, origin_xy[1] + (cell[0] + 0.5) * cell_size


def world_to_cell(xy: tuple[float, float], origin_xy: tuple[float, float], cell_size: float) -> tuple[int, int]:
    eps = 1e-9  # 10 / 0.4 is 24.999... in floating point
    row = int(np.floor((xy[1] - origin_xy[1]) / cell_size + eps))
    col = int(np.floor((xy[0] - origin_xy[0]) / cell_size + eps))
    return row, col


def nearest_free(free: np.ndarray, cell: tuple[int, int]) -> tuple[int, int]:
    """The free cell closest to `cell` (the robot may start on an inflated border)."""
    cells = np.argwhere(free)
    if not len(cells):
        raise ValueError("map has no free cells")
    best = cells[np.argmin(np.abs(cells - np.array(cell)).sum(axis=1))]
    return int(best[0]), int(best[1])
