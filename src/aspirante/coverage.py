"""ROS-free core of the coverage planner (scripts/coverage_path_planning_test.py).

The algorithm is the one described in the report (section 4.3):

1. Reduce the occupancy grid to coarse cells (``reduce_map``).
2. Give every free coarse cell a weight equal to its BFS distance from the
   start cell (``bfs_weights``).
3. Build the path greedily: move to the unvisited 4-neighbour with the highest
   weight; when there is none, jump to the nearest unvisited cell
   (``plan_coverage``).

Changes with respect to the submitted code:

* Unknown cells (-1) are not traversable. A coarse cell is free only when
  every map cell in its block is known and free.
* The grid geometry comes from ``map.info`` (origin and resolution) instead of
  constants, and maps whose size is not a multiple of the reduction factor are
  padded with non-traversable cells.
* The jump goes to the nearest unvisited cell by BFS distance over free cells,
  so it is always reachable. Planning stops when no reachable cell is left.

Conventions: like ``nav_msgs/OccupancyGrid``, data is row-major, the row index
grows with y and the column index grows with x, and cell (0, 0) starts at the
map origin. Coarse cells are addressed as ``(row, col)`` tuples. The map origin
is assumed to have zero yaw (true for map_server and GMapping maps).

Only numpy is required, so this module can be tested without ROS.
"""

from collections import deque

import numpy as np

# Same neighbour order as the submitted planner, so ties break the same way.
NEIGHBOURS = ((-1, 0), (1, 0), (0, -1), (0, 1))


class CoarseGrid(object):
    """Coarse traversability grid plus its placement in the map frame."""

    def __init__(self, free, origin_x, origin_y, cell_size, factor):
        self.free = free            # bool array, shape (rows, cols)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.cell_size = float(cell_size)  # metres per coarse cell
        self.factor = int(factor)          # map cells per coarse cell side

    @property
    def shape(self):
        return self.free.shape

    def contains(self, cell):
        row, col = cell
        return 0 <= row < self.free.shape[0] and 0 <= col < self.free.shape[1]

    def cell_to_world(self, cell):
        """Centre of a coarse cell in the map frame, in metres."""
        row, col = cell
        x = self.origin_x + (col + 0.5) * self.cell_size
        y = self.origin_y + (row + 0.5) * self.cell_size
        return x, y

    def world_to_cell(self, x, y):
        """Coarse cell that contains (x, y). It may lie outside the grid."""
        col = int(np.floor((x - self.origin_x) / self.cell_size))
        row = int(np.floor((y - self.origin_y) / self.cell_size))
        return row, col


def _dilate(mask, radius):
    """Square dilation of a bool mask by ``radius`` cells (numpy only)."""
    if radius <= 0:
        return mask
    out = mask.copy()
    padded = np.pad(mask, radius, mode="constant", constant_values=True)
    h, w = mask.shape
    for dr in range(-radius, radius + 1):
        for dc in range(-radius, radius + 1):
            out |= padded[radius + dr:radius + dr + h, radius + dc:radius + dc + w]
    return out


def reduce_map(data, width, height, resolution, origin_x, origin_y,
               cell_size, occupied_thresh=1, robot_radius=0.0):
    """Reduce an OccupancyGrid to a ``CoarseGrid``.

    A map cell is free when its value is known and below ``occupied_thresh``
    (0 <= v < occupied_thresh; the default 1 accepts only 0, which matches the
    original ``> 0`` obstacle test for known cells). A coarse cell is free only
    when all of its map cells are free. If width or height is not a multiple of
    the reduction factor, the last row/column of coarse cells is padded with
    non-traversable cells.

    With ``robot_radius`` > 0, obstacles and unknown cells are first grown by
    that radius and a coarse cell is free when its centre is free: its centre
    is a pose the robot can occupy without touching a wall (move_base and Nav2
    reject goals inside the inflated core). Requiring the whole block instead
    would close doors that are only slightly wider than the robot whenever the
    block edges do not line up with the doorway.
    """
    if resolution <= 0 or cell_size <= 0:
        raise ValueError("resolution and cell_size must be positive")
    factor = max(1, int(round(cell_size / resolution)))
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    fine_free = (grid >= 0) & (grid < occupied_thresh)

    rows = -(-height // factor)
    cols = -(-width // factor)
    padded = np.zeros((rows * factor, cols * factor), dtype=bool)
    padded[:height, :width] = fine_free
    if robot_radius > 0:
        padded = ~_dilate(~padded, int(np.ceil(robot_radius / resolution)))
        free = padded[factor // 2::factor, factor // 2::factor].copy()
    else:
        free = padded.reshape(rows, factor, cols, factor).all(axis=(1, 3))
    return CoarseGrid(free, origin_x, origin_y, factor * resolution, factor)


def _in_bounds(shape, row, col):
    return 0 <= row < shape[0] and 0 <= col < shape[1]


def bfs_weights(free, start):
    """BFS distance (in cells) + 1 from ``start`` over free cells; 0 = unreached."""
    weights = np.zeros(free.shape, dtype=np.int64)
    weights[start] = 1
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        for dr, dc in NEIGHBOURS:
            nr, nc = row + dr, col + dc
            if (_in_bounds(free.shape, nr, nc) and free[nr, nc]
                    and weights[nr, nc] == 0):
                weights[nr, nc] = weights[row, col] + 1
                queue.append((nr, nc))
    return weights


def nearest_free_cell(free, cell):
    """``cell`` if it is free, otherwise the free cell closest to it (Euclidean
    distance in cells; ``cell`` may be outside the grid). None if no cell is free."""
    row, col = cell
    if _in_bounds(free.shape, row, col) and free[row, col]:
        return (row, col)
    candidates = np.argwhere(free)
    if candidates.size == 0:
        return None
    dist2 = (candidates[:, 0] - row) ** 2 + (candidates[:, 1] - col) ** 2
    best = candidates[int(np.argmin(dist2))]
    return (int(best[0]), int(best[1]))


def start_cell(grid, x, y):
    """Start cell for a robot at (x, y) in the map frame (see nearest_free_cell)."""
    return nearest_free_cell(grid.free, grid.world_to_cell(x, y))


def nearest_reachable_unvisited(free, visited, start):
    """Closest (by BFS over free cells) cell that is free and not visited, or None."""
    seen = np.zeros(free.shape, dtype=bool)
    seen[start] = True
    queue = deque([start])
    while queue:
        row, col = queue.popleft()
        for dr, dc in NEIGHBOURS:
            nr, nc = row + dr, col + dc
            if (_in_bounds(free.shape, nr, nc) and free[nr, nc]
                    and not seen[nr, nc]):
                if not visited[nr, nc]:
                    return (nr, nc)
                seen[nr, nc] = True
                queue.append((nr, nc))
    return None


def plan_coverage(free, start):
    """Ordered list of coarse cells that covers every free cell reachable from
    ``start`` (which must be free), following the report's greedy rule."""
    start = (int(start[0]), int(start[1]))
    if not _in_bounds(free.shape, *start) or not free[start]:
        raise ValueError("start cell %s is not a free cell" % (start,))
    weights = bfs_weights(free, start)
    visited = ~free  # obstacles and unknown cells are never entered
    visited[start] = True
    path = [start]
    current = start
    while True:
        next_cell = None
        max_weight = -1
        row, col = current
        for dr, dc in NEIGHBOURS:
            nr, nc = row + dr, col + dc
            if (_in_bounds(free.shape, nr, nc) and not visited[nr, nc]
                    and weights[nr, nc] > max_weight):
                max_weight = weights[nr, nc]
                next_cell = (nr, nc)
        if next_cell is None:
            next_cell = nearest_reachable_unvisited(free, visited, current)
            if next_cell is None:
                break  # every reachable free cell has been visited
        visited[next_cell] = True
        path.append(next_cell)
        current = next_cell
    return path


def compress(path):
    """Drop the cells in the middle of straight runs of adjacent cells, keeping
    both ends and every turn or jump, so a lane becomes a single goal."""
    if len(path) < 3:
        return list(path)
    keep = [path[0]]
    for prev, cell, nxt in zip(path, path[1:], path[2:]):
        step_in = (cell[0] - prev[0], cell[1] - prev[1])
        step_out = (nxt[0] - cell[0], nxt[1] - cell[1])
        if step_in != step_out or abs(step_in[0]) + abs(step_in[1]) != 1:
            keep.append(cell)
    keep.append(path[-1])
    return keep
