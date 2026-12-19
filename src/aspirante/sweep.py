"""Swept-area geometry shared by the monitor node and the video tool (numpy only)."""

from collections import deque

import numpy as np

from aspirante.coverage import _dilate


def disc(radius_cells):
    """Offsets (row, col) of the cells within radius_cells of the centre."""
    r = int(np.ceil(radius_cells))
    yy, xx = np.mgrid[-r : r + 1, -r : r + 1]
    return np.argwhere(xx**2 + yy**2 <= radius_cells**2) - r


def paint(swept, row, col, brush):
    cells = brush + (row, col)
    ok = (cells[:, 0] >= 0) & (cells[:, 0] < swept.shape[0]) & (cells[:, 1] >= 0) & (cells[:, 1] < swept.shape[1])
    swept[cells[ok, 0], cells[ok, 1]] = True


def reachable_floor(free, start, robot_r, clean_r):
    """Free cells that a disc of clean_r can sweep while the centre stays robot_r from obstacles."""
    centre_ok = ~_dilate(~free, robot_r) if robot_r else free.copy()
    seen = np.zeros_like(free)
    if not centre_ok[start]:
        return seen
    seen[start] = True
    q = deque([start])
    while q:
        r, c = q.popleft()
        for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if 0 <= n[0] < free.shape[0] and 0 <= n[1] < free.shape[1] and centre_ok[n] and not seen[n]:
                seen[n] = True
                q.append(n)
    out = np.zeros_like(free)
    for dr, dc in disc(clean_r):
        out |= np.roll(np.roll(seen, dr, 0), dc, 1)  # no wrap-around: maps have an unknown margin
    return out & free


def missed_cells(cell_free, factor, sweep_grid, min_unswept=0.5):
    """Coarse cells the robot can stand in whose floor is still mostly unswept.

    ``sweep_grid`` is the monitor's /coverage_grid as a 2-D array on the map pixels (-1 not floor,
    0 free and unswept, 100 swept); a coarse cell covers ``factor`` x ``factor`` pixels from the
    origin, as in ``coverage.reduce_map``. Returns (row, col) cells of ``cell_free`` where more than
    ``min_unswept`` of the floor pixels are unswept."""
    h, w = cell_free.shape
    block = np.full((h * factor, w * factor), -1, np.int16)
    sh, sw = min(block.shape[0], sweep_grid.shape[0]), min(block.shape[1], sweep_grid.shape[1])
    block[:sh, :sw] = sweep_grid[:sh, :sw]
    block = block.reshape(h, factor, w, factor)
    floor = (block >= 0).sum(axis=(1, 3))
    unswept = (block == 0).sum(axis=(1, 3))
    hit = cell_free & (floor > 0) & (unswept > min_unswept * np.maximum(floor, 1))
    return [tuple(int(v) for v in rc) for rc in np.argwhere(hit)]
