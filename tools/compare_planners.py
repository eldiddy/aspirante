#!/usr/bin/env python3
"""Compare the planner as submitted with aspirante.coverage on the saved maps (no ROS needed).

It plans on map/aspirante_test{1,2} as map_server would publish them and checks where every
planned cell falls. It does not simulate the robot, so it measures the plans, not the runs.

    python3 tools/compare_planners.py --figure docs/media/coverage_comparison.png
"""

import argparse
import os
import sys

import numpy as np

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO, "src"))
sys.path.insert(0, os.path.join(REPO, "tests"))
from aspirante import coverage  # noqa: E402
from conftest import load_map  # noqa: E402

CELL, RADIUS = 0.4, 0.2


def legacy_plan(m):
    """Submitted planner: a block is a wall only if a value is > 0 (unknown counts as free),
    start fixed at cell (25, 25), jumps to the nearest unvisited cell in straight-line distance."""
    occ = np.asarray(m.data).reshape(m.height, m.width)
    k = int(round(CELL / m.resolution))
    rows, cols = m.height // k, m.width // k
    wall = occ[: rows * k, : cols * k].reshape(rows, k, cols, k).max(axis=(1, 3)) > 0
    weight = coverage.bfs_weights(~wall, (25, 25))
    visited = wall.copy()
    path, cur = [(25, 25)], (25, 25)
    visited[cur] = True
    while True:
        best, best_w = None, -1
        for dr, dc in coverage.NEIGHBOURS:
            n = (cur[0] + dr, cur[1] + dc)
            if 0 <= n[0] < rows and 0 <= n[1] < cols and not visited[n] and weight[n] > best_w:
                best, best_w = n, weight[n]
        if best is None:
            left = np.argwhere(~visited)
            if not len(left):
                return path
            best = tuple(int(v) for v in left[np.argmin(np.hypot(*(left - np.array(cur)).T))])
        visited[best] = True
        path.append(best)
        cur = best


def evaluate(path, grid, m):
    occ = np.asarray(m.data).reshape(m.height, m.width)
    k = grid.factor
    unknown = sum(occ[min(r * k + k // 2, m.height - 1), min(c * k + k // 2, m.width - 1)] < 0 for r, c in path)
    start = path[0] if grid.free[path[0]] else coverage.start_cell(grid, 0.0, 0.0)
    reachable = coverage.bfs_weights(grid.free, start) > 0
    outside = sum(not (0 <= r < grid.shape[0] and 0 <= c < grid.shape[1] and grid.free[r, c]) for r, c in path)
    jumps = sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) > 1 for a, b in zip(path, path[1:]))
    return {
        "cells": len(path),
        "unknown": unknown,
        "outside": outside,
        "jumps": jumps,
        "coverage": len({c for c in path if reachable[c]}) / reachable.sum(),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--figure")
    a = ap.parse_args()
    panels = []
    for name in ("aspirante_test1", "aspirante_test2"):
        m = load_map(os.path.join(REPO, "map", name + ".yaml"))
        grid = coverage.reduce_map(m.data, m.width, m.height, m.resolution, m.origin_x, m.origin_y, CELL, robot_radius=RADIUS)
        start = coverage.start_cell(grid, 0.0, 0.0)
        for label, path in (("submitted", legacy_plan(m)), ("fixed", coverage.plan_coverage(grid.free, start))):
            r = evaluate(path, grid, m)
            print(f"{name} {label:9s} cells {r['cells']:5d}  in unknown space {r['unknown']:5d}  "
                  f"not free for the robot {r['outside']:5d}  jumps {r['jumps']:3d}  reachable cells covered {r['coverage']:.1%}")
            panels.append((name, label, path, grid.free))
        print(f"{name} fixed     goals after compress(): {len(coverage.compress(panels[-1][2]))}")
    if a.figure:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(2, 2, figsize=(11, 8))
        for ax, (name, label, path, free) in zip(axes.ravel(), panels):
            rows, cols = np.argwhere(free).T
            ax.imshow(free, cmap="Greys_r", origin="lower", vmin=-0.6, vmax=1.3)
            p = np.array(path)
            ax.plot(p[:, 1], p[:, 0], color="#3f6b4f", lw=1.2)
            ax.plot(p[0, 1], p[0, 0], "o", color="#6f4e37", ms=7)
            ax.set_xlim(cols.min() - 3, cols.max() + 3)
            ax.set_ylim(rows.min() - 3, rows.max() + 3)
            ax.set_title(f"{name} · {label} planner", fontsize=10)
            ax.set_xticks([])
            ax.set_yticks([])
        fig.suptitle("Planned coverage on the saved maps (0.4 m cells, light = free for a 0.2 m robot radius)")
        fig.tight_layout()
        fig.savefig(a.figure, dpi=130)
        print("figure ->", a.figure)


if __name__ == "__main__":
    main()
