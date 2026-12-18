#!/usr/bin/env python3
"""Grid-level comparison of the original planner and coverage_core on the maps in map/.

No ROS or Gazebo: it plans on the saved maps as map_server would publish them and checks where
the waypoints fall. It does not simulate the robot's motion, so it measures the plans, not runs.

    python3 scripts/simulate_coverage.py --figure docs/media/coverage_comparison.png
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np
from PIL import Image

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import coverage_core as cc  # noqa: E402

MAP_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "map")
CELL = 0.4


def load_map(name: str):
    """Occupancy grid (row 0 at the origin, values 0 / 100 / -1) as map_server builds it."""
    meta = {}
    with open(os.path.join(MAP_DIR, name + ".yaml")) as f:
        for line in f:
            if ":" in line:
                key, value = line.split(":", 1)
                meta[key.strip()] = value.strip()
    img = np.array(Image.open(os.path.join(MAP_DIR, meta["image"])).convert("L"), dtype=float)
    p = (255 - img) / 255  # negate: 0
    occ = np.full(img.shape, -1, dtype=int)
    occ[p > float(meta["occupied_thresh"])] = 100
    occ[p < float(meta["free_thresh"])] = 0
    origin = [float(v) for v in meta["origin"].strip("[]").split(",")[:2]]
    return np.flipud(occ), float(meta["resolution"]), tuple(origin)


def legacy_plan(occ: np.ndarray, resolution: float, start: tuple[int, int]) -> list[tuple[int, int]]:
    """The planner as submitted: blocks with any value > 0 are walls, so unknown (-1) counts as free;
    when boxed in it jumps to the nearest unvisited cell in straight-line distance."""
    k = int(round(CELL / resolution))
    rows, cols = occ.shape[0] // k, occ.shape[1] // k
    wall = occ[: rows * k, : cols * k].reshape(rows, k, cols, k).max(axis=(1, 3)) > 0
    dist = cc.bfs(~wall, start)
    weight = np.where(dist >= 0, dist + 1, 0)
    visited = wall.copy()
    path, cur = [start], start
    visited[start] = True
    while True:
        best = None
        for dr, dc in cc.STEPS:
            n = (cur[0] + dr, cur[1] + dc)
            if 0 <= n[0] < rows and 0 <= n[1] < cols and not visited[n]:
                if best is None or weight[n] > weight[best]:
                    best = n
        if best is None:
            left = np.argwhere(~visited)
            if not len(left):
                return path
            best = tuple(int(v) for v in left[np.argmin(np.hypot(*(left - np.array(cur)).T))])
        visited[best] = True
        path.append(best)
        cur = best


def evaluate(path, free, start, occ, resolution) -> dict:
    k = int(round(CELL / resolution))
    unknown = sum(occ[r * k + k // 2, c * k + k // 2] < 0 for r, c in path)
    reachable = cc.bfs(free, start) >= 0
    jumps = sum(abs(a[0] - b[0]) + abs(a[1] - b[1]) > 1 for a, b in zip(path, path[1:]))
    outside = sum(not free[c] for c in path)
    covered = len({c for c in path if reachable[c]})
    return {
        "waypoints": len(path),
        "outside_free_space": outside,
        "in_unknown_space": unknown,
        "jumps": jumps,
        "coverage": covered / reachable.sum(),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--figure", default=None, help="save a comparison figure here")
    a = ap.parse_args()

    results = []
    for name in ("aspirante_test1", "aspirante_test2"):
        occ, res, origin = load_map(name)
        free = cc.coarse_free(occ, res, CELL)
        start = cc.nearest_free(free, cc.world_to_cell((0.0, 0.0), origin, CELL))
        old = legacy_plan(occ, res, cc.world_to_cell((0.0, 0.0), origin, CELL))
        new = cc.plan_coverage(free, start)
        for label, path in (("original", old), ("coverage_core", new)):
            r = evaluate(path, free, start, occ, res)
            results.append((name, label, path, free))
            print(
                f"{name:16s} {label:14s} cells {r['waypoints']:5d}  in unknown space {r['in_unknown_space']:5d}"
                f"  not free for the robot {r['outside_free_space']:5d}"
                f"  jumps {r['jumps']:4d}  coverage of reachable cells {r['coverage']:.1%}"
            )
        print(f"{name:16s} {'':14s} navigation goals after compress(): {len(cc.compress(new))}")

    if a.figure:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(2, 2, figsize=(11, 8))
        for ax, (name, label, path, free) in zip(axes.ravel(), results):
            rows, cols = np.argwhere(free).T
            pad = 3
            r0, r1, c0, c1 = rows.min() - pad, rows.max() + pad, cols.min() - pad, cols.max() + pad
            ax.imshow(free, cmap="Greys_r", origin="lower", vmin=-0.6, vmax=1.3)
            p = np.array(path)
            ax.plot(p[:, 1], p[:, 0], color="#3f6b4f", lw=1.2)
            ax.plot(p[0, 1], p[0, 0], "o", color="#6f4e37", ms=7)
            ax.set_xlim(c0, c1)
            ax.set_ylim(r0, r1)
            ax.set_title(f"{name} · {label}", fontsize=10)
            ax.set_xticks([])
            ax.set_yticks([])
        fig.suptitle("Planned coverage paths on the saved maps (0.4 m cells; light = free for the robot)")
        fig.tight_layout()
        os.makedirs(os.path.dirname(os.path.abspath(a.figure)), exist_ok=True)
        fig.savefig(a.figure, dpi=130)
        print("figure ->", a.figure)


if __name__ == "__main__":
    main()
