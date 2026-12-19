"""Edge pass: closed loops that keep the robot a fixed distance from walls and furniture.

The lanes of the coverage grid start half a cell or more from a wall, depending on how the grid
lines up with the room, so a strip along every wall stays dirty. Robot vacuums finish with a pass
along the edges; these loops are that pass: the boundary of the region where the robot centre
fits, for the connected part of the house that contains the start.
"""

import cv2
import numpy as np

from aspirante.coverage import _dilate


def edge_loops(occ, resolution, origin_x, origin_y, start_xy, clearance, min_length=0.6):
    """List of (N, 2) arrays of map-frame points, each a closed loop (first point repeated last).

    occ is the OccupancyGrid as a (rows, cols) array (0 free); clearance is the distance from the
    robot centre to the nearest obstacle or unknown cell along the loop.
    """
    ok = ~_dilate(~(np.asarray(occ) == 0), int(np.ceil(clearance / resolution)))
    _, labels = cv2.connectedComponents(ok.astype(np.uint8), connectivity=4)
    r = int((start_xy[1] - origin_y) / resolution)
    c = int((start_xy[0] - origin_x) / resolution)
    if not ok[r, c]:
        rows, cols = np.nonzero(ok)
        if not len(rows):
            return []
        i = np.argmin((rows - r) ** 2 + (cols - c) ** 2)
        r, c = rows[i], cols[i]
    region = (labels == labels[r, c]).astype(np.uint8)
    contours, _ = cv2.findContours(region, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    loops = []
    for cont in contours:
        pts = cv2.approxPolyDP(cont, 1.0, True)[:, 0, :].astype(float)  # (col, row)
        if len(pts) < 3:
            continue
        xy = np.c_[origin_x + (pts[:, 0] + 0.5) * resolution, origin_y + (pts[:, 1] + 0.5) * resolution]
        xy = np.vstack([xy, xy[:1]])
        if np.linalg.norm(np.diff(xy, axis=0), axis=1).sum() >= min_length:
            loops.append(xy)
    return loops
