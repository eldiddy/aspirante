import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import coverage_core as cc  # noqa: E402


def two_rooms(door=True):
    """Two 6x6 rooms side by side, separated by a wall with a 2-cell door, as a coarse free mask."""
    free = np.zeros((8, 15), bool)
    free[1:7, 1:7] = True
    free[1:7, 8:14] = True
    if door:
        free[3:5, 7] = True
    return free


def assert_valid_walk(free, path):
    for a, b in zip(path, path[1:]):
        assert abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1, f"jump from {a} to {b}"
    assert all(free[c] for c in path), "path enters a blocked cell"


def test_covers_both_rooms_through_the_door():
    free = two_rooms()
    path = cc.plan_coverage(free, (1, 1))
    assert_valid_walk(free, path)
    stats = cc.coverage_stats(free, (1, 1), path)
    assert stats["coverage"] == 1.0 and stats["reachable_cells"] == free.sum()


def test_closed_door_room_is_reported_unreachable_not_jumped_into():
    free = two_rooms(door=False)
    path = cc.plan_coverage(free, (1, 1))
    assert_valid_walk(free, path)
    assert all(c[1] < 7 for c in path)
    stats = cc.coverage_stats(free, (1, 1), path)
    assert stats["reachable_cells"] == 36 and stats["coverage"] == 1.0 and stats["free_cells"] == 72


def test_unknown_space_is_blocked_and_robot_radius_keeps_off_walls():
    occ = np.zeros((40, 40), int)
    occ[:, 30:] = -1  # unexplored strip
    occ[20, :10] = 100  # thin wall
    free = cc.coarse_free(occ, resolution=0.05, cell_size=0.4, robot_radius=0.2)
    assert free.shape == (5, 5)
    assert not free[:, 4].any()  # cells over unknown space
    assert not free[2, 0]  # the wall row, inflated
    assert free[0, 0] and free[3, 2] and not free[3, 3]  # column 3 is within a robot radius of unknown
    assert not free[4].any()  # so is the map border


def test_compress_keeps_turns_and_ends():
    path = [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2), (2, 1)]
    assert cc.compress(path) == [(0, 0), (0, 2), (2, 2), (2, 1)]


def test_world_cell_round_trip():
    origin, size = (-10.0, -10.0), 0.4
    cell = cc.world_to_cell((0.0, 0.0), origin, size)
    assert cell == (25, 25)
    x, y = cc.cell_to_world(cell, origin, size)
    assert cc.world_to_cell((x, y), origin, size) == cell


def test_blocked_start_is_rejected_and_nearest_free_recovers():
    free = two_rooms()
    with pytest.raises(ValueError):
        cc.plan_coverage(free, (0, 0))
    assert free[cc.nearest_free(free, (0, 0))]
