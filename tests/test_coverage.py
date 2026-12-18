"""Offline tests for the coverage planner core (no ROS needed)."""

import numpy as np
import pytest

from aspirante import coverage

CELL_SIZE = 0.4  # same coarse cell size as the node's default


def grid_from_rows(rows):
    """Bool grid from strings: '.' free, '#' blocked. Row 0 is the first string."""
    return np.array([[ch == "." for ch in row] for row in rows], dtype=bool)


def plan_for_map(m, x=0.0, y=0.0):
    grid = coverage.reduce_map(m.data, m.width, m.height, m.resolution,
                               m.origin_x, m.origin_y, CELL_SIZE)
    start = coverage.start_cell(grid, x, y)
    return grid, start, coverage.plan_coverage(grid.free, start)


def jumps(path):
    return [(a, b) for a, b in zip(path, path[1:])
            if abs(a[0] - b[0]) + abs(a[1] - b[1]) != 1]


# --------------------------------------------------------------------------
# Saved maps (map/aspirante_test{1,2}.yaml), robot spawned at world (0, 0)
# --------------------------------------------------------------------------

def test_map_waypoints_free_reachable_and_complete(test_map):
    grid, start, path = plan_for_map(test_map)
    weights = coverage.bfs_weights(grid.free, start)
    reachable = {tuple(int(v) for v in c) for c in np.argwhere(weights > 0)}

    assert path[0] == start
    assert len(path) == len(set(path)), "no cell is visited twice"
    assert all(grid.free[c] for c in path), "every waypoint is a free cell"
    assert set(path) <= reachable, "every waypoint is reachable from the start"
    assert set(path) == reachable, "every reachable cell is covered"


def test_map_waypoints_only_on_known_free_map_cells(test_map):
    grid, _, path = plan_for_map(test_map)
    data = np.asarray(test_map.data).reshape(test_map.height, test_map.width)
    f = grid.factor
    for row, col in path:
        block = data[row * f:(row + 1) * f, col * f:(col + 1) * f]
        assert block.shape == (f, f)
        assert np.all(block == 0), "no unknown or occupied map cell under a waypoint"


def test_map_waypoints_inside_walls(test_map):
    grid, _, path = plan_for_map(test_map)
    data = np.asarray(test_map.data).reshape(test_map.height, test_map.width)
    occ = np.argwhere(data == 100)
    res = test_map.resolution
    y_min, x_min = occ.min(axis=0) * res + (test_map.origin_y, test_map.origin_x)
    y_max, x_max = (occ.max(axis=0) + 1) * res + (test_map.origin_y, test_map.origin_x)
    for cell in path:
        x, y = grid.cell_to_world(cell)
        assert x_min < x < x_max and y_min < y < y_max, (cell, x, y)
        # the goal sent to move_base falls on a free map cell
        r = int((y - test_map.origin_y) // res)
        c = int((x - test_map.origin_x) // res)
        assert data[r, c] == 0


def test_map_grid_geometry_comes_from_map_info(test_map):
    grid = coverage.reduce_map(test_map.data, test_map.width, test_map.height,
                               test_map.resolution, test_map.origin_x,
                               test_map.origin_y, CELL_SIZE)
    assert grid.factor == 8
    assert grid.cell_size == pytest.approx(0.4)
    assert grid.shape == (48, 48)
    # World (0, 0) is coarse cell (25, 25) for origin (-10, -10), as the
    # submitted ORIGIN_X/Y constants assumed.
    assert grid.world_to_cell(0.0, 0.0) == (25, 25)


# --------------------------------------------------------------------------
# Synthetic cases
# --------------------------------------------------------------------------

def test_map_size_not_multiple_of_factor_is_padded():
    width, height, res = 13, 10, 0.1          # factor 4 -> 3.25 x 2.5 blocks
    data = np.zeros((height, width), dtype=int)
    data[9, 12] = 100                         # obstacle in the last partial block
    grid = coverage.reduce_map(data.ravel().tolist(), width, height, res,
                               0.0, 0.0, CELL_SIZE)
    assert grid.factor == 4
    assert grid.shape == (3, 4)
    expected = np.zeros((3, 4), dtype=bool)
    expected[:2, :3] = True                   # only the complete blocks are free
    assert np.array_equal(grid.free, expected)
    start = coverage.start_cell(grid, 0.0, 0.0)
    assert sorted(coverage.plan_coverage(grid.free, start)) == sorted(
        map(tuple, np.argwhere(expected).tolist()))


def test_unknown_cells_are_not_traversable():
    # 8 x 12 map cells, factor 4 -> 2 x 3 coarse cells
    data = np.zeros((8, 12), dtype=int)
    data[:, 8:] = -1        # right column of blocks fully unknown
    data[0, 4] = -1         # a single unknown cell spoils block (0, 1)
    grid = coverage.reduce_map(data.ravel().tolist(), 12, 8, 0.1, 0.0, 0.0, CELL_SIZE)
    assert np.array_equal(grid.free, np.array([[True, False, False],
                                               [True, True, False]]))
    path = coverage.plan_coverage(grid.free, (0, 0))
    assert path == [(0, 0), (1, 0), (1, 1)]


def test_occupied_thresh_parameter():
    data = [0, 30, 0, 0]  # 2 x 2 map, factor 1
    strict = coverage.reduce_map(data, 2, 2, 0.4, 0.0, 0.0, CELL_SIZE)
    loose = coverage.reduce_map(data, 2, 2, 0.4, 0.0, 0.0, CELL_SIZE, occupied_thresh=50)
    assert strict.free.tolist() == [[True, False], [True, True]]
    assert loose.free.tolist() == [[True, True], [True, True]]


def test_start_on_obstacle_uses_nearest_free_cell():
    free = grid_from_rows([
        "#####",
        "##..#",
        "#####",
    ])
    assert coverage.nearest_free_cell(free, (1, 1)) == (1, 2)
    assert coverage.nearest_free_cell(free, (0, 4)) == (1, 3)
    assert coverage.nearest_free_cell(free, (-5, 10)) == (1, 3)  # outside the grid
    assert coverage.nearest_free_cell(np.zeros((2, 2), dtype=bool), (0, 0)) is None
    with pytest.raises(ValueError):
        coverage.plan_coverage(free, (1, 1))


def test_start_from_world_pose_on_obstacle():
    data = np.zeros((8, 8), dtype=int)
    data[:4, :4] = 100      # coarse cell (0, 0) occupied, others free
    grid = coverage.reduce_map(data.ravel().tolist(), 8, 8, 0.1, -0.4, -0.4, CELL_SIZE)
    assert grid.world_to_cell(-0.2, -0.2) == (0, 0)
    start = coverage.start_cell(grid, -0.2, -0.2)
    assert start in [(0, 1), (1, 0)] and grid.free[start]


def test_cell_world_round_trip():
    grid = coverage.CoarseGrid(np.ones((48, 48), dtype=bool), -10.0, -10.0, 0.4, 8)
    assert grid.cell_to_world((25, 25)) == pytest.approx((0.2, 0.2))
    assert grid.cell_to_world((0, 3)) == pytest.approx((-8.6, -9.8))
    for cell in [(0, 0), (25, 25), (47, 0), (10, 31)]:
        assert grid.world_to_cell(*grid.cell_to_world(cell)) == cell


def test_jump_goes_to_nearest_cell_by_path_not_straight_line():
    free = grid_from_rows([
        ".###..",
        ".....#",
        ".#.#..",
        "#.##..",
        "......",
    ])
    path = coverage.plan_coverage(free, (0, 0))
    # The greedy walk dead-ends at (0, 5). In a straight line (2, 5) is the
    # closest unvisited cell (distance 2), but it is 4 moves away; (2, 4) is
    # 3 moves away, so the jump must go there.
    i = path.index((0, 5))
    assert path[i + 1] == (2, 4)
    assert set(path) == set(map(tuple, np.argwhere(free).tolist()))


def test_jumps_are_to_nearest_reachable_unvisited_cell():
    rng = np.random.RandomState(1)
    checked = 0
    for _ in range(300):
        free = rng.rand(9, 9) > 0.3
        start = coverage.nearest_free_cell(free, (4, 4))
        if start is None:
            continue
        path = coverage.plan_coverage(free, start)
        reachable = coverage.bfs_weights(free, start) > 0
        assert set(path) == set(map(tuple, np.argwhere(reachable).tolist()))
        for i in range(1, len(path)):
            a, b = path[i - 1], path[i]
            if abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1:
                continue
            dist = coverage.bfs_weights(free, a)  # BFS distance + 1 from a
            unvisited = np.zeros(free.shape, dtype=bool)
            unvisited[tuple(np.array(path[i:]).T)] = True
            assert dist[b] > 0
            assert dist[b] == dist[unvisited & (dist > 0)].min()
            checked += 1
    assert checked > 0


def test_unreachable_region_is_not_visited():
    free = grid_from_rows([
        "..#..",
        "..#..",
        "..#..",
    ])
    path = coverage.plan_coverage(free, (0, 0))
    assert sorted(path) == [(0, 0), (0, 1), (1, 0), (1, 1), (2, 0), (2, 1)]


def two_rooms(door=True):
    """Two 6x6 rooms side by side, separated by a wall with a 2-cell door."""
    free = np.zeros((8, 15), bool)
    free[1:7, 1:7] = True
    free[1:7, 8:14] = True
    if door:
        free[3:5, 7] = True
    return free


def test_two_rooms_through_a_door_are_both_covered():
    free = two_rooms()
    path = coverage.plan_coverage(free, (1, 1))
    assert set(path) == {tuple(c) for c in np.argwhere(free)}


def test_closed_door_leaves_the_second_room_alone():
    free = two_rooms(door=False)
    path = coverage.plan_coverage(free, (1, 1))
    assert all(c[1] < 7 for c in path) and len(path) == 36


def test_robot_radius_keeps_coarse_cells_off_walls():
    occ = np.zeros((40, 40), dtype=np.int8)
    occ[16, :10] = 100  # wall just above coarse row 1 (map rows 8-15), 0.2 m from its centre
    plain = coverage.reduce_map(occ.ravel(), 40, 40, 0.05, 0, 0, 0.4)
    grown = coverage.reduce_map(occ.ravel(), 40, 40, 0.05, 0, 0, 0.4, robot_radius=0.2)
    assert plain.free[1, 0] and not grown.free[1, 0]  # too close to the wall once grown
    assert grown.free[1, 2] and grown.free[3, 0]  # beyond the wall's end, or far from it


def test_compress_keeps_turns_jumps_and_ends():
    path = [(0, 0), (0, 1), (0, 2), (1, 2), (2, 2), (2, 1), (5, 1), (5, 2)]
    assert coverage.compress(path) == [(0, 0), (0, 2), (2, 2), (2, 1), (5, 1), (5, 2)]


def test_door_just_wider_than_robot_stays_open_whatever_the_alignment():
    """0.6 m door, 0.3 m cells, 0.15 m radius: one cell centre always fits through."""
    for shift in range(6):  # move the wall in 5 cm steps against the coarse grid
        occ = np.zeros((60, 80), dtype=np.int8)
        occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = 100
        occ[:, 40 + shift] = 100
        occ[24:36, 40 + shift] = 0  # 0.6 m gap
        grid = coverage.reduce_map(occ.ravel(), 80, 60, 0.05, 0, 0, 0.3, robot_radius=0.15)
        path = coverage.plan_coverage(grid.free, coverage.start_cell(grid, 0.5, 0.5))
        assert any(c[1] * 0.3 > (41 + shift) * 0.05 for c in path), shift
