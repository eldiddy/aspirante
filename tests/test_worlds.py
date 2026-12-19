import pytest

from aspirante import coverage, worlds


@pytest.mark.parametrize("name", sorted(worlds.HOUSES))
def test_every_room_is_reachable_on_the_planner_grid(name):
    house = worlds.HOUSES[name]()
    occ, (ox, oy) = worlds.occupancy(house)
    grid = coverage.reduce_map(
        occ.ravel(), occ.shape[1], occ.shape[0], worlds.RES, ox, oy, 0.25, occupied_thresh=50, robot_radius=0.2
    )
    reach = coverage.bfs_weights(grid.free, coverage.start_cell(grid, *house.start)) > 0
    # only small pockets boxed in by furniture may be left out
    assert reach.sum() >= 0.97 * grid.free.sum()


def test_map_marks_outside_unknown_and_table_tops_invisible():
    house = worlds.studio()
    occ, (ox, oy) = worlds.occupancy(house)
    assert occ[0, 0] == -1  # outside the walls
    r, c = int((3.3 - oy) / worlds.RES), int((1.6 - ox) / worlds.RES)
    assert occ[r, c] == 0  # under the dining table: the lidar sees only its legs
    assert (occ == 100).any()


def test_written_files_match(tmp_path):
    house = worlds.two_rooms()
    yml = worlds.write_map(house, str(tmp_path))
    assert "resolution: 0.05" in open(yml).read()
    assert worlds.to_sdf(house).count("<link name=") == len(house.parts) + 4  # + ground, floor and two camera links
