import numpy as np

from aspirante.edges import edge_loops


def test_room_with_a_box_gives_two_loops_at_the_clearance():
    occ = np.full((60, 80), 100, np.int8)
    occ[1:-1, 1:-1] = 0  # 3.9 x 2.9 m room inside 5 cm walls
    occ[25:35, 35:45] = 100  # 0.5 m box in the middle
    loops = edge_loops(occ, 0.05, 0.0, 0.0, (0.5, 0.5), clearance=0.2)
    assert len(loops) == 2
    outer = max(loops, key=lambda p: np.ptp(p[:, 0]))
    assert np.allclose(outer[0], outer[-1])
    # the outer loop runs 0.2-0.3 m inside the walls (inner wall faces at 0.05 m and 3.95 m)
    assert 0.2 <= outer[:, 0].min() - 0.05 <= 0.3 and 0.2 <= 3.95 - outer[:, 0].max() <= 0.3


def test_unreachable_room_is_left_out():
    occ = np.full((40, 80), 100, np.int8)
    occ[1:-1, 1:39] = 0
    occ[1:-1, 41:-1] = 0  # second room, no door
    loops = edge_loops(occ, 0.05, 0.0, 0.0, (0.5, 0.5), clearance=0.2)
    assert len(loops) == 1 and loops[0][:, 0].max() < 2.0
