import numpy as np

from aspirante.sweep import missed_cells


def test_missed_cells_finds_unswept_blocks_only_where_the_robot_fits():
    cell_free = np.array([[True, True], [True, False]])
    sweep = np.full((10, 10), 100, np.int16)  # factor 5: four blocks, all swept
    sweep[0:5, 5:10] = 0  # top-right block unswept
    sweep[5:10, 5:10] = 0  # bottom-right unswept, but the robot cannot stand there
    sweep[5:10, 0:5] = -1  # bottom-left is not floor
    assert missed_cells(cell_free, 5, sweep) == [(0, 1)]
