"""Hardware-day item 7 plan 1.4-1.5: the cells an exemption changed (those not FREE in the raw snapshot and wholly
inside the rectangle) are counted with their bounding box; a cell the rectangle only overlaps -- the pallet's edge
return sharing a cell with a real obstacle beside it -- is not exempt and is not counted."""
from dataclasses import dataclass

import numpy as np

from forklift_core.live.real_layer import exempt_changed, exempt_region
from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, UNKNOWN


@dataclass
class Snap:
    resolution_m: float
    origin_x_m: float
    origin_y_m: float
    state: np.ndarray
    free_stamp: np.ndarray
    stamp_s: float


def grid():
    state = np.full((40, 40), FREE, dtype=np.uint8)
    return Snap(0.05, 0.0, 0.0, state, np.zeros((40, 40)), 3.0)


def test_the_changed_cells_and_their_box_are_those_inside_and_not_free():
    s = grid()
    s.state[10, 10] = OCCUPIED  # cell [0.50, 0.55] x [0.50, 0.55]
    s.state[12, 11] = UNKNOWN
    region = (0.575, 0.55, 0.25, 0.20, 0.0)  # x 0.45..0.70, y 0.45..0.65
    n, box = exempt_changed(s, region)
    assert n == 2 and box == [0.5, 0.5, 0.65, 0.6]
    assert exempt_region(s, region).state[10, 10] == FREE


def test_a_cell_the_rectangle_only_overlaps_is_neither_exempt_nor_counted():
    s = grid()
    s.state[14, 10] = OCCUPIED  # cell x 0.70..0.75: the rectangle's edge at 0.725 cuts it
    region = (0.6, 0.55, 0.25, 0.20, 0.0)  # x 0.475..0.725
    assert exempt_changed(s, region) == (0, None)
    assert exempt_region(s, region).state[14, 10] == OCCUPIED


def test_nothing_to_change_counts_zero():
    assert exempt_changed(grid(), (0.5, 0.5, 0.3, 0.3, 0.0)) == (0, None)
    assert exempt_changed(grid(), None) == (0, None)


def test_the_occupied_cells_an_exemption_clears_are_counted_apart():
    """Lead 2026-12-08: the operator sees how many exempted cells were OCCUPIED (something besides the pallet may have
    been cleared) -- shown and recorded only; the verdict is the exemption's as before."""
    from forklift_core.live.real_layer import exempt_occupied

    s = grid()
    s.state[10, 10] = OCCUPIED
    s.state[11, 10] = OCCUPIED
    s.state[12, 11] = UNKNOWN
    s.state[14, 10] = OCCUPIED  # only overlapped by the rectangle: not exempt, not counted
    region = (0.575, 0.55, 0.25, 0.20, 0.0)
    assert exempt_occupied(s, region) == 2
    assert exempt_occupied(s, None) == 0
