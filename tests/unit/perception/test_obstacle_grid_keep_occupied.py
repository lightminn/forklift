"""Bundle 5b plan 3 (Codex plan r7-r9): ObstacleGrid.snapshot(keep_occupied=) -- the real layer keeps the baseline
snapshot's OCCUPIED (the same scans with the promoted no-return beams off) in the driving snapshot. Applied right
after the gap closing and before the minimum width, the taper and the free stamps, so those run once on the merged
state; None (the default) is the snapshot as before, byte for byte."""

import hashlib

import numpy as np
import pytest

from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, ObstacleGrid

from test_obstacle_grid import cell, config, scan, wall_ranges
from test_obstacle_grid_suppress import MAIN_BYTES_SHA256, grid_with


def test_none_and_the_default_are_main_byte_for_byte():
    g = grid_with(scan(0.0, wall_ranges()), scan(0.1, wall_ranges(2.5)), scan(0.2, wall_ranges(1.8)))
    h = hashlib.sha256()
    for t, corr, ver in ((0.15, (0.0, 0.0, 0.0), 0), (0.25, (0.05, -0.02, 0.01), 1), (0.6, (0.0, 0.0, 0.0), 2)):
        snap = g.snapshot(t, corr, ver, keep_occupied=None)
        h.update(snap.state.tobytes())
        h.update(snap.free_stamp.tobytes())
        h.update(repr((snap.origin_x_m, snap.origin_y_m, snap.resolution_m, snap.stamp_s, snap.state.shape,
                       snap.state.dtype, snap.free_stamp.dtype)).encode())
    assert h.hexdigest() == MAIN_BYTES_SHA256


def test_a_kept_cell_is_occupied_with_no_free_stamp():
    g = grid_with(scan(0.0, wall_ranges()))
    base = g.snapshot(0.05, (0.0, 0.0, 0.0))
    assert cell(base, 1.5, 0.0) == FREE
    keep = np.zeros_like(base.state, dtype=bool)
    i = int((1.5 - base.origin_x_m) / base.resolution_m)
    j = int((0.0 - base.origin_y_m) / base.resolution_m)
    keep[i, j] = True
    snap = g.snapshot(0.05, (0.0, 0.0, 0.0), keep_occupied=keep)
    assert snap.state[i, j] == OCCUPIED and np.isnan(snap.free_stamp[i, j])


def test_the_kept_cells_are_closed_only_once():
    """Codex plan r9: the baseline's final OCCUPIED already holds its gap closing; closing again would fill a gap the
    baseline left between a closed cell and another (here three cells that close once along a row only)."""
    g = ObstacleGrid(config(close_gap_m=0.1))
    base = g.snapshot(0.0, (0.0, 0.0, 0.0))
    keep = np.zeros_like(base.state, dtype=bool)
    i0, j0 = 40, 40
    for di, dj in ((0, 0), (0, 4), (3, 2)):
        keep[i0 + di, j0 + dj] = True
    gap = int(round(2 * 0.1 / base.resolution_m))
    assert gap >= 4  # the row gap (4 cells) closes, so a second pass could close (0, 2)-(3, 2) as well
    snap = g.snapshot(0.0, (0.0, 0.0, 0.0), keep_occupied=keep)
    occ = snap.state == OCCUPIED
    assert occ[i0 + 1, j0 + 2] == occ[i0 + 2, j0 + 2] == False  # noqa: E712 -- no second-pass column fill


def test_a_wrong_shape_is_refused():
    g = grid_with(scan(0.0, wall_ranges()))
    with pytest.raises(ValueError):
        g.snapshot(0.05, (0.0, 0.0, 0.0), keep_occupied=np.zeros((3, 3), dtype=bool))
