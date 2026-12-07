"""bundled_decision._cells: the oversize outline's occupied 2 cm cells, the same rows in the same order as
``np.unique(np.floor(xy / CELL_M).astype(int), axis=0)``, without the row sort that holds the GIL (2026-12-07: about
270 ms on the Jetson in one C 848 read, the control loop's process stalled on the parent's fallback read)."""
import numpy as np
import pytest

from forklift_core.perception import bundled_decision as bd


def _reference(xy):
    return np.unique(np.floor(xy / bd.CELL_M).astype(int), axis=0)


@pytest.mark.parametrize("seed", range(6))
def test_cells_equal_the_row_unique(seed):
    rng = np.random.default_rng(seed)
    n = int(rng.integers(1, 5000))
    centre = rng.uniform(-6, 6, 2)
    xy = centre + rng.normal(0, rng.uniform(0.01, 1.5), (n, 2))
    if seed % 2:  # cell edges exactly, and repeated points
        xy[: n // 3] = np.round(xy[: n // 3] / bd.CELL_M) * bd.CELL_M
        xy[n // 2:] = xy[: n - n // 2]
    got = bd._cells(xy)
    ref = _reference(xy)
    assert got.dtype == ref.dtype and got.shape == ref.shape
    assert np.array_equal(got, ref)


def test_cells_one_point_and_negative_quadrants():
    for xy in (np.array([[0.0, 0.0]]), np.array([[-0.031, 0.019], [0.019, -0.031], [-0.031, -0.031]]),
               np.array([[-1e-12, 1e-12], [1e-12, -1e-12]])):
        assert np.array_equal(bd._cells(xy), _reference(xy))


def test_cells_wide_spread_keeps_the_order():
    # i spans more than one key stride's worth of j: the combined key must still order i first
    xy = np.array([[10.0, -10.0], [-10.0, 10.0], [10.0, 10.0], [-10.0, -10.0], [0.0, 0.0], [0.0, -10.0]])
    assert np.array_equal(bd._cells(xy), _reference(xy))
