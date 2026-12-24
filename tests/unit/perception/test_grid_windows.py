"""The real run's map computation (2026-12-24): the erosion at the beams' cells and each step in the window its cells need
(``obstacle_grid.prefer_cells``) -- the snapshot of the whole-grid steps, bit for bit, in less time."""

import math

import numpy as np
import pytest

from forklift_core import kernels
from forklift_core.perception import obstacle_grid as og

TABLE = og.AgeErrorTable((0.1, 0.2, 0.3, 1.0, 3.0), (0.024, 0.030, 0.039, 0.091, 0.141), (0.014, 0.022, 0.026, 0.039, 0.059))
BODY = (1.29, 0.17, 0.36)
HALF = 8.0


@pytest.fixture(params=["reference", "numba"])
def mode(request, monkeypatch):
    if request.param == "numba" and not kernels.find_numba():
        pytest.skip("numba is not installed")
    was = kernels.set_mode(request.param)
    monkeypatch.setattr(og, "CLEAR_KERNEL", False)
    monkeypatch.setattr(og, "WINDOWS", False)
    yield request.param
    kernels.set_mode(was)


def scans(seed, inside_free):
    """A truck driving in a room with a few boxes, near the grid's middle or over its border; some beams never return."""
    rng = np.random.default_rng(seed)
    n = 360
    ang = np.linspace(-math.pi, math.pi, n, endpoint=False)
    at = np.array([0.0, 0.0]) if seed % 2 else rng.uniform(-HALF + 0.2, HALF - 0.2, 2) * [1.0, 0.98]
    if seed % 4 == 2:
        at[seed % 8 // 4] = HALF - 0.1  # the body itself over the border
    yaw = rng.uniform(-math.pi, math.pi)
    for k in range(4):
        r = rng.choice([0.6, 1.5, 3.0, 4.6, np.inf], size=12).repeat(n // 12) + rng.normal(0.0, 0.01, n)
        pose = (at[0] + 0.03 * k * math.cos(yaw), at[1] + 0.03 * k * math.sin(yaw), yaw + 0.05 * k)
        yield og.ObstacleScan(0.1 * k, "lidar", pose, (0.21, 0.0, 0.1), ang, r, rng.random(n) < 0.05, True,
                              own_footprint=BODY if seed % 3 else None, inside_free=inside_free)


def snapshot(seed, inside_free):
    g = og.ObstacleGrid(og.GridConfig(x_min_m=-HALF, x_max_m=HALF, y_min_m=-HALF, y_max_m=HALF, error=TABLE, max_mark_m=5.0,
                                      max_clear_m=5.0, free_max_age_s=0.35, free_use_age_s=0.35, occupied_max_age_s=0.35,
                                      close_gap_m=0.25, free_min_width_m=0.5, free_r_cap_m=0.2))
    for s in scans(seed, inside_free):
        g.add_scan(s)
    return g.snapshot(0.37, (0.0, 0.0, 0.0))


@pytest.mark.parametrize("inside_free", [False, True])
def test_the_windows_give_the_whole_grids_snapshot(mode, monkeypatch, inside_free):
    free = occupied = 0
    for seed in range(24):
        whole = snapshot(seed, inside_free)
        monkeypatch.delenv(og.CLEAR_ENV, raising=False)
        assert og.prefer_cells()
        got = snapshot(seed, inside_free)
        og.CLEAR_KERNEL = og.WINDOWS = False
        np.testing.assert_array_equal(got.state, whole.state, err_msg=str(seed))
        np.testing.assert_array_equal(got.free_stamp, whole.free_stamp, err_msg=str(seed))
        free, occupied = free + int((whole.state == og.FREE).sum()), occupied + int((whole.state == og.OCCUPIED).sum())
    assert free > 10_000 and occupied > 1_000


def test_a_named_switch_is_kept(mode, monkeypatch):
    monkeypatch.setenv(og.CLEAR_ENV, "0")
    assert not og.prefer_cells() and not og.CLEAR_KERNEL and not og.WINDOWS
