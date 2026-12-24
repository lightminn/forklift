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


@pytest.mark.parametrize("inside_free", [False, True])
def test_a_clearing_worked_out_once_gives_the_same_snapshots(mode, monkeypatch, inside_free):
    """The real layer's worker (2026-12-24): the obstacles alone, the map to drive on and the one to plan on differ by the hits."""
    monkeypatch.setattr(og, "CLEAR_KERNEL", True)
    asks = ({}, {"suppress": [(1.0, 0.5, 0.3, 1.5, 1.5, True)]}, {"keep": True})
    for seed in range(12):
        g = og.ObstacleGrid(og.GridConfig(x_min_m=-HALF, x_max_m=HALF, y_min_m=-HALF, y_max_m=HALF, error=TABLE, max_mark_m=5.0,
                                          max_clear_m=5.0, free_max_age_s=0.35, free_use_age_s=0.35, occupied_max_age_s=0.35,
                                          close_gap_m=0.25, free_min_width_m=0.5, free_r_cap_m=0.2))
        for s in scans(seed, inside_free):
            g.add_scan(s)
        worked, plain = [], og.ObstacleGrid._clear_group_cells
        monkeypatch.setattr(og.ObstacleGrid, "_clear_group_cells", lambda self, group: worked.append(1) or plain(self, group))
        for at in ((0.37, (0.0, 0.0, 0.0)), (0.37, (0.02, -0.01, 0.01)), (0.41, (0.02, -0.01, 0.01))):
            got = []
            for clears in (None, {}):
                g.clears = clears
                for kw in asks:
                    kw = {"keep_occupied": got[0].state == og.OCCUPIED} if kw.get("keep") else kw
                    got.append(g.snapshot(*at, **kw))
            for a, b in zip(got[:3], got[3:]):
                np.testing.assert_array_equal(a.state, b.state, err_msg=str(seed))
                np.testing.assert_array_equal(a.free_stamp, b.free_stamp, err_msg=str(seed))
        fresh = 3 * 3  # at each of the three instants the first scan is already older than free_max_age_s
        assert len(worked) == 4 * fresh  # three times plain, once shared
        monkeypatch.setattr(og.ObstacleGrid, "_clear_group_cells", plain)


def test_the_disks_cover_the_cells_of_each_point_drawn_alone():
    """The points of one cell are drawn once: the same cells as every point by itself, over the border too."""
    g = og.ObstacleGrid(og.GridConfig(x_min_m=-2.0, x_max_m=2.0, y_min_m=-1.5, y_max_m=1.5, error=TABLE))
    rng = np.random.default_rng(3)
    x, y = rng.uniform(-2.6, 2.6, 60).repeat(5), rng.uniform(-2.1, 2.1, 60).repeat(5)
    x, y = x + rng.normal(0.0, 0.02, 300), y + rng.normal(0.0, 0.02, 300)
    r = rng.choice([0.04, 0.09, 0.2], 300)
    res, want, got = g.config.resolution_m, np.zeros(g.config.shape, np.uint8), np.zeros(g.config.shape, np.uint8)
    for px, py, pr in zip(x, y, r):
        level = np.ceil(pr / (res / 4)) * (res / 4)
        for di, dj in og._reach_offsets(level / res):
            i, j = int(np.floor((px + 2.0) / res)) + di, int(np.floor((py + 1.5) / res)) + dj
            if 0 <= i < want.shape[0] and 0 <= j < want.shape[1]:
                want[i, j] = og.OCCUPIED
    g._mark_disks(got, x, y, r)
    np.testing.assert_array_equal(got, want)
    assert 500 < int((want == og.OCCUPIED).sum()) < want.size


def test_an_exact_mark_is_every_cell_the_point_can_reach_and_no_other():
    """docs/plans/2026-12-25-exact-marks.md: a cell is marked when its square comes within the radius of the hit's own
    point -- a subset of what the point's whole cell is drawn with, and never short of what the hit may be."""
    cfg = dict(x_min_m=-2.0, x_max_m=2.0, y_min_m=-1.5, y_max_m=1.5, error=TABLE)
    exact, wide = og.ObstacleGrid(og.GridConfig(**cfg, exact_marks=True)), og.ObstacleGrid(og.GridConfig(**cfg))
    rng, res = np.random.default_rng(5), exact.config.resolution_m
    x, y, r = rng.uniform(-2.3, 2.3, 200), rng.uniform(-1.8, 1.8, 200), rng.choice([0.0, 0.04, 0.0931, 0.2], 200)
    got, old = np.zeros(exact.config.shape, np.uint8), np.zeros(exact.config.shape, np.uint8)
    exact._mark_disks(got, x, y, r)
    wide._mark_disks(old, x, y, r)
    lo_x, lo_y = -2.0 + res * np.arange(got.shape[0])[:, None, None], -1.5 + res * np.arange(got.shape[1])[None, :, None]
    gap = np.hypot(np.maximum(np.maximum(lo_x - x, x - lo_x - res), 0.0), np.maximum(np.maximum(lo_y - y, y - lo_y - res), 0.0))
    np.testing.assert_array_equal(got == og.OCCUPIED, (gap <= r + 1e-9).any(axis=2))
    assert not ((got == og.OCCUPIED) & (old != og.OCCUPIED)).any() and (got == og.OCCUPIED).sum() < 0.85 * (old == og.OCCUPIED).sum()


def test_a_named_switch_is_kept(mode, monkeypatch):
    monkeypatch.setenv(og.CLEAR_ENV, "0")
    assert not og.prefer_cells() and not og.CLEAR_KERNEL and not og.WINDOWS
