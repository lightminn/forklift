"""GridConfig.inside_free_observed (HIL 2026-12-06 hold:unknown, Codex boundary rounds 1-3): a cell wholly inside the
truck's outline at a scan's pose gets FREE only on the beams alone -- the band erosion over ``raw`` without the body
mask in its support -- and never over an OCCUPIED cell; off, the rule is today's (never FREE). Both clearing
implementations and both kernel modes agree, the numba cell path keeping one erosion cache per mask."""

import math

import numpy as np
import pytest

from forklift_core import kernels
from forklift_core.perception import obstacle_grid as og

TABLE = og.AgeErrorTable((0.1, 0.2, 0.3, 1.0, 3.0), (0.024, 0.030, 0.039, 0.091, 0.141),
                         (0.014, 0.022, 0.026, 0.039, 0.059))
BODY = (0.94, 0.17, 0.36)  # front, rear, half width from the rear axle (the real layer's body)
N = 720


def grid(on: bool) -> og.ObstacleGrid:
    return og.ObstacleGrid(og.GridConfig(x_min_m=-3, x_max_m=3, y_min_m=-3, y_max_m=3, error=TABLE,
                                         inside_free_observed=on))


def scan(t, pose, ranges, *, self_hit=None):
    ang = np.linspace(-math.pi, math.pi, N, endpoint=False)
    return og.ObstacleScan(t, "lidar", pose, (0.0, 0.0, 0.0), ang, np.asarray(ranges, float),
                           np.zeros(N, bool) if self_hit is None else self_hit, True, own_footprint=BODY)


def cell(g, x, y):
    c = g.config
    return int(math.floor((x - c.x_min_m) / c.resolution_m)), int(math.floor((y - c.y_min_m) / c.resolution_m))


def inside_cells(g, pose):
    m = g._rect_mask(pose, BODY, grow_m=-g.config.half_diagonal_m)
    return m


def snap(g, now):
    return g.snapshot(now, (0.0, 0.0, 0.0))


@pytest.fixture(autouse=True, params=["clear_original", "clear_cells"])
def clear_kernel(request, monkeypatch):
    monkeypatch.setattr(og, "CLEAR_KERNEL", request.param == "clear_cells")
    return request.param


def test_off_keeps_the_inside_unknown():
    g = grid(False)
    for k in range(3):
        g.add_scan(scan(0.05 * k, (0.0, 0.0, 0.3), np.full(N, np.inf)))
    s = snap(g, 0.12)
    inside = inside_cells(g, (0.0, 0.0, 0.3))
    assert inside.sum() > 50
    assert not (s.state[inside] == og.FREE).any()


def test_on_frees_the_inside_the_beams_cover():
    g = grid(True)
    for k in range(3):
        g.add_scan(scan(0.05 * k, (0.0, 0.0, 0.3), np.full(N, np.inf)))
    s = snap(g, 0.12)
    inside = inside_cells(g, (0.0, 0.0, 0.3))
    assert (s.state[inside] == og.FREE).mean() > 0.9  # open space: every disc near the LiDAR is crossed
    assert np.isfinite(s.free_stamp[inside & (s.state == og.FREE)]).all()


def test_a_moved_check_finds_the_old_inside_band_free():
    # the HIL row-2 mechanism: scans 1.5 cm to the side of where the truck is checked; a cell just inside the present
    # edge but wholly inside the scans' body (withheld today) must be FREE on the beams
    scan_pose, now_pose = (0.0, 0.015, 0.0), (0.0, 0.0, 0.0)
    target = (0.60, 0.325)  # centre 0.035 inside the present side edge (not withheld), 0.05 inside the scans' one
    for on, want in ((False, False), (True, True)):
        g = grid(on)
        for k in range(3):
            g.add_scan(scan(0.05 * k, scan_pose, np.full(N, np.inf)))
        i, j = cell(g, *target)
        assert inside_cells(g, scan_pose)[i, j] and not inside_cells(g, now_pose)[i, j]
        assert bool(snap(g, 0.12).state[i, j] == og.FREE) is want, on


def test_an_occupied_cell_inside_stays_occupied():
    # a reflection inside the body outline at the first scan, then open scans through it: FREE never covers it in
    # the inside branch (Codex boundary round 3 P1-2: the closing filter's end points stay)
    g = grid(True)
    pose = (0.0, 0.0, 0.0)
    ang = np.linspace(-math.pi, math.pi, N, endpoint=False)
    hit = np.full(N, np.inf)
    k = int(np.argmin(np.abs(ang - math.atan2(-0.25, 0.6))))
    hit[k] = math.hypot(0.6, -0.25)
    g.add_scan(scan(0.0, pose, hit))
    for t in (0.05, 0.10):
        g.add_scan(scan(t, pose, np.full(N, np.inf)))
    s = snap(g, 0.12)
    occ = (s.state == og.OCCUPIED) & inside_cells(g, pose)
    assert occ.any()
    i, j = cell(g, hit[k] * math.cos(ang[k]), hit[k] * math.sin(ang[k]))
    assert s.state[i, j] == og.OCCUPIED


def test_the_body_does_not_fill_the_inside_disc():
    # only a narrow sector of beams is usable: the target cell is crossed, its pose-error disc is not -- the body
    # mask must not complete the disc for an inside cell (Codex boundary round 1 P1)
    g = grid(True)
    pose = (0.0, 0.0, 0.0)
    ang = np.linspace(-math.pi, math.pi, N, endpoint=False)
    target = math.atan2(0.0, 0.6)
    masked = np.abs(ang - target) > math.radians(3.0)
    for k in range(3):
        g.add_scan(scan(0.05 * k, pose, np.full(N, np.inf), self_hit=masked))
    s = snap(g, 0.12)
    i, j = cell(g, 0.6, 0.0)
    assert s.state[i, j] != og.FREE


@pytest.mark.parametrize("mode", ["reference", "numba"])
def test_both_implementations_agree_with_it_on(mode, clear_kernel):
    if mode == "numba":
        pytest.importorskip("numba")
    if clear_kernel != "clear_cells":
        pytest.skip("compared once, from the cell path")
    kernels.set_mode(mode)
    try:
        rng = np.random.default_rng(11)
        freed_inside = 0
        for case in range(16):
            g = grid(True)
            rear = (float(rng.uniform(-1, 1)), float(rng.uniform(-1, 1)), float(rng.uniform(-math.pi, math.pi)))
            group = []
            for k in range(1 + case % 3):
                ranges = rng.uniform(0.3, 6.0, 360)
                ranges[rng.random(360) < 0.4] = np.inf
                ranges[rng.random(360) < 0.05] = np.nan
                ang = np.linspace(-math.pi, math.pi, 360, endpoint=False)
                usable = rng.random(360) > 0.1
                s = og.ObstacleScan(0.0, f"s{k}", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), ang, ranges,
                                    np.zeros(360, bool), True, own_footprint=BODY)
                geo = (rear, (rear[0], rear[1]), ranges, np.cos(ang), np.sin(ang), usable, np.full(360, 6.0))
                group.append((s, float(rng.uniform(0.0, 0.25)), geo))
            out = []
            for cells in (False, True):
                state = np.zeros(g.config.shape, dtype=np.uint8)
                state[::7, ::5] = og.OCCUPIED
                stamp = np.full(g.config.shape, np.nan)
                og.CLEAR_KERNEL = cells
                g._clear_group(group, state, stamp)
                out.append((state, stamp))
            og.CLEAR_KERNEL = True
            assert out[0][0].tobytes() == out[1][0].tobytes(), case
            assert out[0][1].tobytes() == out[1][1].tobytes(), case
            freed_inside += int(((out[0][0] == og.FREE) & inside_cells(g, rear)).sum())
        assert freed_inside > 100  # the inside branch acted
    finally:
        kernels.set_mode("reference")


@pytest.mark.parametrize("mode", ["reference", "numba"])
@pytest.mark.parametrize("direction,curvature", [(1, 0.36), (1, -0.36), (-1, 0.36), (-1, -0.36)])
def test_the_stop_arc_after_a_small_move_is_not_held_unknown(mode, direction, curvature, clear_kernel):
    # the HIL row-2 case end to end: the scans' body 1.5 cm off the checked pose; today the stop arc stops on the
    # band the scans withheld under their outline, with the rule on it walks on through seen cells
    if mode == "numba":
        pytest.importorskip("numba")
    from forklift_core.control.drive_permission import (
        DrivePermission,
        PermissionConfig,
        StoppingModel,
    )
    from forklift_core.planning.geometry import Footprint

    kernels.set_mode(mode)
    try:
        perm = DrivePermission(PermissionConfig(StoppingModel(latency_s=0.3, decel_mps2=0.5, margin_m=0.05),
                                                envelope_offset_m=0.01, evidence_max_age_s=0.35))
        hull, body = Footprint(1.29, 0.17, 0.36), Footprint(*BODY)
        yaw = -0.444  # the logged row 2's heading (an off-axis outline; on the grid's axes the gap does not show)
        out = {}
        for on, offset in ((False, 0.0), (False, 0.015), (True, 0.015)):
            g = grid(on)
            for k in range(3):
                g.add_scan(scan(0.05 * k, (0.0, offset, yaw), np.full(N, np.inf)))
            chk = perm.check_arc(snap(g, 0.12), (0.0, 0.0, yaw), curvature, direction, hull, body, 0.15)
            out[(on, offset)] = (chk.blocked, chk.verified_m)
        assert out[(False, 0.0)][0] is None, out  # scanned where it is checked: no gap (the cause is the move)
        assert out[(False, 0.015)] == ("unknown", 0.0), out
        assert out[(True, 0.015)][0] is None and out[(True, 0.015)][1] > 0.1, out
    finally:
        kernels.set_mode("reference")


def test_the_closing_outside_the_body_is_unchanged():
    # Codex boundary round 3 P1-2: an older reflection inside the body's front, a newer one beyond it on the same
    # bearing; the closing fills between them -- the rule on must leave every cell outside the inside region as off
    pose = (0.0, 0.0, 0.0)
    ang = np.linspace(-math.pi, math.pi, N, endpoint=False)
    k = int(np.argmin(np.abs(ang)))
    states = {}
    for on in (False, True):
        g = og.ObstacleGrid(og.GridConfig(x_min_m=-3, x_max_m=3, y_min_m=-3, y_max_m=3, error=TABLE,
                                          close_gap_m=0.25, inside_free_observed=on))
        for t, x in ((0.0, 0.85), (0.05, 1.25)):
            r = np.full(N, np.inf)
            r[k] = x
            g.add_scan(scan(t, pose, r))
        g.add_scan(scan(0.10, pose, np.full(N, np.inf)))
        states[on] = (snap(g, 0.12).state, inside_cells(g, pose))
    off, inside = states[False]
    on_ = states[True][0]
    np.testing.assert_array_equal(on_[~inside], off[~inside])
    assert (off == og.OCCUPIED).sum() > 0


def scan_flag(t, pose, ranges, flag):
    s = scan(t, pose, ranges)
    return og.ObstacleScan(s.stamp_s, s.sensor, s.odom_rear, s.laser_in_rear, s.angles_rad, s.ranges_m, s.self_hit,
                           s.may_clear, s.own_footprint, s.limit_m, inside_free=flag)


@pytest.mark.parametrize("cfg_on", [False, True])
def test_a_per_scan_verdict_overrides_the_run_wide_flag(cfg_on):
    """Transport plan PR-c1 C5: a scan's own verdict (``inside_free``) decides its inside cells, whatever the run-wide
    flag -- an approved scan frees them, an unapproved one never does; None keeps the run-wide rule."""
    pose = (0.0, 0.0, 0.3)
    inside = None
    for flag, want in ((True, True), (False, False), (None, cfg_on)):
        g = grid(cfg_on)
        for k in range(3):
            g.add_scan(scan_flag(0.05 * k, pose, np.full(N, np.inf), flag))
        s = snap(g, 0.12)
        inside = inside_cells(g, pose)
        frac = (s.state[inside] == og.FREE).mean()
        assert (frac > 0.9) if want else (frac == 0.0), (flag, cfg_on, frac)


def test_a_group_with_one_unapproved_scan_frees_nothing_inside():
    """Same-instant scans clear together: the group frees the inside only when every scan in it is approved."""
    pose = (0.0, 0.0, 0.3)
    g = grid(False)
    g.add_scan(scan_flag(0.0, pose, np.full(N, np.inf), True))
    g.add_scan(scan_flag(0.0, pose, np.full(N, np.inf), False))
    s = snap(g, 0.05)
    assert not (s.state[inside_cells(g, pose)] == og.FREE).any()
