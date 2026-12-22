"""Drive to a spot (a): the strict permit's survey-map fallback for the band the LiDAR cannot see
(docs/plans/2026-12-22-goto-permit-survey-fallback.md 2)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from forklift_core.control.drive_permission import RETAINED
from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, UNKNOWN, GridSnapshot
from forklift_core.planning.geometry import Footprint
from forklift_core.survey import permit_fallback as pf
from forklift_core.survey.goto import DriveMap

BODY = Footprint(0.94, 0.17, 0.36)
RES = 0.05
CFG = pf.FallbackConfig(enabled=True, band_m=0.10, m0_m=0.05, theta0_rad=math.radians(1.5), bias_inv_m=0.028,
                        margin_max_m=0.15, path_max_m=1.5)


def live(state_fill=UNKNOWN, n=80, origin=(-2.0, -2.0), stamp=10.0):
    """A live snapshot (n x n, rows = x) filled with one state; FREE cells stamped ``stamp - 0.1``."""
    state = np.full((n, n), state_fill, dtype=np.uint8)
    fs = np.where(state == FREE, stamp - 0.1, np.nan)
    return GridSnapshot(state, fs, stamp, (0.0, 0.0, 0.0), 0, 1, origin_x_m=origin[0], origin_y_m=origin[1],
                        resolution_m=RES)


def survey(fill=0, origin=(-5.0, -5.0), size_m=10.0, res=0.05, zone=(-4.5, 4.5, -4.5, 4.5), walls=()):
    """A survey map (rows = y): ``fill`` everywhere, ``walls`` (x0, x1, y0, y1) at 100."""
    n = int(round(size_m / res))
    d = np.full((n, n), fill, dtype=np.int8)
    cx = origin[0] + (np.arange(n) + 0.5) * res
    cy = origin[1] + (np.arange(n) + 0.5) * res
    for x0, x1, y0, y1 in walls:
        d[np.ix_((cy >= y0) & (cy <= y1), (cx >= x0) & (cx <= x1))] = 100
    return DriveMap(d, (origin[0], origin[1], 0.0), res, zone)


def cell_xy(snap, i, j):
    return snap.origin_x_m + (i + 0.5) * snap.resolution_m, snap.origin_y_m + (j + 0.5) * snap.resolution_m


def ij(snap, x, y):
    return int(math.floor((x - snap.origin_x_m) / snap.resolution_m)), \
        int(math.floor((y - snap.origin_y_m) / snap.resolution_m))


OUTLINE = Footprint(1.29, 0.17, 0.36)  # what the permit checks: to the fork tips
POSE = (0.0, 0.0, 0.0)
IDENT = (0.0, 0.0, 0.0)
BESIDE = (0.0, 0.40)  # left of the rear axle: in the band (half width 0.36)
FAR = (0.0, 1.20)  # well outside the band


def run(snap, dmap, t=IDENT, *, cfg=CFG, free_ok=True, path_m=0.0, seen=None, pose=POSE):
    return pf.substitute(snap, pose, OUTLINE, BODY, cfg, dmap, t, free_ok=free_ok, path_m=path_m, seen_occupied=seen)


def test_an_unknown_band_cell_takes_the_survey_free_with_the_snapshots_stamp():
    snap = live()
    out = run(snap, survey())
    i, j = ij(snap, *BESIDE)
    assert out.snapshot.state[i, j] == FREE and out.snapshot.free_stamp[i, j] == snap.stamp_s
    assert out.free > 0 and out.occupied == 0
    k, m = ij(snap, *FAR)
    assert out.snapshot.state[k, m] == UNKNOWN  # outside the band: untouched
    assert snap.state[i, j] == UNKNOWN  # the source is never written


@pytest.mark.parametrize("at, freed", [((1.075, 0.325), True), ((1.375, 0.325), True), ((1.375, -0.425), True),
                                       ((1.475, 0.0), False), ((1.075, 0.525), False), ((0.5, 0.0), False)])
def test_the_band_is_round_the_outline_the_permit_checks_beside_and_ahead_of_the_forks(at, freed):
    """12-21 survey: round the body alone, the cells beside the forks held half of the truck's places."""
    assert bool(run(live(), survey()).snapshot.state[ij(live(), *at)] == FREE) is freed


def test_a_survey_wall_within_the_margin_makes_the_band_cell_occupied():
    snap = live()
    out = run(snap, survey(walls=[(-0.3, 0.3, 0.44, 0.50)]))  # 4-10 cm beyond the cell at y 0.40
    i, j = ij(snap, *BESIDE)
    assert out.snapshot.state[i, j] == OCCUPIED and out.occupied > 0


def test_survey_unknown_keeps_the_cell_unknown():
    snap = live()
    out = run(snap, survey(fill=-1))
    i, j = ij(snap, *BESIDE)
    assert out.snapshot.state[i, j] == UNKNOWN and out.free == 0 and out.occupied == 0


@pytest.mark.parametrize("seen_state", [FREE, OCCUPIED, RETAINED])
def test_what_the_lidar_saw_is_never_replaced(seen_state):
    snap = live(state_fill=seen_state)
    out = run(snap, survey(walls=[(-0.3, 0.3, 0.44, 0.50)]))
    assert np.array_equal(out.snapshot.state, snap.state)
    assert out.free == 0 and out.occupied == 0


def test_without_free_ok_only_occupied_is_substituted():
    snap = live()
    walls = [(-0.3, 0.3, -0.50, -0.44)]  # right side wall; left side survey free
    out = run(snap, survey(walls=walls), free_ok=False)
    i, j = ij(snap, *BESIDE)
    k, m = ij(snap, 0.0, -0.40)
    assert out.snapshot.state[i, j] == UNKNOWN and out.snapshot.state[k, m] == OCCUPIED
    assert out.free == 0 and out.occupied > 0


def test_past_the_path_cap_no_cell_is_freed():
    out = run(live(), survey(), path_m=CFG.path_max_m + 0.01)
    assert out.free == 0


def test_the_margin_cap_alone_frees_a_near_cell_and_refuses_a_far_one():
    # inside the path cap; a lowered margin cap leaves the band beside the rear axle and refuses the front corners
    cfg = pf.FallbackConfig(**{**CFG.__dict__, "margin_max_m": 0.09})
    snap = live()
    out = run(snap, survey(), cfg=cfg, path_m=0.5)
    near = ij(snap, 0.0, 0.40)
    far = ij(snap, 0.95, 0.40)
    assert out.snapshot.state[near] == FREE
    assert out.snapshot.state[far] == UNKNOWN and out.refused > 0
    assert pf.margin_m(cfg, 0.5, math.hypot(0.05, 0.45)) <= 0.09 < pf.margin_m(cfg, 0.5, math.hypot(1.0, 0.45))


def test_the_margin_formula():
    assert pf.margin_m(CFG, 0.0, 0.0) == pytest.approx(0.05)
    s, r = 1.0, 1.21
    want = 0.05 + math.radians(1.5) * (s + r) + 0.028 * s * s / 2 + 0.028 * s * r
    assert pf.margin_m(CFG, s, r) == pytest.approx(want)


def test_a_cell_seen_occupied_since_the_goto_began_is_never_freed():
    snap = live()
    seen = np.zeros(snap.state.shape, dtype=bool)
    i, j = ij(snap, *BESIDE)
    seen[i + 1, j] = True  # a neighbour: the memory is dilated one cell
    out = run(snap, survey(), seen=seen)
    assert out.snapshot.state[i, j] == UNKNOWN
    assert out.free > 0  # the rest of the band still frees


def test_a_cell_whose_grown_square_leaves_the_zone_or_the_map_is_not_freed():
    snap = live()
    i, j = ij(snap, *BESIDE)
    # the zone edge 2 cm beyond the cell at y 0.40 (its square ends at 0.425 + margin 0.05)
    out = run(snap, survey(zone=(-4.5, 4.5, -4.5, 0.45)))
    assert out.snapshot.state[i, j] == UNKNOWN
    out = run(snap, survey(origin=(-5.0, -5.0), size_m=5.44))  # the array ends at y 0.44
    assert out.snapshot.state[i, j] == UNKNOWN
    # the right side, well inside both, still frees
    k, m = ij(snap, 0.0, -0.40)
    assert out.snapshot.state[k, m] == FREE


def test_the_frame_a_quarter_turn_and_another_origin_and_resolution():
    # the layer frame is the map turned +90 deg and moved: a layer point (x, y) is the map point (2 - y, 1 + x)
    t = (2.0, 1.0, math.pi / 2)
    snap = live(origin=(-1.9, -2.1))
    # a map wall at map x in [2.42, 2.50]: layer y in [-0.50, -0.42] -- the truck's right side only
    dmap = survey(origin=(-3.0, -4.0), size_m=12.0, res=0.1, walls=[(2.42, 2.5, 0.5, 1.5)])
    out = run(snap, dmap, t)
    right = ij(snap, 0.0, -0.40)
    left = ij(snap, 0.0, 0.40)
    assert out.snapshot.state[right] == OCCUPIED
    assert out.snapshot.state[left] == FREE


def test_map_from_layer_composes_the_fix_with_both_odometries():
    corr = (1.0, 2.0, 0.3)  # map <- wheel odometry
    rear_wheel = (0.5, -0.2, 0.1)  # the rear axle in the wheel odometry now
    rear_layer = (3.0, 4.0, -0.7)  # the same rear axle in the layer's odometry now
    t = pf.map_from_layer(corr, rear_wheel, rear_layer)
    want = pf.compose(corr, rear_wheel)  # the rear axle in the map
    got = pf.compose(t, rear_layer)
    assert got[0] == pytest.approx(want[0]) and got[1] == pytest.approx(want[1])
    assert math.remainder(got[2] - want[2], math.tau) == pytest.approx(0.0, abs=1e-12)


def settings():
    def bounds(m0, th, cap):
        return {"m0_m": {"value": m0, "measured": False, "source": "a"},
                "theta0_deg": {"value": th, "measured": False, "source": "b"},
                "bias_inv_m": {"value": 0.028, "measured": True, "source": "c"}, "margin_max_m": cap}

    return {"enabled": True, "band_m": 0.10, "path_max_m": 1.5, "memory_path_m": 5.0,
            "bounds": {"model": bounds(0.05, 1.5, 0.15), "real": bounds(0.08, 2.0, 0.22)}}


def load(tmp_path, raw, real):
    p = tmp_path / "f.yaml"
    p.write_text(yaml.safe_dump(raw))
    return pf.load_config(p, real=real)


def test_an_estimated_bound_runs_and_is_said_with_its_source(tmp_path):
    raw = settings()
    real, model = load(tmp_path, raw, True), load(tmp_path, raw, False)
    assert real.enabled and real.estimated is True and (real.m0_m, real.margin_max_m) == (0.08, 0.22)
    assert real.bounds["which"] == "real" and real.bounds["m0_m"] == {"value": 0.08, "measured": False, "source": "a"}
    assert model.m0_m == 0.05 and model.theta0_rad == pytest.approx(math.radians(1.5))
    raw["bounds"]["real"]["m0_m"]["measured"] = True
    assert load(tmp_path, raw, True).estimated is True  # both the position and the heading
    raw["bounds"]["real"]["theta0_deg"]["measured"] = True
    assert load(tmp_path, raw, True).estimated is False
    raw["enabled"] = False
    assert load(tmp_path, raw, False).enabled is False


@pytest.mark.parametrize("path, bad", [
    (("enabled",), "false"), (("bounds", "real", "m0_m"), 0.05), (("bounds", "real", "m0_m", "measured"), "false"),
    (("bounds", "real", "m0_m", "value"), float("nan")), (("bounds", "real", "theta0_deg", "value"), "2"),
    (("bounds", "real", "margin_max_m"), -0.1), (("bounds", "real", "theta0_deg", "source"), None)])
def test_a_malformed_setting_is_refused_not_guessed(tmp_path, path, bad):
    raw = settings()
    d = raw
    for k in path[:-1]:
        d = d[k]
    d[path[-1]] = bad
    with pytest.raises(ValueError):
        load(tmp_path, raw, True)


def test_disabled_changes_nothing():
    cfg = pf.FallbackConfig(**{**CFG.__dict__, "enabled": False})
    snap = live()
    out = run(snap, survey(walls=[(-0.3, 0.3, 0.44, 0.50)]), cfg=cfg)
    assert out.snapshot is snap and out.free == out.occupied == 0


REPO_SETTINGS = Path(__file__).resolve().parents[3] / "config" / "real" / "goto_permit_fallback.yaml"


def test_the_repo_settings_the_real_bounds_wider_than_the_models_and_estimated():
    real, model = pf.load_config(REPO_SETTINGS, real=True), pf.load_config(REPO_SETTINGS, real=False)
    assert real.enabled and real.estimated and real.band_m == pytest.approx(0.15)
    assert real.m0_m > model.m0_m and real.theta0_rad > model.theta0_rad


@pytest.mark.parametrize("real", [False, True])
@pytest.mark.parametrize("path_m", [0.0, 0.5, 1.0, 1.1])
def test_the_repo_settings_free_the_band_beside_the_truck_over_a_whole_leg(real, path_m):
    """The lead's check 2026-12-22: the settings must really open the band -- beside the rear axle, and (the real
    truck's wider bounds with their own cap) every band cell up to the client's look spacing of 1 m and its stop."""
    cfg = pf.load_config(REPO_SETTINGS, real=real)
    snap = live()
    out = run(snap, survey(), cfg=cfg, path_m=path_m)
    if path_m <= 1.0:
        assert out.snapshot.state[ij(snap, *BESIDE)] == FREE
        assert out.snapshot.state[ij(snap, -0.22, 0.0)] == FREE  # behind the rear face
    if real:
        assert out.refused == 0 and out.free > 0


def test_a_survey_wall_only_touching_the_grown_square_blocks():
    """Codex impl r1 P2-9: the squares are closed."""
    cfg = pf.FallbackConfig(**{**CFG.__dict__, "theta0_rad": 0.0, "bias_inv_m": 0.0, "m0_m": 0.05})
    snap = live()
    i, j = ij(snap, -0.22, 0.0)  # its square's rear edge at -0.25, grown to -0.30
    out = run(snap, survey(walls=[(-0.35, -0.30, -1.0, 1.0)]), cfg=cfg)  # the wall cell's edge exactly at -0.30
    assert out.snapshot.state[i, j] == OCCUPIED
    out = run(snap, survey(walls=[(-0.40, -0.35, -1.0, 1.0)]), cfg=cfg)
    assert out.snapshot.state[i, j] == FREE


def memory(at=(0.0, 0.0), path_m=5.0):
    return pf.SeenMemory(RES, -20.0, -20.0, at, path_m=path_m)


@pytest.mark.parametrize("at", [(0.0, 0.0), (21.0, -33.0)])
def test_the_memory_lies_around_where_the_session_began_and_past_it_nothing_is_freed(at):
    """Codex impl r1 P1-3: an odometry far from its start still remembers."""
    mem = memory(at)
    snap = live(origin=(at[0] - 2.0, at[1] - 2.0))
    snap.state[10, 20] = OCCUPIED
    mem.add(snap, 0.0, clears=False)
    got = mem.window(snap, 0.0)
    assert got[10, 20] and got.sum() == 1
    off = mem.window(live(origin=(at[0] + 78.0, at[1])), 0.0)  # half past the area's 80 m
    assert off[41:].all() and not off[:39].any()


def test_a_mark_goes_when_a_strict_scan_sees_the_cell_free_after_it_and_past_its_path():
    mem = memory()
    snap = live()
    snap.state[10, 20] = OCCUPIED
    mem.add(snap, 1.0, clears=True)
    seen_free = live(state_fill=FREE, stamp=11.0)
    mem.add(seen_free, 1.0, clears=False)  # the advisory session's FREE clears nothing
    assert mem.window(snap, 1.0)[10, 20]
    mem.add(live(state_fill=FREE, stamp=10.05), 1.0, clears=True)  # FREE evidence (9.95) older than the mark (10.0)
    assert mem.window(snap, 1.0)[10, 20]
    assert mem.window(snap, 6.0)[10, 20] and not mem.window(snap, 6.01)[10, 20]
    mem.add(seen_free, 1.0, clears=True)
    assert not mem.window(snap, 1.0)[10, 20]
