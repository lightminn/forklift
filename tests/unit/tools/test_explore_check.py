"""Plan 2026-10-27 A-v6 6.6, PR-2b: the bundle tool's explore_check (tools/slam_survey_bundle.py) on synthetic truth
-- the explorer's end and home, V2', no truth overlap with the scene's walls, the footprint in the zone, at least one
automatic leg, and the final grid observing >= 80 % of the truth's reachable free cells."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))

import explore_scenes  # noqa: E402
import slam_survey_bundle as sb  # noqa: E402

FOOT = (1.29, 0.17, 0.36)
OFFSET = -0.34  # the rear axle in the base frame (dls08_measured)
ZONE = explore_scenes.ZONE_SITE


def _base(rear_site):
    """Truth base poses (x, y, z, qw, qx, qy, qz, world) for rear-axle poses in the site frame of the scene start."""
    sx, sy, _ = explore_scenes.START
    rows = []
    for x, y, yaw in rear_site:
        bx, by = sx + x - OFFSET * math.cos(yaw), sy + y - OFFSET * math.sin(yaw)
        rows.append((bx, by, 0.0, math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)))
    return np.array(rows)


def _grid(known=True):
    """A grid over the room in the world frame, every cell observed (or none)."""
    x0, x1, y0, y1 = explore_scenes.ROOM_SITE
    ox, oy = x0 + explore_scenes.START[0] - 0.5, y0 - 0.5
    shape = (int((y1 - y0 + 1.0) / 0.05), int((x1 - x0 + 1.0) / 0.05))
    return {"data": np.zeros(shape, np.int8) if known else np.full(shape, -1, np.int8),
            "origin": np.array([ox, oy, 0.0]), "resolution_m": 0.05}


PROBE = {"explore": {"end": "complete", "legs": [{"kind": "goto"}, {"kind": "return"}],
                     "events": [{"event": "goto"}, {"event": "no_frontier"}, {"event": "return"}, {"event": "home"}]}}
PATH = [(0.0, 0.0, 0.0), (1.5, -1.5, 0.0), (4.5, -1.5, 0.0), (1.5, -1.5, 0.0), (0.0, 0.0, 0.0)]


def _check(probe=PROBE, path=PATH, grid=None, world=True, scene="explore_wall", start=True, record=None,
           run_sha="same"):
    record = explore_scenes.scene_record(scene) if record is None else record
    sha = "a" * 64
    return sb.explore_check(probe, record, ZONE, FOOT, _base(path), OFFSET, _grid() if grid is None else grid,
                            {"ok": world}, {"ok": start}, sha, sha if run_sha == "same" else run_sha, sample_every=1)


def test_a_clean_survey_passes():
    out = _check()
    assert out["ok"], out
    assert out["overlap_poses"] == 0 and out["zone_exit_poses"] == 0 and out["observed"] == 1.0
    assert out["auto_legs"] == 1 and out["truth_home_error_m"] == 0.0


def test_the_denominator_is_the_zone_less_the_partition():
    out = _check()
    x0, x1, y0, y1 = ZONE
    zone_cells = round((x1 - x0) / 0.05) * round((y1 - y0) / 0.05)
    bx0, bx1, by0, by1 = explore_scenes.BLOCKS_SITE["explore_wall"][0]
    hidden = round((bx1 - bx0) / 0.05) * round((min(by1, y1) - by0) / 0.05)
    assert abs(out["reachable_cells"] - (zone_cells - hidden)) <= 120  # cell-edge rounding along the partition


def test_a_partly_observed_grid_fails_below_80_percent():
    grid = _grid()
    # the half of the room east of x site 3.0 left unknown
    east = int((3.0 + explore_scenes.START[0] - grid["origin"][0]) / 0.05)
    grid["data"][:, east:] = -1
    out = _check(grid=grid)
    assert out["observed"] < sb.EXPLORE_OBSERVED_MIN and not out["ok"]
    assert not _check(grid=_grid(known=False))["ok"]


def test_a_truth_wall_touch_fails():
    out = _check(path=[(0.0, 0.0, 0.0), (2.3, 1.0, 0.0)])  # the nose into the partition at x 3.4
    assert out["overlap_poses"] >= 1 and not out["ok"]


def test_the_footprint_leaving_the_zone_fails():
    out = _check(path=[(0.0, 0.0, 0.0), (0.0, -2.3, 0.0)])  # its south side past y -2.5
    assert out["zone_exit_poses"] == 1 and out["overlap_poses"] == 0 and not out["ok"]


@pytest.mark.parametrize("probe", [
    {"explore": {**PROBE["explore"], "end": "aborted"}},
    {"explore": {**PROBE["explore"], "end": "return_failed"}},
    {"explore": {**PROBE["explore"], "events": PROBE["explore"]["events"][:-1]}},
    {"explore": {**PROBE["explore"], "legs": [{"kind": "return"}]}},
    {},
])
def test_an_end_away_from_home_or_without_an_automatic_leg_fails(probe):
    assert not _check(probe=probe)["ok"]


def test_v2_prime_failing_fails():
    assert not _check(world=False)["ok"]


def test_a_partial_end_at_home_passes():
    assert _check(probe={"explore": {**PROBE["explore"], "end": "partial"}})["ok"]


def test_a_corner_into_the_partition_between_sample_points_fails():
    # Codex PR-2b round 1 P2-1: the partition's corner 5 mm inside the truck's nose at 45 degrees, no 5 cm sample point
    # in it -- the boxes are tested by their separating axes
    sx, sy, _ = explore_scenes.START
    rear = (-0.533381 - sx, -1.283883 - sy, math.pi / 4)
    out = _check(path=[(0.0, 0.0, 0.0), rear])
    assert out["overlap_poses"] == 1 and not out["ok"]


def test_a_failed_start_check_fails():
    # Codex PR-2b round 1 P2-2: the grid is read in world coordinates only when map <- world is the identity
    out = _check(start=False)
    assert not out["start_ok"] and not out["ok"]


def test_a_scene_other_than_the_runs_fails():
    # Codex PR-2b round 1 P2-3: the truth walls must be the scene the runner recorded
    out = _check(run_sha="b" * 64)
    assert not out["scene_matches_run"] and not out["ok"]
    assert not _check(run_sha=None)["ok"]


def test_a_floor_patch_is_no_wall():
    # Codex PR-2b round 1 P2-4: a floor patch is drawn only (Isaac makes no collider): not an obstacle, not hidden
    record = explore_scenes.scene_record("explore_wall")
    sx, sy, _ = explore_scenes.START
    record["visuals"].append({"kind": "floor", "x_m": sx + 0.5, "y_m": sy, "length_m": 2.0, "width_m": 2.0,
                              "yaw_rad": 0.0, "height_m": 0.002, "colour": [1, 1, 0]})
    clean = _check()
    out = _check(record=record)
    assert out["ok"] and out["overlap_poses"] == 0 and out["reachable_cells"] == clean["reachable_cells"]


def test_look_pose_error_records_each_looks_truth_error_and_what_the_match_did():
    """PR-4c (recorded, not judged): each standing look's site pose against the truth's rear axle at its stamp; an
    accepted match brought 0.10 m back (reduced), another moved the pose 0.08 m away from the truth (worsened)."""
    path = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (2.0, 1.0, 0.0), (0.0, 0.0, 0.0)]
    stamps = np.array([0.0, 1.0, 2.0, 3.0])
    looks = [
        {"standing": True, "stamp_s": 0.0, "site": [0.0, 0.0, 0.0], "match": {"status": "first"}},
        {"standing": True, "stamp_s": 1.0, "site": [2.0, 0.01, 0.0],
         "match": {"status": "accepted", "believed_site": [2.0, 0.11, 0.0], "path_since_accept_m": 2.0}},
        {"standing": True, "stamp_s": 2.0, "site": [2.0, 1.08, 0.0],
         "match": {"status": "accepted", "believed_site": [2.0, 1.0, 0.0], "path_since_accept_m": 1.0}},
        {"standing": True, "stamp_s": 2.0, "site": [2.0, 1.0, 0.0],  # the same stand looked at again: not moved
         "match": {"status": "accepted", "believed_site": [2.0, 1.03, 0.0], "path_since_accept_m": 0.0}},
        {"standing": False, "stamp_s": 2.5, "site": None},
        {"standing": True, "stamp_s": 9.0, "site": [0.0, 0.0, 0.0]},  # no truth at that stamp
    ]
    out = sb.look_pose_error({"explore": {"looks": looks}}, explore_scenes.scene_record("explore_wall"), stamps,
                             _base(path), OFFSET)
    assert out["looks"] == 5 and out["paired"] == 4 and out["unpaired"] == 1
    assert out["position_max_m"] == pytest.approx(0.08, abs=1e-6) and out["accepted"] == 3
    assert out["accepted_moved"] == 2 and out["reduced"] == 1 and out["worsened"] == 1
    assert out["truth_home"] == {"position_m": 0.0, "yaw_rad": 0.0}
