"""The real survey's standing-look match (plan 2026-10-27 A-v6 6.7, PR-4c) on synthetic rooms."""

from __future__ import annotations

import dataclasses
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))

from room_sim import FOOTPRINT, LIDAR, MOUNT, Room, run  # noqa: E402
from test_explore import ROOMS, factory, zone_of  # noqa: E402

from forklift_core.sensors import bench_lidar  # noqa: E402
from forklift_core.survey.explore import ExploreConfig  # noqa: E402
from forklift_core.survey.standing_match import (  # noqa: E402
    StandingMatchConfig,
    StandingMatcher,
    compose,
    correction_of,
)

REAL_ROOM = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.4, 1.5, 2.5), (1.5, 2.5, -2.5, -1.7)])
REAL_ZONE = (-1.0, 7.0, -2.5, 2.5)


def scans_at(room, rear, mast_deg=0.0):
    return [room.scan(rear, mast_deg=mast_deg)[1:] for _ in range(3)]


def test_the_first_look_seeds_the_reference_and_keeps_the_believed_pose():
    m = StandingMatcher(FOOTPRINT, MOUNT)
    out = m.look((4.0, 0.0, 0.0), scans_at(REAL_ROOM, (4.0, 0.0, 0.0)), 0.0)
    assert out.status == "first" and out.rear == (4.0, 0.0, 0.0) and len(m.reference) > 100


def test_a_drifted_believed_pose_is_brought_back_to_the_truth():
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.look((4.0, 0.0, 0.0), scans_at(REAL_ROOM, (4.0, 0.0, 0.0)), 0.0)
    true = (2.0, 0.8, math.radians(30.0))
    believed = (2.08, 0.74, true[2] + math.radians(3.0))  # 3 m of path: within 0.45 m / 8 degrees
    out = m.look(believed, scans_at(REAL_ROOM, true), 3.0)
    assert out.status == "accepted", (out.reason, out.stats)
    assert math.hypot(out.rear[0] - true[0], out.rear[1] - true[1]) < 0.02
    assert abs(math.remainder(out.rear[2] - true[2], 2 * math.pi)) < math.radians(0.3)


def test_a_correction_past_what_the_odometry_can_have_drifted_is_refused():
    # the same 0.5 m offset: refused right after the last accepted look (bound 0.15 m), taken after 5 m of path
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.look((4.0, 0.0, 0.0), scans_at(REAL_ROOM, (4.0, 0.0, 0.0)), 0.0)
    true = (3.0, 0.5, 0.0)
    believed = (3.4, 0.2, 0.0)
    near = m.look(believed, scans_at(REAL_ROOM, true), 0.0)
    assert near.status == "refused" and near.reason == "bound" and near.rear == believed
    assert near.stats["shift_m"] == pytest.approx(0.5, abs=0.02)
    far = m.look(believed, scans_at(REAL_ROOM, true), 5.0)
    assert far.status == "accepted" and math.hypot(far.rear[0] - true[0], far.rear[1] - true[1]) < 0.02


def test_a_corridor_look_is_refused_and_its_points_stay_out_of_the_reference():
    # two long parallel walls, no end within the 8 m reach: the along-corridor direction is unobserved;
    # the look keeps the believed pose, the caller warns and goes on
    hall = Room(-20.0, 20.0, -1.5, 1.5)
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.look((0.0, 0.0, 0.0), scans_at(hall, (0.0, 0.0, 0.0)), 0.0)
    n = len(m.reference)
    believed = (2.1, 0.05, 0.0)
    out = m.look(believed, scans_at(hall, (2.0, 0.0, 0.0)), 2.0)
    # refused by the matcher's own acceptance (unobserved along the corridor: degenerate, or never settling)
    assert out.status == "refused" and out.reason in ("degenerate", "wide_cycle", "not_converged"), out.reason
    assert out.rear == believed
    assert len(m.reference) == n and m.counts == {"first": 1, "accepted": 0, "refused": 1}


def _square_wave(y0, sign, period=0.45, x0=-10.0, x1=10.0, step=0.01):
    xs = np.arange(x0, x1, step)
    tops = np.column_stack((xs, y0 + sign * 0.2 * (np.floor((xs - x0) / (period / 2)) % 2)))
    risers = [(x0 + k * period / 2, y0 + sign * t) for k in range(int((x1 - x0) / (period / 2)))
              for t in np.arange(0.0, 0.2, step)]
    return np.vstack((tops, np.asarray(risers)))


class _Points(StandingMatcher):
    """The matcher on given rear-frame points (a geometry no ray cast here gives cleanly)."""

    live = None

    def _points(self, scans):
        return self.live, np.zeros(len(self.live))


def _periodic():
    ref = np.vstack((_square_wave(1.5, 1), _square_wave(-1.5, -1)))
    m = _Points(FOOTPRINT, MOUNT)
    m._add(ref)
    m.live = ref[np.abs(ref[:, 0] - 0.3) < 3.0] - [0.3, 0.0]
    return m


@pytest.mark.parametrize("off", [0.0, 0.05, 0.10])
def test_a_repeated_pattern_matched_from_one_start_only_is_refused_as_not_unique(off):
    # Codex PR-4c plan r1 P2-1: two square-wave walls of a 0.45 m period -- from a believed pose 5-10 cm off along
    # them, the believed start alone is accepted with every point an inlier at the wrong pose; the starts about it
    # end elsewhere and the look is refused. 0.5 m since the last accepted look: a bound (0.2 m) short of the
    # pattern's half-period locks (0.21-0.24 m off, accepted by the matcher too)
    m = _periodic()
    out = m.look((0.3 + off, 0.0, 0.0), [], 0.5)
    if off == 0.0:
        assert out.status == "accepted" and out.stats["spread_m"] <= m.cfg.agree_m and not out.stats["rivals"]
    else:
        assert out.status == "refused" and out.reason == "not_unique", (out.reason, out.stats)
        assert out.rear == (0.3 + off, 0.0, 0.0)


@pytest.mark.parametrize("off", [0.0, 0.40])
def test_a_repeat_within_the_bound_is_refused_as_ambiguous(off):
    # Codex PR-4c r2 P2-6: 3 m since the last accepted look (a 0.45 m bound), believed 0.40 m off -- the near starts
    # all met at the wrong lock 0.45 m from the truth; the starts at the bound's edge find the other answer within it.
    # Believed at the truth, the period's next lock is within the bound as well: the look cannot tell them apart
    m = _periodic()
    out = m.look((0.3 + off, 0.0, 0.0), [], 3.0)
    assert out.status == "refused" and out.reason in ("ambiguous", "not_unique"), (out.reason, out.stats)
    assert out.rear == (0.3 + off, 0.0, 0.0) and m.counts["accepted"] == 0


@pytest.mark.parametrize("wheels", [0.50, 0.53])
def test_a_second_place_is_not_taken_where_the_first_holds_the_scans_too(wheels):
    # Codex #1094 r1 P1: walls of a 0.70 m period, the truck at 0.30, the drive to spot's matches gone to the next
    # repeat (1.00) and put back 0.5 m from the encoders' place. The look from the encoders' place is refused (at 0.50
    # ambiguous, at 0.53 few_inliers); from the matches' place alone the wrong repeat was the only one within the bound
    ref = np.vstack((_square_wave(1.5, 1, 0.70), _square_wave(-1.5, -1, 0.70)))
    m = _Points(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, agree_m=0.06, max_iterations=80))
    m._add(ref)
    m.live = ref[np.abs(ref[:, 0] - 0.3) < 3.0] - [0.3, 0.0]
    there = (wheels + 0.5, 0.0, 0.05)
    assert m.look((wheels, 0.0, 0.0), [], 4.5, commit=False).status == "refused"
    assert m.look(there, [], 4.5, commit=False).rear[0] == pytest.approx(1.0, abs=0.01)  # alone: 0.70 m off, taken
    out = m.look(there, [], 4.5, also=(wheels, 0.0, 0.0), commit=False)
    assert out.status == "refused" and out.reason == "ambiguous", (out.reason, out.stats)


def test_a_second_place_is_not_taken_where_the_first_is_off_in_place_and_heading_together():
    # Codex #1094 r2 P1: posts 1.05 m apart, only the far ones seen, the encoders 0.55 m and 9.2 deg out at once -- no
    # start moved along or turned alone found the truth, and the matches' place 1.05 m off was taken
    ring = np.arange(0, 6.28, 0.1)
    ref = np.vstack([np.column_stack((k * 1.05 + 0.07 * np.cos(ring), y + 0.07 * np.sin(ring)))
                     for k in range(-10, 11) for y in (-1.5, 1.5)])
    m = _Points(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, agree_m=0.06, max_iterations=80))
    m._add(ref)
    m.live = ref[(np.abs(ref[:, 0]) < 8 * 1.05) & (np.abs(ref[:, 0]) > 4.5)]
    wheels, there = (0.5498, 0.0, 0.16), (1.05, 0.0, 0.025)
    assert m.look(there, [], 4.5, commit=False).status == "accepted"  # alone
    out = m.look(there, [], 4.5, also=wheels, commit=False)
    assert out.status == "refused" and out.reason == "ambiguous", (out.reason, out.stats)
    assert any(abs(r[0]) < 0.02 for r in out.stats["rivals"])


@pytest.mark.parametrize("off", [(0.55, 0.0, 0.166), (-0.35, 0.42, -0.166), (0.0, -0.55, 0.166)])
def test_a_second_place_is_taken_where_only_it_holds_the_scans(off):
    # the truck, 2026-12-22: the encoders 0.55 m and 9.5 deg out after 8 m, the matches right
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.look((4.0, 0.0, 0.0), scans_at(REAL_ROOM, (4.0, 0.0, 0.0)), 0.0)
    true = (3.8, 0.1, 0.05)
    wheels = tuple(a + b for a, b in zip(true, off, strict=True))
    out = m.look((3.86, 0.06, 0.07), scans_at(REAL_ROOM, true), 8.0, also=wheels, commit=False)
    assert out.status == "accepted", (out.reason, out.stats)
    assert math.hypot(out.rear[0] - true[0], out.rear[1] - true[1]) < 0.02


def test_a_repeat_at_45_degrees_within_the_bound_is_refused_too():
    # Codex PR-4c r3 P2-5: the same walls turned 45 degrees, believed 0.40 m off along them -- axis-only starts at the
    # bound found no rival and took the lock 0.45 m from the truth; the diagonal starts find the truth within it
    c, s_ = math.cos(math.pi / 4), math.sin(math.pi / 4)
    rot = np.array([[c, -s_], [s_, c]])
    m = _Points(FOOTPRINT, MOUNT)
    m.cfg = m.cfg  # defaults
    ref = np.vstack((_square_wave(1.5, 1), _square_wave(-1.5, -1)))
    m._add(ref @ rot.T)
    live = ref[np.abs(ref[:, 0] - 0.3) < 3.0] - [0.3, 0.0]
    m.live = live
    truth = (0.3 * c, 0.3 * s_, math.pi / 4)
    believed = (truth[0] + 0.40 * c, truth[1] + 0.40 * s_, truth[2])
    out = m.look(believed, [], 3.0)
    assert out.status == "refused" and out.reason in ("ambiguous", "not_unique"), (out.reason, out.stats)


def test_the_correction_bound_is_capped():
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.look((4.0, 0.0, 0.0), scans_at(REAL_ROOM, (4.0, 0.0, 0.0)), 0.0)
    out = m.look((3.0, 0.5, 0.0), scans_at(REAL_ROOM, (3.0, 0.5, 0.0)), 50.0)
    assert out.stats["bound_m"] == pytest.approx(0.6) and out.stats["bound_rad"] == pytest.approx(math.radians(10.0), abs=1e-5)


def test_the_trucks_own_points_are_dropped_before_matching():
    # a mast in front of the LiDAR (fixed in the scan): dropped, so it cannot pull the match toward no motion
    m = StandingMatcher(FOOTPRINT, MOUNT)
    pts = m.rear_points(scans_at(REAL_ROOM, (4.0, 0.0, 0.0), mast_deg=10.0))
    g = m.cfg.body_margin_m
    inside = ((pts[:, 0] <= FOOTPRINT.front_m + g) & (pts[:, 0] >= -FOOTPRINT.rear_m - g)
              & (np.abs(pts[:, 1]) <= FOOTPRINT.half_width_m + g))
    assert len(pts) and not inside.any()
    m.look((4.0, 0.0, 0.0), scans_at(REAL_ROOM, (4.0, 0.0, 0.0), mast_deg=10.0), 0.0)
    true = (3.0, 0.0, 0.0)
    out = m.look((3.12, 0.0, 0.0), scans_at(REAL_ROOM, true, mast_deg=10.0), 1.0)
    assert out.status == "accepted" and abs(out.rear[0] - 3.0) < 0.02


def test_too_few_points_for_a_reference():
    m = StandingMatcher(FOOTPRINT, MOUNT)
    out = m.look((0.0, 0.0, 0.0), [(np.full(400, np.nan), -math.pi, 2 * math.pi / 400)], 0.0)
    assert out.status == "refused" and out.reason == "too_few_points" and not len(m.reference)


def test_correction_of_composes_back():
    odom, corrected = (1.0, 2.0, 0.4), (1.3, 1.7, 0.55)
    c = correction_of(corrected, odom)
    assert compose(c, odom) == pytest.approx(corrected)


@pytest.mark.parametrize("deg_per_m", [0.9, 1.2, 1.5])
def test_a_drifting_run_with_matched_look_stops_stays_off_the_walls_and_ends_home_in_truth(deg_per_m):
    # the Isaac odometry's heading drift (0.9 degree a metre) and past the odometry-only limit (about 1.1, the
    # 2026-12-12 sweep): matching only at the legs' ends still left a 12.6 m leg 0.6 m and 11 degrees off and into a
    # block in truth (2026-12-13); stopping to look keeps every accepted look on the truth and the run home. The truck's
    # spacing, 1 m out and 3 m home: with 3 m out and every corner looked into, one drift of ten (0.95) had 5.6 m of narrow
    # way without a look, 0.38 m off at its end and into the corner's wall (2026-12-25; the permit is not modelled here)
    cfg = ExploreConfig(plan_deadline_s=2.0, zone_inset_per_m=0.05, zone_inset_max_m=0.6, path_budget_m=30.0,
                        home_in_bounds=True, worth_cells_per_m=0.0)
    looks = []
    ex, path, legs = run(REAL_ROOM, REAL_ZONE, (4.0, 0.0, 0.0), factory(cfg), home=(0.0, 0.0, 0.0),
                         heading_bias_per_m=math.radians(deg_per_m), matcher=StandingMatcher(FOOTPRINT, MOUNT),
                         looks=looks, look_every_m=1.0, return_look_every_m=3.0)
    assert ex.end in ("complete", "partial") and ex.events[-1]["event"] == "home", ex.events[-5:]
    assert sum(u["size_m"] for u in ex.left()) <= 1.0, ex.left()  # a corner no plan leads to, by where the looks were
    assert legs >= 2 and not REAL_ROOM.overlaps(path)
    assert any(e["event"] == "look_stop" for e in ex.events)
    accepted = [(t, a) for t, _b, a, s in looks if s == "accepted"]
    assert accepted and all(math.hypot(a[0] - t[0], a[1] - t[1]) < 0.03 for t, a in accepted)
    x, y, _ = path[-1]
    assert math.hypot(x, y) <= 0.3  # home in truth, not only in the believed frame


def test_a_refused_look_adds_hits_only_and_does_not_count():
    from forklift_core.survey.explore import ExploreMap
    m1, m2 = ExploreMap(REAL_ZONE, ExploreConfig()), ExploreMap(REAL_ZONE, ExploreConfig())
    (lx, ly, lyaw), r, a0, da = REAL_ROOM.scan((4.0, 0.0, 0.0))
    m1.add_scan((lx, ly, lyaw), r, a0, da, (4.0, 0.0, 0.0), FOOTPRINT)
    m2.add_scan((lx, ly, lyaw), r, a0, da, (4.0, 0.0, 0.0), FOOTPRINT, free=False)
    assert m1.scans == 1 and m2.scans == 0
    assert not m2.passes.any() and not m2.hits.any() and m1.passes.any()
    assert (m2.soft == (m1.hits > 0)).all()  # its hits are temporary obstacles, not counted


def test_refused_hits_never_turn_a_known_free_cell_and_clear_on_the_next_confident_scan():
    # Codex PR-4c r2 P2-4: a free cell (two passes) under two refused scans' stray hits stays free -- no frontier or
    # gain changes -- while the planning grid keeps off it until a scan placed with confidence comes
    from forklift_core.survey.explore import FREE
    ex = _seen_explorer()
    states0 = ex.map.states()
    i, j = ex.map.cell(2.6, 1.5)  # free, and under neither the handover's nor the home's never-seen outline
    assert states0[i, j] == FREE and not ex.planning_grid().occupied[i, j]
    beside = (2.6, 0.5, math.pi / 2)  # a stray scan: from 1 m below, its hit lands on (2.6, 1.5)
    for _ in range(2):
        ranges = np.full(360, np.nan)
        ranges[0] = 1.0
        ex.observe(beside, ranges, 0.0, 2 * math.pi / 360, (2.6, -0.1, math.pi / 2), free=False)
    assert ex.map.states()[i, j] == FREE and (ex.map.states() == states0).all()
    assert ex.planning_grid().occupied[i, j]
    (lx, ly, lyaw), r, a0, da = REAL_ROOM.scan((4.0, 0.0, 0.0))
    ex.observe((lx, ly, lyaw), r, a0, da, (4.0, 0.0, 0.0))
    assert not ex.map.soft.any() and not ex.planning_grid().occupied[i, j]


def test_no_accepted_match_for_ten_metres_sends_the_explorer_home():
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.look((4.0, 0.0, 0.0), scans_at(REAL_ROOM, (4.0, 0.0, 0.0)), 2.0)
    assert not m.lost(11.9) and m.lost(12.0)
    ex = factory(ExploreConfig(plan_deadline_s=2.0))(REAL_ZONE, (4.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    ex.go_home("match_lost", driven_m=12.0)
    assert ex.mode == "return" and ex.result == "partial" and ex.events[-1]["event"] == "match_lost"
    ex.go_home("match_lost", driven_m=13.0)  # once
    assert [e["event"] for e in ex.events].count("match_lost") == 1


def _seen_explorer(at=(4.0, 0.0, 0.0), home=(0.0, 0.0, 0.0)):
    ex = factory(ExploreConfig(plan_deadline_s=2.0))(REAL_ZONE, at, home)
    for _ in range(3):
        (lx, ly, lyaw), r, a0, da = REAL_ROOM.scan(at)
        ex.observe((lx, ly, lyaw), r, a0, da, at)
    return ex


def test_a_goto_cut_by_a_look_stop_plans_on_to_the_same_goal_first():
    ex = _seen_explorer()
    d = ex.decide((4.0, 0.0, 0.0), 0.0, 0.0)
    assert d.kind == "goto"
    goal, cluster = tuple(d.plan.poses[-1]), d.cluster
    mid = tuple(d.plan.poses[len(d.plan.poses) // 3])
    ex.report("look")
    assert ex.events[-1]["event"] == "look_stop" and np.allclose(ex.resume["goal"][:2], goal[:2])
    again = ex.decide(mid, 1.0, 2.0)
    assert again.kind == "goto" and again.cluster == cluster and ex.events[-1]["event"] == "resume"
    assert np.allclose(again.plan.poses[-1][:2], goal[:2], atol=0.05)
    assert ex.resume is None and ex.pending["kind"] == "goto"


def test_a_longer_way_than_the_rest_of_the_cut_leg_is_not_taken(monkeypatch):
    """Demonstration mock 2026-12-23: after every look the plan to the same goal turned back, 3.3 m left and 8.7 m
    planned, and the truck went to and fro over 1 m for 7 minutes. The rest is driven on, unless the map shut it."""
    from dataclasses import replace

    def cut_after_1m(times=2.7):  # 8.7 m for the 3.3 left
        ex = _seen_explorer()
        d = ex.decide((4.0, 0.0, 0.0), 0.0, 0.0)
        s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(d.plan.poses[:, :2], axis=0).T))]
        i = int(np.searchsorted(s, 1.0))
        assert d.kind == "goto" and s[-1] > 1.5
        ex.report("look", float(s[i]))
        real, left = ex._plan, float(s[-1] - s[i])
        monkeypatch.setattr(ex, "_plan", lambda *a, **k: replace(real(*a, **k), length_m=times * left))
        return ex, d.plan, i, left

    ex, plan, i, left = cut_after_1m()
    again = ex.decide(tuple(plan.poses[i] + [0.03, 0.02, 0.01]), 1.0, 2.0)
    assert again.kind == "goto" and np.array_equal(again.plan.poses, plan.poses[i:])
    assert again.plan.length_m == pytest.approx(left) and len(again.plan.directions) == len(again.plan.poses)
    assert again.plan.directions[0] == plan.directions[i + 1] and [e["event"] for e in ex.events][-2:] == ["rest_kept", "resume"]
    # and the rest of the rest, at the next look
    ex.report("look", 0.2)
    assert ex.cut.length_m == pytest.approx(left - 0.2, abs=0.06)
    # a way a little longer is what the look showed: taken
    ex, plan, i, left = cut_after_1m(1.3)
    assert ex.decide(tuple(plan.poses[i]), 1.0, 2.0).plan.length_m == pytest.approx(1.3 * left)
    # the truck is not where the rest begins, or something stands on it: the new plan
    for blocked in (False, True):
        ex, plan, i, left = cut_after_1m()
        rear = tuple(plan.poses[i] + ([0.0, 0.0, 0.0] if blocked else [0.0, 0.4, 0.0]))
        if blocked:
            monkeypatch.setattr("forklift_core.survey.explore.make_checker", _no_room(plan.poses[-1][:2]))
        again = ex.decide(rear, 1.0, 2.0)
        assert "rest_kept" not in [e["event"] for e in ex.events] and again.plan.length_m == pytest.approx(2.7 * left)


def test_the_way_home_is_never_the_rest_of_a_leg_to_a_cluster():
    """Codex P1: the time ran out at a look stop near the leg's end, the way home was longer than the rest of the leg,
    and the truck drove to the cluster as its return."""
    ex = _seen_explorer()
    d = ex.decide((4.0, 0.0, 0.0), 0.0, 0.0)
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(d.plan.poses[:, :2], axis=0).T))]
    i = int(np.searchsorted(s, s[-1] - 0.8))
    ex.report("look", float(s[i]))
    assert ex.cut is not None
    home = ex.decide(tuple(d.plan.poses[i]), ex.cfg.time_budget_s + 1.0, float(s[i]))
    assert home.kind == "return" and math.dist(home.plan.poses[-1][:2], ex.home[:2]) <= 0.15
    # cut in its turn, the rest of the way home is its own
    ex.report("look", 0.5)
    assert ex.cut is not None and ex.cut_kind == "return"


def _no_room(at):
    """A checker that finds the poses about ``at`` taken."""
    from types import SimpleNamespace

    return lambda *a, **k: SimpleNamespace(free=lambda pose, margin: math.dist(pose[:2], at) > 0.3)


def test_a_resumed_leg_past_the_path_budget_is_not_driven():
    # Codex PR-4c r2 P2-3: the resume takes the same length check as a candidate's leg
    ex = _seen_explorer()
    d = ex.decide((4.0, 0.0, 0.0), 0.0, 0.0)
    assert d.kind == "goto"
    ex.report("look")
    again = ex.decide((4.0, 0.0, 0.0), 1.0, ex.cfg.path_budget_m - 0.5)
    assert {"event": "resume_failed", "cluster": list(d.cluster), "status": "over_budget"} in ex.events
    assert again.kind != "goto" or float(again.plan.length_m) <= 0.5


def test_the_room_check_wants_the_clearance_and_the_margin():
    ex = _seen_explorer()
    ok = ex.room_checker((4.0, 0.0, 0.0))
    assert ok((3.0, 0.0, 0.0), 0.10)
    # beside the block (1.5-2.5, -2.5..-1.7): the footprint's side 0.12 m off its face -- the clearance (0.10) holds,
    # the clearance and the margin do not
    y = -1.7 + 0.36 + 0.12
    assert ok((1.6, y, 0.0), 0.0) and not ok((1.6, y, 0.0), 0.10)


def test_a_refused_hit_near_the_handover_still_blocks_the_planning():
    # Codex PR-4c r3 P2-4: the never-seen exemption reaches 1 m round the handover pose; a refused look's hit 0.6 m
    # ahead of the fork tips (a known free cell inside it) blocks the planning there -- only under the body it does not
    ex = _seen_explorer()
    ahead = ex.map.cell(4.0 + FOOTPRINT.front_m + 0.6, 0.0)
    under = ex.map.cell(4.5, 0.0)
    ex.map.soft[ahead] = ex.map.soft[under] = True
    g = ex.planning_grid()
    assert g.occupied[ahead] and not g.occupied[under]


def test_a_frozen_reference_from_the_map_matches_and_never_grows():
    """Drive-to-spot plan D1: the built map's wall points as a fixed reference -- the first look is matched against it
    (no "first" seeding), an accepted look's points do not join it, a drift is brought back."""
    walls = np.argwhere(REAL_ROOM.occ) * REAL_ROOM.res + np.array([REAL_ROOM.x0, REAL_ROOM.y0]) + REAL_ROOM.res / 2
    m = StandingMatcher(FOOTPRINT, MOUNT)
    m.preset(walls)
    n = len(m.reference)
    truth = (3.0, 0.5, 0.2)
    out = m.look((3.08, 0.45, 0.17), scans_at(REAL_ROOM, truth), 0.5)
    assert out.status == "accepted", out.reason
    assert math.hypot(out.rear[0] - truth[0], out.rear[1] - truth[1]) < 0.03 and abs(out.rear[2] - truth[2]) < 0.01
    assert len(m.reference) == n and m.driven_at_accept == 0.5
    m.reset()
    assert len(m.reference) == n  # a frozen reference is the map's: reset does not drop it


def test_a_survey_that_ends_on_refused_looks_or_a_long_unmatched_path_says_its_position_is_uncertain():
    m = StandingMatcher(FOOTPRINT, MOUNT)
    assert m.position_end(0.0, None)["uncertain"]  # never a look taken
    m.look((0.5, 0.0, 0.0), scans_at(REAL_ROOM, (0.5, 0.0, 0.0)), 0.0)
    assert not m.position_end(2.9, "accepted")["uncertain"]
    assert m.position_end(0.5, "refused") == {"uncertain": True, "why": ["last_look_refused"],
                                              "path_since_match_m": 0.5, "last_look": "refused"}
    assert m.position_end(3.1, "accepted")["why"] == ["long_since_match"]
    # the odometry the path is summed on is gone, or the start T was never looked at: unsure whatever the looks said
    assert m.position_end(0.4, "accepted", odometry_broken=True) == {
        "uncertain": True, "why": ["odometry_broken"], "path_since_match_m": None, "last_look": "accepted"}
    assert m.position_end(0.4, "accepted", start_seen=False)["why"] == ["no_start_reference"]


@pytest.mark.parametrize("deg_per_m", [0.0, 1.5])
def test_looks_a_metre_apart_keep_matching_past_pillars(deg_per_m):
    """The first leg between the pillars (2.7 m) showed so much not seen before that the look after it was refused even
    without drift (inliers 0.51-0.53 of the 0.6 wanted), every later one too, and the survey was given up after ten
    metres (2026-12-22). A metre apart the looks overlap enough: matched, home in truth, and nothing left but the half
    metre behind a pillar that no stand sees (counted since 2026-12-25)."""
    cfg = ExploreConfig(plan_deadline_s=5.0, return_deadline_s=25.0, zone_inset_per_m=0.05, zone_inset_max_m=0.6,
                        path_budget_m=30.0, home_in_bounds=True, worth_cells_per_m=0.0)
    room, start = ROOMS["pillars"]
    looks = []
    ex, path, _ = run(room, zone_of(room), start, factory(cfg), heading_bias_per_m=math.radians(deg_per_m),
                      matcher=StandingMatcher(FOOTPRINT, MOUNT), looks=looks, look_every_m=1.0,
                      return_look_every_m=3.0)
    assert ex.end in ("complete", "partial") and ex.events[-1]["event"] == "home", ex.events[-5:]
    assert all(u["size_m"] <= 0.5 and u["why"] in ("no_way", "slow") for u in ex.left()), ex.left()
    assert not room.overlaps(path)
    refused = sum(s == "refused" for *_, s in looks)
    assert refused <= 1, refused
    # the look at the end knows where it stands; how far beside home that is, is the drift since the look before it (3 to 6 m)
    truth, _, matched, status = looks[-1]
    assert status == "accepted" and math.dist(matched[:2], truth[:2]) < 0.05, looks[-1]
    way = np.array([q[:2] for q in path], float)
    before = len(way) - 1 - int(np.argmin(np.hypot(*(way[::-1] - np.array(looks[-2][0][:2])).T)))
    blind = float(np.hypot(*np.diff(way[before:], axis=0).T).sum())
    assert blind < 6.5 and math.hypot(path[-1][0] - start[0], path[-1][1] - start[1]) <= 0.1 + 0.5 * math.radians(deg_per_m) * blind**2


WIDE = Room(-1.5, 12.5, -6.0, 6.0, boxes=[(3.0, 3.8, -4.0, -3.2), (4.2, 5.0, 3.0, 3.8), (8.5, 9.2, -2.4, -1.6)])


def scans_720(rear):
    """The truck's own beam count: half a degree apart, 9 cm at 10 m."""
    return [WIDE.scan(rear, beams=720, range_max=16.0)[1:] for _ in range(3)]


def test_a_far_wall_counts_by_the_distance_across_it():
    """The lab1 survey (2026-12-22): 6 m on, two thirds of the points had no reference point within 5 cm although the
    pose was right -- the beams stand 9 cm apart on a wall 10 m away."""
    share = {}
    for by_wall in (False, True):
        m = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, count_by_wall=by_wall))
        m.look((0.0, 0.0, 0.0), scans_720((0.0, 0.0, 0.0)), 0.0)
        res = m.look((3.05, 0.04, 0.01), scans_720((3.0, 0.0, 0.0)), 3.0, commit=False)
        share[by_wall] = res.stats["inlier_fraction"]
    assert res.status == "accepted" and math.dist(res.rear[:2], (3.0, 0.0)) < 0.02
    assert share[True] > share[False] + 0.05


def test_counting_by_wall_still_refuses_a_wall_that_is_not_there():
    m = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, count_by_wall=True))
    m.look((0.0, 0.0, 0.0), scans_720((0.0, 0.0, 0.0)), 0.0)
    other = Room(-1.5, 9.0, -3.5, 7.5, boxes=[(5.0, 6.5, -1.0, 0.5)])
    res = m.look((3.0, 0.0, 0.0), [other.scan((3.0, 0.0, 0.0), beams=720, range_max=16.0)[1:] for _ in range(3)], 3.0)
    assert res.status == "refused"


def test_a_preset_map_is_counted_as_before():
    """The goto's reference is a map's wall cells: no beams, so nothing along the wall is granted."""
    pts = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0)).rear_points(scans_720((0.0, 0.0, 0.0)))
    out = []
    for by_wall in (False, True):
        m = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, count_by_wall=by_wall))
        m.preset(pts)
        out.append(m.look((1.0, 0.0, 0.0), scans_720((1.0, 0.0, 0.0)), 1.0, commit=False).stats["inlier_fraction"])
    assert out[0] == out[1]


@pytest.mark.parametrize("wall, tooth, true, believed, first, every", [
    ((3.6, 3.7), (3.0, 3.6), 4.0, 3.6, -5.76, .48),  # the true place 0.64 on the walls, short of information
    ((2.8, 2.9), (2.0, 2.8), 4.5, 4.1, -5.76, .48),  # the true place 0.59, the wrong one 0.63
    ((2.8, 2.9), (2.0, 2.8), 4.5, 4.1, -6.6, .55),  # the true place 0.58 and never settled: it goes round in 0.3 mm
])
def test_a_repeat_of_the_room_is_refused_although_the_true_place_is_not_taken_itself(wall, tooth, true, believed,
                                                                                     first, every):
    """Teeth all along one side: counted by wall the look agreed on a place about 0.55 m off from every start, and the
    true one was no rival because it was just not good enough to be taken (Codex explore-handover-match r1-r3)."""
    teeth = [(-22, 22, -10.1, -10), (-22, 22, *wall)] + [(x, x + .05, *tooth) for x in np.arange(first, 22, every)]
    m = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, count_by_wall=True))
    lidar = dataclasses.replace(LIDAR, mount=(*LIDAR.mount[:3], MOUNT[2]))  # turned as the room's figures have it

    def looked(at):
        r = np.asarray(bench_lidar.scan(at, teeth, lidar, beams=720, rmax=16.0)[1], dtype=np.float32)
        return [(r, -math.pi, 2 * math.pi / 720)] * 3

    m.look((0.0, 0.0, 0.0), looked((0.0, 0.0, 0.0)), 0.0)
    res = m.look((believed, 0.0, 0.0), looked((true, 0.0, 0.0)), believed)
    assert res.status == "refused" and res.reason == "ambiguous", (res.reason, res.rear)


def test_the_distance_along_a_wall_leaves_the_distance_across_it_out():
    m = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(count_by_wall=True))
    wall = np.column_stack((np.arange(0.0, 6.0, 0.2), np.full(30, 2.0)))
    m._add(wall, np.full(30, 0.09))
    off = wall[3:-3] + (0.085, 0.045)  # 8.5 cm along, 4.5 cm across: 9.6 cm away
    assert m._share_by_wall(off, (0.0, 0.0, 0.0), None, None) == 1.0
    assert m._share_by_wall(wall[3:-3] + (0.095, 0.045), (0.0, 0.0, 0.0), None, None) == 0.0
    assert m._share_by_wall(np.zeros((0, 2)), (0.0, 0.0, 0.0), None, None) == 0.0


def test_a_coarser_scan_that_adds_no_point_grants_no_more_along_the_wall():
    m = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, count_by_wall=True))
    fine = scans_720((0.0, 0.0, 0.0))[0]
    coarse = (np.asarray(fine[0])[::2], fine[1], 2 * fine[2])
    a, b = (m.look((0.0, 0.0, 0.0), [fine, fine, x], 0.0, commit=False) for x in (fine, coarse))
    assert np.array_equal(a.points, b.points) and np.array_equal(a.along, b.along)


FOUR = json.loads((Path(__file__).parents[2] / "fixtures" / "standing_match_four_poses.json").read_text())


def _four_poses():
    m = StandingMatcher(FOOTPRINT, MOUNT, StandingMatchConfig(range_max_m=14.0, agree_m=0.06, max_iterations=80,
                                                              count_by_wall=True))
    x, y = ((FOUR["origin_m"][k] + (np.array(FOUR[n]) + 0.5) * FOUR["resolution_m"]) for k, n in enumerate(("cols", "rows")))
    m.preset(np.column_stack((x, y)))
    return m, np.array(FOUR["look_um"]) / 1e6


def test_a_match_going_round_poses_a_hair_apart_is_taken():
    """A mock go-to (2026-12-27) stood 120 s and gave up: every look had all its points on the walls and went round four
    poses 0.06 mm apart, which the matcher knows as settled for two only. (With the compiled search, the Jetson's; the
    others choose otherwise between equally near points and settle here.)"""
    m, live = _four_poses()
    got = m.solve_from(live, tuple(FOUR["believed"]))
    assert got.accepted and got.reason == "settled" and got.inlier_fraction == 1.0
    assert math.dist(got.pose[:2], FOUR["believed"][:2]) < 0.005


@pytest.mark.parametrize("apart_m, information, reason", [
    (6e-5, 300.0, "settled"), (0.05, 300.0, "not_converged"), (6e-5, 20.0, "not_converged")])
def test_only_a_still_and_sure_unsettled_match_is_taken(monkeypatch, apart_m, information, reason):
    """Four poses in turn, 80 iterations a whole number of rounds: a wide round ends where it began and is still refused;
    so is a still one that leaves a direction free."""
    from forklift_core.localization.scan_match import MatchResult
    from forklift_core.survey import standing_match

    def going_round(reference, live, initial, *, max_iterations, **kw):
        k = round(initial[0] / apart_m) + max_iterations
        return MatchResult(False, "not_converged", (apart_m * (k % 4), 0.0, 0.0), 1.0, 0.02, information, max_iterations)

    monkeypatch.setattr(standing_match, "match_scans", going_round)
    m, live = _four_poses()
    monkeypatch.setattr(m, "_share_by_wall", lambda *a: 1.0)
    assert m.solve_from(live, (0.0, 0.0, 0.0)).reason == reason


@pytest.mark.parametrize("share, status", [(0.61, "accepted"), (0.95, "refused")])
def test_a_settled_answer_elsewhere_speaks_as_an_unsettled_one_did(monkeypatch, share, status):
    """Codex: a near start that settles 0.10 m off on 0.61 of the points was passed over beside a place that holds them all, and
    still is; one about as good is a rival, as before."""
    from forklift_core.localization.scan_match import MatchResult

    m, live = _four_poses()
    here, off = tuple(FOUR["believed"]), (FOUR["believed"][0] + 0.10, *FOUR["believed"][1:])

    def solve(live_, start, *a):
        away = start[0] > here[0] + 0.05
        return MatchResult(True, "settled" if away else "ok", off if away else here, share if away else 1.0, 0.01, 300.0, 5)

    monkeypatch.setattr(m, "_solve", solve)
    monkeypatch.setattr(m, "_points", lambda scans: (live, np.zeros(len(live))))
    assert m.look(here, [], 1.0, commit=False).status == status
