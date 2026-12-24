"""The way home backs out along the way just driven when it is found by no plan (plan 2026-10-27, 2026-12-22)."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
for d in ("tests/unit/survey", "tests/unit/tools", "tools"):
    sys.path.insert(0, str(REPO / d))

import test_bridge_scan as bscan  # noqa: E402 -- the real scan permit on synthetic scans and wheel counts
from survey_tour import TourDriver  # noqa: E402
from test_explore import FOOTPRINT, PLANNER, _fake_plan  # noqa: E402

from forklift_core.planning.hybrid_astar import PlanResult  # noqa: E402
from forklift_core.survey.explore import (  # noqa: E402
    FREE,
    OCCUPIED,
    ExploreConfig,
    Explorer,
    from_site,
    to_site,
)

ZONE = (-3.0, 8.0, -4.0, 4.0)
NO_PATH = PlanResult(False, "no_path", np.zeros((0, 3)), np.zeros(0, np.int8), np.zeros(0), 0.0, 1)


def explorer(monkeypatch, plans, states=None, **cfg):
    """On the way home over open floor (``states``: another map), each plan the next of ``plans`` (then the last)."""
    ex = Explorer(ZONE, (0.0, 0.0, 0.0), FOOTPRINT, PLANNER, ExploreConfig(**cfg))
    st = np.full((ex.map.nx, ex.map.ny), FREE, dtype=ex.map.states().dtype) if states is None else states(ex)
    monkeypatch.setattr(ex.map, "states", lambda: st)
    ex.map.scans = 10
    ex.mode, ex.result = "return", "partial"
    left = list(plans)
    monkeypatch.setattr(ex, "_plan", lambda *a, **k: left.pop(0) if len(left) > 1 else left[0])
    return ex


def arc(n, kappa=0.0, start=(0.0, 0.0, 0.0), ds=0.05):
    q, out = tuple(start), [tuple(start)]
    for _ in range(n):
        q = (q[0] + ds * math.cos(q[2]), q[1] + ds * math.sin(q[2]), q[2] + ds * kappa)
        out.append(q)
    return out


def drive(ex, poses):
    for q in poses:
        ex.drove(q)
    return tuple(poses[-1])


def test_a_return_no_plan_finds_backs_about_a_metre_along_the_way_driven(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH, _fake_plan(2.0)])
    way = arc(60, kappa=0.25)
    here = drive(ex, way)
    d = ex.decide(here, 0.0, 3.0)
    assert d.kind == "return" and np.allclose(d.plan.poses[0], here, atol=1e-6)
    assert (np.asarray(d.plan.directions) == -1).all() and 0.9 <= d.plan.length_m <= 1.05
    for q in d.plan.poses:  # on the way driven, not a straight line back
        assert min(math.hypot(q[0] - w[0], q[1] - w[1]) for w in way) < 0.01
    assert np.allclose(d.plan.curvatures_inv_m, 0.25, atol=0.03)
    TourDriver(d.plan.poses, d.plan.directions, d.plan.curvatures_inv_m, waypoints=[])  # a path the tracker takes
    for q in d.plan.poses:
        ex.drove(q)
    ex.report("arrived")
    d = ex.decide(tuple(d.plan.poses[-1]), 1.0, 4.0)
    assert d.kind == "return" and d.plan.length_m == 2.0 and ex.return_tries == 1  # the failed plan is no attempt


def test_the_way_back_is_taken_from_where_the_match_puts_the_truck(monkeypatch):
    # the look at the stand moved the believed pose: the metre behind the truck keeps its shape and hangs on it
    ex = explorer(monkeypatch, [NO_PATH])
    way = arc(40, kappa=0.2)
    here = drive(ex, way)
    moved = from_site(here, (0.3, -0.2, math.radians(4.0)))
    d = ex.decide(moved, 0.0, 2.0)
    assert np.allclose(d.plan.poses[0], moved, atol=1e-6)
    rel = [to_site(tuple(q), moved) for q in d.plan.poses]
    was = [to_site(q, here) for q in way]
    for q in rel:
        assert min(math.hypot(q[0] - w[0], q[1] - w[1]) for w in was) < 0.01


def test_no_way_planned_home_is_the_way_it_came_each_time_farther_back_until_it_is_there(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH])
    here, ends = drive(ex, arc(120)), []
    for k in range(20):
        d = ex.decide(here, float(k), 10.0)
        if d.kind == "done":
            break
        assert d.kind == "return", (ends, here, ex.events[-3:])
        assert (np.asarray(d.plan.directions) == -1).all()  # never forward again over the last one
        for q in d.plan.poses:
            ex.drove(q)
        here = tuple(d.plan.poses[-1])
        ends.append(round(here[0], 2))
        ex.report("arrived")
    assert ends == pytest.approx([5.0, 4.0, 2.0, 0.0], abs=0.25) and ex.end == "partial", (ends, ex.end)


@pytest.mark.parametrize("outcome", ("stalled", "blocked", "arrived"))
def test_a_way_back_held_where_the_truck_stands_ends_after_so_many_tries(monkeypatch, outcome):
    ex = explorer(monkeypatch, [NO_PATH], others=0)  # the attempts alone; the other movements after them are below
    here, n = drive(ex, arc(100)), 0
    while ex.decide(here, float(n), 5.0).kind == "return":
        n += 1
        assert n < 10
        ex.report(outcome)
    assert ex.end == "return_failed" and n == ex.cfg.return_attempts


def movement(d):
    p = np.asarray(d.plan.poses)
    return int(d.plan.directions[0]), round(float(d.plan.length_m), 2), int(np.sign(round(float(p[-1, 2] - p[0, 2]), 6)))


def test_a_way_home_held_where_it_stands_is_tried_another_way(monkeypatch):
    """HIL 2026-12-25: the same 0.22 m back three times, then the survey ended where the truck stood. Whatever moves it is
    enough: the way home is planned anew from there."""
    ex = explorer(monkeypatch, [_fake_plan(4.0)])
    here = (4.0, 0.0, 0.0)
    d = ex.decide(here, 0.0, 5.0)
    ahead = int(d.plan.directions[0])
    ex.report("stalled")
    tried = []
    for k in range(5):  # five of them held as well
        d = ex.decide(here, 1.0 + k, 5.0)
        assert d.kind == "return" and d.plan.status == "other"
        tried.append(movement(d))
        ex.report("stalled")
    assert tried[0][0] == -ahead and len(set(tried)) == 5 and {t[0] for t in tried} == {-1, 1}
    assert {t[2] for t in tried} == {-1, 0, 1}  # straight and turned either way
    d = ex.decide(here, 9.0, 5.0)
    here = tuple(d.plan.poses[-1])
    ex.report("arrived", d.plan.length_m)
    d = ex.decide(here, 10.0, 5.0)
    assert d.plan.length_m == 4.0 and ex.return_tries < ex.cfg.return_attempts
    ex.report("arrived", 4.0)
    assert ex.decide((0.0, 0.0, 0.0), 11.0, 9.0).kind == "done" and ex.end == "partial"


def test_no_movement_left_is_the_end_and_none_is_made_twice_from_a_stand(monkeypatch):
    ex = explorer(monkeypatch, [_fake_plan(4.0)])
    here, tried = (4.0, 0.0, 0.0), []
    for k in range(60):
        d = ex.decide(here, float(k), 5.0)
        if d.kind == "done":
            break
        if d.plan.status == "other":
            tried.append(movement(d))
        ex.report("stalled")
    assert ex.end == "return_failed" and len(tried) == len(set(tried)) == 18  # three lengths, two gears, three turns


def test_movements_that_bring_nothing_end_too(monkeypatch):
    # each takes it somewhere else, and from none of the stands does the way home go
    ex = explorer(monkeypatch, [_fake_plan(4.0)])
    here = (4.0, 2.0, 0.0)
    for k in range(120):
        d = ex.decide(here, float(k), 5.0)
        if d.kind == "done":
            break
        if d.plan.status == "other":
            here = tuple(d.plan.poses[-1])
            ex.report("arrived", d.plan.length_m)
        else:
            ex.report("stalled")
    assert ex.end == "return_failed" and len(ex.others) == ex.cfg.others


def test_another_movement_keeps_off_what_the_map_holds_and_one_cut_by_the_truck_is_made_again(monkeypatch):
    def walls(ex):
        st = np.full((ex.map.nx, ex.map.ny), FREE, dtype=ex.map.states().dtype)
        st[(ex.map.cx > 4.0 + FOOTPRINT.front_m + 0.15) & (ex.map.cx < 4.0 + FOOTPRINT.front_m + 0.35)] = OCCUPIED
        return st

    ex = explorer(monkeypatch, [_fake_plan(4.0)], states=walls)
    here = (4.0, 0.0, 0.0)
    ex.decide(here, 0.0, 5.0)
    ex.report("stalled")
    for k in range(30):
        d = ex.decide(here, 1.0 + k, 5.0)
        if d.kind == "done" or d.plan.status != "other":
            break
        assert d.plan.directions[0] < 0 or max(q[0] for q in d.plan.poses) < 4.15, movement(d)  # the wall ahead
        ex.report("paused")
        again = ex.decide(here, 1.5 + k, 5.0)
        assert ex.return_tries <= ex.cfg.return_attempts
        if again.plan.status == "other":
            assert movement(again) == movement(d)
        ex.report("stalled")
    assert k > 5


def test_movements_that_take_it_are_not_ever_the_same_way(monkeypatch):
    # Codex: only the reverse held, each step ahead taken: 24 times 0.6 m straight on, away from home, never a turn
    ex = explorer(monkeypatch, [_fake_plan(-4.0)])
    here, tried = (4.0, 2.0, 0.0), []
    for k in range(20):
        d = ex.decide(here, float(k), 5.0)
        if d.plan.status == "other":
            tried.append(movement(d))
            here = tuple(d.plan.poses[-1])
            ex.report("arrived", d.plan.length_m)
        else:
            ex.report("stalled")
    assert len(tried) == len(set(tried)) >= 8 and math.hypot(here[0] - 4.0, here[1] - 2.0) < 1.5, (tried, here)


@pytest.mark.parametrize("each, ends", [(1.0, False), (0.0, True)])
def test_the_tries_home_are_counted_from_where_it_came_nearest(monkeypatch, each, ends):
    """Lead 2026-12-25: a count that only ever grows ends every way home that is long enough."""
    ex = explorer(monkeypatch, [_fake_plan(12.0 - each * k) for k in range(10)], others=3)
    for k in range(10):
        d = ex.decide((12.0 - each * k, 0.0, 0.0), float(k), 5.0)
        if d.kind == "done":
            break
        ex.report("interrupted", each)
    assert (ex.end == "return_failed") is ends, (k, ex.end)


def test_a_short_movement_given_up_where_it_stood_is_no_arrival(monkeypatch):
    ex = explorer(monkeypatch, [_fake_plan(4.0)])
    here = (4.0, 0.0, 0.0)
    ex.decide(here, 0.0, 5.0)
    ex.report("stalled")
    for k in range(3):
        d = ex.decide(here, 1.0 + k, 5.0)
        assert d.plan.status == "other"
        ex.report("arrived", 0.0)  # 0.2 m from its goal: the tracker's word (live_console_probe.leg_outcome)
    assert ex.return_tries == 1


def test_the_permits_region_round_the_only_way_out_is_not_the_end(monkeypatch):
    ex = explorer(monkeypatch, [_fake_plan(4.0)])
    here = (4.0, 0.0, 0.0)
    ex.return_tries = ex.cfg.return_attempts
    fits = [False]
    monkeypatch.setattr(ex, "_other", lambda states, rear: None if ex._held_now else fits.append(True))  # noqa: SLF001
    assert ex.hold_region([(6.2, 0.0, 0.1, 0.1, 0.0)], here) == 1
    assert ex.decide(here, 0.0, 5.0).kind == "wait" and ex.end is None
    ex.decide(here, 1.0, 5.0)
    assert fits[-1] and ex.end == "return_failed"  # asked once more without the region, then the end


def test_another_movement_stays_within_the_reach(monkeypatch):
    ex = explorer(monkeypatch, [_fake_plan(4.0)], states=lambda ex: np.full((ex.map.nx, ex.map.ny), OCCUPIED * 0, dtype=ex.map.states().dtype))
    here = (4.0, 0.0, 0.0)
    ex.map.beyond = ex.map.cx > here[0] + FOOTPRINT.front_m + 0.05
    ex.return_held, ex.return_tries = -1, 1
    for k in range(18):
        d = ex._other(ex.map.states(), here)  # noqa: SLF001
        if d is None:
            break
        assert movement(d)[0] == -1, movement(d)
    assert k >= 3


def test_a_way_back_held_for_a_while_goes_on(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH])
    here = drive(ex, arc(100))
    for k in range(2):
        assert ex.decide(here, float(k), 5.0).kind == "return"
        ex.report("stalled")
    for k in range(9):
        d = ex.decide(here, 5.0 + k, 5.0)
        if d.kind == "done":
            break
        for i, q in enumerate(d.plan.poses):
            ex.drove(q, max(0, i - 1))
        here = tuple(d.plan.poses[-1])
        ex.report("arrived")
    assert ex.end == "partial"


@pytest.mark.parametrize("off", (0.0, 0.08, -0.08))
@pytest.mark.parametrize("cusp", (False, True))
def test_a_second_retreat_goes_on_from_where_the_first_ended_beside_the_way(monkeypatch, off, cusp):
    # the tracker ends a few centimetres beside the way: what it backed along is behind it no more, all the same
    ex = explorer(monkeypatch, [NO_PATH])
    way = arc(60, kappa=0.2)
    if cusp:  # the way ended with half a metre backwards: the retreat goes forward over that first
        way += [tuple(q) for q in reversed(way[-11:-1])]
    here = drive(ex, way)
    d = ex.decide(here, 0.0, 3.0)
    beside = [(x - off * math.sin(h) * min(1.0, k / 5), y + off * math.cos(h) * min(1.0, k / 5), h)
              for k, (x, y, h) in enumerate(d.plan.poses)]
    for k, q in enumerate(beside[:-1]):  # and stops a little short of the end
        ex.drove(q, max(0, k - 1))
    ex.report("arrived", 0.95)
    d2 = ex.decide(beside[-2], 1.0, 4.0)
    assert d2.kind == "return" and (np.asarray(d2.plan.directions) == -1).all() and d2.plan.length_m > 0.9
    assert math.dist(d2.plan.poses[-1][:2], beside[-2][:2]) > 0.85


def test_a_retreat_that_never_moved_leaves_the_way_as_it_was(monkeypatch):
    # the way ends with a turn-back 6 cm ahead: near it is not past it -- only the tracker's own segment says so
    ex = explorer(monkeypatch, [NO_PATH])
    way = [(x, 0.0, 0.0) for x in (1.88, 1.94, 2.0, 2.06, 2.12, 2.18, 2.24, 2.30, 2.24)]
    here = drive(ex, way)
    d = ex.decide(here, 0.0, 0.6)
    assert d.kind == "return" and list(d.plan.directions[:3]) == [1, 1, -1]
    for _ in range(20):
        ex.drove(here, 0)
    ex.report("stalled")
    d2 = ex.decide(here, 1.0, 0.6)
    assert d2.kind == "return" and d2.plan.length_m == pytest.approx(d.plan.length_m)


def test_a_retreat_cut_by_the_truck_before_it_drove_is_none_of_the_two(monkeypatch):
    # Codex explore-goes-on P2: the lease gone twice right after the plan used both retreats up where it stood
    ex = explorer(monkeypatch, [NO_PATH])
    here = drive(ex, [(x, 0.0, 0.0) for x in np.arange(0.0, 4.01, 0.1)])
    for _ in range(5):
        d = ex.decide(here, 0.0, 4.0)
        assert d.kind == "return" and ex.return_retreats == 1
        ex.report("paused")
    assert ex.return_retreats == 0


@pytest.mark.parametrize("back", (0.005, 0.02, 0.035, 0.055))
def test_a_retreat_stalled_before_the_first_point_goes_on_backwards(monkeypatch, back):
    ex = explorer(monkeypatch, [NO_PATH])
    here = drive(ex, [(x, 0.0, 0.0) for x in np.arange(2.0, 3.21, 0.06)])
    ex.decide(here, 0.0, 1.2)
    stood = (here[0] - back, 0.0, 0.0)
    ex.drove(stood, 0)
    ex.report("stalled")
    d = ex.decide((stood[0] + 0.1, 0.02, 0.0), 1.0, 1.2)  # and the match moves it
    assert d.kind == "return" and (np.asarray(d.plan.directions) == -1).all()


def test_a_retreat_that_ran_past_its_end_goes_on_backwards(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH])
    here = drive(ex, [(x, 0.0, 0.0) for x in np.arange(2.0, 4.41, 0.06)])
    d = ex.decide(here, 0.0, 2.4)
    stood = (float(d.plan.poses[-1][0]) - 0.03, 0.0, 0.0)  # within the tracker's tolerance
    ex.drove(stood, len(d.plan.poses) - 2)
    ex.report("arrived")
    d = ex.decide(stood, 1.0, 3.4)
    assert d.kind == "return" and (np.asarray(d.plan.directions) == -1).all()


def test_how_far_a_leg_came_is_read_from_where_the_truck_stands():
    from live_console_probe import leg_driven_m

    plan = _fake_plan(2.0)
    x0, y0, h = (float(v) for v in plan.poses[0][:3])
    at = lambda s, e=0.05: {"pose": {"x_m": x0 + s * math.cos(h) - e * math.sin(h),  # noqa: E731
                                     "y_m": y0 + s * math.sin(h) + e * math.cos(h), "yaw_rad": h}}
    # the stall watch's own number moves in steps over 5 cm and stops before the braking
    k = int(np.searchsorted(np.hypot(*(plan.poses[:, :2] - plan.poses[0, :2]).T), 1.0)) - 1
    assert leg_driven_m(plan, at(1.13), 1.0, k) == pytest.approx(1.13, abs=0.01)
    assert leg_driven_m(plan, at(0.98), 1.0, k) == 1.0 and leg_driven_m(plan, None, 1.0, k) == 1.0
    assert leg_driven_m(plan, at(1.13), 1.0, None) == 1.0  # never started: no segment
    there, back = arc(20), arc(20)[::-1][1:]
    n = len(there) + len(back)
    cusp = PlanResult(True, "ok", np.array(there + back), np.array([1] * 21 + [-1] * 20, np.int8), np.zeros(n), 2.0, 0)
    q = lambda x: {"pose": {"x_m": x, "y_m": 0.0, "yaw_rad": 0.0}}  # noqa: E731
    assert leg_driven_m(cusp, q(0.7), 0.6, 11) == pytest.approx(0.7, abs=0.01)  # there, not on the way back
    assert leg_driven_m(cusp, q(0.96), 0.95, 19) == pytest.approx(0.96, abs=0.01)  # nor when the turn is near
    assert leg_driven_m(cusp, q(0.6), 1.35, 27) == pytest.approx(1.4, abs=0.01)


def test_a_way_back_the_map_has_since_filled_is_not_driven(monkeypatch):
    def states(ex):
        st = np.full((ex.map.nx, ex.map.ny), FREE, dtype=np.int8)
        ix, iy = ex.map.cell(np.array([1.2]), np.array([0.0]))  # behind the truck at x = 2: its rear end is at 1.83
        st[int(ix[0]) - 1:int(ix[0]) + 2, int(iy[0]) - 3:int(iy[0]) + 4] = OCCUPIED
        return st
    ex = explorer(monkeypatch, [NO_PATH], states=states)
    d = ex.decide(drive(ex, arc(40)), 0.0, 2.0)
    assert d.kind == "return" and 0.3 <= d.plan.length_m < 0.63  # up to it
    ex = explorer(monkeypatch, [NO_PATH], states=states)
    d = ex.decide(drive(ex, arc(28)), 0.0, 1.4)  # rear end at 1.23, against it: nothing to back along
    assert d.kind == "wait" and ex.return_tries == 1


def test_no_way_driven_is_no_retreat(monkeypatch):
    ex = explorer(monkeypatch, [NO_PATH])
    assert ex.decide((3.0, 0.0, 0.0), 0.0, 0.0).kind == "wait"


def test_look_stops_that_get_nearer_home_are_no_attempts_and_the_others_are(monkeypatch):
    ex = explorer(monkeypatch, [_fake_plan(20.0 - k) for k in range(15)] + [_fake_plan(6.0)], others=0)
    for k in range(15):  # more than the eight stops that were free before
        assert ex.decide((4.0, 0.0, 0.0), float(k), 0.0).kind == "return"
        ex.report("look")
    assert ex.end is None and ex.return_tries == 0
    for k in range(ex.cfg.return_attempts + 1):  # the way home as long as before: each is an attempt
        d = ex.decide((4.0, 0.0, 0.0), 20.0 + k, 0.0)
        ex.report("look")
    d = ex.decide((4.0, 0.0, 0.0), 30.0, 0.0)
    assert d.kind == "done" and ex.end == "return_failed"


@pytest.mark.parametrize("box", (None, (-0.9, -0.6, -0.2, 0.2)))
def test_the_permit_stops_a_retreat_the_estimate_is_wrong_about(monkeypatch, box):
    """The wheels slipped on the way in: the truck believes a metre lies open behind it, it came 0.3 m. The box it
    started from stands in the way of the retreat; the drive permit, on live scans, stops the truck short of it."""
    w = bscan.World([] if box is None else [box])
    w.pose_x = 0.3  # the truth; the counts begin here
    w.step(60)
    ex = explorer(monkeypatch, [NO_PATH])
    x = drive(ex, arc(20))[0]  # the estimate: 1.0 m from the start
    d = ex.decide((x, 0.0, 0.0), 0.0, 1.0)
    assert d.kind == "return" and d.plan.length_m > 0.9 and (np.asarray(d.plan.directions) == -1).all()
    came, held, whys = 0.0, 0, []
    for _ in range(3000):  # a minute
        if came >= d.plan.length_m or held >= 100:  # two seconds held is a stop (one scan's unseen cell is not)
            break
        lim, why = w.ask(-1)
        held = held + 1 if lim <= 0.0 else 0
        whys = [*whys, str(why)] if held else []
        v = min(0.13, lim)
        w.step(1, speed=-v)
        came += v * 0.02
    rear_end = w.pose_x - FOOTPRINT.rear_m
    if box is None:
        assert held == 0 and came >= d.plan.length_m, whys
    else:
        # held by the box itself (its cells read occupied, the ones behind it unseen), with room left before it
        assert held == 100 and rear_end > box[1] + 0.05, (came, rear_end, why)
        assert any("occupied" in r for r in whys) and all("occupied" in r or "unknown" in r for r in whys), set(whys)


def test_a_retreat_stays_in_the_planners_bounds(monkeypatch):
    # the match moved the truck 0.24 m toward the zone's edge: the way back, moved with it, leaves the inset at a point
    # the zone itself still holds -- the permit does not know the zone
    ex = explorer(monkeypatch, [NO_PATH], zone_inset_m=0.3)
    way = [(x, 0.0, 0.0) for x in np.arange(6.5, 3.4, -0.05)]  # backed in from the far end: the way back leads there
    here = drive(ex, way[:20])
    moved = (here[0] + 0.24, 0.0, 0.0)
    d = ex.decide(moved, 0.0, 2.0)
    bound = ex.search_bounds(moved).x_max_m
    assert bound < ZONE[1]
    assert d.kind == "return" and d.plan.length_m > 0.5
    end = max(q[0] + FOOTPRINT.front_m for q in d.plan.poses)
    assert bound - 0.1 < end <= bound + 1e-6  # as far as the bounds go, no farther


def test_the_ways_length_going_up_and_down_costs_only_the_ups(monkeypatch):
    ex = explorer(monkeypatch, [_fake_plan(v) for v in (12.0, 14.0, 13.0, 12.5, 9.0, 9.0)])
    tries = []
    for k in range(5):
        assert ex.decide((4.0, 0.0, 0.0), float(k), 0.0).kind == "return"
        ex.report("look")
        tries.append(ex.return_tries)
    assert tries == [0, 1, 1, 1, 0]  # 9 m: nearer than it ever was, counted anew
    ex = explorer(monkeypatch, [_fake_plan(12.0 + 2.0 * (k % 2)) for k in range(40)], others=0)
    for k in range(40):  # swinging for ever ends
        if ex.decide((4.0, 0.0, 0.0), float(k), 0.0).kind == "done":
            break
        ex.report("look")
    assert ex.end == "return_failed" and k <= 2 * ex.cfg.return_attempts


def test_what_is_left_is_counted_from_where_the_leg_stopped(monkeypatch):
    # 12 m, 3 m of it driven: 9 m left. The next plan is 11 m long and 3 m of it driven: 8 m, nearer
    ex = explorer(monkeypatch, [_fake_plan(12.0), _fake_plan(11.0), _fake_plan(11.0)])
    for left in (9.0, 8.0):
        ex.decide((4.0, 0.0, 0.0), 0.0, 0.0)
        ex.report("look", 3.0)
        assert ex.return_tries == 0 and ex.return_cut_m == left


def test_the_last_stretch_under_a_step_is_no_correction(monkeypatch):
    # 0.306 m driven, the newest trail point 4.6 cm back: the trail stays where it was, all of the way counts
    ex = explorer(monkeypatch, [NO_PATH])
    here = drive(ex, [(x, 0.0, 0.0) for x in (2.0, 2.052, 2.104, 2.156, 2.208, 2.260, 2.306)])
    d = ex.decide(here, 0.0, 0.3)
    assert ex.trail[0][0] == pytest.approx(2.0) and d.kind == "return" and d.plan.length_m == pytest.approx(0.306)


def test_a_look_gain_of_nothing_is_refused():
    with pytest.raises(ValueError, match="return_look_gain_m"):
        Explorer(ZONE, (0.0, 0.0, 0.0), FOOTPRINT, PLANNER, ExploreConfig(return_look_gain_m=0.0))


def test_a_retreat_the_permit_held_near_its_goal_is_no_arrival():
    from live_console_probe import leg_outcome

    for leg_end in ("replan", "tracker_failed:stall"):
        assert leg_outcome(leg_end, 0.29, 0.06) == "arrived"  # as every other leg
        assert leg_outcome(leg_end, 0.29, 0.06, blocked_retreat=True) == "stalled"
        assert leg_outcome(leg_end, 0.29, 0.70, blocked_retreat=True) == "interrupted"
    assert leg_outcome("arrived", 0.05, 1.0, blocked_retreat=True) == "arrived"
    assert leg_outcome("look_stop", 2.0, 1.0) == "look" and leg_outcome("correction", 2.0, 0.0) == "interrupted"
