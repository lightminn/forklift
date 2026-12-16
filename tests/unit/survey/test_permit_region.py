"""PR-4d: the drive permit's occupied region round a stalled leg's blocked cells, an obstacle for the explorer's next
decision only, and the straight backoff when it alone leaves the start inside the clearance (plan 2026-10-27 6.7
"재발 시 적용안"; Codex PR-4d r1)."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))

from room_sim import FOOTPRINT  # noqa: E402
from test_standing_match import _seen_explorer  # noqa: E402

AT = (4.0, 0.0, 0.0)
TIP = AT[0] + FOOTPRINT.front_m
SIDE = (TIP - 0.05, -(FOOTPRINT.half_width_m + 0.10), 0.10, 0.10, 0.0)  # 5 cm off the side at the fork tips


def _returning():
    ex = _seen_explorer(at=AT)
    ex.mode, ex.result = "return", "complete"
    return ex


def test_the_region_lives_until_the_leg_planned_with_it_ends_and_never_on_the_truck_or_home():
    ex = _returning()
    under = (AT[0] + 0.5, 0.0, 0.2, 0.2, 0.0)  # under the truck: it stands there
    home = (ex.home[0] + 0.5, ex.home[1], 0.2, 0.2, 0.0)  # on the home T's outline: home must stay a goal (r1 P2-1)
    far = (2.0, 2.0, 0.2, 0.2, 0.0)
    assert ex.hold_region([far, under, home], AT) == 1
    assert ex.decide(AT, 0.0, 0.0).kind == "return" and len(ex.held_rects) == 1  # its leg is driven round it
    ex.report("look")  # a look stop is a step of that leg (r2 P2-2): kept
    assert len(ex.held_rects) == 1
    ex.report("stalled")
    assert ex.held_rects == [] and ex.events[-1] == {"event": "permit_region_dropped", "why": "leg:stalled"}


def test_a_region_that_drives_nothing_is_dropped_and_costs_the_return_no_attempt_once():
    # r1 P2-1, r2 P2-4: a region round the whole truck leaves no plan -- one wait, no attempt taken, region dropped
    ex = _returning()
    ring = [(AT[0] + 0.6, y, 2.6, 0.1, 0.0) for y in (-0.6, 0.6)] + [(AT[0] + x, 0.0, 0.1, 1.3, 0.0) for x in (-0.6, 1.9)]
    assert ex.hold_region(ring, AT) == 4
    d = ex.decide(AT, 0.0, 0.0)
    assert d.kind == "wait" and ex.return_tries == 0 and ex.held_rects == []
    assert ex.decide(AT, 1.0, 0.0).kind == "return" and ex.return_tries == 1


def test_a_region_beside_the_tips_backs_the_return_straight_off_as_its_own_leg():
    # the crate match return (Isaac, 2026-12-13): the region 5 cm off the side leaves the start inside the 0.10 m
    # clearance; the explorer drives the straight backoff alone (a joined reverse rest would be steered before the
    # straight ends, r1 P2-5), no return attempt for it, the region kept for the plan home from its end
    ex = _returning()
    ex.hold_region([SIDE], AT)
    d = ex.decide(AT, 0.0, 0.0)
    assert d.kind == "return" and ex.return_tries == 1, ex.events[-3:]
    length, need = d.plan.length_m, ex.pending["prefix_need_m"]
    # driven past the tracker's 10 cm tolerance beyond the checked distance, within the straight's clear run (r3 P2-1)
    assert 0.0 < need <= ex.cfg.held_backoff_m + 0.12 and need + 0.10 < length
    assert ex.pending["prefix"] and ex.held_backoffs == 1
    assert (d.plan.directions == -1).all() and np.allclose(d.plan.curvatures_inv_m, 0.0)
    assert np.allclose(d.plan.poses[-1], (AT[0] - length, 0.0, 0.0))
    ex.report("arrived")
    assert ex.return_tries == 0 and ex.events[-1] == {"event": "backoff_done", "kind": "return"} and ex.held_rects
    # it stopped 2 cm in (r2 P2-1: "arrived" within the tracker's tolerance): the next decision backs off again from
    # where it stands -- twice at most for one region
    short = (AT[0] - 0.02, 0.0, 0.0)
    again = ex.decide(short, 1.0, 0.02)
    assert again.kind == "return" and ex.pending["prefix"] and ex.held_backoffs == 2
    ex.report("arrived")
    n = len(ex.events)
    ex.decide(short, 2.0, 0.04)  # a third is not taken: the region alone fails the plan, which drops it
    assert not any(e["event"] == "backoff_leg" for e in ex.events[n:]) and ex.held_rects == []


def test_a_region_along_the_forks_is_backed_off_past_the_old_cap():
    # 2026-12-17: 0.9 m of region beside the forks is cleared about 1 m back (the crate room's return, 2026-12-13)
    ex = _returning()
    ex.hold_region([(TIP - 0.45, -(FOOTPRINT.half_width_m + 0.06), 0.90, 0.10, 0.0)], AT)
    d = ex.decide(AT, 0.0, 0.0)
    assert d.kind == "return" and ex.pending["prefix"], ex.events[-3:]
    assert (d.plan.directions == -1).all() and 0.60 < ex.pending["prefix_need_m"] <= ex.cfg.held_backoff_m + 0.03


def test_a_goto_whose_backoff_is_past_the_path_budget_is_not_driven():
    # 2026-12-17 (Codex): the budget saw only the plan from the backoff's end -- 0.5 m left, and 1.16 m back was driven
    near = (AT[0] - 1.35, 0.0, 0.0)  # about 0.3 m past the backoff's end
    for left, driven in ((0.5, False), (20.0, True)):
        ex = _seen_explorer(at=AT)
        ex.hold_region([(TIP - 0.45, -(FOOTPRINT.half_width_m + 0.08), 0.90, 0.10, 0.0)], AT)
        ex.resume = {"goal": near, "cluster": (3, 1), "unknown_before": 0}
        d = ex.decide(AT, 0.0, ex.cfg.path_budget_m - left)
        assert (d.kind == "goto" and bool(ex.pending["prefix"])) == driven, ex.events[-3:]
        assert driven or any(e["event"] == "resume_failed" and e["status"] == "over_budget" for e in ex.events)


def test_no_backoff_for_a_start_the_map_alone_refuses():
    # r1 P2-4: a start inside the clearance of a mapped obstacle is not the region's doing -- a far region held does
    # not turn it into a backoff
    ex = _returning()
    ex.map.soft[ex.map.cell(TIP - 0.05, -(FOOTPRINT.half_width_m + 0.06))] = True
    ex.hold_region([(1.0, 2.0, 0.2, 0.2, 0.0)], AT)
    ex.decide(AT, 0.0, 0.0)
    assert not any(e["event"] in ("start_backoff", "backoff_leg") for e in ex.events)


def test_clusters_are_not_failed_by_plans_the_region_was_in():
    # r1 P2-6: a region held across the truck's way charges no plan_failed to clusters whose plans it blocked
    ex = _seen_explorer(at=AT)
    wall = [(AT[0] + x, y, 0.1, 0.1, 0.0) for x in np.arange(-1.0, 2.6, 0.1) for y in (-0.55, 0.55)]
    wall += [(AT[0] + x, 0.0, 0.1, 1.2, 0.0) for x in (-1.0, 2.5)]
    ex.hold_region(wall, AT)
    ex.decide(AT, 0.0, 0.0)
    assert not any(e["event"] == "cluster_failed" and e["why"] == "plan_failed" for e in ex.events)


def test_a_held_detour_past_the_budget_leaves_nothing_behind_once_dropped():
    # r3 P2-3: the search round the region found only legs past the budget; that is not kept once the region goes
    ex = _seen_explorer(at=AT)
    wall = [(AT[0] + x, y, 0.1, 0.1, 0.0) for x in np.arange(-1.0, 2.6, 0.1) for y in (-0.55, 0.55)]
    ex.hold_region(wall, AT)
    d = ex.decide(AT, 0.0, ex.cfg.path_budget_m - 0.3)
    if d.kind == "wait":
        assert not ex.budget_limited and not ex.tried_goals and ex.held_rects == []


def test_a_region_by_the_rear_wheel_is_escaped_ahead_and_one_ahead_of_the_tips_back():
    # Isaac crate match 2026-12-13: the crate's corner beside the rear wheel, no clear straight back -- the escape
    # goes the way away from the region first (ahead), and for a region at the fork tips back as before
    rear = (AT[0] - 0.05, -(FOOTPRINT.half_width_m + 0.06), 0.3, 0.1, 0.0)  # 1 cm off the side by the rear wheel
    ex = _seen_explorer(at=AT, home=(2.0, 1.2, 0.0))
    ex.mode, ex.result = "return", "complete"
    ex.hold_region([rear], AT)
    d = ex.decide(AT, 0.0, 0.0)
    assert d.kind == "return" and ex.pending["prefix"], ex.events[-3:]
    # ahead past the region's end and its clearance (0.38 m), 3 cm more, then past the tracker's tolerance
    assert (d.plan.directions == 1).all() and np.isclose(ex.pending["prefix_need_m"], 0.41)
    assert np.isclose(d.plan.poses[-1][0], AT[0] + d.plan.length_m) and d.plan.length_m > 0.51
    ex.report("arrived")
    assert ex.held_rects and ex.return_tries == 0
    ex2 = _returning()
    ex2.hold_region([SIDE], AT)
    d2 = ex2.decide(AT, 0.0, 0.0)
    assert d2.kind == "return" and (d2.plan.directions == -1).all() and d2.plan.poses[-1][0] < AT[0]


def test_the_other_way_is_tried_when_the_way_away_is_shut():
    # a region at the tips (back first) with a wall right behind: back has no clear straight, ahead does not either
    # (the region) -- unmet both ways, recorded per direction
    ex = _returning()
    behind = (AT[0] - FOOTPRINT.rear_m - 0.06, 0.0, 0.05, 1.0, 0.0)
    ex.hold_region([SIDE, behind], AT)
    ex.decide(AT, 0.0, 0.0)
    rec = next(e for e in ex.events if e["event"] == "start_backoff")
    assert sorted(t["direction"] for t in rec["tried"]) == [-1, 1] and rec["status"] == "unmet"
