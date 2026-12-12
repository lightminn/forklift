"""PR-4d: the drive permit's occupied region round a stalled leg's blocked cells, a temporary obstacle for the
explorer's next plans, and the straight backoff when it leaves the start inside the clearance (plan 2026-10-27 6.7
"재발 시 적용안")."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))

from room_sim import FOOTPRINT  # noqa: E402
from test_standing_match import _seen_explorer  # noqa: E402

AT = (4.0, 0.0, 0.0)


def test_a_held_region_blocks_the_plans_until_a_leg_arrives():
    ex = _seen_explorer(at=AT)
    # a 0.4 x 0.2 m region 1 m ahead of the fork tips, turned 30 degrees; one rectangle reaching under the body is cut
    # there (the truck stands on those cells)
    ahead = (AT[0] + FOOTPRINT.front_m + 1.0, 0.5)
    under = (AT[0] + 0.5, 0.0)
    added = ex.hold_region([(*ahead, 0.4, 0.2, math.radians(30)), (*under, 0.2, 0.2, 0.0)], AT)
    assert added > 0 and ex.events[-1]["event"] == "permit_region"
    g = ex.planning_grid()
    assert g.occupied[ex.map.cell(*ahead)] and ex.map.held[ex.map.cell(*ahead)]
    assert not ex.map.held[ex.map.cell(*under)]
    # a corner of the turned rectangle is held, a point outside it is not
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    corner = (ahead[0] + 0.18 * c - 0.08 * s, ahead[1] + 0.18 * s + 0.08 * c)
    assert ex.map.held[ex.map.cell(*corner)] and not ex.map.held[ex.map.cell(ahead[0], ahead[1] + 0.4)]
    ex.report("interrupted")  # a leg that did not get past it keeps it
    assert ex.map.held.any()
    ex.report("arrived")
    assert not ex.map.held.any() and ex.events[-1] == {"event": "permit_region_cleared", "outcome": "arrived"}


def test_a_held_region_beside_the_tips_backs_the_return_straight_off_first():
    # the crate match return (Isaac, 2026-12-13): the permit's region 5 cm off the side at the fork tips leaves the
    # start inside the 0.10 m clearance -- the plan backs straight off (the outline alone checked on the straight)
    # and plans home from its end at the full clearance
    ex = _seen_explorer(at=AT)
    ex.mode, ex.result = "return", "complete"
    tip = AT[0] + FOOTPRINT.front_m
    ex.hold_region([(tip - 0.05, -(FOOTPRINT.half_width_m + 0.10), 0.10, 0.10, 0.0)], AT)
    d = ex.decide(AT, 0.0, 0.0)
    assert d.kind == "return", ex.events[-3:]
    rec = d.plan.start_backoff
    assert rec["status"] == "prefix" and 0.0 < rec["length_m"] <= ex.cfg.held_backoff_m
    n = int(np.argmax(np.hypot(d.plan.poses[:, 0] - AT[0], d.plan.poses[:, 1] - AT[1]) >= rec["length_m"] - 1e-6))
    assert (d.plan.directions[1:n + 1] == -1).all() and np.allclose(d.plan.poses[:n + 1, 1:], [0.0, 0.0])
    assert {"event": "start_backoff", "status": "prefix", "length_m": rec["length_m"], "plan": "success"} in ex.events


def test_no_held_region_no_backoff():
    # a start inside the clearance with nothing held is the plain planner's answer (the backoff is PR-4d's only)
    ex = _seen_explorer(at=AT)
    ex.mode, ex.result = "return", "complete"
    ex.map.soft[ex.map.cell(AT[0] + FOOTPRINT.front_m - 0.05, -(FOOTPRINT.half_width_m + 0.06))] = True
    d = ex.decide(AT, 0.0, 0.0)
    assert not any(e["event"] == "start_backoff" for e in ex.events)
    assert d.kind == "wait" or getattr(d.plan, "start_backoff", None) is None
