"""PR-4d: the drive permit's occupied region round a stalled leg's blocked cells, an obstacle for the explorer's next
decision only, and the straight backoff when it alone leaves the start inside the clearance (plan 2026-10-27 6.7
"재발 시 적용안"; Codex PR-4d r1)."""

from __future__ import annotations

import math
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


def test_the_region_is_for_the_next_decision_only_and_never_on_the_truck_or_home():
    ex = _returning()
    under = (AT[0] + 0.5, 0.0, 0.2, 0.2, 0.0)  # under the truck: it stands there
    home = (ex.home[0] + 0.5, ex.home[1], 0.2, 0.2, 0.0)  # on the home T's outline: home must stay a goal (r1 P2-1)
    assert ex.hold_region([SIDE, under, home], AT) == 1 and len(ex.held_rects) == 1
    ex.decide(AT, 0.0, 0.0)
    assert ex.held_rects == [] and ex._held_now == []
    assert {"event": "permit_region", "rects": 3, "held": 1} in ex.events


def test_a_region_beside_the_tips_backs_the_return_straight_off_as_its_own_leg():
    # the crate match return (Isaac, 2026-12-13): the region 5 cm off the side leaves the start inside the 0.10 m
    # clearance; the explorer drives the straight backoff alone (a joined reverse rest would be steered before the
    # straight ends, r1 P2-5), no return attempt for it, then plans home from its end
    ex = _returning()
    ex.hold_region([SIDE], AT)
    d = ex.decide(AT, 0.0, 0.0)
    assert d.kind == "return" and ex.return_tries == 1, ex.events[-3:]
    length = d.plan.length_m
    assert 0.0 < length <= ex.cfg.held_backoff_m and ex.pending["prefix"]
    assert (d.plan.directions == -1).all() and np.allclose(d.plan.curvatures_inv_m, 0.0)
    assert np.allclose(d.plan.poses[-1], (AT[0] - length, 0.0, 0.0))
    ex.report("arrived")
    assert ex.return_tries == 0 and ex.events[-1] == {"event": "backoff_done", "kind": "return"}
    again = ex.decide((AT[0] - length, 0.0, 0.0), 1.0, length)
    assert again.kind == "return" and not again.plan.start_backoff if hasattr(again.plan, "start_backoff") else True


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
