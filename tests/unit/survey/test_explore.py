"""The autonomous survey explorer on synthetic rooms (plan A-v6 6.6, CPU stage PR-1)."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).parent))

from room_sim import FOOTPRINT, Room, coverage, run  # noqa: E402

from forklift_core.planning.hybrid_astar import PlannerConfig  # noqa: E402
from forklift_core.survey.explore import (  # noqa: E402
    FREE,
    OCCUPIED,
    UNKNOWN,
    ExploreConfig,
    ExploreMap,
    Explorer,
)

PLANNER = PlannerConfig(curvature_limit_inv_m=0.36, clearance_m=0.10, max_expansions=20000, primitive_length_m=0.3,
                        obstacle_heuristic_resolution_m=0.2, goal_connection="reeds_shepp")


def factory(config=None):
    def make(zone, start, home=None):
        return Explorer(zone, start, FOOTPRINT, PLANNER, config or ExploreConfig(plan_deadline_s=2.0), home_rear=home)
    return make


ROOMS = {
    "rectangle": (Room(-1.0, 9.0, -3.0, 3.0), (0.5, 0.0, 0.0)),
    "l_shape": (Room(-1.0, 9.0, -3.0, 6.0, boxes=[(-1.0, 4.0, 1.5, 6.0)]), (0.5, -0.5, 0.0)),
    "pillars": (Room(-1.0, 9.0, -3.0, 3.0, boxes=[(2.5, 3.1, -1.6, -1.0), (2.5, 3.1, 1.0, 1.6), (5.5, 6.1, -0.3, 0.3)]),
                (0.5, 0.0, 0.0)),
    "dead_end": (Room(-1.0, 10.0, -3.0, 3.0, boxes=[(3.0, 10.0, -3.0, -0.6), (3.0, 7.0, 1.2, 3.0)]), (0.5, 0.3, 0.0)),
}


def zone_of(room):
    return (room.x0, room.x0 + room.occ.shape[0] * room.res, room.y0, room.y0 + room.occ.shape[1] * room.res)


@pytest.mark.parametrize("name", sorted(ROOMS))
def test_rooms_complete_cover_and_return(name):
    room, start = ROOMS[name]
    ex, path, legs = run(room, zone_of(room), start, factory())
    assert ex.end == "complete", ex.events[-5:]
    assert coverage(room, ex) >= 0.90
    assert not room.overlaps(path)
    x, y, yaw = path[-1]
    assert math.hypot(x - start[0], y - start[1]) <= 0.3
    if name != "rectangle":  # the rectangle is seen whole from the start; the others need a drive
        assert legs >= 2


@pytest.mark.parametrize("mast_deg", [0.0, 10.0])
def test_real_zone_handover_at_m3_returns_to_start_t(mast_deg):
    # the widened default zone (plan 6.3, PR-4), the handover at M3 (x 4.0 m), the return to the start T
    room = Room(-1.0, 7.0, -2.5, 2.5, boxes=[(5.0, 5.4, 1.5, 2.5), (1.5, 2.5, -2.5, -1.7)])
    home = (0.0, 0.0, 0.0)
    ex, path, legs = run(room, (-1.0, 7.0, -2.5, 2.5), (4.0, 0.0, 0.0), factory(), home=home, mast_deg=mast_deg)
    assert ex.end in ("complete", "partial"), ex.events[-5:]
    assert legs >= 2  # at least one exploring leg besides the return
    assert not room.overlaps(path)
    x, y, yaw = path[-1]
    assert math.hypot(x - home[0], y - home[1]) <= 0.3 and abs(math.remainder(yaw - home[2], 2 * math.pi)) <= 0.17
    assert coverage(room, ex) >= 0.90


def test_heading_bias_keeps_clear_of_walls():
    room, start = ROOMS["pillars"]
    ex, path, legs = run(room, zone_of(room), start, factory(), heading_bias_per_m=math.radians(0.5))
    assert ex.end in ("complete", "partial", "return_failed")
    assert not room.overlaps(path)


def test_unreachable_frontier_parks_and_ends_partial():
    # a 0.5 m gap (narrower than the truck) into an unseen room: its frontier is parked, the survey is partial
    room = Room(-1.0, 9.0, -3.0, 6.0, boxes=[(-1.0, 3.75, 2.0, 2.4), (4.25, 9.0, 2.0, 2.4)])
    ex, path, legs = run(room, zone_of(room), (0.5, 0.0, 0.0), factory())
    assert ex.end == "partial"
    assert any(e["event"] == "parked" for e in ex.events)
    assert not room.overlaps(path)


def test_budget_ends_partial_and_returns():
    room, start = ROOMS["dead_end"]
    ex, path, legs = run(room, zone_of(room), start, factory(ExploreConfig(path_budget_m=1.0)))
    assert ex.end == "partial"
    assert any(e["event"] == "budget" for e in ex.events)


def test_map_ignores_invalid_beams_and_own_body():
    cfg = ExploreConfig()
    m = ExploreMap((-1.0, 5.0, -2.0, 2.0), cfg)
    rear = (0.0, 0.0, 0.0)
    ranges = np.array([np.nan, np.inf, 0.05, 0.5, 2.5, 2.5])  # nan, inf, inside range_min, own forks, two walls
    angles = np.array([0.5, 1.0, 1.5, 0.0, math.pi / 2, -math.pi / 2])
    for _ in range(3):
        for r, a in zip(ranges, angles, strict=True):
            m.add_scan((0.22, 0.0, 0.0), [r], a, 0.0, rear, FOOTPRINT)
    st = m.states()
    # no cell along the nan / inf / short beams' directions, beyond the truck, turned free or occupied
    for a in (0.5, 1.0):
        i, j = m.cell(0.22 + 2.5 * math.cos(a), 2.5 * math.sin(a))
        assert st[i, j] == UNKNOWN
    i, j = m.cell(0.72, 0.0)  # the forks' return (inside the outline + margin) marks nothing
    assert st[i, j] != OCCUPIED
    i, j = m.cell(0.22, 2.5)
    assert st[i, j] == OCCUPIED
    i, j = m.cell(0.22, 1.2)
    assert st[i, j] == FREE


def test_one_scan_never_decides():
    room, start = ROOMS["rectangle"]
    ex = factory()(zone_of(room), start)
    lidar, r, a0, da = room.scan(start)
    ex.observe(lidar, r, a0, da, start)
    assert ex.decide(start, 0.0, 0.0).kind == "wait"
    ex.observe(lidar, r, a0, da, start)
    assert ex.decide(start, 0.0, 0.0).kind != "wait" or ex.map.scans >= 2
