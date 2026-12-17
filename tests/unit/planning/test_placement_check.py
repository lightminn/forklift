"""placement_check (docs/plans/2026-12-17-map-placement.md 4): why a placed pallet or drop cannot be used, which way
to move it, and the route preview. A 7 x 5 m hall, the truck at the origin facing +x."""

from __future__ import annotations

import math

import numpy as np
import pytest

from forklift_core.planning import placement_check as pc
from forklift_core.planning.geometry import Bounds, Rectangle
from forklift_core.planning.grid_collision import rasterize
from forklift_core.planning.pallet_mission import SyntheticMissionGeometry

BOUNDS = Bounds(-1.0, 6.0, -2.5, 2.5)
GEOMETRY = SyntheticMissionGeometry(pallet_depth_m=0.4, pallet_width_m=0.3)
TRUCK = (0.0, 0.0, 0.0)


def scene(*boxes, **more):
    return {"geometry": GEOMETRY, "bounds": BOUNDS, "truck": TRUCK,
            "occupancy": rasterize([Rectangle(*b, 0.0) for b in boxes], BOUNDS, 0.05), **more}


@pytest.mark.parametrize("item, pose, boxes, reason", [
    ("pallet", (3.5, 0.0, 0.0), (), None),
    ("pallet", (5.95, 0.0, 0.0), (), pc.OUTSIDE),
    ("pallet", (3.5, 0.0, 0.0), ((3.5, 0.1, 0.3, 0.3),), pc.ON_WALL),
    ("pallet", (1.3, 0.0, 0.0), (), pc.ON_TRUCK),
    ("pallet", (3.5, 0.0, math.pi), ((4.6, 0.0, 0.3, 0.6),), pc.NO_ROOM),  # driven in from the +x side: boxed there
    ("drop", (4.0, -1.5, -math.pi / 2), (), None),
    ("drop", (4.0, 1.5, -math.pi / 2), (), pc.NO_ROOM),  # driven towards -y from the zone's +y edge
])
def test_the_reason_names_what_is_wrong_at_the_spot(item, pose, boxes, reason):
    assert pc.static_reason(item, pose, **scene(*boxes)) == reason


@pytest.mark.parametrize("pallet_x, drop_x", [(5.78, 3.5), (3.5, 5.73), (3.5, 3.7), (3.5, 5.6)])
def test_the_spots_judgement_is_the_planners_own(pallet_x, drop_x):
    """Codex PR-1 round 2 P2-4: a spot is bad only where the mission's plan fails too (one pallet, so the two places
    may overlap), and one the fixed straights cannot use never reads as usable."""
    s = scene()
    spots = {"pallet": (pallet_x, 0.0, 0.0), "drop": (drop_x, 0.0, 0.0)}
    got = pc.check_spots(spots, "pallet", **s)
    route, plan = pc.check_route(*spots.values(), TRUCK, TRUCK, geometry=GEOMETRY, bounds=BOUNDS, occupancy=s["occupancy"])
    assert (got["state"] == "ok") == plan.success, (got, plan.status)


def test_the_suggested_move_is_usable_and_the_nearest():
    s = scene((3.5, 0.2, 0.3, 0.3))
    got = pc.check_static("pallet", (3.5, 0.0, 0.0), **s)
    assert got["state"] == "bad" and got["move"] is not None
    dx, dy = got["move"]
    assert pc.static_reason("pallet", (3.5 + dx, dy, 0.0), **s) is None
    assert math.hypot(dx, dy) < 0.8  # beside the box, not across the hall


def test_the_item_just_moved_is_named_first_and_an_unplaced_one_is_skipped():
    s = scene((3.5, 0.0, 0.3, 0.3), (4.0, -1.5, 0.3, 0.3))
    spots = {"pallet": (3.5, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}
    assert pc.check_spots(spots, "drop", **s)["item"] == "drop"
    assert pc.check_spots(spots, "pallet", **s)["item"] == "pallet"
    assert pc.check_spots({"pallet": None, "drop": (3.0, -1.0, -math.pi / 2)}, "pallet", **s)["item"] == "drop"


def test_no_usable_spot_within_reach_gives_no_direction():
    full = {**scene(), "occupancy": rasterize([Rectangle(2.5, 0.0, 7.0, 5.0, 0.0)], BOUNDS, 0.05)}
    assert pc.check_static("pallet", (3.5, 0.0, 0.0), **full) == {
        "item": "pallet", "state": "bad", "reason": pc.ON_WALL, "pose": [3.5, 0.0, 0.0], "move": None}


def test_the_route_preview_runs_from_the_truck_to_the_drop():
    got, plan = pc.check_route((3.5, 0.0, 0.0), (4.0, -1.5, -math.pi / 2), TRUCK, TRUCK, geometry=GEOMETRY,
                               bounds=BOUNDS, occupancy=scene()["occupancy"])
    assert plan.success and got["state"] == "ok"
    path = got["path"]
    assert path[0][:2] == [0.0, 0.0] and {p[2] for p in path} == {1, -1}  # backs out of the pallet once at least
    end = plan.transport.poses[-1]
    assert path[-1][:2] == [round(float(end[0]), 3), round(float(end[1]), 3)]
    gaps = np.hypot(*np.diff(np.array(path)[:, :2], axis=0).T)
    assert gaps.max() < 0.2  # a line the screen can draw


def test_a_route_that_cannot_start_names_the_truck():
    got, plan = pc.check_route((1.5, 0.0, 0.0), (4.0, -1.5, -math.pi / 2), TRUCK, TRUCK, geometry=GEOMETRY,
                               bounds=BOUNDS, occupancy=scene()["occupancy"])
    assert not plan.success
    assert (got["state"], got["item"], got["reason"], got["path"]) == ("bad", "pallet", "truck_boxed", [])


# --- the screen's whole answer (map placement PR-4) -----------------------------------------------------------------
def test_the_whole_answer_goes_from_the_spots_to_the_route():
    spot, drop = (3.5, 0.0, 0.0), (4.0, -1.5, -math.pi / 2)
    given = {k: v for k, v in scene().items() if k != "truck"}
    ask = {"spots": {"pallet": spot, "drop": None}, "first": "pallet", "truck": TRUCK, "home": TRUCK, "scene": given}
    got = pc.judge(**ask)
    assert (got["state"], got["path"]) == ("ok", [])  # one item: the spot only
    ask["spots"]["drop"] = drop
    assert pc.judge(**{**ask, "truck": None})["path"] == []  # its place unknown: no route to draw
    full = pc.judge(**ask)
    assert full["state"] == "ok" and len(full["path"]) > 5
    bad = pc.judge(**{**ask, "spots": {"pallet": (5.95, 0.0, 0.0), "drop": drop}})
    assert (bad["state"], bad["item"], bad["reason"]) == ("bad", "pallet", pc.OUTSIDE) and bad["move"][0] < 0


def test_a_pallet_put_down_earlier_is_gone_round_or_named():
    """#965 plans round it, so the preview does too; in the way of a straight, that pallet is the reason."""
    given = {**{k: v for k, v in scene().items() if k != "truck"},
             "parts": [[0.0, 0.17, 0.36, 0.0], [0.55, 0.0, 0.05, 0.1], [0.55, 0.0, 0.05, -0.1]]}
    ask = {"spots": {"pallet": (4.6, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}, "first": "pallet", "truck": TRUCK,
           "home": TRUCK, "scene": given}

    def off(got):
        return max(abs(p[1]) for p in got["path"] if p[0] < 2.3)

    beside = pc.judge(**ask, put=[("P-2", (1.2, -0.3, 0.0))])
    assert beside["state"] == "ok" and off(beside) > off(pc.judge(**ask)) + 0.2
    ask["spots"]["pallet"] = (3.5, 0.0, 0.0)
    assert pc.judge(**ask)["state"] == "ok"
    got = pc.judge(**ask, put=[("P-2", (1.4, 0.5, 0.0))])
    assert (got["state"], got["reason"], got["pallets"], got["item"]) == ("bad", pc.PALLET_IN_WAY, ["P-2"], None)
