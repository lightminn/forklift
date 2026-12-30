"""placement_check (docs/plans/2026-12-17-map-placement.md 4): why a placed pallet or drop cannot be used, which way
to move it, and the route preview. A 7 x 5 m hall, the truck at the origin facing +x."""

from __future__ import annotations

import dataclasses
import math
import re
from pathlib import Path
from types import SimpleNamespace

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


@pytest.mark.parametrize("truck, close", [((0.0, 0.0, 0.0), False), ((0.008, 0.0012, 0.0097), True)])
def test_a_route_backing_up_right_before_the_pallet_is_told(truck, close):
    """The start without the camera refuses such a route (``case_a:approach_reverse_in_d5_lead``, ws1 29699: the truck
    back from its first pallet stood 8 mm and 0.5 deg off), so the map tells it before the start."""
    from forklift_core.live import real_case_a as rca
    from forklift_core.live import real_run as rr
    from forklift_core.planning.pallet_mission import make_transport_planner_config
    from forklift_core.plant.real_vehicle import chassis_model_path

    urdf = chassis_model_path(Path("config/real/vehicle.yaml")).parent / "forklift.urdf"
    g = rr.mission_geometry(urdf, 0.6, 0.4)
    spot, drop, lead = (2.6, 0.0, 0.0), (3.2, -1.49, -math.pi / 2), g.alignment_straight_m + 0.2
    given = {"geometry": g, "bounds": BOUNDS, "occupancy": scene()["occupancy"],
             "planner": make_transport_planner_config(curvature_limit_inv_m=0.3616)}
    ask = {"spots": {"pallet": spot, "drop": drop}, "first": "pallet", "truck": truck, "home": TRUCK}
    got = pc.judge(**ask, scene={**given, "lead_m": lead})
    assert got["state"] == "ok" and got.get("too_close", False) is close
    # the start plans once more with a longer straight, and so does the map: the reverse it will drive is on it
    again = pc.judge(**ask, scene={**given, "lead_m": lead, "retry_straight_m": lead + 0.01})
    assert again["state"] == "ok" and "too_close" not in again
    assert (again["path"] != got["path"]) is close and any(p[2] < 0 for p in again["path"][:3]) is close
    # no room for the longer one: the route stays, told as before
    stuck = pc.judge(**ask, scene={**given, "lead_m": lead, "retry_straight_m": 4.0})
    assert {**stuck, "ways": None} == {**got, "ways": None}
    assert "too_close" not in pc.judge(**ask, scene=given)
    _, plan = pc.check_route(spot, drop, truck, TRUCK, **given)
    said = rca.path_check(plan, rca.corridor([0.0, 0.0, 0.0], spot, g.inserted_offset_m), d5_lead_m=lead).refusals
    assert said == (["case_a:approach_reverse_in_d5_lead"] if close else [])  # the start's own answer


def test_a_pallet_put_down_behind_the_truck_that_takes_the_way_back_is_named():
    """Codex 2026-12-17: 0.17 m back for the first plan, the pallet behind 0.18 m away, and the second plan has no way:
    nobody is to be told to push the truck back into it."""
    from forklift_core.live import real_run as rr
    from forklift_core.live.real_recognition import truck_parts
    from forklift_core.planning.pallet_mission import make_transport_planner_config
    from forklift_core.plant.real_vehicle import chassis_model_path

    g = rr.mission_geometry(chassis_model_path(Path("config/real/vehicle.yaml")).parent / "forklift.urdf", 0.6, 0.4)
    lead = g.alignment_straight_m + 0.2
    given = {"geometry": g, "bounds": BOUNDS, "occupancy": scene()["occupancy"], "parts": truck_parts(g), "lead_m": lead,
             "planner": make_transport_planner_config(curvature_limit_inv_m=0.3616), "retry_straight_m": lead + 0.01}
    ask = {"spots": {"pallet": (2.32, 0.0, 0.0), "drop": (3.2, -1.49, -math.pi / 2)}, "first": "pallet",
           "truck": TRUCK, "home": TRUCK, "scene": given}
    assert "too_close" not in pc.judge(**ask)
    got = pc.judge(**ask, put=[("P-2", (-0.65, 0.0, math.pi))])
    assert (got["state"], got["too_close"], got["pallets"]) == ("ok", True, ["P-2"])



def test_a_support_in_the_transports_way_is_gone_round_not_called_blocked():
    """The real truck's outline in the HIL scene: the conveyor under the pallet stands where the floor job's transport
    drives on to the drop. There is a way round it (ws1 and the laptop, 2026-12-27; "in the way" was said of it before,
    once the first, plain look had the time to end). The screen's judgement gives the ways round its own short time
    (lead 2026-12-18, ws1 job 30117: a mission took 296 s): a slow computer has not found it by then, and is asked again
    with more. A drop behind it is reached."""
    import time

    from forklift_core.planning import other_pallets as op
    from forklift_core.planning.geometry import Footprint, FootprintCollisionChecker
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    truck = SyntheticMissionGeometry(unloaded_footprint=Footprint(1.29, 0.17, 0.36), pallet_depth_m=0.6,
                                     pallet_width_m=0.4, axle_to_fork_tip_m=1.29, carriage_limit_m=0.346,
                                     insertion_reserve_m=0.016)
    given = {**{k: v for k, v in scene((2.6, 1.4, 0.6, 0.4)).items() if k != "truck"}, "geometry": truck,
             "planner": make_transport_planner_config(curvature_limit_inv_m=0.36),
             "parts": [[0.944, 0.17, 0.36, 0.0], [1.29, 0.0, 0.0275, 0.095], [1.29, 0.0, 0.0275, -0.095]]}
    conveyor = op.SupportsOnRoute((op.Support("pallet_support", 2.6, 0.0, 0.0, 0.6, 0.4, 0.13, "pick"),), 0.2275)
    ask = {"spots": {"pallet": (2.6, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}, "first": "pallet", "truck": TRUCK,
           "home": TRUCK, "scene": given, "supports": conveyor}
    assert pc.judge(**{**ask, "supports": None})["state"] == "ok"
    body = FootprintCollisionChecker([Rectangle(2.6, 0.0, 0.6, 0.4, 0.0)], Footprint(0.944, 0.17, 0.36), BOUNDS)

    def goes_round(got):
        assert got["state"] == "ok" and not got.get("unconfirmed"), got
        way = got["ways"]["transport"].poses
        assert np.hypot(*np.diff(way, axis=0)[:, :2].T).max() < 0.06  # so 4 cm at its poses is none between them either
        return all(body.free(tuple(q), 0.04) for q in way)

    began = time.monotonic()
    got = pc.judge(**ask)
    took = time.monotonic() - began
    assert got.get("late") or goes_round(got), got
    assert took < op.DETOUR_S, took  # what a mission's ways round alone have
    got = pc.judge(**ask, detour_s=80.0)  # asked again with more: found, on a slow computer too
    assert goes_round(got), got
    behind = pc.judge(**{**ask, "spots": {"pallet": (2.6, 0.0, 0.0), "drop": (1.0, -1.5, -math.pi / 2)}})
    assert behind["state"] == "ok", behind
    assert pc.others_of([], truck, given["parts"], conveyor).budget_s is None  # a mission planned with it has its own


# docs/plans/2026-12-17-far-growth-replan.md, mock day 30125: a drop the screen took whose way in needed the search past
# its second ladder step is told as hard, with one move away from what stands beside its last straight.
def _judge_scene(*boxes):
    return {k: v for k, v in scene(*boxes).items() if k != "truck"}  # the judge's scene: the truck is its own argument


def _plan(*attempt_counts):
    from types import SimpleNamespace
    legs = [SimpleNamespace(search_attempts=tuple(("success" if i == n - 1 else "expansion_limit",) for i in range(n)))
            for n in attempt_counts]
    return SimpleNamespace(success=True, transport=legs[0] if legs else None, blocking_pallets=())


@pytest.mark.parametrize("attempts, hard", [(0, False), (1, False), (2, True), (8, True)])
def test_a_route_is_hard_past_the_first_plain_ladder_step(attempts, hard):
    """The margin rung is not in ``search_attempts``; the first plain one is one entry (5.0 m of the calibration, 12 s)."""
    assert pc.hard_route(_plan(attempts)) is hard


def test_the_easier_move_goes_sideways_away_from_a_shelf_beside_the_last_straight():
    """A shelf at x 4.7-5.0 beside the way in to a drop at (4.5, -1.5) facing -y, behind its predelivery pose: the move
    is along the drop's lateral axis (x), away from the shelf, until 1.0 m of the drop's centre is clear."""
    s = scene((4.85, 1.8, 0.3, 1.2))  # y 1.2 .. 2.4, behind the predelivery pose
    move = pc.easier_move((4.5, -1.5, -math.pi / 2), geometry=GEOMETRY, bounds=BOUNDS, occupancy=s["occupancy"])
    assert move is not None and move[1] == 0.0 and -0.85 <= move[0] <= -0.7  # 4.7 - 1.0 = 3.7: about 0.8 m left


def test_no_easier_move_when_both_sides_are_close_or_none_is_needed():
    narrow = scene((2.95, 0.0, 0.3, 5.0), (4.85, 0.0, 0.3, 5.0))  # 1.6 m between the two walls: no 1 m each side
    assert pc.easier_move((3.9, -1.5, -math.pi / 2), geometry=GEOMETRY, bounds=BOUNDS,
                          occupancy=narrow["occupancy"]) is None
    assert pc.easier_move((3.0, -1.5, -math.pi / 2), geometry=GEOMETRY, bounds=BOUNDS,
                          occupancy=scene()["occupancy"]) is None  # 2 m clear already: nothing to move


def test_the_judgement_keeps_ok_and_adds_the_hard_route_and_the_checked_easier_move(monkeypatch):
    s = _judge_scene((4.85, 1.8, 0.3, 1.2))
    calls = []

    def route(pallet, drop, truck, home, **kw):
        calls.append((tuple(drop), kw.get("deadline")))
        plan = _plan(8 if len(calls) == 1 else 1)
        return {"item": None, "state": "ok", "reason": None, "move": None, "path": [[0.0, 0.0, 1]]}, plan

    monkeypatch.setattr(pc, "check_route", route)
    got = pc.judge(spots={"pallet": (3.0, 0.0, 0.0), "drop": (4.5, -1.5, -math.pi / 2)}, first="drop", truck=TRUCK,
                   home=TRUCK, scene=s)
    assert got["state"] == "ok" and got["hard_route"] is True
    assert got["easier"] == pc.easier_move((4.5, -1.5, -math.pi / 2), geometry=GEOMETRY, bounds=BOUNDS,
                                           occupancy=s["occupancy"])
    assert calls[0][1] is None and calls[1][1] is not None  # the move's own check is bounded
    assert calls[1][0][1] == -1.5 and calls[1][0][0] == pytest.approx(4.5 + got["easier"][0])


def test_an_easier_move_whose_own_route_is_hard_or_fails_is_not_offered(monkeypatch):
    s = _judge_scene((4.85, 1.8, 0.3, 1.2))
    answers = iter([_plan(8), _plan(3)])
    monkeypatch.setattr(pc, "check_route", lambda *a, **k: (
        {"item": None, "state": "ok", "reason": None, "move": None, "path": []}, next(answers)))
    got = pc.judge(spots={"pallet": (3.0, 0.0, 0.0), "drop": (4.5, -1.5, -math.pi / 2)}, first="drop", truck=TRUCK,
                   home=TRUCK, scene=s)
    assert got["hard_route"] is True and "easier" not in got


def test_an_easy_route_has_neither_field(monkeypatch):
    monkeypatch.setattr(pc, "check_route", lambda *a, **k: (
        {"item": None, "state": "ok", "reason": None, "move": None, "path": []}, _plan(1)))
    got = pc.judge(spots={"pallet": (3.0, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}, first="drop", truck=TRUCK,
                   home=TRUCK, scene=_judge_scene())
    assert "hard_route" not in got and "easier" not in got


# Lead 2026-12-18: the warning within 30 s of the press -- the screen's transport search stops where it would go past
# its second ladder step (``PlannerConfig.ladder_steps``) and says the way is unconfirmed, the state still ok.
def test_a_ladder_limit_stops_the_search_after_its_first_plain_step(monkeypatch):
    import dataclasses
    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning.geometry import Footprint, Pose2D
    from forklift_core.planning.hybrid_astar import PlanResult, PlannerConfig, planner_config_record

    calls = []

    def search(start, goal, obstacles, footprint, bounds, config, **kw):
        calls.append(config)
        return PlanResult(False, "expansion_limit", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0,
                          config.max_expansions)

    monkeypatch.setattr(pm, "plan_hybrid_astar", search)
    args = (Pose2D(0, 0, 0), Pose2D(3, 0, 0), (), Footprint(1.0, 0.2, 0.3), BOUNDS)
    full = pm._search(*args, PlannerConfig())
    assert len(calls) > 2 and full.status == "expansion_limit"
    calls.clear()
    cut = pm._search(*args, dataclasses.replace(PlannerConfig(), ladder_steps=1))
    assert len(calls) == 1 and cut.status == pm.LADDER_STOPPED and len(cut.search_attempts) == 1
    assert "ladder_steps" not in planner_config_record(PlannerConfig())  # off: recorded as every earlier run
    assert planner_config_record(dataclasses.replace(PlannerConfig(), ladder_steps=1))["ladder_steps"] == 1


def test_a_stopped_transport_search_is_ok_unconfirmed_with_the_checked_move(monkeypatch):
    from forklift_core.planning.pallet_mission import LADDER_STOPPED, MissionPlan

    s, asked = _judge_scene((4.85, 1.8, 0.3, 1.2)), []

    def plan(scenario, config, **kw):
        asked.append((scenario.destination.x_m, kw["transport_travel_config"].ladder_steps, kw.get("deadline")))
        if len(asked) == 1:
            return MissionPlan(False, f"transport:{LADDER_STOPPED}")
        return _plan(1)

    monkeypatch.setattr(pc, "plan_transport", plan)
    monkeypatch.setattr(pc, "route_poses", lambda plan: [[0.0, 0.0, 1]])
    got = pc.judge(spots={"pallet": (3.0, 0.0, 0.0), "drop": (4.5, -1.5, -math.pi / 2)}, first="drop", truck=TRUCK,
                   home=TRUCK, scene=s)
    assert got["state"] == "ok" and got["hard_route"] is True and got["unconfirmed"] is True and got["path"] == []
    assert got["easier"] == [-0.85, 0.0]
    assert [a[1] for a in asked] == [1, 1] and asked[0][2] is None and asked[1][2] is not None


def test_the_rounded_easier_move_keeps_the_far_side_clear_too():
    """Codex PR-1027 round 1 P3: 1.37 m and 0.64 m either side -- 0.36 m rounds to 0.40 m, which leaves 0.97 m on the
    far side: no move offered."""
    bounds = Bounds(3.99, 6.0, -2.5, 2.5)
    grid = rasterize([], bounds, 0.05)
    drop = (5.36, -1.5, -math.pi / 2)
    assert pc.easier_move(drop, geometry=GEOMETRY, bounds=bounds, occupancy=grid) is None


def test_the_longer_straight_plans_the_approach_alone_on_the_screen_too(monkeypatch):
    from types import SimpleNamespace

    from forklift_core.planning.pallet_mission import LADDER_STOPPED, MissionPlan

    leg, asked = SimpleNamespace(poses=np.zeros((2, 3)), directions=np.array([1, -1])), []
    first = MissionPlan(False, f"transport:{LADDER_STOPPED}", approach=leg)
    monkeypatch.setattr(pc, "plan_transport", lambda *a, **k: asked.append(k["legs_of"]) or first)
    monkeypatch.setattr(pc, "reverse_within_end", lambda approach, lead: True)
    pc.judge(spots={"pallet": (3.0, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}, first="drop", truck=TRUCK, home=TRUCK,
             scene={**_judge_scene(), "lead_m": 1.7, "retry_straight_m": 1.71})
    assert len(asked) >= 2 and asked[0] is None and asked[1] is first


def test_a_stopped_transport_search_still_judges_its_approach_and_a_pallets_refusal_stands(monkeypatch):
    """Codex PR-1027 round 2 P2-1 / P2-2: the stop keeps the approach for too_close, and a pallet put down earlier that
    takes the way is still told as such."""
    from types import SimpleNamespace

    from forklift_core.planning.pallet_mission import LADDER_STOPPED, MissionPlan

    leg = SimpleNamespace(poses=np.zeros((2, 3)), directions=np.array([1, -1]))
    answers = []
    monkeypatch.setattr(pc, "plan_transport", lambda *a, **k: answers.pop(0))
    monkeypatch.setattr(pc, "reverse_within_end", lambda approach, lead: approach is leg)
    spots = {"pallet": (3.0, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}
    s = {**_judge_scene(), "lead_m": 1.7}
    answers[:] = [MissionPlan(False, f"transport:{LADDER_STOPPED}", approach=leg), MissionPlan(False, "approach:no_path")]
    got = pc.judge(spots=spots, first="drop", truck=TRUCK, home=TRUCK, scene=s)
    assert got["state"] == "ok" and got["too_close"] is True and got["unconfirmed"] is True
    answers[:] = [MissionPlan(False, f"transport:{LADDER_STOPPED}", blocking_pallets=("P-2",))]
    got = pc.judge(spots=spots, first="drop", truck=TRUCK, home=TRUCK, scene=_judge_scene())
    assert (got["state"], got["reason"], got["pallets"]) == ("bad", pc.PALLET_IN_WAY, ["P-2"])


def test_a_search_that_ran_out_of_time_is_no_answer_yet(monkeypatch):
    """Lead 2026-12-25: blocked only where there is no way, not where the time was too short to find it."""
    from forklift_core.planning.pallet_mission import MissionPlan

    answers, detours = [], []

    def plan(scenario, *a, **k):
        detours.append(scenario.others.budget_s)
        return answers.pop(0)

    monkeypatch.setattr(pc, "plan_transport", plan)
    spots = {"pallet": (3.0, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}
    ask = dict(spots=spots, first="drop", truck=TRUCK, home=TRUCK, scene=_judge_scene(), put=(("P-2", (4.0, 1.5, 0.0)),))
    answers[:] = [MissionPlan(False, "transport:timeout", blocking_pallets=("P-2",), out_of_time=True)]
    got = pc.judge(**ask)
    assert got["late"] is True and got["reason"] != pc.PALLET_IN_WAY and "pallets" not in got
    answers[:] = [MissionPlan(False, "transport:no_path", blocking_pallets=("P-2",))]
    got = pc.judge(**ask, detour_s=40.0)
    assert "late" not in got and got["reason"] == pc.PALLET_IN_WAY
    assert detours == [pc.JUDGE_DETOUR_S, 40.0]


def test_a_longer_straight_there_was_no_time_for_is_no_answer_yet_either(monkeypatch):
    from forklift_core.planning.pallet_mission import MissionPlan

    leg = SimpleNamespace(poses=np.zeros((2, 3)), directions=np.array([1, -1]))
    first = SimpleNamespace(success=True, status="success", approach=leg, transport=None, blocking_pallets=())
    answers = [first, MissionPlan(False, "approach:timeout", blocking_pallets=("P-2",), out_of_time=True)]
    monkeypatch.setattr(pc, "plan_transport", lambda *a, **k: answers.pop(0))
    monkeypatch.setattr(pc, "route_poses", lambda plan: [[0.0, 0.0, 1]])
    monkeypatch.setattr(pc, "reverse_within_end", lambda approach, lead: True)
    got = pc.judge(spots={"pallet": (3.0, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}, first="drop", truck=TRUCK,
                   home=TRUCK, scene={**_judge_scene(), "lead_m": 1.7, "retry_straight_m": 1.71})
    assert got.get("late") is True and "too_close" not in got


def test_the_start_goes_on_with_the_ways_of_the_check_and_searches_what_is_no_longer_clear(monkeypatch):
    """docs/plans/2026-12-25-start-with-found-way.md: the check's own ways, taken with no search from where it stands."""
    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning import plan_worker

    given = {k: v for k, v in scene().items() if k != "truck"}
    spots = {"pallet": (3.0, 0.0, 0.0), "drop": (4.0, -1.5, -math.pi / 2)}
    ways = pc.judge(spots=spots, first="drop", truck=TRUCK, home=TRUCK, scene=given)["ways"]
    searched, search = [], pm._search  # noqa: SLF001
    monkeypatch.setattr(pm, "_search", lambda start, *a, **kw: searched.append(start) or search(start, *a, **kw))

    def begin(truck=TRUCK, occupancy=given["occupancy"]):
        searched.clear()
        world = pm.TransportScenario(0, pm.Pose2D(*truck), pm.PalletSite(*spots["pallet"]),
                                     pm.PalletSite(*spots["drop"]), (), given["bounds"])
        got = plan_worker._run("plan_transport", {  # noqa: SLF001
            "args": (world, pm.make_transport_planner_config()), "found": ways,
            "kwargs": {"geometry": given["geometry"], "occupancy": occupancy, "return_to": pm.Pose2D(*truck),
                       "search_return": False, "trace": []}})
        assert got["result"].success
        return got

    got = begin()
    assert got["found"] == "taken" and not searched
    for leg in ("approach", "transport"):
        assert np.allclose(getattr(got["result"], leg).poses, ways[leg].poses)
    near = (TRUCK[0] + 0.01, TRUCK[1], TRUCK[2])
    assert begin(near)["found"] == "taken" and not searched
    assert begin((TRUCK[0] - 0.05, TRUCK[1], TRUCK[2]))["found"] == "blocked" and len(searched) == 1  # the carry is kept
    x, y, yaw = min(ways["transport"].poses, key=lambda p: -p[0])  # where it turns, by the load's outer front corner
    x, y = x + 1.2 * math.cos(yaw) - 0.3 * math.sin(yaw), y + 1.2 * math.sin(yaw) + 0.3 * math.cos(yaw)
    occupied = given["occupancy"].occupied.copy()
    grid = given["occupancy"]
    i, j = int((x - grid.origin_x_m) / grid.resolution_m), int((y - grid.origin_y_m) / grid.resolution_m)
    occupied[i, j] = True  # something stands on the carry since
    got = begin(occupancy=dataclasses.replace(grid, occupied=occupied))
    assert len(searched) >= 1 and not np.array_equal(got["result"].transport.poses, ways["transport"].poses)


def test_a_way_found_before_another_pallet_came_beside_it_is_searched_again():
    """Codex 2026-12-25: the LiDAR does not see a pallet, so one within its error of the way counts as the search's."""
    from forklift_core.planning import other_pallets as op
    from forklift_core.planning import pallet_mission as pm

    start, joint, end = pm.Pose2D(0.0, 0.0, 0.0), pm.Pose2D(4.0, 0.0, 0.0), pm.Pose2D(5.0, 0.0, 0.0)
    way = pm._append_straight(pm._straight_path(start, joint, 1), pm._straight_path(joint, end, 1))  # noqa: SLF001
    given, parts = scene(), [[0.0, 0.17, 0.36, 0.0]]

    def found(way, *others):
        return pm._found_search(way, start, joint, end, [], given["geometry"].unloaded_footprint,  # noqa: SLF001
                                given["bounds"], 0.05, None, parts, others)

    beside = op.OtherPallet("P-2", 2.0, 0.36 + 0.03 + 0.15, 0.0, 0.3, 0.3, error_m=0.05)  # 3 cm off, seen to 5 cm
    assert found(way) is not None and found(way, beside) is None
    assert found(dataclasses.replace(way, other_pallets={"close": ["P-2"]}), beside) is not None  # found beside it
    # a platform it passed only within what may be past an unseen side, measured anew: into the way (Codex 2026-12-30)
    board = op.OtherPallet("board", 2.0, 0.36 - 0.01 + 0.4, 0.0, 0.8, 0.8, unseen=("right",))
    for note in ({"past": ["board"]}, {"past": ["board"], "close": ["board"]}):
        assert found(dataclasses.replace(way, other_pallets=note), board) is None
    assert found(dataclasses.replace(way, other_pallets={"past": ["board"]}), dataclasses.replace(board, y_m=board.y_m + 0.05)) is not None


def test_the_pages_room_before_a_drop_is_the_planners():
    """console/web/js/moves.js ``FRONT``: the floor before the pallet's face the page asks for as a drop is marked, against the
    least the measured truck is planned in with, for the bundled pallet: never less, and at most 0.1 m more."""
    from forklift_core.live.real_run import mission_geometry

    repo = Path(__file__).resolve().parents[3]
    text = (repo / "console/web/js/moves.js").read_text(encoding="utf-8")
    again, out, half = (float(v) for v in re.search(r"near: \{ again: ([0-9.]+), out: ([0-9.]+), half: ([0-9.]+),", text).groups())
    geometry = mission_geometry((repo / "sim/models/dls08_measured/forklift.urdf").read_bytes(), 0.295, 0.455)
    bounds = Bounds(-6.0, 6.0, -3.0, 3.0)
    face = -0.295 / 2

    def goes(item, *walls):
        return pc.static_reason(item, (0.0, 0.0, 0.0), geometry=geometry, bounds=bounds,
                                occupancy=rasterize([Rectangle(*w, 0.0) for w in walls], bounds, 0.05)) is None

    def behind(free_m):
        return (face - free_m - 0.1, 0.0, 0.2, 6.0)

    for item, need in (("pallet", again), ("drop", out)):
        assert goes(item, behind(need + 0.05)), item
        assert not goes(item, behind(need - 0.10)), item
    # a wall along the way in: its nearest cell's middle is half a cell past its face
    assert goes("pallet", *((-1.6, s * (half + 0.075 + 0.05), 3.0, 0.1) for s in (1, -1)))
    assert not goes("pallet", *((-1.6, s * (half - 0.05 + 0.05), 3.0, 0.1) for s in (1, -1)))


def test_the_pages_walls_beside_a_drop_are_the_last_trys():
    """``WALLS`` against the clearance of the leg's last try with a wall grown as the operating run's planner draws one from near
    (how far: tests/unit/live/test_link_play_permit.py)."""
    from forklift_core.live.real_run import mission_geometry
    from forklift_core.planning.pallet_mission import make_transport_planner_config

    repo = Path(__file__).resolve().parents[3]
    text = (repo / "console/web/js/moves.js").read_text(encoding="utf-8")
    half = float(re.search(r"near: \{ again: [0-9.]+, out: [0-9.]+, half: ([0-9.]+),", text).group(1))
    grown, ahead = (float(v) for v in re.search(r"beside: FRONT\.near\.half \+ ([0-9.]+), ahead: 0\.06 \+ ([0-9.]+) \}", text).groups())
    assert ahead <= grown
    geometry = mission_geometry((repo / "sim/models/dls08_measured/forklift.urdf").read_bytes(), 0.295, 0.455)
    bounds = Bounds(-6.0, 6.0, -3.0, 3.0)
    planner = dataclasses.replace(make_transport_planner_config(), clearance_m=0.06)

    def goes(wall_m):
        wall = Rectangle(-1.0, wall_m - grown + 0.05 + grown / 2, 6.0, 0.1 + grown, 0.0)  # its marks' near side, and on past it
        return pc.static_reason("drop", (0.0, 0.0, 0.0), geometry=geometry, bounds=bounds, planner=planner,
                                occupancy=rasterize([wall], bounds, 0.05)) is None

    assert goes(half + grown + 0.05) and not goes(half + grown - 0.10)


def test_the_pages_room_before_a_rounds_drop_is_the_drives_over_the_map():
    """``FRONT.round`` against ``survey.goto.snap_goal`` with the round's own goals: the lens 1.0 m before the face to come for the
    pallet, the blades in it and 0.75 m straight back out to put it down (tools/hwday/pallet_go.py ``marked``, pallet_put.py)."""
    from forklift_core.planning.geometry import Footprint
    from forklift_core.planning.hybrid_astar import PlannerConfig
    from forklift_core.survey import goto as G

    repo = Path(__file__).resolve().parents[3]
    text = (repo / "console/web/js/moves.js").read_text(encoding="utf-8")
    again, out, half = (float(v) for v in re.search(r"round: \{ again: ([0-9.]+), out: ([0-9.]+), half: ([0-9.]+),", text).groups())
    planner = PlannerConfig(curvature_limit_inv_m=0.36, clearance_m=0.10)

    def as_asked(axle_m, front_m, back_m, free_m, half_m=3.0):
        """Whether the truck stands on the very spot asked for, ``free_m`` of floor before the face at x = 0."""
        n = 200
        x = -6.0 + (np.arange(n) + 0.5) * 0.05
        y = -5.0 + (np.arange(n) + 0.5) * 0.05
        data = np.where((x[None, :] > -free_m) & (np.abs(y[:, None]) < half_m), 0, 100).astype(np.int8)
        dmap = G.DriveMap(data=data, origin=(-6.0, -5.0, 0.0), resolution_m=0.05, zone=(-6.0, 4.0, -5.0, 5.0))
        got = G.snap_goal(dmap, Footprint(front_m, 0.17, 0.36), planner, (-axle_m, 0.0, 0.0), (-axle_m, 0.0), 0.0, clearance_m=0.10,
                          back_m=back_m, plan=lambda *a, **k: SimpleNamespace(success=True, length_m=1.0, directions=()))
        return got.reason == "as_clicked"

    for need, how in ((again, (1.959, 1.29, 0.0)), (out, (1.015, 1.45, 0.75))):
        assert as_asked(*how, need + 0.05)
        assert not as_asked(*how, need - 0.10)
    assert as_asked(1.959, 1.29, 0.0, 3.0, half + 0.05)
    assert not as_asked(1.959, 1.29, 0.0, 3.0, half - 0.05)


# --- the place the carry refuses, once the pallet is on the forks (docs/plans/2026-12-29-drop-place-moves.md) --------------
def _carry(wall_y=None, box=None):
    import math as m

    import numpy as np

    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning.geometry import Bounds as B, Pose2D as P
    from forklift_core.planning.grid_collision import OccupancyGrid as G

    g = pm.SyntheticMissionGeometry()
    grid = np.zeros((240, 160), dtype=bool)  # x -2..10, y -4..4
    if wall_y is not None:
        grid[100:, m.floor((wall_y + 4) / 0.05):] = True  # from x = 3 on: the start stands clear
    if box is not None:
        x0, x1, y0, y1 = (round(v / 0.05) for v in (box[0] + 2, box[1] + 2, box[2] + 4, box[3] + 4))
        grid[x0:x1, y0:y1] = True
    sc = pm.TransportScenario(0, P(0.0, 0.0, 0.0), pm.PalletSite(-1.0, -3.0, 0.0), pm.PalletSite(5.0, 0.0, 0.0), (),
                              B(-2.0, 10.0, -4.0, 4.0))
    cfg = pm.make_transport_planner_config()
    kw = {"geometry": g, "travel_config": None, "occupancy": G(-2.0, -4.0, 0.05, grid)}
    return {"kind": "transport", "args": (sc, P(0.0, 0.0, 0.0), cfg), "kwargs": kw, "tight_args": (sc, P(0.0, 0.0, 0.0), cfg),
            "tight_kwargs": kw}


def _looked(job, cuts=None):
    """The carry's tries until the search for a place that goes along with them is through."""
    from forklift_core.planning import plan_worker as pw

    ask = {}
    while True:
        out = pw._run("leg", {**job, "drop_moves": ask})
        if "drop_more" not in out:
            return out
        ask = {"so_far": out["drop_more"]}
        if cuts is not None:
            cuts.append(out["drop_more"])


def test_a_carry_refused_at_the_drop_tells_the_nearest_place_it_reaches():
    from forklift_core.planning import plan_worker as pw

    half = _carry()["kwargs"]["geometry"].loaded_footprint.half_width_m
    job = _carry(wall_y=half - 0.05)
    assert "drop_move" not in pw._run("leg", job)  # not asked for: as before
    out = _looked(job)
    assert not out["result"].success and out["result"].status in pw.NEAR_ON
    dx, dy = out["drop_move"]
    assert dy < 0 and abs(dx) < 0.15 and 0.1 <= -dy <= 0.35  # away from the wall, about as far as it needs
    sc, start, cfg = job["args"]
    from dataclasses import replace
    there = replace(sc, destination=replace(sc.destination, x_m=sc.destination.x_m + dx, y_m=sc.destination.y_m + dy))
    assert pw._run("leg", {**job, "args": (there, start, cfg), "drop_moves": {}})["result"].success


def test_a_way_that_is_shut_tells_no_place(monkeypatch):
    from types import SimpleNamespace

    from forklift_core.planning import pallet_mission as pm, plan_worker as pw

    monkeypatch.setattr(pm, "plan_transport_leg", lambda *a, **k: SimpleNamespace(success=False, status="no_path"))
    assert not {"drop_move", "drop_more"} & set(pw._run("leg", {**_carry(), "drop_moves": {}}))  # the drop itself is free


def test_no_place_near_by_is_told_in_time():
    import time as clock

    began = clock.monotonic()
    assert _looked(_carry(box=(3.0, 10.0, -4.0, 4.0)))["drop_move"] is None and clock.monotonic() - began < 10.0


def test_the_search_for_a_place_is_cut_into_the_carrys_own_tries(monkeypatch):
    """Codex 2026-12-29: the carry itself, its drop free again by now, is asked again after a slice; what was looked at is not
    looked at again, and it comes to the same place."""
    from forklift_core.planning import plan_worker as pw

    job = _carry(wall_y=_carry()["kwargs"]["geometry"].loaded_footprint.half_width_m - 0.05)
    whole, cuts = _looked(job)["drop_move"], []
    monkeypatch.setattr(pw, "DROP_SLICE_S", 0.0)  # one place in each
    assert _looked(job, cuts)["drop_move"] == whole
    assert len(cuts) > 3 and [c["next"] for c in cuts] == sorted({c["next"] for c in cuts})


def test_a_place_with_the_drives_room_alone_is_told_where_there_is_none_with_more():
    """Codex 2026-12-29: between two walls the 5 cm more shut the one place there was, and the search began anew for ever."""
    job = _carry()
    grid, half = job["kwargs"]["occupancy"], job["kwargs"]["geometry"].loaded_footprint.half_width_m
    clear = job["args"][2].clearance_m
    cells = np.zeros_like(grid.occupied)
    wide = round(2 * (half + clear) / 0.05) + 2  # a lane with the drive's room and a cell to spare
    first = 80 + 4 - wide // 2  # its middle 0.2 m beside the drop
    cells[90:, :first], cells[90:, first + wide:] = True, True
    from dataclasses import replace
    out = _looked({**job, "kwargs": {**job["kwargs"], "occupancy": replace(grid, occupied=cells)},
                   "tight_kwargs": {**job["kwargs"], "occupancy": replace(grid, occupied=cells)}})
    assert not out["result"].success and out["drop_move"] is not None and 0.05 <= out["drop_move"][1] <= 0.35
