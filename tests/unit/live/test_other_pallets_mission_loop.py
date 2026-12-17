"""The pallets that are not the target in every plan the real loop asks for (docs/plans/
2026-12-17-other-pallets-as-obstacles.md, PR B)."""

from __future__ import annotations

import time
from dataclasses import replace
from types import SimpleNamespace

import pytest

from forklift_core.live.real_recognition import truck_parts
from forklift_core.live import recognition_worker as rw
from forklift_core.mission import core as mc
from forklift_core.mission.targets import Pose
from forklift_core.planning.pallet_mission import plan_transport

from test_other_pallets_b import with_others
from test_real_loop_b_mission import ended, run_until
from test_real_loop_c_mission import FACE_AHEAD_M, c_open, c_rig, c_submitted  # noqa: F401 -- c_open is a fixture
from test_real_loop_recognition import DEPTH, PID, REAR


def put(r, name, dx, dy, *, state="delivered", yaw=0.0, **kw):
    """A pallet in the book, ``(dx, dy)`` from the target's centre as registered."""
    own = r.core.targets.pallets.get(PID)
    base = rw.base_pose(r.loop.odom_pose, REAR)  # before the registration: where the rig's target is read
    at = (own and (own.pose or own.last_pose)) or Pose(base[0] + FACE_AHEAD_M + DEPTH / 2, base[1], base[2])
    r.core.targets.add_pallet(name, "bundled", Pose(at.x_m + dx, at.y_m + dy, at.yaw_rad + yaw), depth_m=0.30, width_m=0.42)
    change(r, name, state=state, **kw)


def change(r, name, **kw):
    book = r.core.targets.pallets
    book[name] = replace(book[name], **kw)


def mission_plan(r):
    run_until(r, lambda: any(n == "plan_transport" for n, _ in r.jobs.submitted) or ended(r), limit=600)
    return [p for n, p in r.jobs.submitted if n == "plan_transport"][-1]


def names(r):
    got = r.loop.others_on_route()
    return [] if got is None else [o.name for o in got.pallets]


def test_a_pallet_put_down_beside_the_next_pick_is_in_its_plan_which_still_goes(c_open):
    """The last job's pallet 0.10 m beside the next one: the plan knows it and takes the pallet."""
    r = c_rig()
    put(r, "P-S10-2", 0.0, 0.52, uncertainty_m=0.0)
    c_submitted(r)
    p = mission_plan(r)
    scenario = p["args"][0]
    (o,) = scenario.others.pallets
    assert o.name == "P-S10-2" and o.error_m == r.loop.OTHER_PALLET_MIN_M and not scenario.props
    res = plan_transport(*p["args"], **p["kwargs"])
    assert res.success, res.status
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    assert r.core.ms.phase == "approach"


def test_one_before_the_face_refuses_the_plan_by_its_name(c_open):
    r = c_rig()
    put(r, "P-S10-2", -0.45, 0.0)
    c_submitted(r)
    p = mission_plan(r)
    res = plan_transport(*p["args"], **p["kwargs"])
    assert not res.success and res.blocking_pallets == ("P-S10-2",)


def test_what_b_saw_stays_in_cs_plan(c_open):
    r = with_others(c_rig(), (1.75, 0.60))
    c_submitted(r)
    (o,) = mission_plan(r)["args"][0].others.pallets
    assert o.name.startswith(("S", "B")) and o.error_deg == 15.0


def test_who_counts(c_open):
    r = c_rig()
    c_submitted(r)
    assert names(r) == []  # the target alone
    put(r, "FAR", 0.0, 2.0, state="available")
    r.loop._same_pallet = (None, frozenset())  # noqa: SLF001 -- judged at the first plan: before it
    put(r, "ON-IT", 0.02, 0.05)  # the target's own place: the same pallet under another name
    put(r, "GONE", 1.0, 1.0, pose=None)  # carried away: no place
    (o,) = r.loop.others_on_route().pallets
    assert (o.name, o.error_m) == ("FAR", r.loop.OTHER_PALLET_M)  # its record names no error
    change(r, "FAR", uncertainty_m=0.30)
    assert r.loop.others_on_route().pallets[0].error_m == pytest.approx(0.30)


def test_the_target_lifted_is_no_obstacle_but_its_neighbour_is(c_open):
    """What was judged the target under another name stays it for the mission (Codex PR B round 2 P2-3)."""
    r = c_rig()
    c_submitted(r)
    put(r, "BESIDE", 0.0, 0.52)
    put(r, "ON-IT", 0.02, 0.05)
    r.loop._same_pallet = (None, frozenset())  # noqa: SLF001 -- both were there before the first plan
    assert names(r) == ["BESIDE"]
    change(r, PID, last_pose=r.core.targets.pallets[PID].pose, pose=None, state="carried")
    assert names(r) == ["BESIDE"]


def test_the_same_pallet_is_judged_by_the_missions_own_size(c_open):
    """Round 3 P1-2: the first plan is asked while the core still has the run's larger pallet; one 0.29 m away is not
    the 0.30 x 0.42 target under another name."""
    r = c_rig()
    put(r, "ZZ", 0.29, 0.0)
    change(r, "ZZ", depth_m=0.60, width_m=0.80)
    assert r.core.geometry.pallet_depth_m == 0.60
    c_submitted(r)
    p = mission_plan(r)
    (o,) = p["args"][0].others.pallets
    assert (o.name, o.depth_m, o.width_m) == ("ZZ", 0.60, 0.80)
    load = max(q[0] for q in p["args"][0].others.parts)
    assert load == pytest.approx(max(q[0] for q in truck_parts(p["kwargs"]["geometry"], None)), abs=1e-9)
    assert names(r) == ["ZZ"]


def test_every_plan_of_the_core_asks_with_them(c_open):
    """The one door: ``grid_world``; the Isaac runner's has none."""
    r = c_rig()
    c_submitted(r)
    sc = r.loop.base_scenario
    assert r.core.hooks.grid_world(sc).others is None
    put(r, "BESIDE", 0.0, 0.52)
    assert [o.name for o in r.core.hooks.grid_world(sc).others.pallets] == ["BESIDE"]


def test_a_failed_leg_and_a_failed_mission_name_them():
    plan = SimpleNamespace(status="no_path", other_pallets={"blocking": ["P2", "S1"]})
    assert mc.named_failure(plan) == "blocked_by_pallet:P2,S1:no_path"
    assert mc.named_failure(SimpleNamespace(status="no_path")) == "no_path"


def test_a_path_passing_within_the_error_is_told_once(c_open):
    r = c_rig()
    c_submitted(r)
    path = SimpleNamespace(length_m=1.0, poses=[0], other_pallets={"close": ["P2"], "blocking": [], "gaps": {}})
    for _ in range(2):
        assert r.core.hooks.path_record(path)["other_pallets"]["close"] == ["P2"]
    rows = [w for w in r.loop.real_status(r.now)["warnings"] if w["kind"] == "other_pallet_close"]
    assert len(rows) == 1 and rows[0]["pallets"] == ["P2"]
    assert "other_pallets" not in r.core.hooks.path_record(SimpleNamespace(length_m=1.0, poses=[0]))


def test_the_blocked_returns_answer_names_the_pallet():
    row = {"status": "no_path", "blocking_pallets": ["P2"]}
    assert mc.MissionCore._blocked_why(row) == {"blocking_pallets": ["P2"]}  # noqa: SLF001


def test_the_withdraw_check_carries_them_to_the_worker(c_open):
    """Before the lower and after it: a straight back onto another pallet is not planned through it."""
    from forklift_core.planning import plan_worker

    r = c_rig()
    c_submitted(r)
    payload = r.core._withdraw_payload((1.0, 0.0, 0.0), "after_lower", 0.9)  # noqa: SLF001
    assert "others" not in payload and plan_worker._run("withdraw", payload)["result"].success  # noqa: SLF001
    put(r, "BEHIND", -2.2, 0.0)
    payload = r.core._withdraw_payload((1.0, 0.0, 0.0), "after_lower", 0.9)  # noqa: SLF001
    at = payload["others"].pallets[0]
    assert -1.0 < at.x_m < 0.8, at  # on the way back
    got = plan_worker._run("withdraw", payload)["result"]  # noqa: SLF001
    assert not got.success and got.other_pallets["blocking"] == ["BEHIND"]


def test_a_correction_never_makes_the_target_of_a_neighbour(c_open):
    """Codex PR B round 1 P1-3: what B saw moves with the correction, the carried target's last pose does not."""
    r = with_others(c_rig(), (1.75 + 0.31, 0.0))
    c_submitted(r)
    before = names(r)
    assert len(before) == 1
    for target in ({}, {"last_pose": r.core.targets.pallets[PID].pose, "pose": None, "state": "carried"}):
        change(r, PID, **target)
        for x in (0.0, -0.17, -0.31):
            r.tracker.applied = ((x, 0.0, 0.0), 0)
            assert names(r) == before


def test_an_unknown_size_is_the_runs_not_the_c_targets(c_open):
    """Codex PR B round 1 P2-8: the same pallet before and after C's geometry is taken on."""
    r = c_rig()
    put(r, "P2", 0.0, 2.0)
    c_submitted(r)
    change(r, "P2", depth_m=None, width_m=None)
    run = (r.core.geometry.pallet_depth_m, r.core.geometry.pallet_width_m)
    (a,) = r.loop.others_on_route().pallets
    run_until(r, lambda: r.core.ms.phase == "approach" or ended(r), limit=600)
    assert r.core.geometry.pallet_depth_m != run[0]
    (b,) = r.loop.others_on_route().pallets
    assert (a.depth_m, a.width_m) == (b.depth_m, b.width_m) == run


def test_a_stop_replan_keeps_its_ten_seconds(c_open):
    r = c_rig()
    put(r, "P2", 0.0, 2.0)
    c_submitted(r)
    asked = []
    r.core._request = lambda site, kind, payload, *a, **k: asked.append(payload)  # noqa: SLF001
    r.core.paths["transport"] = r.plan.approach
    for spent in (0.0, 8.5, 9.4):
        now_ = time.monotonic()
        r.core._stop_replan_submit(100.0 + spent, (0.0, 0.0, 0.0),  # noqa: SLF001
                                   {"phase": "transport", "first_s": 100.0, "charged": True})
        p = asked[-1]
        left = r.core.GRID_WAIT_S - spent
        for kw in (p["kwargs"], p["tight_kwargs"]):
            assert 0.2 < kw["deadline"] - now_ < left  # the first way, those round it and the retry
        assert 2 * p["args"][0].others.budget_s <= max(left - r.core.STOP_ANSWER_S, 0.0)
