"""A gear change on the way to a pallet stood just short (three jobs' mock, ws1 32926: 1.3-2.0 cm, four times; each ended
the approach, a new way was searched, and two minutes without 5 cm gained called the person). B's and C's approach go on
from where the truck stands, as the carry and the way home do (``test_real_loop_cusp_stand_release.py``)."""

import math

import pytest
from real_loop_rig import CuspPath
from test_real_loop_b_mission import run_until
from test_real_loop_one_press import arrived_again, goes_in, pressed, put
from test_real_loop_one_press import press_rig as press_rig_
from test_real_loop_stop_replan import inject

STAND = {"real_cusp_stand_release": True}


def press_rig(**options):
    r = press_rig_()
    for k, v in {**STAND, **options}.items():
        setattr(r.core.options, k, v)
    return r


def stood_short(r, monkeypatch, back=0.4):
    """The approach backs up first; its gear change stood within 2 cm (``no_progress``)."""
    r.plan.approach = CuspPath(0.0, -back, float(r.plan.approach.poses[-1, 0]), -1)
    put(r)
    pressed(r)
    return inject(r, monkeypatch, "no_progress", phase="approach",
                  when=lambda r_: int(r_.core.trackers["approach"].leg_index) == 0
                  and r_.core.trackers["approach"].leg_remaining_m() <= 0.02)


def released(r):
    return r.core.state.get("cusp_releases") or []


def test_the_way_to_the_pallet_goes_on_from_the_stand(monkeypatch):
    r = press_rig()
    done = stood_short(r, monkeypatch)
    run_until(r, lambda: released(r), limit=8000)
    assert done
    tracker, row = r.core.trackers["approach"], released(r)[0]
    assert (row["decision"], row["why"], row["phase"], row["leg"]) == ("released", None, "approach", 0)
    assert int(tracker.leg_index) == 1
    assert arrived_again(r, 1) == ["approach_only_done"]  # one mission, no new way searched
    w = [e for e in r.got if e.get("t") == "warning" and e.get("kind") == "cusp_off_tolerance"]
    assert len(w) == 1 and w[0]["continued"] is True
    assert goes_in(r, 2) == "complete"


@pytest.mark.parametrize("what", ["obstacle", "pallet", "beside"])
def test_what_stands_on_the_next_leg_ends_the_way_as_before(monkeypatch, what):
    r = press_rig()
    stood_short(r, monkeypatch)
    run_until(r, lambda: getattr(r.core, "real_cusp_ready", None) is not None, limit=8000)
    if what == "obstacle":
        r.core.obstacle["layer"].next_leg_blocked = lambda way, **k: "occupied"
    elif what == "pallet":  # its own pallet, where the next leg drives: what B's plan keeps off
        r.core.b_request["b"].update(hull=[0.9, 0.0, 0.3, 0.42, 0.0], hull_odom=None)
    else:
        r.core.b_request["b"].update(
            others=[{"name": "P9", "odom": (0.9, 0.0, 0.0), "depth_m": 0.3, "width_m": 0.42, "error_m": 0.0,
                     "error_deg": 0.0}], truck_parts=((0.6, 0.2, 0.2, 0.0),))
    run_until(r, lambda: released(r), limit=400)
    assert released(r)[0]["decision"] == "refused"
    assert released(r)[0]["why"] == {"obstacle": "obstacle:occupied", "pallet": "collision",
                                     "beside": "other_pallet:P9"}[what]
    run_until(r, lambda: r.loop.session.results, limit=8000)
    assert r.loop.session.results[0]["reason"] == "cusp_off_tolerance"


def test_a_next_leg_past_bs_own_bounds_ends_the_way_as_before(monkeypatch):
    """Codex P2: the steering comes back to the path, but turned further than B's heading bound: ``b_off_path`` on the way."""
    r = press_rig()
    stood_short(r, monkeypatch)
    run_until(r, lambda: getattr(r.core, "real_cusp_ready", None) is not None, limit=8000)
    b = r.core.b_request["b"]
    b["bounds"] = {**b["bounds"], "cross_track_max_m": 0.0, "heading_max_deg": -1.0}
    run_until(r, lambda: released(r), limit=400)
    assert (released(r)[0]["decision"], released(r)[0]["why"]) == ("refused", "b_off_path")


def test_a_pose_corrected_before_the_next_leg_starts_ends_the_way(monkeypatch):
    """Codex P1: the leg was checked from the stand as it was; a B has no replan of its own from the new one."""
    r = press_rig()
    stood_short(r, monkeypatch)
    run_until(r, lambda: released(r), limit=8000)
    row = released(r)[0]
    assert row["decision"] == "released"
    follow = r.core.follow
    r.core.follow = lambda t, rear, *a: follow(t, (rear[0], rear[1] + 0.009, rear[2]), *a)
    run_until(r, lambda: r.loop.session.results, limit=200)
    r.core.follow = follow
    assert r.loop.session.results[0]["reason"] == "cusp_off_tolerance" and row["moved_m"] > 0.002
    assert arrived_again(r, 2) == ["cusp_off_tolerance", "approach_only_done"]  # and goes on by a new way


def test_the_last_leg_end_before_the_pallet_is_never_let_go(monkeypatch):
    r = press_rig()
    put(r)
    pressed(r)
    inject(r, monkeypatch, "no_progress", phase="approach",
           when=lambda r_: r_.core.trackers["approach"].leg_remaining_m() <= 0.02)
    run_until(r, lambda: r.loop.session.results, limit=8000)
    assert r.loop.session.results[0]["reason"] == "cusp_off_tolerance" and not released(r)


def test_c_keeps_off_its_own_pallet_on_the_next_leg():
    """C's approach is checked against the outline its plan keeps off, not the pallet's own rectangle."""
    r = press_rig()
    put(r)
    pressed(r)
    assert arrived_again(r, 1) == ["approach_only_done"]
    run_until(r, lambda: r.core.mission_kind == "C" and r.core.ms.phase == "approach" and r.core.c_plan, limit=8000)
    x, y, length, _, yaw = r.core.c_plan["approach_rect"]
    g, check = r.core.geometry, r.core.cusp_leg_checker()
    front = g.unloaded_footprint.front_m
    near = lambda gap: (x - (length / 2 + front + gap) * math.cos(yaw),  # noqa: E731
                        y - (length / 2 + front + gap) * math.sin(yaw), yaw)
    assert check.free(near(0.02), 0.0) and not check.free(near(-0.02), 0.0)
    assert r.core.stand_release_open("approach")


def test_an_a_approach_is_replanned_as_before():
    r = press_rig()
    r.core.mission_kind = "A"
    assert not r.core.stand_release_open("approach") and r.core.stand_release_open("transport")
