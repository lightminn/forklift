"""A gear change on the way to a pallet stood just short (three jobs' mock, ws1 32926: 1.3-2.0 cm, four times; each ended
the approach, a new way was searched, and two minutes without 5 cm gained called the person). B's and C's approach go on
from where the truck stands, as the carry and the way home do (``test_real_loop_cusp_stand_release.py``)."""

import math

import numpy as np
import pytest
from real_loop_rig import CuspPath
from test_real_loop_b_mission import run_until
from test_real_loop_one_press import arrived_again, goes_in, pressed, put
from test_real_loop_one_press import press_rig as press_rig_
from test_real_loop_stop_replan import inject

from forklift_core.live import real_run

STAND = {"real_cusp_stand_release": True}
M15 = -0.0127, -0.0537  # m aside, rad: with the last millimetres of the way 1.5 cm off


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


def gear_change_off(side, turned):
    """One press whose way backs to a gear change; at its last 1 cm the wheels slip the truck ``side`` m aside and ``turned`` rad:
    what steers it and what checks it see the same pose. The options are the operating run's own."""
    ours = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)
    r = press_rig(**{k: ours[k] for k in ("real_cusp_release_rad", "real_cusp_release_phases")})
    # 0.9 m of next leg: the steering is back on the way before it ends (the truck's was 6 m)
    r.plan.approach = CuspPath(0.0, -0.7, float(r.plan.approach.poses[-1, 0]), -1)
    put(r)
    pressed(r)

    def near():
        tracker = r.core.trackers.get("approach")
        return tracker is not None and int(tracker.leg_index) == 0 and tracker.leg_remaining_m() < 0.01

    run_until(r, near, limit=8000)
    x, y, yaw = r.odo.pose
    r.odo.pose = (x, y + side, yaw + turned)
    return r


def test_the_way_to_the_pallet_goes_on_from_a_gear_change_as_far_off_as_the_trucks():
    """The truck's run of 2026-12-28 16:27 (m15): 1.5 cm and 0.0537 rad off at the gear change, over the 0.05 rad -- the approach
    ended and all of it was driven again, 90 s. It goes on from there once the next leg passes its checks (0.070 rad)."""
    r = gear_change_off(*M15)
    run_until(r, lambda: released(r) or r.loop.session.results, limit=8000)
    row = released(r)[0]
    assert (row["reason"], row["decision"], row["why"], row["phase"], row["leg"]) == (
        "cusp_pending", "released", None, "approach", 0)
    assert row["decided_position_error_m"] == pytest.approx(0.0147, abs=0.001)
    assert abs(row["decided_yaw_error_rad"]) == pytest.approx(0.0537, abs=0.001)
    assert arrived_again(r, 1) == ["approach_only_done"]  # one mission, no new way searched
    w = [e for e in r.got if e.get("t") == "warning" and e.get("kind") == "cusp_off_tolerance"]
    assert len(w) == 1 and w[0]["continued"] is True


@pytest.mark.parametrize("what", ["obstacle", "pallet", "beside", "bounds"])
def test_turned_that_far_the_next_leg_is_checked_as_from_any_stand(what):
    """Codex P1: past the 0.05 rad the leg was begun with none of the checks a stand just short gets."""
    r = gear_change_off(*M15)
    run_until(r, lambda: getattr(r.core, "real_cusp_ready", None) is not None, limit=8000)
    b = r.core.b_request["b"]
    if what == "obstacle":
        r.core.obstacle["layer"].next_leg_blocked = lambda way, **k: "occupied"
    elif what == "pallet":
        b.update(hull=[0.9, 0.0, 0.3, 0.42, 0.0], hull_odom=None)
    elif what == "beside":
        b.update(others=[{"name": "P9", "odom": (0.9, 0.0, 0.0), "depth_m": 0.3, "width_m": 0.42, "error_m": 0.0,
                          "error_deg": 0.0}], truck_parts=((0.6, 0.2, 0.2, 0.0),))
    else:
        b["bounds"] = {**b["bounds"], "cross_track_max_m": 0.0, "heading_max_deg": 4.0}
    run_until(r, lambda: released(r) or r.loop.session.results, limit=400)
    assert (released(r)[0]["decision"], released(r)[0]["why"]) == ("refused", {
        "obstacle": "obstacle:occupied", "pallet": "collision", "beside": "other_pallet:P9", "bounds": "b_off_path"}[what])
    run_until(r, lambda: r.loop.session.results, limit=8000)
    assert r.loop.session.results[0]["reason"] == "cusp_off_tolerance"


def test_past_four_degrees_the_way_is_drawn_anew_as_before():
    r = gear_change_off(M15[0], 0.080)
    run_until(r, lambda: r.loop.session.results, limit=8000)
    assert r.loop.session.results[0]["reason"] == "cusp_off_tolerance" and not released(r)
    r.plan.approach = CuspPath(float(r.core.hooks.rear()[0]), -0.8, float(r.plan.approach.poses[-1, 0]), -1)
    assert arrived_again(r, 2) == ["cusp_off_tolerance", "approach_only_done"]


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


# --- the camera on the pallet as the forks come out ------------------------------------------------------------------
class Looks:
    """``real_recognition_feed.DeckLook``'s side of the tick, in every phase it is asked in."""

    def __init__(self, r, fails=False):
        self.r, self.fails, self.asked, self.on = r, fails, [], False
        self.seen_n = 5

    @property
    def seen(self):
        """As if the switch were on: what the way out is not to be driven by."""
        return (0.03, 0.1) if self.r.core.ms.phase == "withdraw" else None

    def step(self, now_ns, face, tip_x_m, odom, rear_x_m, odom_ns):
        self.asked.append((self.r.core.ms.phase, face, tip_x_m))
        self.on = True
        if self.fails and self.r.core.ms.phase == "withdraw":
            raise ValueError("x")
        return {"face": list(face), "tip_m": face[0] - tip_x_m, "side_m": 0.0, "gap_m": 0.04, "yaw_deg": 2.5}

    def end(self):
        was, self.on = self.on, False
        return {"reads": 1} if was else None


@pytest.mark.parametrize("fails", [False, True])
def test_the_pallet_put_down_is_looked_at_as_the_forks_come_out_and_nothing_waits_for_it(fails):
    """The first whole job on the truck (2026-12-28) put the pallet down 2-3 deg turned, by the next job's read: where the turn
    came from cannot be told without a read taken right after."""
    r = press_rig()
    look = r.loop.recognition.s.deck_look = Looks(r, fails=fails)
    looked, sights = r.loop._deck_look_tick, []  # noqa: SLF001
    r.loop._deck_look_tick = lambda *a: (looked(*a), sights.append((r.core.ms.phase, r.core.insert_sight)))  # noqa: SLF001
    put(r)
    pressed(r)
    assert arrived_again(r, 1) == ["approach_only_done"] and goes_in(r, 2) == "complete"
    out = [(face[0] - tip, face[2]) for phase, face, tip in look.asked if phase == "withdraw"]
    assert {p for p, *_ in look.asked} == {"insert", "withdraw"}
    assert out[0][0] < -0.15 < 0.0 < out[-1][0]  # from 18 cm in, the rig's depth, till the tips are out of it
    rows = [e for e in r.got if e.get("t") == "put_look"]
    if fails:
        assert rows and {e["why"] for e in rows} == {"failed:ValueError"}
        return
    assert len(rows) == len(out) and rows[-1]["yaw_deg"] == 2.5 and rows[-1]["by_map"][2] == pytest.approx(out[-1][1])
    assert [e["reads"] for e in r.got if e.get("t") == "put_look_end"] == [1]
    assert {x for phase, x in sights if phase == "withdraw"} == {None} and r.loop.real_status(r.now)["insert_camera"] is None


# --- the gear changes of a turn in a narrow aisle ----------------------------------------------------------------------
class TurnPath(CuspPath):
    """0 -> -0.7 -> -0.1 -> -0.7 -> ``to`` on the x axis: three gear changes."""

    def __init__(self, to):
        super().__init__(0.0, -0.7, to, -1)
        parts, directions = [np.array([0.0])], [np.array([-1])]
        for a, b in ((0.0, -0.7), (-0.7, -0.1), (-0.1, -0.7), (-0.7, to)):
            n = round(abs(b - a) / 0.02)
            parts.append(np.linspace(a, b, n + 1)[1:])
            directions.append(np.full(n, 1 if b > a else -1))
        xs = np.concatenate(parts)
        self.poses = np.column_stack((xs, np.zeros(len(xs)), np.zeros(len(xs))))
        self.directions, self.curvatures_inv_m = np.concatenate(directions), np.zeros(len(xs))
        self.length_m = float(np.abs(np.diff(xs)).sum())


def test_let_go_at_one_gear_change_the_way_to_the_next_one_is_not_stopped_by_the_first_ones_miss():
    """Aisle 2.50 m in the mock (seed 0): 0.0515 rad off at a gear change, let go; on the same tick the next leg was stopped for that
    miss as if it were its own, refused 0.6 s later, and all of the way, 37 legs and 245 s, was driven again."""
    ours = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)
    r = press_rig(**{k: ours[k] for k in ("real_cusp_release_rad", "real_cusp_release_phases")})
    r.plan.approach = TurnPath(float(r.plan.approach.poses[-1, 0]))
    put(r)
    pressed(r)

    def near():
        tracker = r.core.trackers.get("approach")
        return tracker is not None and int(tracker.leg_index) == 0 and tracker.leg_remaining_m() < 0.01

    run_until(r, near, limit=8000)
    x, y, yaw = r.odo.pose
    r.odo.pose = (x, y + M15[0], yaw + M15[1])
    run_until(r, lambda: released(r), limit=400)
    rows = r.core.state["cusp_releases"]
    assert arrived_again(r, 1) == ["approach_only_done"]
    assert [(q["leg"], q["decision"]) for q in rows] == [(0, "released")]


def corrected(r, monkeypatch, aside, blocked=False):
    """The pose corrected by ``aside`` once the next leg is let go, before its first command."""
    stood_short(r, monkeypatch)
    run_until(r, lambda: released(r), limit=8000)
    assert released(r)[0]["decision"] == "released"
    if blocked:
        r.core.obstacle["layer"].next_leg_blocked = lambda way, **k: "occupied"
    x, y, yaw = r.odo.pose
    r.odo.pose = (x, y + aside, yaw)
    return released(r)[0]


@pytest.mark.parametrize("aside", [0.003, 0.009, 0.018])
def test_a_pose_corrected_before_the_next_leg_starts_is_checked_from_there_and_goes_on(monkeypatch, aside):
    """The truck's run of 2026-12-28 23:10 (m1): 8.9 mm of correction in the second between the two ended the way."""
    r = press_rig()
    row = corrected(r, monkeypatch, aside)
    assert arrived_again(r, 1) == ["approach_only_done"]
    assert row["moved_m"] == pytest.approx(aside, abs=0.002) and row["checked_again"] == [None]


@pytest.mark.parametrize("aside, blocked, why", [(0.009, True, "obstacle:occupied"), (0.045, False, "errors")])
def test_a_next_leg_not_to_be_driven_from_the_corrected_pose_ends_the_way_as_before(monkeypatch, aside, blocked, why):
    r = press_rig()
    row = corrected(r, monkeypatch, aside, blocked)
    run_until(r, lambda: r.loop.session.results, limit=400)
    assert r.loop.session.results[0]["reason"] == "cusp_off_tolerance" and row["checked_again"] == [why]
