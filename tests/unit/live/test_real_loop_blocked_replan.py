"""8.1 follow-up (docs/plans/2026-12-07-real-blocked-replan.md): on the real transport core a transport or return_home
whose output the obstacle permission holds at zero for an occupied cell for 1 s (accumulated per tracker and leg
direction) asks a plan from the measured pose to the stage's final goal (a blocked need, ``real_blocked_replans`` per
mission). A different path is installed; the same path, no path, the grid wait's limit and three adoption drops close
the need without ending the mission, and the next opens after 5 s and a fresh 1 s of hold. With the budget spent the
loop warns ``obstacle_replans_spent`` once and goes on asking further apart; the budget is one stand's. Inside the final goal hold (and
on the delivery straight's C1 cap) an occupied hold is warned ``obstacle_at_goal`` and asks nothing."""

import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest
from real_loop_rig import Path_, Rig
from test_real_loop_stop_replan import ENDED, no_path, run_until

from forklift_core.mcu_link.messages import Drive
from forklift_core.mission.core import MissionCore
from forklift_core.planning.path_compare import same_path

ON = {"real_transport_core": True, "real_stop_replans": 2, "real_blocked_replans": 5,
      "cusp_heading_pending_phases": ("transport", "return_home"), "cusp_heading_pending_rad": 0.08,
      "real_cusp_release_rad": 0.070, "real_cusp_release_phases": ("return_home",)}


def other_path(pend):
    """A path from the asking pose that differs from the current one (its end 3 cm further: the lengths differ by more
    than 2 cm)."""
    return Path_(float(pend.rear[0]), -0.03, -1)


def blocked_return(options=None, where=lambda x: x < 0.9, phase="return_home", live_legs=None):
    """The full transport on the fake truck; in ``phase`` the layer answers ``occupied`` where ``where(x)`` holds of the
    asking pose, while ``block['on']`` and no blocked replan has been installed."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options={**ON, **(options or {})})
    r.events = []
    r.loop.events = r.events.append
    if live_legs is not None:
        r.live_legs = live_legs
    r.start()
    r.submit()
    block = {"on": True, "where": where, "why": "occupied"}
    run_until(r, lambda rec: r.core.ms.phase == phase)
    obstacle = r.core.obstacle
    obstacle["dumps"] = 99  # the fake layer has no snapshot to dump
    obstacle.setdefault("dumped_phases", set()).update({"transport", "return_home"})

    def limit(*a, **k):
        installed = any(row.get("status") == "success" for row in r.core.state.get("blocked_replans", []))
        if (block["on"] and not installed and r.core.ms.phase == phase
                and block["where"](float(k["current_pose"][0]))):
            return 0.0, block["why"]
        return math.inf, "ok"
    obstacle["layer"].limit = limit
    return r, block


def warnings(r, kind):
    return [e for e in r.events if e.get("t") == "warning" and e.get("kind") == kind]


def rows(r):
    return r.core.state.get("blocked_replans", [])


def now(r):
    return r.loop._t(r.now)  # noqa: SLF001


def first_hold(r):
    rec = run_until(r, lambda rec: rec.reason == "hold:occupied")
    return now(r)


def drives_since(r, k):
    return [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)]


def test_an_occupied_return_is_replanned_after_one_second_and_completes():
    r, _ = blocked_return()
    r.stop_answers = [other_path]
    t0 = first_hold(r)
    k = len(r.transport.sent)
    old = r.core.trackers["return_home"]
    run_until(r, lambda rec: rows(r))
    assert 1.0 - 0.03 <= rows(r)[0]["time_s"] - t0 <= 1.2
    run_until(r, lambda rec: r.core.trackers["return_home"] is not old or r.core.commands.status in ENDED)
    assert r.core.commands.status == "running"
    held = drives_since(r, k)
    assert held and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in held)  # wheels 0 to the new path
    row = rows(r)[0]
    assert row["status"] == "success" and row["phase"] == "return_home" and row["count"] == 1
    assert r.core.blocked_replans_used == 1 and r.core.stop_replans_used == 0
    assert r.core.state.get("stop_replans", []) == []
    asked = warnings(r, "obstacle_replan")
    assert [w["stage"] for w in asked] == ["asked", "answered"] and asked[1]["installed"] is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    result = r.loop.session.results[-1]
    assert [x["status"] for x in result["blocked_replans"]] == ["success"]


def test_a_blocked_need_never_opens_beside_a_live_leg_ask():
    """Codex impl r1 P2-1: the first return leg answered no path, its retry and the blocked need fell on one tick; the
    need's close then took the live leg's wait and grid anchor and the mission was cancelled. The need opened in the
    permission makes its tick a plan wait (no live leg asked beside it), and a close leaves another plan's wait."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    fails = {"n": 2}

    def leg(rear):
        if fails["n"] > 0:
            fails["n"] -= 1
            return no_path(None)
        return Path_(float(rear[0]), 0.0, -1)
    r.live_legs = {"return_home": leg}
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "return_home")
    obstacle = r.core.obstacle
    obstacle["dumps"] = 99
    obstacle.setdefault("dumped_phases", set()).update({"return_home"})
    obstacle["layer"].limit = lambda *a, **k: ((0.0, "occupied") if r.core.ms.phase == "return_home"
                                               else (math.inf, "ok"))
    core, both = r.core, 0
    for _ in range(2500):
        r.tick()
        live_ = ((core.grid_need is not None and core.grid_need.site == "live_leg")
                 or (core.pending is not None and core.pending.site == "live_leg"))
        both += core.stop_need is not None and live_
        assert core.commands.status not in ENDED, core.commands.end_reason
    assert both == 0 and rows(r)


def test_without_a_budget_the_hold_asks_nothing():
    r, _ = blocked_return({"real_blocked_replans": 0})
    t0 = first_hold(r)
    run_until(r, lambda rec: now(r) - t0 > 4.0)
    assert rows(r) == [] and r.core.stop_need is None and not warnings(r, "obstacle_replan")
    assert r.core.commands.status == "running"


def test_held_time_accumulates_across_single_released_ticks():
    """A hold that one control tick in twelve releases (a moving DRIVE goes out and the stop detector loses its stand)
    still opens the need on its accumulated second (Codex plan r2 P2-1, impl r1 P2-4: released per tick, the motion
    and the lost stand checked)."""
    r, block = blocked_return()
    r.stop_answers = [other_path]
    t0 = first_hold(r)
    k = len(r.transport.sent)
    lost_stand = 0
    for i in range(1, 400):
        block["on"] = i % 12 != 0
        r.tick()
        lost_stand += not r.core.slam["stop_now"]
        if rows(r):
            break
    block["on"] = True
    assert rows(r) and rows(r)[0]["time_s"] - t0 >= 1.0 - 0.03
    moving = [m for m in drives_since(r, k) if m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0]
    assert moving and lost_stand > 0  # the released ticks moved the truck and broke the stand


def test_a_hold_that_lifts_for_two_seconds_starts_again():
    r, block = blocked_return(where=lambda x: x < 0.9)
    t0 = first_hold(r)
    run_until(r, lambda rec: now(r) - t0 >= 0.8)
    block["on"] = False
    t1 = now(r)
    run_until(r, lambda rec: now(r) - t1 >= 2.1)
    assert rows(r) == []
    block["on"] = True
    t2 = first_hold(r)
    run_until(r, lambda rec: now(r) - t2 >= 0.6)
    assert rows(r) == []  # 0.8 s + 0.6 s across the release: not one second of the new hold
    run_until(r, lambda rec: rows(r) or now(r) - t2 > 2.0)
    assert rows(r) and rows(r)[0]["time_s"] - t2 >= 1.0 - 0.03


def test_the_same_path_closes_the_need_and_the_next_opens_after_five_seconds():
    """The worker's default answer is the straight from the measured pose to the stage's end: the path the truck is on.
    Nothing installed, the need, its job and its wait closed, the mission running; the next need 5 s later."""
    r, _ = blocked_return()
    first_hold(r)
    old = r.core.trackers["return_home"]
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked")
    t_close = now(r)
    assert rows(r)[0]["status"] == "same_path" and r.core.trackers["return_home"] is old
    assert r.core.stop_need is None and r.core.pending is None and r.core.grid_need is None
    assert not r.core._wait_open()  # noqa: SLF001 -- the work clock runs again
    assert r.core.blocked_replans_used == 1 and r.core.commands.status == "running"
    run_until(r, lambda rec: len(rows(r)) == 2 or now(r) - t_close > 8.0)
    # 5 s, then a fresh second of hold counted from there (Codex impl r1 P2-3)
    gap = rows(r)[1]["time_s"] - t_close if len(rows(r)) == 2 else None
    assert gap is not None and gap >= MissionCore.BLOCKED_RETRY_S + MissionCore.BLOCKED_REPLAN_S - 0.03, gap


def test_no_path_closes_the_need_without_ending_the_mission():
    r, _ = blocked_return()
    r.stop_answers = [no_path]
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked")
    assert rows(r)[0]["status"] == "no_path" and r.core.commands.status == "running"
    assert len(r.stop_asked) == 1  # no retry on a newer grid, no clearance-0 retry
    assert r.jobs.submitted[-1][1]["retry_on"] == ()


NO_ROOM = {"start": [0.5, 0.0, 0.0], "limit_m": 1.2, "step_m": 0.01, "pad_m": 0.03, "advice_m": None, "last_m": None,
           "length_m": 0.0, "status": "unmet:no_advice",
           "blocked_by": {"kind": "behind", "at_m": 0.35, "cells_xy": [[2.825, 0.975], [2.875, 0.975]]}}


def no_room(pend):
    """The planner's answer where no distance back frees the truck (PlanResult, pallet_mission._backed_off)."""
    return dataclasses.replace(no_path(pend), status="invalid_start", start_backoff=dict(NO_ROOM))


def test_a_failed_backoff_is_recorded_and_told_with_the_cell_in_the_way():
    """Lead 2026-12-17: the row keeps the failed plan's backoff record, and the answer and the spent budget both tell the
    distance looked over and the cell."""
    r, _ = blocked_return({"real_blocked_backoff_m": 1.20})
    r.stop_answers = [no_room] * 5
    first_hold(r)
    run_until(r, lambda rec: warnings(r, "obstacle_replans_spent") or now(r) > 200.0, limit=40000)
    assert all(x["status"] == "invalid_start" and x["start_backoff"] == NO_ROOM for x in rows(r)[:5]) and len(rows(r)) == 6
    answered = [w for w in warnings(r, "obstacle_replan") if w["stage"] == "answered"]
    for w in (answered[0], warnings(r, "obstacle_replans_spent")[0]):
        assert (w["backoff_status"], w["backoff_limit_m"], w["backoff_need_m"]) == ("unmet:no_advice", 1.2, None)
        assert (w["backoff_blocked"], w["backoff_blocked_at_m"], w["cell_xy"]) == ("behind", 0.35, [2.825, 0.975])
    assert r.core.commands.status == "running"


@pytest.mark.parametrize("states, cell", [(["free", "occupied"], [2.0, 1.0]), ("not_comparable", None),
                                          (["free", "free"], None), (None, None)])
def test_a_cell_that_stopped_the_truck_is_named_only_where_the_plans_grid_holds_it_too(states, cell):
    row = {"status": "no_path", "cells": {"cells_xy": [[1.0, 1.0], [2.0, 1.0]]},
           "submits": [] if states is None else [{"states": states}]}
    assert MissionCore._blocked_why(row).get("cell_xy") == cell  # noqa: SLF001


def test_the_search_home_is_told_from_the_distance_it_was_tried_at():
    back = {**NO_ROOM, "status": "unmet:search_no_path", "advice_m": 0.59, "last_m": 1.2}
    back.pop("blocked_by")
    said = MissionCore._blocked_why({"status": "no_path", "start_backoff": back})  # noqa: SLF001
    assert said["backoff_tried_m"] == pytest.approx(0.62) and said["backoff_need_m"] == 0.59


def test_the_spent_budget_tells_only_its_own_stand():
    """Codex 2026-12-17: the budget is the mission's -- spent in the transport, its reason is not the return's."""
    core = SimpleNamespace(BLOCKED_RESET_M=MissionCore.BLOCKED_RESET_M)
    rows_ = [{"status": "no_path", "phase": "transport", "rear": [1.0, 0.0, 0.0]}]
    for phase, x, same in (("transport", 1.05, True), ("return_home", 1.0, False), ("transport", 1.3, False)):
        assert MissionCore._same_stand(core, rows_, {"phase": phase, "pose": [x, 0.0, 0.0]}) is same  # noqa: SLF001


def test_with_the_budget_spent_it_is_warned_once_and_asked_on_further_apart():
    """docs/plans/2026-12-25-return-in-narrow.md 2: five tries at one stand, then after 10 s, 20 s, 30 s and every 30 s;
    a way found then is driven."""
    r, _ = blocked_return()
    r.stop_answers = [no_path] * 8 + [other_path]
    first_hold(r)
    run_until(r, lambda rec: len(rows(r)) == 9 or now(r) > 400.0, limit=40000)
    gaps = [b["time_s"] - a["closed_s"] for a, b in zip(rows(r), rows(r)[1:])]
    assert gaps == pytest.approx([6.0] * 4 + [11.0, 21.0, 31.0, 31.0], abs=0.2)  # a fresh second of hold each
    spent = warnings(r, "obstacle_replans_spent")
    assert len(spent) == 1 and spent[0]["phase"] == "return_home" and spent[0]["last_status"] == "no_path"
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert [x["status"] for x in r.loop.session.results[-1]["blocked_replans"]] == ["no_path"] * 8 + ["success"]
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_truck_that_has_gone_on_is_not_held_to_the_last_stands_pause():
    """Codex 2026-12-25: seven ways looked for at one stand, then the truck goes on and is blocked again: the next is
    asked after a second there, not after the first stand's half minute."""
    r, block = blocked_return()
    r.stop_answers = [no_path] * 7 + [other_path]
    r.core._blocked_odom = lambda rear: (float(rear[0]), float(rear[1]))  # noqa: SLF001 -- the rig's odometry stays at 0
    first_hold(r)
    run_until(r, lambda rec: len(rows(r)) == 7 and rows(r)[-1]["status"] != "asked", limit=40000)
    x0 = rows(r)[-1]["rear"][0]
    block["where"] = lambda x: x < x0 - 0.35  # over 0.30 m on, and still outside the last half metre (the goal's own hold)
    run_until(r, lambda rec: rec.reason != "hold:occupied")
    run_until(r, lambda rec: rec.reason == "hold:occupied")
    t0 = now(r)
    run_until(r, lambda rec: len(rows(r)) == 8)
    assert rows(r)[7]["time_s"] - t0 <= 1.2 and r.core.blocked_replans_used <= 1


def test_a_try_that_ran_out_of_its_time_is_followed_by_one_longer_a_stand():
    """The search at the permission's clearance took up to 6 s on a laptop: over the ten seconds on the truck's computer."""
    r, _ = blocked_return()
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: len(rows(r)) == 3 and rows(r)[-1]["status"] != "asked", limit=40000)
    took = [x["closed_s"] - x["time_s"] for x in rows(r)]
    assert [x["status"] for x in rows(r)] == ["timeout"] * 3 and r.core.commands.status == "running"
    assert took == pytest.approx([MissionCore.GRID_WAIT_S, MissionCore.STOP_LONG_S, MissionCore.GRID_WAIT_S], abs=0.2)


def test_in_a_narrow_aisle_every_try_after_one_out_of_time_is_the_longer_one(monkeypatch):
    """HIL 2.35 m aisle, 2026-12-31: a way there takes some 13 s to find; the same 4.5 s were searched every 35 s for 12 minutes."""
    r, _ = blocked_return()
    monkeypatch.setattr(r.core, "_narrow_aisle", lambda: True)
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: len(rows(r)) == 3 and rows(r)[-1]["status"] != "asked", limit=40000)
    took = [x["closed_s"] - x["time_s"] for x in rows(r)]
    assert took == pytest.approx([MissionCore.GRID_WAIT_S, MissionCore.STOP_LONG_S, MissionCore.STOP_LONG_S], abs=0.2)


def test_in_a_narrow_aisle_an_answer_out_of_time_by_another_name_is_followed_by_a_longer_one(monkeypatch):
    """Codex 2026-12-31: ``invalid_goal`` of the first straight, the shorter one's search cut off: ``late`` beside it."""
    r, _ = blocked_return()
    monkeypatch.setattr(r.core, "_narrow_aisle", lambda: True)
    r.stop_answers, r.answer_extras = [no_path] * 3, [{"late": True}, {}, {}]
    first_hold(r)
    run_until(r, lambda rec: len(rows(r)) == 3 and rows(r)[-1]["status"] != "asked", limit=40000)
    assert ["second_try_s" in x for x in rows(r)] == [False, True, False]


@pytest.mark.parametrize("moved, used", [(0.25, 3), (0.35, 0)])
def test_the_tries_are_counted_anew_once_the_truck_has_gone_on(moved, used):
    core = SimpleNamespace(_blocked_from=(1.0, 0.0), blocked_replans_used=3, _blocked_stands=0,
                           BLOCKED_PROGRESS_M=MissionCore.BLOCKED_PROGRESS_M,
                           _blocked_odom=lambda rear: (float(rear[0]), float(rear[1])))
    MissionCore._blocked_count_moved(core, (1.0 - moved, 0.0, 0.0))  # noqa: SLF001
    assert core.blocked_replans_used == used and core._blocked_stands == (used == 0)  # noqa: SLF001


def test_the_grid_wait_limit_closes_a_blocked_need_without_ending():
    r, _ = blocked_return()
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: rows(r))
    t_open = rows(r)[0]["time_s"]
    run_until(r, lambda rec: rows(r)[0]["status"] != "asked" or r.core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "timeout" and r.core.commands.status == "running"
    assert MissionCore.GRID_WAIT_S <= now(r) - t_open <= MissionCore.GRID_WAIT_S + 0.1
    assert r.core.pending is None and not r.core._wait_open()  # noqa: SLF001


@pytest.mark.parametrize("why", ["drift", "moving", "slam_mode"])
def test_three_adoption_drops_close_it_without_the_stop_drop_count(monkeypatch, why):
    r, _ = blocked_return()
    core = r.core
    orig = core._job_invalid  # noqa: SLF001
    monkeypatch.setattr(core, "_job_invalid", lambda p, t, rear: why if p.site == "stop_replan" else orig(p, t, rear))
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked" or core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "dropped" and core.commands.status == "running"
    assert rows(r)[0]["drops"] == 3
    assert core.state.get("async_plan_drops", {}).get("stop_replan", 0) == 0


def test_a_correction_drop_is_asked_again_inside_the_need_uncharged(monkeypatch):
    r, _ = blocked_return()
    core = r.core
    r.stop_answers = [other_path] * 3
    orig = core._job_invalid  # noqa: SLF001
    left = {"n": 2}

    def invalid(p, t, rear):
        if p.site == "stop_replan" and left["n"] > 0:
            left["n"] -= 1
            return "correction"
        return orig(p, t, rear)
    monkeypatch.setattr(core, "_job_invalid", invalid)
    first_hold(r)
    old = core.trackers["return_home"]
    run_until(r, lambda rec: core.trackers["return_home"] is not old or core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "success" and core.blocked_replans_used == 1
    assert len(r.stop_asked) == 3 and len(rows(r)) == 1


def test_repeated_correction_drops_end_only_in_the_needs_timeout(monkeypatch):
    r, _ = blocked_return()
    core = r.core
    orig = core._job_invalid  # noqa: SLF001
    monkeypatch.setattr(core, "_job_invalid",
                        lambda p, t, rear: "correction" if p.site == "stop_replan" else orig(p, t, rear))
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked" or core.commands.status in ENDED)
    assert rows(r)[0]["status"] == "timeout" and core.commands.status == "running"
    assert core.blocked_replans_used == 1


def test_no_blocked_need_while_the_slam_tracker_holds_or_a_monitor_stop_holds():
    r, _ = blocked_return()
    core = r.core
    first_hold(r)
    assert core._blocked_refusal() is None  # noqa: SLF001
    core.slam["tracker"].mode = "holding"
    assert core._blocked_refusal() == "slam_hold"  # noqa: SLF001
    core.slam["tracker"].mode = "tracking"
    core.slam["pending_release"] = {"x": 1}
    assert core._blocked_refusal() == "slam_hold"  # noqa: SLF001
    core.slam["pending_release"] = None
    mon = core.hooks.cusp_monitor()
    mon.stop = {"reason": "stalled"}
    assert core._blocked_refusal() == "cusp_stop"  # noqa: SLF001
    mon.stop = None


def test_a_blocked_need_never_releases_the_slam_hold():
    r, _ = blocked_return()
    core = r.core
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: rows(r))
    core.slam["tracker"].mode = "holding"
    run_until(r, lambda rec: rows(r)[0]["status"] != "asked" or core.commands.status in ENDED)
    assert not any(h.get("reason") == "stop_replan" for h in core.slam["holds"])
    assert rows(r)[0]["status"] == "timeout"


def test_a_held_stop_takes_over_an_open_blocked_need():
    r, _ = blocked_return()
    core = r.core
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: core.stop_need is not None)
    assert core.stop_need["kind"] == "blocked"
    assert core.stop_replan(now(r), "stalled", {"leg": 0}) is True
    assert rows(r)[0]["status"] == "superseded" and core.stop_need["kind"] == "stop"
    assert core.state["stop_replans"][0]["status"] == "asked"


def test_a_stop_need_keeps_its_retries():
    """The stop replan's own submit is unchanged: its no-path answers are retried on a newer grid and at clearance 0."""
    from test_real_loop_stop_replan import transport_cusp
    r = transport_cusp()
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    assert r.jobs.submitted[-1][1]["retry_on"] == ("invalid_start", "no_path")
    assert r.core.stop_need["kind"] == "stop"


def test_an_occupied_hold_inside_the_final_goal_hold_is_warned_and_asks_nothing():
    r, _ = blocked_return(where=lambda x: x < 0.3)
    first_hold(r)
    assert r.core.slam["tracker"].mode == "holding"  # the last half metre: the goal's SLAM hold
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 4.0)
    at_goal = warnings(r, "obstacle_at_goal")
    assert len(at_goal) == 1 and at_goal[0]["phase"] == "return_home"
    assert rows(r) == [] and r.core.stop_need is None and r.core.commands.status == "running"


def test_a_zero_c1_cap_on_the_delivery_straight_is_warned_at_the_goal():
    """The transport's delivery straight: the permission does not act, the loop's C1 cap holds the truck at zero for
    the occupied cell (Codex plan r3 P2) -- warned once, no plan asked."""
    r, _ = blocked_return(phase="transport", where=lambda x: True)
    assert not r.core.permission_acting()[0]
    t0 = now(r)
    run_until(r, lambda rec: now(r) - t0 > 3.0)
    at_goal = warnings(r, "obstacle_at_goal")
    assert len(at_goal) == 1 and at_goal[0]["phase"] == "transport"
    assert rows(r) == [] and r.core.stop_need is None


def test_same_path_rules():
    cur = SimpleNamespace(poses=np.column_stack((np.linspace(2.0, 0.0, 101), np.zeros(101), np.zeros(101))))
    rest = SimpleNamespace(poses=np.column_stack((np.linspace(1.0, 0.0, 37), np.zeros(37), np.zeros(37))))
    assert same_path(rest, cur, 1.0)
    shifted = SimpleNamespace(poses=rest.poses + np.array([0.0, 0.02, 0.0]))
    assert not same_path(shifted, cur, 1.0)
    longer = SimpleNamespace(poses=np.column_stack((np.linspace(1.0, -0.03, 37), np.zeros(37), np.zeros(37))))
    assert not same_path(longer, cur, 1.0)
    turned = SimpleNamespace(poses=rest.poses + np.array([0.0, 0.0, 0.03]))
    assert not same_path(turned, cur, 1.0)


def test_the_isaac_rule_holds_where_a_window_would_not():
    """Codex impl r2 P2-2: the whole rule (in the worker) -- a there-and-back path and a densely sampled straight are
    the path the truck is on."""
    def line(*xs, step=0.05):
        pts = [np.linspace(a, b, max(int(abs(b - a) / step) + 1, 2)) for a, b in zip(xs[:-1], xs[1:])]
        x = np.concatenate([p if i == 0 else p[1:] for i, p in enumerate(pts)])
        return SimpleNamespace(poses=np.column_stack((x, np.zeros(len(x)), np.zeros(len(x)))))
    assert same_path(line(0, 2, 0.7, 3), line(0, 2.3, 1, 3), 5.6)
    dense = line(0, 1.5, step=0.0015)
    assert same_path(dense, dense, 1.5)


def test_the_blocked_job_carries_the_current_path_and_the_worker_judges_it():
    from forklift_core.planning.path_compare import same_as_answer
    r, _ = blocked_return()
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    payload = r.jobs.submitted[-1][1]
    cur = r.core.trackers["return_home"]
    assert payload["same_as"]["remaining_m"] == pytest.approx(cur.remaining_to_goal_m(), abs=0.02)
    ok = Path_(1.0, 0.0, -1)
    assert same_as_answer(ok, {"poses": ok.poses, "remaining_m": 1.0}) == {"same_path": True}
    assert same_as_answer(no_path(None), payload["same_as"]) == {}
    assert same_as_answer(ok, None) == {}


def test_a_stop_jobs_payload_is_unchanged():
    from test_real_loop_stop_replan import transport_cusp
    r = transport_cusp()
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    assert "same_as" not in r.jobs.submitted[-1][1]


def test_an_installed_blocked_path_is_not_replaced_by_a_first_live_leg_still_to_come(monkeypatch):
    """Codex impl r2 P2-1: the first return leg answered no path; the blocked replan's path is taken -- the live leg
    is not asked again over it (it replaced the path, then failed the mission at its fifth no-path)."""
    fails, after, box = {"n": 1}, [], {}

    def leg(rear):
        state = box["r"].core.state
        if any(x["status"] == "success" for x in state.get("blocked_replans", [])):
            after.append(float(rear[0]))  # asked over the installed blocked path
        if fails["n"] > 0:
            fails["n"] -= 1
            return no_path(None)
        return no_path(None) if state.get("blocked_replans") else Path_(float(rear[0]), 0.0, -1)
    orig_init = Rig.__init__

    def init(self, *a, **k):
        orig_init(self, *a, **k)
        box["r"] = self
    monkeypatch.setattr(Rig, "__init__", init)  # the leg reads the rig being built
    r, _ = blocked_return(live_legs={"return_home": leg}, where=lambda x: True)
    r.stop_answers = [other_path]
    first_hold(r)
    run_until(r, lambda rec: any(x["status"] == "success" for x in rows(r)) or r.core.commands.status in ENDED)
    assert fails["n"] == 0  # the first live leg had answered no path
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert after == []


def test_the_goal_warning_keeps_its_own_second_inside_the_retry_time():
    """Codex impl r2 P2-3: a need closed (no path), the truck goes on and stops on an occupied cell inside the goal's
    hold within the 5 s -- warned one second after that hold, not after the retry time."""
    r, block = blocked_return(where=lambda x: x < 0.7)
    r.stop_answers = [no_path]
    first_hold(r)
    run_until(r, lambda rec: rows(r) and rows(r)[0]["status"] != "asked")
    t_close = now(r)
    block["where"] = lambda x: x < 0.45
    t_hold = first_hold(r)
    assert r.core.slam["tracker"].mode == "holding"
    assert t_hold - t_close < MissionCore.BLOCKED_RETRY_S - 1.2  # the hold starts well inside the retry time
    run_until(r, lambda rec: warnings(r, "obstacle_at_goal") or now(r) - t_hold > 3.0)
    at_goal = warnings(r, "obstacle_at_goal")
    assert at_goal and 1.0 - 0.03 <= at_goal[0]["time_s"] - t_hold <= MissionCore.BLOCKED_REPLAN_S + 0.1


def test_the_goal_warning_does_not_inherit_a_hold_counted_outside_the_goal():
    """Codex impl r3 P2: 0.8 s held just outside the goal's hold, released, a few centimetres on and held inside it --
    the goal's second is its own."""
    r, block = blocked_return(where=lambda x: x < 0.58)
    t0 = first_hold(r)
    assert r.core.slam["tracker"].mode == "tracking"
    run_until(r, lambda rec: now(r) - t0 >= 0.8)
    assert rows(r) == []
    block["where"] = lambda x: x < 0.5
    run_until(r, lambda rec: r.core.slam["tracker"].mode == "holding")
    t_hold = first_hold(r)
    run_until(r, lambda rec: warnings(r, "obstacle_at_goal") or now(r) - t_hold > 3.0)
    at_goal = warnings(r, "obstacle_at_goal")
    assert at_goal and at_goal[0]["time_s"] - t_hold >= 1.0 - 0.03


def test_the_plan_worker_adds_the_same_path_answer_only_when_asked(monkeypatch):
    from forklift_core.planning import pallet_mission as pm
    from forklift_core.planning import plan_worker
    path = Path_(1.0, 0.0, -1)
    monkeypatch.setattr(pm, "plan_return_leg", lambda *a, **k: path)
    job = {"kind": "return", "args": (), "kwargs": {}, "retry_on": (), "tight_args": (), "tight_kwargs": {}}
    assert "same_path" not in plan_worker._run("leg", job)  # noqa: SLF001 -- every other leg's answer as before
    same = plan_worker._run("leg", {**job, "same_as": {"poses": path.poses, "remaining_m": 1.0}})  # noqa: SLF001
    assert same["same_path"] is True
    other = plan_worker._run("leg", {**job, "same_as": {"poses": path.poses + [0.0, 0.03, 0.0], "remaining_m": 1.0}})  # noqa: SLF001,E501
    assert other["same_path"] is False


def asked_payload(r):
    r.stop_hold_ticks = 10 ** 9
    first_hold(r)
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    return r.jobs.submitted[-1][1]


def test_a_blocked_return_asks_the_contact_checked_start_backoff():
    """docs/plans/2026-12-11-real-blocked-escape.md D2/D3: an invalid start of the blocked return backs straight off up to
    real_blocked_backoff_m, the straight checked for contact only; the tight retry stays off."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    payload = asked_payload(r)
    kw = payload["kwargs"]
    assert kw["return_start_backoff_m"] == 0.60 and kw["backoff_straight_clearance_m"] == 0.0
    assert isinstance(kw["backoff_slot_props"], list)
    assert payload["retry_on"] == ()


@pytest.mark.parametrize("options", [{}, {"real_blocked_backoff_m": 0.0}])
def test_no_backoff_without_the_option(options):
    r, _ = blocked_return(options)
    kw = asked_payload(r)["kwargs"]
    assert "backoff_straight_clearance_m" not in kw and "return_start_backoff_m" not in kw


def test_the_operating_options_carry_the_blocked_backoff():
    from forklift_core.live import real_run
    assert real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)["real_blocked_backoff_m"] == 1.20


def backoff_stand(r, *, stage=True, backoffs=5, q=-0.23):
    """docs/plans/2026-12-11-real-blocked-escape.md section 8 (HIL 28135): the blocked return stands on the old path's
    steering (-0.23 rad) and every installed path starts with a backoff prefix (a straight reverse); the layer answers
    ``occupied`` for a reverse whose arc the held steering swings into the cell (|kappa| over 0.2) and ``ok`` for a
    straight one. ``stage`` False takes the stage away at each install (the loop as before it)."""
    def answer(pend):
        p = other_path(pend)
        p.start_backoff = {"status": "prefix", "length_m": 0.30}
        return p
    r.stop_answers = [answer] * backoffs
    first_hold(r)
    # the old path's steering, held by every hold frame from here: the stand's axis watch started on it (a fake MCU's
    # steering set in mid-hold would be a move the watch latches on)
    r.mcu.q = q
    if r.loop._axis is not None:  # noqa: SLF001
        r.loop._axis["q0"] = q  # noqa: SLF001
        r.loop._stand.update(q0=q, at=q, aim=q)  # noqa: SLF001
    block = {"stand": None}

    def limit(*a, **k):
        installed = any(row.get("status") == "success" for row in rows(r))
        if r.core.ms.phase != "return_home":
            return math.inf, "ok"
        if not installed:
            return 0.0, "occupied"
        if k.get("direction") == -1 and abs(float(k["curvature_inv_m"])) > 0.2:
            return 0.0, "occupied"
        return math.inf, "ok"
    r.core.obstacle["layer"].limit = limit
    if not stage:
        r.loop._backoff_steer = lambda *a, **k: (setattr(r.core, "backoff_steer", None), None)[1]  # noqa: SLF001
    return block


def test_an_installed_backoff_prefix_stands_steers_with_the_wheels_at_zero_then_drives():
    """Section 8: after the install the truck stands (wait frames until the standstill is confirmed), steers to the
    prefix's straight with zero-wheel DRIVEs (no permission asked, so no hold frame on the old steering), and the
    permission then allows the reverse at the steering the wheels hold -- the prefix drives and the return completes."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    backoff_stand(r)
    k = len(r.transport.sent)
    frames = run_stage(r)
    statuses = [w["status"] for w in warnings(r, "backoff_steer")]
    assert statuses[-1] == "steered" and statuses.index("hand_over") < statuses.index("steer"), statuses
    assert [m for m in frames if m.steering_rad > -0.23 + 1e-6]
    assert frames and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in frames)
    assert abs(r.mcu.q) <= r.loop.kin.presteer_threshold_rad
    x0 = float(r.loop.odom_pose[0])
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    # the first install drove: no second blocked need
    assert [x["status"] for x in r.loop.session.results[-1]["blocked_replans"]] == ["success"]
    moving = [m for m in drives_since(r, k) if m.left_wheel_rad_s < 0.0 and m.right_wheel_rad_s < 0.0]
    assert moving, "the prefix never drove"
    assert float(r.loop.odom_pose[0]) < x0 - 0.1


def test_without_the_stage_the_installed_prefix_never_starts():
    """The control (the loop before section 8, HIL 28135): the hold frames keep -0.23 rad, the reverse arc stays
    occupied and every install is followed by another blocked need until the budget is spent."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    backoff_stand(r, stage=False)
    k = len(r.transport.sent)
    run_until(r, lambda rec: warnings(r, "obstacle_replans_spent") or r.core.commands.status in ENDED)
    assert r.core.commands.status == "running"
    assert not [m for m in drives_since(r, k) if m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0]
    assert abs(r.mcu.q + 0.23) < 1e-6


def test_the_stage_ends_after_its_time_and_the_loop_goes_on_as_before(monkeypatch):
    """Section 8: a standstill never confirmed (the encoders never read still) -- the stage waits on wait frames, notes
    ``timeout`` after BACKOFF_STEER_MAX_S of work time and ends after the hand-over's grace; nothing moved meanwhile."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    backoff_stand(r, backoffs=1)
    monkeypatch.setattr(type(r.loop), "play_standing", lambda self: False)
    k = len(r.transport.sent)
    run_until(r, lambda rec: r.core.backoff_steer is not None)
    run_until(r, lambda rec: r.core.backoff_steer is None or r.core.commands.status in ENDED)
    statuses = [w["status"] for w in warnings(r, "backoff_steer")]
    assert statuses == ["stop_wait", "timeout"], statuses
    assert r.core.backoff_steer is None
    assert not [m for m in drives_since(r, k) if m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0]
    assert abs(r.mcu.q + 0.23) < 1e-6  # the steering held where it stood


def until_installed(r):
    run_until(r, lambda rec: any(row.get("status") == "success" for row in rows(r))
              or r.core.commands.status in ENDED)
    assert r.core.backoff_steer is not None


def run_stage(r):
    """Ticks until the stage ends; the DRIVEs written by its own ticks (the ending tick drives as before, so its frames
    are not the stage's)."""
    frames = []
    for _ in range(2000):
        k = len(r.transport.sent)
        r.tick()
        ws = warnings(r, "backoff_steer")
        if (ws and ws[-1]["status"] in ("steered", "timeout")) or r.core.commands.status in ENDED:
            return frames
        frames += drives_since(r, k)
    raise AssertionError("the stage did not end")


@pytest.mark.parametrize("case", ["slew", "lift", "drift"])
def test_the_standing_steer_moves_neither_wheels_nor_lift_and_hands_the_axis_watch_over(case):
    """Codex r4 (P1, P2): a wheel slew still carried in ``command_speed`` is cut to zero, the lift is held at its
    measurement (not the mission's target), and a steering that drifted inside the wait's tolerance does not trip the
    axis watch: a zero-wheel DRIVE at the held steering ends the watch before the steering turns."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    backoff_stand(r)
    if case == "lift":
        r.mcu.lift = r.mcu.lift_target = 0.02  # the forks 2 cm up, the mission's target still 0
        r.loop._axis["h0"] = 0.02  # noqa: SLF001 -- the stand's watch on that height (as q0 in backoff_stand)
    until_installed(r)
    if case == "slew":
        r.core.state["command_speed"] = -0.06
    if case == "drift":
        r.mcu.q = -0.226  # 4 mrad inside the watch's 20 mrad
    frames = run_stage(r)
    statuses = [w["status"] for w in warnings(r, "backoff_steer")]
    assert r.core.commands.status == "running", r.core.commands.end_reason
    assert statuses[-1] == "steered" and statuses.index("hand_over") < statuses.index("steer"), statuses
    assert frames and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in frames)
    if case == "lift":
        assert all(abs(m.lift_m - 0.02) < 1e-3 for m in frames), [m.lift_m for m in frames]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_with_the_play_contact_unknown_the_stage_does_not_end_on_the_motor_angle():
    """Codex r4 P2: the play compensation on with the contact side unknown -- the motor at the target is not the wheel
    there; the stage ends only once every angle the wheel may hold is within the tolerance."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    backoff_stand(r)
    until_installed(r)
    play = SimpleNamespace(active=True, contact_known=False,
                           wheel_range=lambda m: (float(m) - 0.04, float(m) + 0.03))
    r.loop.kin = SimpleNamespace(**{n: getattr(r.loop.kin, n) for n in ("cfg", "presteer_threshold_rad")}, play=play)
    r.loop._measured_steering = lambda: 0.0  # noqa: SLF001 -- the motor at the prefix's straight
    r.loop._axis = None  # noqa: SLF001 -- the wait's axis watch already handed over
    assert r.loop._backoff_steer(r.loop._t(r.now), -0.05, False) is not None  # noqa: SLF001
    assert r.core.backoff_steer is not None
    play.contact_known = True
    play.wheel_range = lambda m: (float(m), float(m))
    r.loop._backoff_steer(r.loop._t(r.now), -0.05, False)  # noqa: SLF001
    assert r.core.backoff_steer is None and warnings(r, "backoff_steer")[-1]["status"] == "steered"


def test_an_aligned_stand_hands_the_axis_watch_over_before_it_drives():
    """Codex r5 P2: the held steering already within the tolerance of the prefix's -- the stage still ends the wait's
    axis watch on a zero-wheel DRIVE at that steering before the first moving DRIVE (else the turn to the prefix's angle
    in that DRIVE was a move the watch latched on)."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    backoff_stand(r, q=-0.01)
    until_installed(r)
    frames = run_stage(r)
    statuses = [w["status"] for w in warnings(r, "backoff_steer")]
    assert statuses[-2:] == ["hand_over", "steered"], statuses
    assert frames and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in frames)
    assert all(abs(m.steering_rad + 0.01) < 1e-6 for m in frames)  # the hand-over keeps the held steering
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_past_the_time_limit_the_axis_watch_is_still_handed_over_before_a_normal_drive(monkeypatch):
    """Codex r6 P2: the standstill unconfirmed until past BACKOFF_STEER_MAX_S (the wait's axis watch on all along) --
    the stage ends ``timeout`` without steering, yet the first frame after it is the hand-over's zero-wheel DRIVE at the
    held steering, not a normal DRIVE that moves the steering under the watch."""
    r, _ = blocked_return({"real_blocked_backoff_m": 0.60})
    backoff_stand(r, backoffs=5)
    until_installed(r)
    standing = {"on": False}
    real_standing = type(r.loop).play_standing
    monkeypatch.setattr(type(r.loop), "play_standing", lambda self: standing["on"] and real_standing(self))
    since = r.core.backoff_steer["since_s"]
    run_until(r, lambda rec: r.loop._t(r.now) - since > r.core.BACKOFF_STEER_MAX_S + 0.5)  # noqa: SLF001
    assert r.core.backoff_steer is not None  # timed out, still waiting for the hand-over
    assert r.loop._axis is not None  # noqa: SLF001
    standing["on"] = True
    k = len(r.transport.sent)
    run_until(r, lambda rec: r.core.backoff_steer is None or r.core.commands.status in ENDED)
    statuses = [w["status"] for w in warnings(r, "backoff_steer")]
    assert statuses[:3] == ["stop_wait", "timeout", "hand_over"], statuses
    first = drives_since(r, k)
    assert first and first[0].left_wheel_rad_s == 0.0 == first[0].right_wheel_rad_s
    assert abs(first[0].steering_rad + 0.23) < 1e-6
    for _ in range(300):  # the loop as before from here (the rig's later answers are the same path): no axis latch
        r.tick()
    assert r.core.commands.status == "running", r.core.commands.end_reason


# --- docs/plans/2026-12-25-confirmed-way.md 2: before cells not seen empty, and the short moves -----------------------
def test_unseen_ground_ahead_is_replanned_and_told_as_an_occupied_cell_is():
    r, block = blocked_return()
    block["why"] = "unknown"
    r.stop_answers = [no_room, other_path]
    run_until(r, lambda rec: rows(r) and r.core.pending is not None)
    assert rows(r)[0]["why"] == "unknown" and "cells" not in rows(r)[0]
    ask = r.jobs.submitted[-1][1]["short"]
    assert ask["held"] == (-1, 0) and ask["first"] is False and ask["tried"] == [] and ask["until"] > 0.0
    run_until(r, lambda rec: r.core.blocked_wait(now(r)) is not None)
    told = r.core.blocked_wait(now(r))
    assert told["why"] == "unknown" and told["limit_s"] is None
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [x["status"] for x in r.loop.session.results[-1]["blocked_replans"]] == ["invalid_start", "success"]


def test_a_covered_lidars_stand_is_waited_out_not_replanned():
    r, block = blocked_return()
    block["why"] = "unknown"
    r.core.obstacle["layer"].shut_hold = lambda way: [[0.0, 0.3]]
    run_until(r, lambda rec: rec.reason == "hold:unknown")
    for _ in range(200):
        r.tick()
    assert r.core.covered_stands and not rows(r) and r.core.blocked_wait(now(r)) is None


def test_an_occupied_stand_asks_for_a_short_move_the_second_time_and_never_the_same_again():
    r, _ = blocked_return()
    r.stop_answers = [no_room, no_room, no_room, no_room, no_room]
    asked = []
    for n in range(1, 5):
        run_until(r, lambda rec: len(rows(r)) == n and rows(r)[-1]["status"] not in ("asked",))
        asked.append(r.jobs.submitted[-1][1].get("short"))
        if n == 2:
            r.core._shorts_made.append(("return_home", tuple(rows(r)[-1]["odom"]), (1, 0, 0.4)))  # noqa: SLF001
            r.core._shorts_made.append(("return_home", (9.0, 9.0), (1, 1, 0.4)))  # noqa: SLF001 -- another place
    assert asked[0] is None and asked[1]["tried"] == [] and asked[2]["tried"] == [[1, 0, 0.4]]
    assert [a["first"] for a in asked[1:]] == [True, True, False]


def test_a_short_move_installed_is_recorded_told_and_steered_for_standing():
    r, block = blocked_return()
    block["why"] = "unknown"

    def short(pend):
        from forklift_core.planning import pallet_mission as pm
        from forklift_core.planning.hybrid_astar import PlanResult

        x = float(pend.rear[0])
        there, home = np.linspace(x, x + 0.4, 11), np.linspace(x + 0.4, -0.03, 40)

        def line(xs, gear):
            poses = np.column_stack((xs, np.zeros((len(xs), 2))))
            return PlanResult(True, "success", poses, np.full(len(xs), gear, np.int8), np.zeros(len(xs)), abs(xs[-1] - xs[0]), 1)
        return pm._join_prefix(line(there, 1), line(home, -1),
                               {"status": "prefix", "length_m": 0.4, "short_move": [1, 0, 0.4]}, "start_backoff")
    r.stop_answers = [short]
    r.answer_extras = [{"same_path": False, "short_move": [1, 0, 0.4]}]
    until_installed(r)
    k = len(r.transport.sent)
    assert rows(r)[0]["short_move"] == [1, 0, 0.4]
    assert r.core._shorts_made == [("return_home", tuple(rows(r)[0]["odom"]), (1, 0, 0.4))]  # noqa: SLF001
    assert warnings(r, "obstacle_replan")[-1]["short_move"] == [1, 0, 0.4]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    moved = [np.sign(m.left_wheel_rad_s) for m in drives_since(r, k) if m.left_wheel_rad_s]
    assert moved[0] == 1 and moved[-1] == -1 and (np.diff(moved) != 0).sum() == 1  # forward, then all the way back


def test_a_way_home_round_something_in_it_may_still_end_beside_a_wall(monkeypatch):
    """Home beside a wall, its way blocked on the way: asked for without that, home itself was refused and the truck stood (Codex, 2026-12-30)."""
    r, _ = blocked_return()
    r.stop_answers, asked = [other_path], []
    orig = r.core._request
    monkeypatch.setattr(r.core, "_request", lambda site, name, payload, *a, **k: asked.append((site, payload)) or orig(site, name, payload, *a, **k))
    first_hold(r)
    run_until(r, lambda rec: any(site == "stop_replan" for site, _ in asked))
    payload = next(p for site, p in asked if site == "stop_replan")
    assert payload["kind"] == "return" and payload["begins"] is True and payload["home_s"] > 0.0


def test_the_drive_permission_asks_the_same_beside_a_way_that_ends_nearer(monkeypatch):
    """Only the search for the way goes nearer to the wall: what the permission is asked with on it is what it was before."""
    r, block = blocked_return()
    r.stop_answers, asked = [other_path], {False: [], True: []}
    monkeypatch.setattr(r, "_extra", lambda: {"ends_near": True})
    layer, first = r.core.obstacle["layer"], r.core.obstacle["layer"].limit

    def limit(*a, **k):
        if r.core.ms.phase == "return_home":
            asked[bool(rows(r)) and rows(r)[0].get("status") == "success"].append(
                (len(a), {q: v for q, v in k.items() if isinstance(v, (bool, str, type(None))) or "clear" in q or "margin" in q}, sorted(k)))
        return first(*a, **k)
    layer.limit = limit
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.end_reason == "complete" and asked[False] and asked[True]
    assert asked[True][0] == asked[False][0]


def test_a_way_home_that_ran_out_of_its_time_is_given_twice_as_long_the_next_time(monkeypatch):
    """A blocked asking closes with its answer, whatever ended it: ten seconds each time never found a way that takes eleven (Codex)."""
    r, _ = blocked_return()
    asked, orig = [], r.core._request
    monkeypatch.setattr(r.core, "_request", lambda site, name, payload, *a, **k: asked.append((site, payload)) or orig(site, name, payload, *a, **k))
    monkeypatch.setattr(r, "_extra", lambda: {"home_late": True})
    r.stop_answers = [no_path, no_path, other_path]
    run_until(r, lambda rec: sum(site == "stop_replan" for site, _ in asked) >= 3 or r.core.commands.status in ENDED)
    given = [p["home_s"] for site, p in asked if site == "stop_replan"]
    assert given[0] < 10.0 and given[1:] == [20.0, 40.0], given
