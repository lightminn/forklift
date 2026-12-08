"""Hardware-day item 7 (docs/plans/2026-12-08-real-assist-withdraw.md): after the put-down, a withdraw blocked on the
planning grid offers the operating console's [포크 빼기]. One press installs the straight back along the truck's heading,
the planned length less what is already out, without the grid's verdict; the put-down pallet's outline + 0.05 m is
exempt in the layer for that attempt only (fixed at the press); every other stop reason stays. The withdrawn answer
then goes on to return_home as before."""

import math

import numpy as np
import pytest
from real_loop_rig import PALLET, Rig
from test_real_loop_withdrawn_close import run_until

from forklift_core.mission.core import MissionCore

CORE = {"real_transport_core": True}


def ended(r):
    return r.core.commands.status in ("done", "failed", "cancelled", "recovery_required")


def blocked_rig(stage="after_settled", **kw):
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE, **kw)
    r.withdraw_blocked = lambda s: s == stage
    r.start()
    r.submit()
    return r


def offered(r):
    view = r.core.assist_view
    return view is not None and view["available"]


def t_of(r):
    return r.core.hooks.now_s()


def block(r, on=True):
    """An obstacle outside the exempt outline: the layer's limit zero (the stub layer keeps no snapshot to dump)."""
    obstacle = r.core.obstacle
    obstacle["dumps"] = 99
    obstacle.setdefault("dumped_phases", set()).update({"withdraw"})
    obstacle["layer"].limit = (lambda *a, **k: (0.0, "occupied")) if on else (lambda *a, **k: (math.inf, "ok"))


def press(r):
    return r.core.assist_withdraw(t_of(r), r.core.assist_view["offer"])


def test_a_real_block_after_the_put_down_offers_the_button_and_waits_past_the_grid_limit():
    r = blocked_rig()
    run_until(r, lambda rec: r.core.settled_at is not None)
    t0 = t_of(r)
    run_until(r, lambda rec: t_of(r) > t0 + MissionCore.GRID_WAIT_S + 2.0 or ended(r))
    assert not ended(r), r.core.commands.end_reason
    assert r.core.ms.phase == "lower" and offered(r)
    view = r.core.assist_view
    assert view["offer"] == 1 and view["remaining_m"] == pytest.approx(r.core.withdraw_length_m, abs=0.011)


def test_a_block_with_no_grid_collision_still_ends_at_the_limit():
    """1.2: only a planning-grid collision waits; a check blocked otherwise (here the straight leaves the bounds only)
    ends at the wait's limit as before, with no button."""
    from forklift_core.planning.pallet_mission import PlanResult

    r = blocked_rig(stage="none")

    def answer(pend):
        if pend.ctx["stage"] != "after_settled":
            return Rig.withdraw_answer(r, pend)
        return {"result": PlanResult(False, "straight_collision", np.empty((0, 3)), np.empty(0, dtype=np.int8),
                                     np.empty(0), 0.0, 0),
                "evidence": {"blocked_samples": 0, "samples": 2, "first_blocked": None, "first_blocked_m": None}}
    r.withdraw_answer = answer
    seen = []
    run_until(r, lambda rec: seen.append(offered(r)) or ended(r))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert not any(seen)


def test_a_block_before_the_lower_offers_no_button():
    r = blocked_rig(stage="before_lower")
    seen = []
    run_until(r, lambda rec: seen.append(offered(r)) or ended(r))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert not any(seen) and r.core.ms.phase == "transport"


def test_no_button_with_the_lift_off_the_floor_band_or_the_truck_moved_against_the_pallet():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    real_read = r.core._lift_read  # noqa: SLF001
    r.core._lift_read = lambda: (0.03, None, None, True, 0.03, 0.03)  # noqa: SLF001
    r.tick()
    assert not offered(r)
    r.core._lift_read = real_read  # noqa: SLF001
    r.tick()
    assert offered(r) and r.core.assist_view["offer"] == 2  # a new round once it holds again
    placed = r.core.placed_pallet
    rear = list(placed["rear"])
    placed["rear"] = [rear[0], rear[1] + 0.03, rear[2]]  # sideways against where it was put down
    r.tick()
    assert not offered(r)
    placed["rear"] = [rear[0] - 0.03, rear[1], rear[2]]  # pushed forward, towards the pallet
    r.tick()
    assert not offered(r)
    placed["rear"] = rear
    r.tick()
    assert offered(r)


def test_the_press_installs_the_straight_exempts_the_outline_and_runs_to_complete():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    length = r.core.withdraw_length_m
    assert press(r) is None
    assert r.core.ms.phase == "withdraw" and not offered(r)
    path = r.core.paths["withdraw"]
    rear = np.asarray(r.core.hooks.rear(), dtype=float)
    assert path.length_m == pytest.approx(length, abs=0.011)
    assert np.allclose(path.poses[0], rear, atol=1e-6) and set(path.directions.tolist()) == {-1}
    region = r.core.obstacle["layer"].exempt
    placed = r.core.placed_pallet["pose"]
    g = r.core.geometry
    # lead 2026-12-08 (나): the hull's sweep backing out, inside the put-down pallet's length
    assert region == pytest.approx(r.core.assist_sweep_region(
        tuple(rear), placed[:2], g.pallet_depth_m, g.unloaded_footprint, 0.0, r.core.ASSIST_CELL_M))
    rows = r.core.state["withdraw_assist"]
    assert len(rows) == 1 and rows[0]["remaining_m"] == pytest.approx(length, abs=0.011)
    run_until(r, lambda rec: r.core.ms.phase != "withdraw" or ended(r))
    assert r.core.obstacle["layer"].exempt is None  # released on leaving the withdraw, not moved with the truck
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert r.core.obstacle["layer"].exempt is None and r.core.assist_view is None


def test_the_region_stays_where_it_was_set_while_the_truck_backs():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    region = r.core.obstacle["layer"].exempt
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: abs(r.core.hooks.rear()[0] - x0) > 0.05 or ended(r))
    assert r.core.obstacle["layer"].exempt == region


def test_a_stale_or_doubled_press_is_refused():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    offer = r.core.assist_view["offer"]
    assert r.core.assist_withdraw(t_of(r), offer + 1) == "stale_offer"
    assert r.core.assist_withdraw(t_of(r), offer) is None
    assert r.core.assist_withdraw(t_of(r), offer) == "stale_offer"


def test_the_press_is_refused_when_another_exemption_holds_the_slot():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    r.core.obstacle["layer"].exempt = (0.0, 0.0, 1.0, 1.0, 0.0)
    assert press(r) == "exempt_busy"
    assert r.core.ms.phase == "lower"


def test_an_obstacle_stop_of_a_second_reoffers_and_the_second_press_takes_the_remaining_length():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    length = r.core.withdraw_length_m
    press(r)
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: abs(r.core.hooks.rear()[0] - x0) > 0.06 or ended(r))
    block(r)
    run_until(r, lambda rec: offered(r) or ended(r))
    assert not ended(r) and r.core.ms.phase == "withdraw"
    out = math.hypot(*(np.asarray(r.core.hooks.rear()[:2]) - np.asarray(r.core.placed_pallet["rear"][:2])))
    assert r.core.assist_view["remaining_m"] == pytest.approx(length - out, abs=0.01)
    assert press(r) is None  # taken at the next tick's start, the press tick's permission still zero
    r.tick()
    block(r, on=False)
    assert r.core.paths["withdraw"].length_m == pytest.approx(length - out, abs=0.011)
    assert len(r.core.state["withdraw_assist"]) == 2
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_an_obstacle_cleared_inside_the_second_goes_on_without_a_press():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    rows = r.core.state["withdraw_assist"]  # the mission's list (the end hands the record a fresh state)
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: abs(r.core.hooks.rear()[0] - x0) > 0.04 or ended(r))
    block(r)
    r.tick(20)  # 0.4 s
    block(r, on=False)
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert len(rows) == 1


def test_a_correction_change_drops_the_exemption_and_holds_until_pressed_again():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: abs(r.core.hooks.rear()[0] - x0) > 0.04 or ended(r))
    real_applied = r.core._applied_now  # noqa: SLF001
    r.core._applied_now = lambda: (0.01, 0.0, 0.0)  # noqa: SLF001
    r.tick()
    assert r.core.obstacle["layer"].exempt is None
    x1 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: offered(r) or ended(r))
    assert abs(r.core.hooks.rear()[0] - x1) < 0.02  # it stood (the stop's own run-out only)
    rear_at = tuple(float(v) for v in r.core.hooks.rear())
    assert press(r) is None and r.core.obstacle["layer"].exempt is not None  # a new rectangle, new correction
    po, g = r.core.placed_pallet["pose_odom"], r.core.geometry
    assert r.core.obstacle["layer"].exempt == pytest.approx(r.core.assist_sweep_region(
        rear_at, (po[0] + 0.01, po[1]), g.pallet_depth_m, g.unloaded_footprint, 0.0, r.core.ASSIST_CELL_M))
    r.core._applied_now = real_applied  # noqa: SLF001


def test_a_correction_change_drops_an_attempt_without_an_exemption_too():
    """Codex item 7 impl r4 P2-2: an attempt whose press found no cell to exempt still drops its path when the applied
    correction changes -- it does not back on along the old one."""
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    r.core._assist_region = lambda applied, rear: None  # noqa: SLF001 -- the hull front already out of the face
    assert press(r) is None and r.core.assist["region"] is None and r.core.obstacle["layer"].exempt is None
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: abs(r.core.hooks.rear()[0] - x0) > 0.04 or ended(r))
    real_applied = r.core._applied_now  # noqa: SLF001
    r.core._applied_now = lambda: (0.005, 0.0, 0.0)  # noqa: SLF001
    r.tick()
    g = r.core.withdraw_guard
    assert g is not None and g["stage"] == "assist" and g.get("closed") == "correction"
    x1 = r.core.hooks.rear()[0]
    r.tick(20)
    assert abs(r.core.hooks.rear()[0] - x1) < 0.02  # it stood (the stop's own run-out only)
    r.core._applied_now = real_applied  # noqa: SLF001


def test_a_press_with_the_forks_already_out_goes_to_the_withdrawn_question():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    block(r)
    run_until(r, lambda rec: offered(r) or ended(r))
    placed = r.core.placed_pallet
    rear = r.core.hooks.rear()
    yaw = placed["rear"][2]
    length = r.core.withdraw_length_m  # the truck stands L0 back from where it put the pallet down
    placed["rear"] = [rear[0] + length * math.cos(yaw), rear[1] + length * math.sin(yaw), yaw]
    r.tick()
    assert offered(r)
    transitions = len(r.core.state["transitions"])
    assert press(r) is None  # an obstacle stop's re-press: taken at the next tick's start (Codex item 7 impl r3 P2-3)
    r.tick(3)
    assert [tr["to"] for tr in r.core.state["transitions"][transitions:]] == ["settle"]
    assert r.core.obstacle["layer"].exempt is None


def test_the_tracking_limit_on_an_assisted_withdraw_is_a_warning():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    block(r)
    limit = r.core.tracking_limit(t_of(r))
    t0 = t_of(r)
    run_until(r, lambda rec: t_of(r) > t0 + limit + 1.0 or ended(r))
    assert not ended(r), r.core.commands.end_reason
    assert [w for w in r.loop.warnings if w["kind"] == "tracking_slow" and w.get("phase") == "withdraw"]



def console_rig():
    r = Rig(frames=True, real_requests=True, operator="confirm_all", full_transport=True, core_options=CORE)
    r.withdraw_blocked = lambda s: s == "after_settled"
    r.start()
    r.console_out.clear()
    pid = next(iter(r.core.targets.pallets))
    reply = ask(r, "pallet_register", pallet_id=pid, pose=list(PALLET))
    assert reply["t"] == "ack", reply
    r.tick(30)  # stands
    assert ask(r, "operator_start")["t"] == "ack"
    r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=reply["targets_revision"])
    return r


def ask(r, request_kind, /, **fields):
    rid = r.say(request_kind, **fields)
    r.tick()
    out, r.console_out[:] = list(r.console_out), []
    mine = [m for m in out if m.get("t") in ("ack", "reject") and m.get("request_id") == rid]
    assert mine, (request_kind, out)
    return mine[0]


def answering_until(r, cond, limit=20000):
    """The console answers every operator request ``confirm`` until ``cond``."""
    seen = set()
    for _ in range(limit):
        op = r.core.operator_open()
        if op is not None and op["serial"] not in seen:
            seen.add(op["serial"])
            ask(r, "operator_answer", kind=op["kind"], serial=op["serial"], verdict="confirm")
        else:
            r.tick()
        if cond():
            return
    raise AssertionError(f"not reached: {r.core.ms.phase} {r.core.commands.status} {r.core.commands.end_reason}")


def test_the_console_request_is_checked_against_the_mission_and_the_round_and_taken_at_the_next_tick():
    r = console_rig()
    answering_until(r, lambda: offered(r))
    shown = r.loop.real_status(r.now)["assist_withdraw"]
    assert shown["available"] and shown["offer"] == r.core.assist_view["offer"]
    mid = r.core.commands.mission_id
    assert ask(r, "assist_withdraw", mission_id="m-other", offer=shown["offer"])["reason"] == "stale_mission"
    assert ask(r, "assist_withdraw", mission_id=mid, offer=shown["offer"] + 1)["reason"] == "stale_offer"
    reply = ask(r, "assist_withdraw", mission_id=mid, offer=shown["offer"])
    assert reply["t"] == "ack", reply
    r.tick()
    assert r.core.ms.phase == "withdraw" and r.core.state["withdraw_assist"]
    assert not r.loop.real_status(r.now)["assist_withdraw"]["available"]
    again = ask(r, "assist_withdraw", mission_id=mid, offer=shown["offer"])
    assert again["t"] == "reject" and again["reason"] == "stale_offer"


def test_a_late_layer_result_with_the_lift_raised_sends_no_moving_reverse():
    """Plan 2 (loop): after the press the reverse waits for the layer; the lift raised meanwhile holds every moving
    frame (the lift band on each assisted frame)."""
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    r.core._lift_read = lambda: (0.03, None, None, True, 0.03, 0.03)  # noqa: SLF001
    x0 = r.core.hooks.rear()[0]
    r.tick(150)  # 3 s
    assert abs(r.core.hooks.rear()[0] - x0) < 0.005 and not ended(r)


def test_no_button_while_the_stand_is_not_measured():
    """Codex item 7 impl r1 P1: the button, the press and the first reverse need the measured stand."""
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    r.core.slam["stop_now"] = False
    r.core._assist_watch(t_of(r), 0.0, False)  # noqa: SLF001
    assert not offered(r) and r.core.assist_view["why"] == "not_standing"
    assert not offered(r)


def test_a_refused_press_comes_back_as_a_new_round():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    first = r.core.assist_view["offer"]
    r.core.obstacle["layer"].exempt = (0.0, 0.0, 1.0, 1.0, 0.0)
    assert press(r) == "exempt_busy"
    r.core.obstacle["layer"].exempt = None
    r.tick()
    assert offered(r) and r.core.assist_view["offer"] == first + 1


def test_the_pose_off_before_the_first_reverse_drops_the_attempt_and_the_button_returns_when_it_holds_again():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    placed = r.core.placed_pallet
    rear = list(placed["rear"])
    placed["rear"] = [rear[0], rear[1] + 0.03, rear[2]]
    r.tick()
    assert r.core.obstacle["layer"].exempt is None and r.core.withdraw_guard["closed"] == "pose_changed"
    placed["rear"] = rear
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: offered(r) or ended(r), limit=200)
    assert offered(r) and abs(r.core.hooks.rear()[0] - x0) < 0.005


def test_a_block_from_the_bounds_or_a_slot_prop_is_not_a_real_block():
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    core = r.core
    rear = core.hooks.rear()
    core._assist_block_seen(1.0, {"blocked_samples": 2}, rear, 50.0)  # noqa: SLF001 -- backs out of the site
    assert core.assist_block is None
    core._assist_block_seen(1.0, {"blocked_samples": 2}, rear, core.withdraw_length_m)  # noqa: SLF001
    assert core.assist_block is not None


def test_a_repress_whose_obstacle_cleared_that_tick_is_dropped_and_the_attempt_goes_on():
    """Codex item 7 impl r2 P2-2."""
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: abs(r.core.hooks.rear()[0] - x0) > 0.04 or ended(r))
    block(r)
    run_until(r, lambda rec: offered(r) or ended(r))
    path = r.core.paths["withdraw"]
    assert press(r) is None
    r.core.assist["permit_zero"] = False  # the press tick's permission came back positive
    block(r, on=False)
    r.tick()
    assert r.core.paths["withdraw"] is path and len(r.core.state["withdraw_assist"]) == 1
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_round_offered_under_another_correction_is_stale():
    """Codex item 7 impl r2 P2-1."""
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    offer = r.core.assist_view["offer"]
    r.core._applied_now = lambda: (0.01, 0.0, 0.0)  # noqa: SLF001
    assert r.core.assist_withdraw(t_of(r), offer) == "stale_offer"
    r.tick()
    assert not offered(r)  # the block was judged under the old correction


def test_a_console_repress_whose_obstacle_cleared_on_its_tick_is_judged_on_that_ticks_permission():
    """Codex item 7 impl r3 P2-1: the re-press tick still computes the permission (no plan wait for a deferred press),
    and the take reads that tick's permission -- the obstacle gone before the press keeps the attempt as it is."""
    r = console_rig()
    answering_until(r, lambda: offered(r))
    mid = r.core.commands.mission_id
    assert ask(r, "assist_withdraw", mission_id=mid, offer=r.core.assist_view["offer"])["t"] == "ack"
    x0 = r.core.hooks.rear()[0]
    answering_until(r, lambda: abs(r.core.hooks.rear()[0] - x0) > 0.04 or ended(r))
    block(r)
    answering_until(r, lambda: offered(r) or ended(r))
    path = r.core.paths["withdraw"]
    block(r, on=False)  # cleared before the press: the press tick's permission is no longer zero
    assert ask(r, "assist_withdraw", mission_id=mid, offer=r.core.assist_view["offer"])["t"] == "ack"
    r.tick()
    assert r.core.paths["withdraw"] is path and len(r.core.state["withdraw_assist"]) == 1
    assert r.core.state["withdraw_assist_released"][-1]["why"] == "repress_dropped:permit_restored"


def test_a_correction_change_between_a_repress_and_its_take_drops_the_repress():
    """Codex item 7 impl r3 P2-2: the correction change is handled before a re-press waiting for the next tick."""
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    press(r)
    x0 = r.core.hooks.rear()[0]
    run_until(r, lambda rec: abs(r.core.hooks.rear()[0] - x0) > 0.04 or ended(r))
    block(r)
    run_until(r, lambda rec: offered(r) or ended(r))
    assert press(r) is None
    r.core._applied_now = lambda: (0.005, 0.0, 0.0)  # noqa: SLF001
    r.tick()
    assert len(r.core.state["withdraw_assist"]) == 1 and r.core.obstacle["layer"].exempt is None
    assert r.core.state["withdraw_assist_released"][-1]["why"] == "repress_dropped:correction"


def test_a_block_judged_under_a_correction_does_not_come_back_with_it():
    """Codex item 7 impl r3 P2-2: A -> B -> A with no new grid -- the old block of A no longer offers the button."""
    r = blocked_rig()
    run_until(r, lambda rec: offered(r))
    assert r.core.ms.phase == "lower"
    real_applied = r.core._applied_now  # noqa: SLF001
    a_ = real_applied()
    r.withdraw_blocked = lambda s: False  # no new block is judged (a re-check would be free)
    r.core._applied_now = lambda: (0.01, 0.0, 0.0)  # noqa: SLF001
    r.tick()
    assert not offered(r)
    r.core._applied_now = lambda: a_  # noqa: SLF001
    r.tick()
    assert not offered(r) and r.core.assist_block is None
    r.core._applied_now = real_applied  # noqa: SLF001


def test_the_status_shows_the_occupied_cells_the_presss_exemption_cleared():
    """Lead 2026-12-08: the most OCCUPIED cells the current press's exemption cleared, on the status (shown only); a
    row for another region does not count."""
    r = console_rig()
    answering_until(r, lambda: offered(r))
    shown = r.loop.real_status(r.now)["assist_withdraw"]
    assert shown["cleared_occupied"] == 0
    assert ask(r, "assist_withdraw", mission_id=r.core.commands.mission_id, offer=shown["offer"])["t"] == "ack"
    r.tick()
    region = [float(v) for v in r.core.assist["region"]]
    rows = [{"t": "exempt_cells", "region": region, "cells": 40, "occupied": 6},
            {"t": "exempt_cells", "region": region, "cells": 38, "occupied": 3},
            {"t": "exempt_cells", "region": [0.0, 0.0, 1.0, 1.0, 0.0], "cells": 9, "occupied": 9}]
    from types import SimpleNamespace

    r.loop.real_layer = SimpleNamespace(take_sparse_events=lambda: [],  # the rig has no real layer: its events only
                                        take_exempt_events=lambda: [rows.pop(0)] if rows else [])
    for _ in range(3):
        r.loop.scan_sparse_warnings(1.0)
    assert r.loop.real_status(r.now)["assist_withdraw"]["cleared_occupied"] == 6
