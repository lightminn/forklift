"""Transport plan PR-b 1 (docs/plans/2026-12-03-real-full-pipeline.md): with ``real_transport_core`` the withdraw is
made where the truck stopped and checked twice by the planning worker -- (1) before the lower, on the planning grid, and
(2) after the operator's ``settled`` confirmation, on a grid holding a scan taken after it. A blocked check is a warning
(``withdraw_plan_blocked`` before the lower, ``withdraw_blocked`` after it, cause ``unattributed``) and a retry on a
newer grid inside the grid wait's limit, then ``grid_wait_timeout:withdraw``. The pose the pallet was put down at
(``placed_pallet``) is what the return plans around."""

import math

import numpy as np
import pytest
from real_loop_rig import Rig
from test_real_loop_withdrawn_close import run_until

from forklift_core.mission.core import MissionCore

CORE = {"real_transport_core": True}


def ended(r):
    return r.core.commands.status in ("done", "failed", "cancelled", "recovery_required")


def withdraw_jobs(r):
    return [(k, payload) for k, (name, payload) in enumerate(r.jobs.submitted, 1) if name == "withdraw"]


def rig(**kw):
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE, **kw)
    r.start()
    r.submit()
    return r


def test_the_transport_end_checks_the_withdraw_from_the_stop_before_the_lower():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "lower")
    jobs = withdraw_jobs(r)
    assert len(jobs) == 1
    stop = np.asarray(r.core.hooks.rear(), dtype=float)
    start = jobs[0][1]["start"]
    assert np.allclose((start.x_m, start.y_m, start.yaw_rad), stop, atol=1e-9)
    assert r.core.state["withdraw_checks"][0]["stage"] == "before_lower"
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_without_the_option_no_withdraw_check_is_asked():
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    r.submit()
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert withdraw_jobs(r) == []


def test_a_blocked_withdraw_check_before_the_lower_warns_unattributed_and_ends_after_the_limit():
    r = rig()
    r.withdraw_blocked = lambda stage: True  # every check blocked
    run_until(r, lambda rec: withdraw_jobs(r))
    t0 = r.now
    run_until(r, lambda rec: ended(r))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 >= MissionCore.GRID_WAIT_S
    rows = [w for w in r.loop.warnings if w["kind"] == "withdraw_plan_blocked"]
    assert rows and rows[0]["cause"] == "unattributed"
    assert r.core.ms.phase == "transport"  # never lowered


def test_a_blocked_check_clearing_inside_the_limit_lowers_and_completes():
    r = rig()
    blocked = {"n": 2}

    def withdraw_blocked(stage):
        blocked["n"] -= 1
        return blocked["n"] >= 0
    r.withdraw_blocked = withdraw_blocked
    run_until(r, lambda rec: r.core.ms.phase == "lower")
    checks = [c for c in r.core.state["withdraw_checks"] if c["stage"] == "before_lower"]
    assert [c["ok"] for c in checks] == [False, False, True]  # every check recorded
    assert len([w for w in r.loop.warnings if w["kind"] == "withdraw_plan_blocked"]) == 1  # shown once a stage
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_after_settled_the_withdraw_is_checked_again_on_a_grid_newer_than_the_confirmation():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "withdraw")
    checks = r.core.state["withdraw_checks"]
    assert [c["stage"] for c in checks] == ["before_lower", "after_settled"]
    assert checks[1]["newer_than_s"] is not None


def leg_jobs(r, kind):
    return [payload for name, payload in r.jobs.submitted if name == "leg" and payload["kind"] == kind]


def test_check_one_carries_the_expected_pallet_outline_and_check_two_does_not():
    """PR-b 1 (1) (Codex PR-b round 4 P1): before the lower the worker also checks where the pallet will sit -- the
    stop composed with the carried pallet's pose; after it the pallet is down (its own returns are in the grid)."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "withdraw")
    (_, first), (_, second) = withdraw_jobs(r)[:2]
    start = first["start"]
    off = r.core.geometry.inserted_offset_m
    expected = (start.x_m + off * math.cos(start.yaw_rad), start.y_m + off * math.sin(start.yaw_rad), start.yaw_rad)
    assert np.allclose(first["pallet"]["pose"], expected, atol=1e-9)
    g = r.core.geometry
    assert (first["pallet"]["length_m"], first["pallet"]["width_m"]) == (g.pallet_depth_m, g.pallet_width_m)
    assert "pallet" not in second


def test_the_placed_pallet_is_where_the_truck_lowered_and_the_return_plans_around_it():
    """PR-b 1 (Codex PR-b round 4 P2-5): the return plans around the pallet where it was put down; the registered
    destination and the return scenario stay as they were (the destination registry is not the put-down's)."""
    r = rig()
    did = r.core.commands.mission.destination_id if r.core.commands.mission else "D-S10"
    registered = r.core.targets.destinations[did]
    scenario_before = r.core.slam.get("return_scenario")
    run_until(r, lambda rec: r.core.ms.phase == "withdraw")
    placed = r.core.state["placed_pallet"]
    rear = placed["rear"]
    off = r.core.geometry.inserted_offset_m
    assert np.allclose(placed["pose"], (rear[0] + off * math.cos(rear[2]), rear[1] + off * math.sin(rear[2]),
                                        rear[2]), atol=1e-9)
    run_until(r, lambda rec: leg_jobs(r, "return") or ended(r))
    dest = leg_jobs(r, "return")[0]["args"][0].destination
    assert np.allclose((dest.x_m, dest.y_m, dest.yaw_rad), placed["pose"], atol=1e-9)
    assert r.core.targets.destinations[did] == registered
    assert r.core.slam.get("return_scenario") is scenario_before


def put_down_then_correction(monkeypatch, correction):
    """The rig with the release after the put-down applying ``correction`` (a map <- odometry change)."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    orig_release = r.tracker.release

    def release(odom_from_base=None):
        if r.core.placed_pallet is None:
            return orig_release(odom_from_base)
        r.tracker.mode = "tracking"
        r.tracker.applied = (tuple(correction), 1)
        return float(np.hypot(correction[0], correction[1])), float(correction[2])
    monkeypatch.setattr(r.tracker, "release", release)
    r.start()
    r.submit()
    return r


def placed_now(r, correction):
    from forklift_core.localization.slam_pose import compose

    return compose(tuple(correction), tuple(r.core.state["placed_pallet"]["pose_odom"]))


def test_a_release_after_the_put_down_carries_the_placed_pallet_into_the_return_plan(monkeypatch):
    """PR-b 1: the return replan at the release plans around the pallet where it was put down, in the released
    correction's frame (kept in odometry with the correction it was put down under)."""
    corr = (0.03, 0.01, 0.0)
    r = put_down_then_correction(monkeypatch, corr)
    run_until(r, lambda rec: any(p.site == "release" for p in [r.core.pending] if p is not None) or leg_jobs(
        r, "return") or ended(r))
    dest = leg_jobs(r, "return")[0]["args"][0].destination
    assert np.allclose((dest.x_m, dest.y_m, dest.yaw_rad), placed_now(r, corr), atol=1e-9)


def test_a_small_release_after_the_put_down_still_carries_the_placed_pallet(monkeypatch):
    """Codex PR-b round 4 P2-4: a release of 2 cm or less asks no replan, but the return leg asked after it plans
    around the pallet in the new correction's frame, not the hold's."""
    corr = (0.015, 0.0, 0.0)
    r = put_down_then_correction(monkeypatch, corr)
    run_until(r, lambda rec: leg_jobs(r, "return") or ended(r))
    dest = leg_jobs(r, "return")[0]["args"][0].destination
    assert np.allclose((dest.x_m, dest.y_m, dest.yaw_rad), placed_now(r, corr), atol=1e-9)
    assert not np.allclose((dest.x_m, dest.y_m), r.core.state["placed_pallet"]["pose"][:2], atol=1e-3)


@pytest.mark.parametrize("corr, said", [((0.03, 0.01, 0.0), False), ((0.08, 0.0, 0.0), True), ((0.0, 0.0, 0.05), True)])
def test_a_large_correction_at_the_return_says_the_put_down_pallet_moved(monkeypatch, corr, said):
    """The correction the return starts with is the one the pallet's place keeps: far from the put-down's it is told."""
    r = put_down_then_correction(monkeypatch, corr)
    run_until(r, lambda rec: leg_jobs(r, "return") or ended(r))  # past the release; the rig's jobs answer no such leg
    r.core.transition("return_home", r.now * 1e-9)
    assert r.core.placed_pallet["left_under"] == pytest.approx(list(corr))
    told = [w for w in r.loop.warnings if w["kind"] == "put_down_moved"]
    assert bool(told) == said


def test_check_two_waits_for_a_grid_holding_a_scan_taken_after_the_confirmation():
    """PR-b 1 (2): a grid installed before the settled confirmation is not a new observation of the put-down pallet's
    surroundings -- the check is asked only once the grid holds a scan whose first beam is later."""
    box = {"fresh_after": None, "asked": []}

    def grid_ready(newer_than_s=None):
        if newer_than_s is None:
            return True
        box["asked"].append(newer_than_s)
        box["fresh_after"] = box["fresh_after"] or newer_than_s + 0.5  # the first scan after it: 0.5 s on
        return box["rig"].core.hooks.now_s() >= box["fresh_after"]
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE, grid_ready=grid_ready)
    box["rig"] = r
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.settled_at is not None)
    settled = r.core.settled_at
    n = len(withdraw_jobs(r))
    run_until(r, lambda rec: len(withdraw_jobs(r)) > n)
    assert r.core.hooks.now_s() >= settled + 0.5 - 1e-9
    assert box["asked"] and all(v == settled for v in box["asked"])
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_blocked_check_after_the_lower_warns_withdraw_blocked_and_ends_after_the_limit():
    r = rig()
    r.withdraw_blocked = lambda stage: stage == "after_settled"
    run_until(r, lambda rec: r.core.settled_at is not None)
    t0 = r.now
    run_until(r, lambda rec: ended(r))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 >= MissionCore.GRID_WAIT_S
    rows = [w for w in r.loop.warnings if w["kind"] == "withdraw_blocked"]
    assert rows and rows[0]["cause"] == "unattributed" and rows[0]["stage"] == "after_settled"


def test_a_retry_answered_past_the_limit_is_not_taken():
    """Codex PR-b round 4 P2-3: the limit counts from the first need through the retries to the adoption -- a retry's
    success answered past GRID_WAIT_S ends the mission as the wait would, it does not lower."""
    r = rig()
    calls = {"n": 0}

    def withdraw_blocked(stage):
        calls["n"] += 1
        if calls["n"] == 1:
            r.withdraw_hold_ticks = int((MissionCore.GRID_WAIT_S + 0.5) / 0.02)  # the retry answers late
            return True
        return False
    r.withdraw_blocked = withdraw_blocked
    run_until(r, lambda rec: ended(r))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert r.core.ms.phase == "transport"


def test_the_tick_check_two_is_asked_on_is_a_plan_wait():
    """Codex PR-b round 4 P2-2: the settled confirmation is taken in the tick's timers step, after the plan wait was
    judged -- the check it asks (waiting for a fresh grid) holds that very tick's output too."""
    box = {}

    def grid_ready(newer_than_s=None):
        return newer_than_s is None  # no grid newer than the confirmation yet
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE, grid_ready=grid_ready)
    r.start()
    r.submit()
    box["rec"] = run_until(r, lambda rec: r.core.settled_at is not None)
    rec = box["rec"]
    assert r.core.grid_need is not None and r.core.grid_need.site == "withdraw"
    assert rec.branch == "wait", rec  # the plan wait's frame (wheels 0), not an emergency (Codex round 5 P3)
    assert r.loop.book.frames[-1].speed_mps == 0.0


def test_check_one_is_checked_again_on_the_grid_of_the_adoption():
    """Codex PR-b round 5 P1: the worker passed check (1) on the grid it was asked on; a scan installed since then
    puts something where the pallet will be put down -- the answer is checked again on the grid of the adoption and
    the lower does not start."""
    from forklift_core.planning.geometry import Bounds, Rectangle
    from forklift_core.planning.grid_collision import rasterize

    r = rig()
    orig = r.core.hooks.grid_kwargs
    box = {"on": False}

    def grid_kwargs(*a, **k):
        out = dict(orig(*a, **k))
        if box["on"]:
            out["occupancy"] = box["grid"]
        return out
    r.core.hooks.grid_kwargs = grid_kwargs
    run_until(r, lambda rec: withdraw_jobs(r))
    pallet = withdraw_jobs(r)[0][1]["pallet"]
    x, y, yaw = pallet["pose"]
    under = Rectangle(x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw), 0.06, 0.06, yaw)
    box["grid"] = rasterize([under], Bounds(x - 5, x + 5, y - 5, y + 5), 0.02)
    box["on"] = True  # a scan installed after the submit
    run_until(r, lambda rec: ended(r) or r.core.ms.phase != "transport" or r.core.state.get("withdraw_checks"))
    assert r.core.ms.phase == "transport", r.core.ms.phase
    row = r.core.state["withdraw_checks"][0]
    assert row["ok"] is False and row["status"] == "pallet_outline_collision" and row["rechecked"]
    run_until(r, lambda rec: ended(r))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)


def test_the_recheck_and_the_first_drive_take_the_grid_as_it_looks_from_near():
    """Plan 2026-12-17-far-growth-replan (Codex round 2 P1): a wall grown for its range covers the put-down on the grid
    the core checks the answer on, its near cells do not -- lowered, pulled out and done, the first failure recorded."""
    from dataclasses import replace

    from forklift_core.planning.geometry import Bounds, Rectangle
    from forklift_core.planning.grid_collision import rasterize

    r = rig()
    orig = r.core.hooks.grid_kwargs
    box = {"on": False}

    def grid_kwargs(*a, **k):
        out = dict(orig(*a, **k))
        if box["on"]:
            out["occupancy"] = box["grid"]
        return out
    r.core.hooks.grid_kwargs = grid_kwargs
    run_until(r, lambda rec: withdraw_jobs(r))
    x, y, yaw = withdraw_jobs(r)[0][1]["pallet"]["pose"]
    under = Rectangle(x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw), 0.06, 0.06, yaw)
    grown = rasterize([under], Bounds(x - 5, x + 5, y - 5, y + 5), 0.02)
    box["grid"] = replace(grown, near=np.zeros_like(grown.occupied))
    box["on"] = True
    run_until(r, lambda rec: ended(r) or r.core.ms.phase != "transport")
    row = r.core.state["withdraw_checks"][0]
    assert row["ok"] and row["rechecked"] and row["near_growth"] == "pallet_outline_collision"
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_an_unanswered_check_ends_at_the_limit():
    """Codex PR-b round 5 P2-1: a check whose answer never comes is held to the same limit as a grid wait."""
    r = rig()
    r.withdraw_hold_ticks = 10 ** 9
    run_until(r, lambda rec: withdraw_jobs(r))
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int((MissionCore.GRID_WAIT_S + 2) / 0.02))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= MissionCore.GRID_WAIT_S + 0.1


def test_check_two_holds_when_the_truck_turned_against_the_put_down_pallet(monkeypatch):
    """Codex PR-b round 5 P1-2: after the put-down the truck's pose against the pallet is the forks' in its pockets --
    turned 0.10 rad since the put-down, a straight along the new heading would drag the forks; the check is blocked
    (withdraw_blocked, cause pose_changed) and the truck stays, never withdrawing on it."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    tick = r.core.hooks._base._tick
    orig = tick.slam_rear

    def slam_rear(t):
        rear = np.asarray(orig(t), dtype=float).copy()
        if r.core.settled_at is not None:
            rear[2] += 0.10
        return rear
    monkeypatch.setattr(tick, "slam_rear", slam_rear)
    r.start()
    r.submit()
    run_until(r, lambda rec: ended(r) or r.core.ms.phase == "withdraw")
    assert r.core.ms.phase != "withdraw"
    rows = [w for w in r.loop.warnings if w["kind"] == "withdraw_blocked"]
    assert rows and rows[0]["cause"] == "pose_changed"
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)


def shifted_after(r, monkeypatch, when, delta):
    """The control pose moved by ``delta`` (x along the heading, y left, yaw) while ``when()`` holds."""
    tick = r.core.hooks._base._tick
    orig = tick.slam_rear

    def slam_rear(t):
        rear = np.asarray(orig(t), dtype=float).copy()
        for cond, (fwd, left, turn) in zip(when, delta, strict=True):
            if cond():
                c, s = math.cos(rear[2]), math.sin(rear[2])
                rear += (fwd * c - left * s, fwd * s + left * c, turn)
        return rear
    monkeypatch.setattr(tick, "slam_rear", slam_rear)


def test_check_one_installs_the_withdraw_from_the_pose_of_the_adoption(monkeypatch):
    """Codex PR-b round 6 P1-1: the truck crept 1 cm (inside the plan drift) between the submit and the adoption --
    the straight installed and checked is the one from where it stands at the adoption, not from the submit."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    r.withdraw_hold_ticks = 3
    shifted_after(r, monkeypatch, [lambda: bool(withdraw_jobs(r))], [(0.01, 0.0, 0.0)])
    r.start()
    r.submit()
    run_until(r, lambda rec: ended(r) or r.core.ms.phase == "lower")
    submitted = withdraw_jobs(r)[0][1]["start"]
    installed = r.core.state["withdraw_from_stop"][0]["start"]
    now = np.asarray(r.core.hooks.rear(), dtype=float)
    assert np.allclose(installed, now, atol=1e-9)
    assert not np.allclose(installed[:2], (submitted.x_m, submitted.y_m), atol=5e-3)
    assert np.allclose(r.core.state["withdraw_checks"][0]["start"], now, atol=1e-9)


def test_check_two_judges_the_turn_at_the_adoption_not_at_the_submit(monkeypatch):
    """Codex PR-b round 6 P1-1: 0.012 rad turned before the check was asked, 0.012 more before its answer was taken
    (each inside the plan drift): 0.024 rad against the put-down pallet at the adoption -- pose_changed."""
    def grid_ready(newer_than_s=None):
        if newer_than_s is None:
            return True
        return box["rig"].core.hooks.now_s() >= newer_than_s + 0.3
    box = {}
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE, grid_ready=grid_ready)
    box["rig"] = r
    r.withdraw_hold_ticks = 3

    def after_submit():
        return any(c.get("stage") == "after_settled" for c in
                   [p.ctx for p in [r.core.pending] if p is not None and p.site == "withdraw"]) or bool(
            r.core.state.get("withdraw_checks", [])[1:])
    shifted_after(r, monkeypatch, [lambda: r.core.settled_at is not None, after_submit],
                  [(0.0, 0.0, 0.012), (0.0, 0.0, 0.012)])
    r.start()
    r.submit()
    run_until(r, lambda rec: ended(r) or r.core.ms.phase == "withdraw")
    assert r.core.ms.phase != "withdraw"
    rows = [w for w in r.loop.warnings if w["kind"] == "withdraw_blocked"]
    assert rows and rows[0]["cause"] == "pose_changed"
    assert abs(rows[0]["turn_rad"] - 0.024) < 1e-6


def test_the_lower_starts_in_the_tick_check_one_is_taken():
    """Codex PR-b round 6 P1-2: the grid check (1) was rechecked on is the one the lower starts on -- the lift moves in
    the adoption's own tick, no tick (and no grid install) between them."""
    r = rig()
    while not ended(r):
        phase, lift = r.core.ms.phase, float(r.core.ms.lift_command)
        r.tick()
        if phase == "transport" and r.core.ms.phase == "lower":
            assert float(r.core.ms.lift_command) != lift
            return
    raise AssertionError("never lowered")


def test_a_blocked_recheck_asks_again_on_a_grid_newer_than_the_recheck(monkeypatch):
    """Codex PR-b round 6 P2-1: the recheck blocked the answer on the adoption's grid -- the retry waits for a scan
    newer than the one that grid held, not the one the submit saw (it would be asked again on the same scan)."""
    from forklift_core.planning.geometry import Bounds, Rectangle
    from forklift_core.planning.grid_collision import rasterize

    r = rig()
    r.core.hooks.grid_newest_s = lambda: r.core.hooks.now_s() - 0.05
    orig = r.core.hooks.grid_kwargs
    box = {"on": False}

    def grid_kwargs(*a, **k):
        out = dict(orig(*a, **k))
        if box["on"]:
            out["occupancy"] = box["grid"]
        return out
    r.core.hooks.grid_kwargs = grid_kwargs
    r.withdraw_hold_ticks = 3
    run_until(r, lambda rec: withdraw_jobs(r))
    pallet = withdraw_jobs(r)[0][1]["pallet"]
    x, y, yaw = pallet["pose"]
    under = Rectangle(x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw), 0.06, 0.06, yaw)
    box["grid"] = rasterize([under], Bounds(x - 5, x + 5, y - 5, y + 5), 0.02)
    box["on"] = True
    run_until(r, lambda rec: ended(r) or len(r.core.state.get("withdraw_checks", [])) >= 1)
    row = r.core.state["withdraw_checks"][0]
    assert row["rechecked"] and row["recheck_grid_newest_s"] > row["grid_newest_s"]
    retry = r.core.grid_need.newer_than if r.core.grid_need is not None else r.core.pending.ctx["newer_than"]
    assert retry == row["recheck_grid_newest_s"]


def test_an_answer_kept_for_the_stand_confirmation_is_held_to_the_limit(monkeypatch):
    """Codex PR-b round 6 P2-2: an answer kept while the stop detector has not confirmed the stand is still inside
    the withdraw's wait -- the limit ends it there as well."""
    monkeypatch.setattr(MissionCore, "ASYNC_STAND_CONFIRM_S", 1e6)
    r = rig()
    orig = r.core._job_invalid

    def job_invalid(p, t, rear):
        return "moving" if p.site == "withdraw" else orig(p, t, rear)
    monkeypatch.setattr(r.core, "_job_invalid", job_invalid)
    run_until(r, lambda rec: withdraw_jobs(r))
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int((MissionCore.GRID_WAIT_S + 2) / 0.02))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= MissionCore.GRID_WAIT_S + 0.1


def test_check_two_judges_the_sideways_shift_at_the_fork_tips_too(monkeypatch):
    """Codex PR-b round 6 (note): 4 mm sideways and 0.015 rad turned are each inside their own threshold, but together
    they move the fork tips about 23 mm sideways in the pockets -- pose_changed, judged at the tips as well."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    shifted_after(r, monkeypatch, [lambda: r.core.settled_at is not None], [(0.0, 0.004, 0.015)])
    r.start()
    r.submit()
    run_until(r, lambda rec: ended(r) or r.core.ms.phase == "withdraw")
    assert r.core.ms.phase != "withdraw"
    rows = [w for w in r.loop.warnings if w["kind"] == "withdraw_blocked"]
    assert rows and rows[0]["cause"] == "pose_changed"
    tip = 0.004 + r.core.geometry.axle_to_fork_tip_m * math.sin(0.015)
    assert abs(rows[0]["tip_shift_m"] - tip) < 1e-6
