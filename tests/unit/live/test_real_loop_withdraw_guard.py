"""Transport plan PR-b 1 (Codex PR-b round 7): a withdraw check taken is held until the first DRIVE that moves its
stage is written -- check (1) until the first lowering DRIVE, check (2) until the first reverse DRIVE. Each tick before
that the same check runs again on the grid and pose of that tick (a send deferred past the adoption tick, a scan
installed since, a pose that drifted while the wait held); a failed one holds the stage at a wait frame and warns, to
the limit of the wait it belongs to. A plan answer dropped as ``moving`` (the stop detector never confirmed the
stand) keeps the first need's limit and the floor of the scans it waited for."""

from dataclasses import replace
import math

import numpy as np
from real_loop_rig import Rig
from test_real_loop_withdraw_check import CORE, ended, rig, shifted_after, withdraw_jobs
from test_real_loop_withdrawn_close import run_until

from forklift_core.mission.core import MissionCore

TICK = 0.02


def frames(r):
    seen = []
    r.loop.events = seen.append
    return seen


def drives(seen):
    return [e for e in seen if e.get("t") == "frame_queued" and e.get("purpose") == "drive"]


def defer(r, monkeypatch, when):
    """The send of the ticks ``when(count)`` is true for is a wait frame (as a readiness wait would make it)."""
    orig = r.loop._wait_reason_now
    box = {"n": 0}

    def wait_reason_now(now_ns, out):
        why = orig(now_ns, out)
        if when(box):
            return "test_defer"
        return why
    monkeypatch.setattr(r.loop, "_wait_reason_now", wait_reason_now)
    return box


def outline_grid(r):
    from forklift_core.planning.geometry import Bounds, Rectangle
    from forklift_core.planning.grid_collision import rasterize

    orig = r.core.hooks.grid_kwargs
    box = {"on": False, "grid": None}

    def grid_kwargs(*a, **k):
        out = dict(orig(*a, **k))
        if box["on"]:
            out["occupancy"] = box["grid"]
        return out
    r.core.hooks.grid_kwargs = grid_kwargs

    def place():
        x, y, yaw = withdraw_jobs(r)[0][1]["pallet"]["pose"]
        under = Rectangle(x + 0.25 * math.cos(yaw), y + 0.25 * math.sin(yaw), 0.06, 0.06, yaw)
        box["grid"] = rasterize([under], Bounds(x - 5, x + 5, y - 5, y + 5), 0.02)
    box["place"] = place
    return box


def lower_deferred_then_occupied(monkeypatch):
    r = rig()
    seen = frames(r)
    grid = outline_grid(r)

    def when(box):
        if r.core.ms.phase == "lower" and box["n"] == 0:
            box["n"] = 1
            grid["place"]()
            grid["on"] = True  # a scan installed after the adoption, before the lowering DRIVE goes out
            return True
        return False
    defer(r, monkeypatch, when)
    run_until(r, lambda rec: r.core.ms.phase == "transport" and withdraw_jobs(r))
    carry = float(r.core.ms.lift_command)
    del seen[:]  # the frames from here: the approach's (forks low) are not the lower's
    return r, seen, grid, carry


def test_a_lower_deferred_past_the_adoption_tick_is_checked_again_before_the_lift_moves(monkeypatch):
    """Codex PR-b round 7 P1-1: check (1) taken, the adoption tick's DRIVE deferred; the next tick a scan puts
    something where the pallet will go -- no lowering DRIVE goes out on it, the stage holds and warns, then ends."""
    r, seen, grid, carry = lower_deferred_then_occupied(monkeypatch)
    run_until(r, lambda rec: ended(r), limit=int((MissionCore.GRID_WAIT_S + 3) / TICK))
    lowered = [e for e in drives(seen) if e["lift_m"] < carry - 1e-6]
    assert lowered == [], lowered[:2]
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    rows = [w for w in r.loop.warnings if w["kind"] == "withdraw_plan_blocked"]
    assert rows and rows[-1]["status"] == "pallet_outline_collision" and rows[-1]["guard"]


def test_a_held_lower_goes_on_when_the_place_clears_inside_the_limit(monkeypatch):
    r, seen, grid, carry = lower_deferred_then_occupied(monkeypatch)
    run_until(r, lambda rec: any(w["kind"] == "withdraw_plan_blocked" for w in r.loop.warnings))
    held_at = r.now
    for _ in range(50):
        r.tick()
    assert not [e for e in drives(seen) if e["lift_m"] < carry - 1e-6]
    grid["on"] = False  # the place clears
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    first = [e for e in drives(seen) if e["lift_m"] < carry - 1e-6][0]
    assert first["decided_ns"] > held_at
    assert r.core.withdraw_guard is None


def drift_after_check_two(monkeypatch, yaw_per_tick, ticks=30):
    """Check (2) taken, then the first reverse DRIVE deferred ``ticks`` ticks while the pose input turns
    ``yaw_per_tick`` each tick (odometry noise under a standing truck)."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    seen = frames(r)
    box = {"n": 0}

    def when(b):
        if r.core.ms.phase == "withdraw" and b["n"] < ticks:
            b["n"] += 1
            box["n"] = b["n"]
            return True
        return False
    tick = r.core.hooks._base._tick
    orig = tick.slam_rear

    def slam_rear(t):
        rear = np.asarray(orig(t), dtype=float).copy()
        rear[2] += yaw_per_tick * box["n"]
        return rear
    monkeypatch.setattr(tick, "slam_rear", slam_rear)
    r.start()
    r.submit()
    defer(r, monkeypatch, when)
    run_until(r, lambda rec: r.core.ms.phase == "withdraw")
    return r, seen


def test_the_pose_is_judged_again_up_to_the_first_reverse_drive(monkeypatch):
    """Codex PR-b round 7 P1-2: 0.012 rad turned while the first reverse DRIVE waited -- the fork tips about 15 mm
    sideways against the put-down pallet: no reverse DRIVE goes out, withdraw_blocked (pose_changed), then the end."""
    r, seen = drift_after_check_two(monkeypatch, 0.0004)
    start = len(drives(seen))
    run_until(r, lambda rec: ended(r), limit=int((MissionCore.GRID_WAIT_S + 3) / TICK))
    assert [e for e in drives(seen)[start:] if e["speed_mps"] != 0.0] == []
    rows = [w for w in r.loop.warnings if w["kind"] == "withdraw_blocked"]
    assert rows and rows[-1]["cause"] == "pose_changed" and rows[-1]["guard"]
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)


def test_a_small_drift_before_the_first_reverse_drive_withdraws(monkeypatch):
    r, seen = drift_after_check_two(monkeypatch, 0.0001)  # 0.003 rad: about 4 mm at the tips
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert not [w for w in r.loop.warnings if w["kind"] == "withdraw_blocked"]


def moving_answers(r, monkeypatch, stage, n=10 ** 9):
    orig = r.core._job_invalid
    box = {"n": n}

    def job_invalid(p, t, rear):
        if p.site == "withdraw" and p.ctx.get("stage") == stage and box["n"] > 0:
            box["n"] -= 1
            return "moving"
        return orig(p, t, rear)
    monkeypatch.setattr(r.core, "_job_invalid", job_invalid)
    return box


def test_a_moving_drop_keeps_the_first_needs_limit(monkeypatch):
    """Codex PR-b round 7 P2: each answer dropped as ``moving`` and asked again -- the limit still runs from the
    first need (it was given 10 s again on every re-ask)."""
    monkeypatch.setattr(MissionCore, "ASYNC_MAX_DISCARDS", 100)
    r = rig()
    moving_answers(r, monkeypatch, "before_lower")
    run_until(r, lambda rec: withdraw_jobs(r))
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int((MissionCore.GRID_WAIT_S + 3) / TICK))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= MissionCore.GRID_WAIT_S + 0.1
    assert len(withdraw_jobs(r)) >= 3  # asked again after each drop


def test_a_moving_drop_keeps_the_scan_floor_a_blocked_check_set(monkeypatch):
    """Codex PR-b round 7 P2: a blocked check asked again on a newer scan; that answer dropped as ``moving`` -- the
    next ask still waits for a scan newer than the blocked check's."""
    r = rig()
    r.core.hooks.grid_newest_s = lambda: r.core.hooks.now_s() - 0.05
    blocked = {"n": 1}

    def withdraw_blocked(stage):
        blocked["n"] -= 1
        return blocked["n"] >= 0
    r.withdraw_blocked = withdraw_blocked
    moving = moving_answers(r, monkeypatch, "before_lower", n=0)
    run_until(r, lambda rec: r.core.state.get("withdraw_checks"))
    floor = r.core.grid_need.newer_than if r.core.grid_need is not None else r.core.pending.ctx["newer_than"]
    assert floor is not None
    moving["n"] = 10 ** 9  # the retry's answer dropped as moving (kept ASYNC_STAND_CONFIRM_S, then dropped)
    run_until(r, lambda rec: len(withdraw_jobs(r)) >= 3 or ended(r))
    assert any(row.get("dropped") == "moving" for row in r.core.state["async_plans"])
    asked = [p.ctx for p in [r.core.pending] if p is not None]
    need = r.core.grid_need
    third = asked[0]["newer_than"] if asked else need.newer_than
    assert third is not None and third >= floor


def test_a_deferred_lower_waits_for_the_stand_again(monkeypatch):
    """Codex PR-b round 8 P1-1: the adoption judged the stand; the lower's DRIVE deferred, the stand is lost the next
    ticks (the stop detector says moving) -- no lowering DRIVE until the stand is back."""
    r = rig()
    seen = frames(r)
    box = {"lost": 0}

    def when(b):
        if r.core.ms.phase == "lower" and b["n"] == 0:
            b["n"] = 1
            box["lost"] = 20  # the next 20 ticks: not standing
            return True
        return False
    defer(r, monkeypatch, when)
    orig = r.core.job_hold

    def job_hold(t, rear, speed, paused, **kw):
        if box["lost"] > 0:
            box["lost"] -= 1
            r.core.slam["stop_now"] = False
        return orig(t, rear, speed, paused, **kw)
    monkeypatch.setattr(r.core, "job_hold", job_hold)
    run_until(r, lambda rec: r.core.ms.phase == "transport" and withdraw_jobs(r))
    carry = float(r.core.ms.lift_command)
    del seen[:]
    run_until(r, lambda rec: r.core.ms.phase == "lower")
    for _ in range(19):
        r.tick()
        assert not [e for e in drives(seen) if e["lift_m"] < carry - 1e-6]
    rows = list(r.core.state["withdraw_guard"])  # the mission's end resets the state
    assert any(row.get("event") == "blocked" and row.get("status") == "moving" for row in rows)
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_each_stage_ends_its_guard_on_its_own_motion():
    """Codex PR-b round 8 P1-2: (1) ends on the first lowering DRIVE, (2) only on the first DRIVE that moves the
    wheels -- a lift step still settling after the confirmation does not end it."""
    core = MissionCore.__new__(MissionCore)
    core.withdraw_guard = {"stage": "after_settled", "lift_from": 0.0025}
    assert not core.withdraw_guard_moves(0.0, 0.0004)
    assert core.withdraw_guard_moves(-0.006, 0.0025)
    core.withdraw_guard = {"stage": "before_lower", "lift_from": 0.08}
    assert core.withdraw_guard_moves(0.0, 0.079)
    assert not core.withdraw_guard_moves(0.0, 0.08)


def test_a_hold_cleared_past_the_limit_does_not_lower(monkeypatch):
    """Codex PR-b round 8 P2-1: the place stays occupied to the wait's limit and clears just after it -- the limit
    ends the run before any lowering DRIVE."""
    r, seen, grid, carry = lower_deferred_then_occupied(monkeypatch)
    run_until(r, lambda rec: any(w["kind"] == "withdraw_plan_blocked" for w in r.loop.warnings))
    since = r.core.withdraw_guard["since"]
    run_until(r, lambda rec: ended(r) or r.core.hooks.now_s() >= since + MissionCore.GRID_WAIT_S - 0.005)
    grid["on"] = False
    run_until(r, lambda rec: ended(r), limit=200)
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert not [e for e in drives(seen) if e["lift_m"] < carry - 1e-6]


def test_the_operator_lost_before_the_lowering_takes_none_of_the_guards_time(monkeypatch):
    """The lead, 2026-12-28: the stand for a lost operator may last minutes; the guard's ten seconds do not run in it."""
    r, seen, grid, carry = lower_deferred_then_occupied(monkeypatch)
    r.arbiter.config = replace(r.arbiter.config, auto_lease_loss="wait")  # as assemble_run
    run_until(r, lambda rec: any(w["kind"] == "withdraw_plan_blocked" for w in r.loop.warnings))
    r.channels.disconnect("c1", "op")
    r.lease = None
    for _ in range(round(30e9 / r.step_ns)):
        r.tick()
    assert r.arbiter.operator_wait is not None and r.core.commands.status == "running", r.core.commands.end_reason
    grid["on"] = False
    r.channels.connect("c1", "op")
    r.say("lease_request")
    r.tick()
    r.lease = r.arbiter.lease.lease_id
    monkeypatch.setattr(r.loop, "_operator_evidence_new", lambda: True)  # this rig has no scans of its own
    run_until(r, lambda rec: ended(r))
    assert r.core.commands.end_reason == "complete"


def test_the_straight_checked_is_the_one_followed(monkeypatch):
    """Codex PR-b round 8 P2-2 / round 9 P2-1: the pose drifted (inside the threshold) while the first reverse DRIVE
    waited -- the guard checks the installed straight (the one the tracker follows) on each tick's grid, the pose
    change from the put-down at the current pose; the path is not replaced (its grid key stays, so the layer can
    install for it)."""
    import forklift_core.planning.pallet_mission as pm

    starts = []
    orig = pm.withdraw_from_stop

    def spy(start, *a, **k):
        starts.append((float(start.x_m), float(start.y_m), float(start.yaw_rad)))
        return orig(start, *a, **k)
    monkeypatch.setattr(pm, "withdraw_from_stop", spy)
    r, seen = drift_after_check_two(monkeypatch, 0.0001)
    installed = np.asarray(r.core.paths["withdraw"].poses[0], dtype=float)
    del starts[:]
    del seen[:]
    run_until(r, lambda rec: [e for e in drives(seen) if e["speed_mps"] != 0.0] or ended(r))
    assert len(starts) >= 25  # one check per waiting tick
    assert all(np.allclose(s_, installed, atol=1e-9) for s_ in starts)
    rows = [row for row in r.core.state["withdraw_from_stop"] if row["stage"] == "after_settled"]
    assert len(rows) == 1


def test_the_adoption_judges_the_speed_bound_too(monkeypatch):
    """Codex PR-b round 9 P1: the stop detector says standing, the measured speed bound is 0.06 m/s at the tick check
    (1) would be taken -- no lowering DRIVE until the bound is back under the stand's."""
    r = rig()
    seen = frames(r)
    run_until(r, lambda rec: r.core.ms.phase == "transport" and withdraw_jobs(r))
    carry = float(r.core.ms.lift_command)
    del seen[:]
    orig = r.core.job_hold
    box = {"n": 20}

    def job_hold(t, rear, speed, paused, **kw):
        if box["n"] > 0 and r.core.pending is not None:
            box["n"] -= 1
            speed = 0.06
        return orig(t, rear, speed, paused, **kw)
    monkeypatch.setattr(r.core, "job_hold", job_hold)
    while box["n"] > 0 and not ended(r):
        r.tick()
        assert not [e for e in drives(seen) if e["lift_m"] < carry - 1e-6]
    run_until(r, lambda rec: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_drift_drop_keeps_the_first_needs_limit(monkeypatch):
    """Codex PR-b round 9 P2-2: answers dropped as ``drift`` and asked again keep the first need's limit."""
    monkeypatch.setattr(MissionCore, "ASYNC_MAX_DISCARDS", 100)
    r = rig()
    orig = r.core._job_invalid

    def job_invalid(p, t, rear):
        if p.site == "withdraw" and p.ctx.get("stage") == "before_lower":
            return "drift"
        return orig(p, t, rear)
    monkeypatch.setattr(r.core, "_job_invalid", job_invalid)
    run_until(r, lambda rec: withdraw_jobs(r))
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int((MissionCore.GRID_WAIT_S + 3) / TICK))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= MissionCore.GRID_WAIT_S + 0.1


def test_a_guard_never_reaching_its_drive_ends_at_the_limit(monkeypatch):
    """Codex PR-b round 9 P2-1: the check passes every tick but no lowering DRIVE goes out (every send deferred) --
    the wait the check belonged to ends at its limit."""
    r = rig()
    defer(r, monkeypatch, lambda b: r.core.ms.phase == "lower")
    run_until(r, lambda rec: withdraw_jobs(r))
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int((MissionCore.GRID_WAIT_S + 3) / TICK))
    assert "grid_wait_timeout:withdraw" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= MissionCore.GRID_WAIT_S + 0.1


def test_check_one_is_judged_again_at_the_pose_of_each_tick(monkeypatch):
    """Codex PR-b round 10 P1-1: the truck crept 15 mm after the adoption (the lower's send deferred) -- the guard
    judges the put-down outline and the straight from where the truck stands now, not from the adoption."""
    import forklift_core.planning.pallet_mission as pm

    starts = []
    orig = pm.withdraw_from_stop

    def spy(start, *a, **k):
        starts.append((float(start.x_m), float(start.y_m), float(start.yaw_rad)))
        return orig(start, *a, **k)
    monkeypatch.setattr(pm, "withdraw_from_stop", spy)
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE)
    box = {"crept": False}
    shifted_after(r, monkeypatch, [lambda: box["crept"]], [(0.015, 0.0, 0.0)])
    r.start()
    r.submit()

    def when(b):
        if r.core.ms.phase == "lower" and b["n"] < 3:
            b["n"] += 1
            box["crept"] = True
            return True
        return False
    defer(r, monkeypatch, when)
    run_until(r, lambda rec: r.core.ms.phase == "lower")
    adopted = np.asarray(r.core.paths["withdraw"].poses[0], dtype=float)
    del starts[:]
    r.tick()
    r.tick()
    now = np.asarray(r.core.hooks.rear(), dtype=float)
    assert starts and np.allclose(starts[-1], now, atol=1e-9)
    assert not np.allclose(starts[-1][:2], adopted[:2], atol=5e-3)


def test_check_ones_guard_ends_only_on_a_lift_below_the_measured_height():
    """Codex PR-b round 10 P1-2: the command 0.080 m, the forks measured at 0.074 m -- a 0.079 m DRIVE does not lower
    them; the guard ends on the first DRIVE below the measured height."""
    core = MissionCore.__new__(MissionCore)
    core.withdraw_guard = {"stage": "before_lower", "lift_from": 0.080}
    assert not core.withdraw_guard_moves(0.0, 0.079, 0.074)
    assert core.withdraw_guard_moves(0.0, 0.073, 0.074)
    assert core.withdraw_guard_moves(0.0, 0.079, None)  # no measurement: the command it stood at


def test_a_re_ask_inside_the_wait_keeps_the_motion_watch(monkeypatch):
    """Codex PR-b round 10 P2: the speed bound stays 0.06 m/s while answers are dropped and asked again -- the
    1 s motion watch runs on from the first moving tick (planning_wait_moving), not from each new job."""
    monkeypatch.setattr(MissionCore, "ASYNC_MAX_DISCARDS", 100)
    r = rig()
    orig_inv = r.core._job_invalid

    def job_invalid(p, t, rear):
        if p.site == "withdraw" and p.ctx.get("stage") == "before_lower":
            return "drift"
        return orig_inv(p, t, rear)
    monkeypatch.setattr(r.core, "_job_invalid", job_invalid)
    orig = r.core.job_hold

    def job_hold(t, rear, speed, paused, **kw):
        if withdraw_jobs(r):
            speed = 0.06
        return orig(t, rear, speed, paused, **kw)
    monkeypatch.setattr(r.core, "job_hold", job_hold)
    run_until(r, lambda rec: withdraw_jobs(r))
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int(3.0 / TICK))
    assert "planning_wait_moving" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= 1.2


def grid_blocked_after_first_drop(monkeypatch, speed_while):
    """Check (1)'s first answer dropped as ``drift``; the re-ask then waits for its grid (never ready) while the speed
    bound is ``speed_while(r)``."""
    box = {"block": False}

    def grid_ready(newer_than_s=None):
        return not box["block"]
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=CORE, grid_ready=grid_ready)
    r.start()
    r.submit()
    orig_inv = r.core._job_invalid

    def job_invalid(p, t, rear):
        if p.site == "withdraw" and p.ctx.get("stage") == "before_lower":
            box["block"] = True  # the re-ask waits for a grid
            return "drift"
        return orig_inv(p, t, rear)
    monkeypatch.setattr(r.core, "_job_invalid", job_invalid)
    orig = r.core.job_hold

    def job_hold(t, rear, speed, paused, **kw):
        if withdraw_jobs(r):
            speed = speed_while(r)
        return orig(t, rear, speed, paused, **kw)
    monkeypatch.setattr(r.core, "job_hold", job_hold)
    run_until(r, lambda rec: withdraw_jobs(r))
    return r, box


def test_the_motion_watch_runs_while_the_re_ask_waits_for_its_grid(monkeypatch):
    """Codex PR-b round 11 P2: moving 0.06 m/s while the re-ask waits for its grid -- planning_wait_moving at 1 s."""
    r, _ = grid_blocked_after_first_drop(monkeypatch, lambda r: 0.06)
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int(3.0 / TICK))
    assert "planning_wait_moving" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= 1.2


def test_a_stand_during_the_grid_wait_restarts_the_motion_watch(monkeypatch):
    """Codex PR-b round 11 P2: moving, then standing through the grid wait, then moving again -- the watch starts at
    the new motion, not at the old one."""
    box = {"speed": 0.06}
    r, grid = grid_blocked_after_first_drop(monkeypatch, lambda r: box["speed"])
    for _ in range(10):
        r.tick()
    box["speed"] = 0.0
    for _ in range(60):
        r.tick()
    box["speed"] = 0.06
    grid["block"] = False
    for _ in range(20):  # 0.4 s of new motion: inside the watch's 1 s
        r.tick()
        assert "planning_wait_moving" not in str(r.core.commands.end_reason)


def test_the_guard_keeps_the_one_second_motion_watch(monkeypatch):
    """Codex PR-b round 12 P2: check (1) taken, its lower deferred, the speed bound stays 0.06 m/s -- the guard ends
    the run at the plan wait's 1 s motion watch (planning_wait_moving), not at the wait's 10 s limit."""
    r = rig()
    box = {"fast": False}
    defer(r, monkeypatch, lambda b: r.core.ms.phase == "lower")
    orig = r.core.job_hold

    def job_hold(t, rear, speed, paused, **kw):
        if r.core.withdraw_guard is not None and r.core.ms.phase == "lower":
            box["fast"] = True
        return orig(t, rear, 0.06 if box["fast"] else speed, paused, **kw)
    monkeypatch.setattr(r.core, "job_hold", job_hold)
    run_until(r, lambda rec: box["fast"])
    t0 = r.now
    run_until(r, lambda rec: ended(r), limit=int(3.0 / TICK))
    assert "planning_wait_moving" in str(r.core.commands.end_reason)
    assert (r.now - t0) / 1e9 <= 1.2
