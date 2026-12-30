"""Transport plan PR-b 4+0 (docs/plans/2026-12-03-real-full-pipeline.md): on the real transport core a stop the real
cusp monitor holds in transport or return_home -- a cusp heading miss held for judgement, a cusp stall, off the path,
a stall anywhere else -- stands 5 s measured, is warned, and is replanned once from the measured pose to the stage's
final goal (``stop_replan``, at most ``real_stop_replans`` per mission) instead of ending the mission. One plan wait
from the first need, at most ``GRID_WAIT_S``; the work clock stands still from the stop to the new path; wheels 0 the
whole time. A stall inside the final leg's end window is the endpoint branch's: warned and taken as the arrival."""

from types import SimpleNamespace

import numpy as np
import pytest
from real_loop_rig import CuspPath, Path_, Rig

from forklift_core.mcu_link.messages import Drive
from forklift_core.mission.core import MissionCore
from forklift_core.planning.pallet_mission import PlanResult

ON = {"real_transport_core": True, "real_stop_replans": 2,
      "cusp_heading_pending_phases": ("transport", "return_home"), "cusp_heading_pending_rad": 0.08,
      "real_cusp_release_rad": 0.070, "real_cusp_release_phases": ("return_home",)}
ENDED = ("done", "failed", "cancelled", "recovery_required")


def run_until(r, cond, limit=40000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} status {r.core.commands.status} "
                         f"end {r.core.commands.end_reason}")


def transport_cusp(yaw_c=0.12, options=None):
    """The transport backs from the pallet to a cusp at x 1.4 whose sample is yawed ``yaw_c`` (0.12 -> about
    0.063 rad on arrival: held for judgement in transport, where no release applies), then forward to x 1.5."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options={**ON, **(options or {})})
    r.live_legs = {"transport": lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=yaw_c)}
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def stop_of(r):
    return r.core.hooks.cusp_monitor().stop


def warnings(r, kind=None):
    return [e for e in r.events if e.get("t") == "warning" and (kind is None or e.get("kind") == kind)]


def drives_since(r, k):
    return [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)]


def test_a_transport_cusp_held_for_judgement_is_replanned_after_the_stand_and_the_mission_completes():
    r = transport_cusp()
    run_until(r, lambda rec: stop_of(r) is not None)
    stop = stop_of(r)
    assert stop["reason"] == "cusp_pending" and stop["phase"] == "transport"
    k, t0 = len(r.transport.sent), r.loop._t(r.now)  # noqa: SLF001
    tracker0 = r.core.trackers["transport"]
    run_until(r, lambda rec: r.core.trackers["transport"] is not tracker0)
    t_new = r.loop._t(r.now)  # noqa: SLF001
    assert t_new - t0 >= 5.0  # the 5 s measured stand first
    held = drives_since(r, k)
    assert held and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in held)  # wheels 0 to the new path
    assert len(r.stop_asked) == 1 and r.stop_asked[0][0] == "transport"
    rows = r.core.state["stop_replans"]
    assert len(rows) == 1 and rows[0]["status"] == "success" and rows[0]["reason"] == "cusp_pending"
    assert r.core.stop_need is None and r.core.stop_replans_used == 1
    w = warnings(r, "cusp_off_tolerance")
    assert len(w) == 1 and w[0]["replan_asked"] is True and w[0]["reason"] == "cusp_pending"
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert not any(rec.branch == "emergency" for rec in r.loop.records)
    result = r.loop.session.results[-1]  # Codex PR-b round 20 P3: the mission's result keeps its stop replans
    assert [x["status"] for x in result["stop_replans"]] == ["success"]


def test_without_budget_the_stop_ends_the_mission_as_before():
    r = transport_cusp(options={"real_stop_replans": 0})
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "cusp_off_tolerance")
    assert r.stop_asked == []
    w = warnings(r, "cusp_off_tolerance")
    assert len(w) == 1 and not w[0].get("replan_asked")


def cusp_to(xc, x1=1.5):
    """A replan's answer: from where the truck stands to another missed cusp at ``xc``, then to ``x1``."""
    return lambda pend: CuspPath(float(pend.rear[0]), xc, x1, 1 if xc > pend.rear[0] else -1, yaw_c=0.12 if xc > pend.rear[0] else -0.12)


def test_stops_at_other_places_are_replanned_past_two_and_the_return_counts_its_own():
    """ws1 29839 (2026-12-17): two cusps missed in the carry left the return none, and its first miss ended a mission
    that was getting on. Two replans are one place's; a stage has six."""
    r = transport_cusp()
    r.stop_answers = [cusp_to(1.8), cusp_to(1.3), cusp_to(1.9)]  # every one 0.5 m or more from the last
    run_until(r, lambda rec: r.core.ms.phase == "lower" or r.core.commands.status in ENDED)
    assert r.core.ms.phase == "lower", r.core.commands.end_reason
    rows = r.core.state["stop_replans"]
    assert [x["status"] for x in rows] == ["success"] * 4 and r.core.stop_replans_used == 4
    r.live_legs["return_home"] = lambda rear: CuspPath(float(rear[0]), 0.6, 0.0, -1, yaw_c=0.0)
    assert r.core.stop_replans_left("return_home", (1.9, 0.0, 0.0)) and r.core.stop_replans_left("return_home", (9.0, 0.0, 0.0))


def test_a_third_stop_at_the_same_place_ends_the_mission(monkeypatch):
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    for n, left in enumerate((0.45, 0.36, 0.27)):  # 9 cm on each time
        inject(r, monkeypatch, "stalled",
               when=lambda r_, left=left: r_.core.trackers["transport"].remaining_to_goal_m() < left)
        run_until(r, lambda rec, n=n: len(r.stop_asked) == n + 1 or r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "mid_leg_stall")
    assert len(r.stop_asked) == 2


def test_a_stage_has_six_replans_whatever_the_places():
    r = transport_cusp(options={"real_stop_replans_stage": 3})
    r.stop_answers = [cusp_to(1.8), cusp_to(1.3), cusp_to(1.9)]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.end_reason == "cusp_off_tolerance" and len(r.stop_asked) == 3
    assert MissionCore.STOP_REPLANS_STAGE == 6


def test_a_grid_that_never_comes_ends_the_wait_at_the_grid_wait_from_its_first_need(monkeypatch):
    """Codex PR-b round 14 P2-1 / round 15 P2-1: no plan asked -- the need's limit runs from its first need whatever
    the state, then grid_wait_timeout:stop_replan."""
    r = transport_cusp()
    run_until(r, lambda rec: r.core.stop_need is not None)
    t0 = r.loop._t(r.now)  # noqa: SLF001
    monkeypatch.setattr(MissionCore, "_grid_ok", lambda self, newer_than=None: False)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    # the other grid waits' end: the core's require on the real loop is the emergency DISARM (loaded: a recovery)
    assert r.core.commands.status in ("failed", "recovery_required")
    assert "grid_wait_timeout:stop_replan" in str(r.core.commands.end_reason)
    assert MissionCore.GRID_WAIT_S <= r.loop._t(r.now) - t0 <= MissionCore.GRID_WAIT_S + 0.2  # noqa: SLF001


def test_a_slow_search_is_waited_for_and_leaves_the_ten_seconds_as_they_were():
    """Lead 2026-12-25: a mission on a four times slower machine ended as cancelled while its way home was still being
    looked for. The search's own time is no part of the limit; a grid or an answer without a way still is."""
    r = transport_cusp()
    r.stop_answers = [no_path]
    r.stop_hold_ticks = int(25.0 / 0.02)
    run_until(r, lambda rec: r.core.stop_need is not None)
    t0 = r.loop._t(r.now)  # noqa: SLF001
    run_until(r, lambda rec: r.core.stop_need is None or r.core.commands.status in ENDED)
    assert r.core.state["stop_replans"][0]["status"] == "success" and len(r.stop_asked) == 2
    assert r.loop._t(r.now) - t0 > 50.0  # noqa: SLF001
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def no_path(pend):
    return PlanResult(False, "no_path", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)


def test_a_no_path_answer_is_asked_again_inside_the_same_wait_and_charged_once():
    r = transport_cusp()
    r.stop_answers = [no_path, no_path]
    run_until(r, lambda rec: r.core.stop_need is not None)
    waits0 = len(r.core.commands.waits)
    run_until(r, lambda rec: len(r.stop_asked) == 3 or r.core.commands.status in ENDED)
    assert len(r.stop_asked) == 3
    assert len(r.core.commands.waits) == waits0  # one wait through the retries
    assert r.core.stop_replans_used == 1
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_the_work_clock_stands_still_from_the_stop_so_the_stand_never_times_the_tracking_out(monkeypatch):
    """Codex PR-b round 14 P2-2: 0.6 s of tracking time left when the stop came -- the 5 s stand and the replan wait
    are outside the follower's limit."""
    r = transport_cusp()
    run_until(r, lambda rec: stop_of(r) is not None)
    core = r.core
    left = core.tracking_limit(r.loop._t(r.now)) - core.commands.work_elapsed(  # noqa: SLF001
        core.ms.phase_started, r.loop._t(r.now))  # noqa: SLF001
    limit_now = core.tracking_limit(r.loop._t(r.now)) - left + 0.6  # noqa: SLF001
    tracker0 = core.trackers["transport"]
    monkeypatch.setattr(core, "tracking_limit",
                        lambda t: limit_now if core.trackers["transport"] is tracker0 else 1e9)
    run_until(r, lambda rec: core.trackers["transport"] is not tracker0 or core.commands.status in ENDED)
    assert core.commands.status == "running", core.commands.end_reason


def test_the_hold_near_the_goal_is_released_standing_and_the_replan_is_asked_once_on_the_released_grid(monkeypatch):
    """Codex PR-b round 14 P1 (its suggested test): the transport cusp lies inside the hold's last half metre; the
    stop replan releases the hold itself (a 3 cm correction here), standing, no second release job, and asks exactly
    one plan -- from the released pose, on the grid of the released correction; wheels 0 throughout."""
    r = transport_cusp()
    released = []

    def release(odom_from_base=None):
        r.tracker.mode = "tracking"
        r.tracker.applied = ((0.03, 0.0, 0.0), 1)
        released.append(r.now)
        return 0.03, 0.0
    seen = []
    orig = r.core._request

    def request(site, name, payload, t, rear, applied, ctx):
        if site in ("stop_replan", "release"):
            seen.append((site, tuple(r.core.obstacle["applied"]), applied))
        return orig(site, name, payload, t, rear, applied, ctx)
    run_until(r, lambda rec: r.core.stop_need is not None)
    assert r.tracker.mode == "holding"  # the follower's hold near the goal
    monkeypatch.setattr(r.tracker, "release", release)  # from here: the transport start's release is long done
    monkeypatch.setattr(r.core, "_request", request)
    k = len(r.transport.sent)
    tracker0 = r.core.trackers["transport"]
    run_until(r, lambda rec: r.core.trackers["transport"] is not tracker0)
    assert len(released) == 1
    assert seen == [("stop_replan", (0.03, 0.0, 0.0), (0.03, 0.0, 0.0))]
    rel = [h for h in r.core.slam["holds"] if h.get("event") == "release"]
    assert rel and rel[-1]["reason"] == "stop_replan"
    held = drives_since(r, k)
    assert held and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in held)


def return_cusp(yaw_c):
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON)
    r.live_legs = {"return_home": lambda rear: CuspPath(float(rear[0]), -0.6, 0.0, -1, yaw_c=yaw_c)}
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def test_a_return_cusp_beyond_the_release_bound_is_replanned_instead_of_ending():
    """With the pending angle at 0.08 the 0.079 rad return cusp is held, the (ga) release refuses it (over 0.070),
    the stand runs to 5 s and the stop replan takes over."""
    r = return_cusp(0.15)
    run_until(r, lambda rec: r.core.hooks.cusp_monitor().stop is not None)
    stop = r.core.hooks.cusp_monitor().stop
    assert stop["reason"] == "cusp_pending" and stop["phase"] == "return_home" and stop["yaw_error_rad"] > 0.070
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [p for p, _, _ in r.stop_asked] == ["return_home"]
    w = warnings(r, "cusp_off_tolerance")
    assert len(w) == 1 and w[0]["replan_asked"] is True


def inject(r, monkeypatch, reason, phase="transport", when=None, motion_hold=None, slow_ns=None):
    """The real monitor's own stop forced once in ``phase`` (``when(rig)`` true), as its branches would make it
    (``motion_hold``: the permission's unconfirmed-output hold on that same tick)."""
    m = r.core.hooks.cusp_monitor()
    orig = m.tick
    done = []

    def tick(now_s, phase_, tracker, raw, tracking, **kw):
        if not done and phase_ == phase and m.stop is None and (when is None or when(r)):
            done.append(now_s)
            if motion_hold is not None:
                r.core.state["motion_hold"] = motion_hold
            if slow_ns is not None:
                r.tick_cost_ns = slow_ns  # this tick's send runs late (the loop's tick_slow wait)
            m._key = (phase_, id(tracker), int(tracker.leg_index))  # noqa: SLF001
            m._ticks += 1  # noqa: SLF001
            return m._stop(reason, now_s, phase_, tracker, float(tracker.leg_remaining_m()), raw, tracking)  # noqa: SLF001
        return orig(now_s, phase_, tracker, raw, tracking, **kw)
    monkeypatch.setattr(m, "tick", tick)
    return done


def detect_tick(r, done, limit=40000):
    """Tick until the injected stop's tick; the DRIVE index from before that tick (its frames are drives_since)."""
    for _ in range(limit):
        k = len(r.transport.sent)
        r.tick()
        if done:
            return k
    raise AssertionError("no stop")


def straight(r):
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def test_off_the_path_mid_leg_stops_at_once_and_is_replanned(monkeypatch):
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    done = inject(r, monkeypatch, "off_path", when=lambda r_: r_.core.trackers["transport"].remaining_to_goal_m() < 0.4)
    k = detect_tick(r, done)
    zero = drives_since(r, k)
    assert zero and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in zero)  # written on the stop's tick
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    w = warnings(r, "cross_track_off")
    assert len(w) == 1 and w[0]["replan_asked"] is True and [p for p, _, _ in r.stop_asked] == ["transport"]


def test_a_stall_away_from_any_cusp_is_warned_as_a_mid_leg_stall_and_replanned(monkeypatch):
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    inject(r, monkeypatch, "stalled", phase="return_home",
           when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 1.0)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    w = warnings(r, "mid_leg_stall")
    assert len(w) == 1 and w[0]["replan_asked"] is True and [p for p, _, _ in r.stop_asked] == ["return_home"]


def test_an_end_stall_is_the_endpoint_branchs_warning_and_arrival_never_a_replan(monkeypatch):
    """Codex PR-b rounds 15-16: inside the final leg's end window the stall stops the wheels from its own tick, stands
    1 s, is warned as endpoint_off_tolerance and taken as the arrival where it stands."""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    done = inject(r, monkeypatch, "end_stall", phase="return_home",
                  when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 0.04)
    k = detect_tick(r, done)
    zero = drives_since(r, k)
    assert zero and all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in zero)  # written on the stop's tick
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert r.stop_asked == []
    assert [w["phase"] for w in warnings(r, "endpoint_off_tolerance")] == ["return_home"]


def test_a_third_stop_of_a_mission_at_a_third_place_is_replanned_too(monkeypatch):
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    inject(r, monkeypatch, "stalled", when=lambda r_: r_.core.trackers["transport"].remaining_to_goal_m() < 0.45)
    run_until(r, lambda rec: len(r.stop_asked) == 1 or r.core.commands.status in ENDED)
    inject(r, monkeypatch, "stalled", phase="return_home",
           when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 1.5)
    run_until(r, lambda rec: len(r.stop_asked) == 2 or r.core.commands.status in ENDED)
    inject(r, monkeypatch, "stalled", phase="return_home",
           when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 0.6)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert len(r.stop_asked) == 3


def test_the_replan_is_submitted_only_on_a_stand(monkeypatch):
    """Codex PR-b round 16 P2-1: its grid ready while the truck does not stand -- the same need waits (no submit) and
    is submitted on the first standing tick, inside the same limit."""
    r = transport_cusp()
    run_until(r, lambda rec: r.core.stop_need is not None)
    standing = {"v": False}
    monkeypatch.setattr(r.core, "_stop_standing", lambda: standing["v"])
    submitted = []
    orig = r.core._request
    monkeypatch.setattr(r.core, "_request", lambda site, *a, **k: (submitted.append(site), orig(site, *a, **k))[1])
    for _ in range(50):
        r.tick()
    assert submitted == [] and r.core.stop_need is not None and r.core.commands.status == "running"
    standing["v"] = True
    run_until(r, lambda rec: bool(submitted))
    assert submitted == ["stop_replan"]


def test_the_real_core_options_turn_the_transport_core_and_its_stop_replans_on():
    from forklift_core.live import real_run

    opts = real_run.core_options({"drive_acceleration_mps2": 0.3}, 0.0)
    assert opts["real_transport_core"] is True and opts["real_stop_replans"] == 2
    assert opts["cusp_heading_pending_phases"] == ("transport", "return_home")
    assert opts["cusp_heading_pending_rad"] == 0.08 and opts["max_cusp_replans"] == 0
    assert opts["real_cusp_release_rad"] == 0.070 and opts["cusp_heading_hold_phases"] == ()
    assert real_run.REAL_REPLAN_PHASES == ("transport", "return_home")


def test_a_no_path_retry_waits_for_a_grid_newer_than_the_one_the_worker_saw(monkeypatch):
    """Codex PR-b round 19 P2-1: the floor is the grid the failed request was asked on, not the newest at the answer."""
    r = transport_cusp()
    clock = {"v": 1.0}
    from forklift_core.live import real_assembly as asm

    monkeypatch.setattr(asm.RealHooks, "grid_newest_s", lambda self: clock["v"])  # the hooks are behind the guard
    r.stop_answers = [no_path]
    r.stop_hold_ticks = 20
    run_until(r, lambda rec: r.core.pending is not None and r.core.pending.site == "stop_replan")
    clock["v"] = 2.0  # newer grids installed while the worker computes
    run_until(r, lambda rec: len(r.stop_asked) == 1)
    run_until(r, lambda rec: r.core.pending is None)  # the answer taken (the rig answers after the core's poll)
    assert r.core.stop_need["newer_than"] == 1.0 and not r.core.stop_need["asked"]


def test_drift_drops_of_a_stop_replan_keep_the_wait_but_count_towards_the_drop_limit(monkeypatch):
    """Codex PR-b round 19 P2-2: every answer dropped as drift -- asked again in the same wait, and the shared drop
    limit still ends it."""
    r = transport_cusp()
    orig = MissionCore._job_invalid
    monkeypatch.setattr(MissionCore, "_job_invalid",
                        lambda self, p, t, rear: "drift" if p.site == "stop_replan" else orig(self, p, t, rear))
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert "async_plan_discarded:stop_replan:drift" in str(r.core.commands.end_reason)
    assert len(r.stop_asked) == MissionCore.ASYNC_MAX_DISCARDS + 1


def test_a_stall_decided_on_a_tick_the_permission_holds_is_withdrawn(monkeypatch):
    """Codex PR-b round 19 P2-3: a motion hold on the stall's own tick -- the output is the hold's wait, the stall is
    not confirmed (no 5 s stand, no replan from it)."""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    done = inject(r, monkeypatch, "stalled", when=lambda r_: r_.core.trackers["transport"].remaining_to_goal_m() < 0.4,
                  motion_hold="obstacle_limit")
    detect_tick(r, done)
    m = r.core.hooks.cusp_monitor()
    assert m.stop is None and m.records[-1].get("withdrawn") is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete") and r.stop_asked == []


def test_an_end_stall_decided_on_a_slow_tick_is_withdrawn(monkeypatch):
    """Codex PR-b round 20 P2: the stall's own tick sent late (tick_slow's wait frame) -- the end stall is not
    confirmed; the arrival comes the normal way."""
    from real_loop_rig import MS

    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    done = inject(r, monkeypatch, "end_stall", phase="return_home",
                  when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 0.04, slow_ns=41 * MS)
    detect_tick(r, done)
    r.tick_cost_ns = 0
    m = r.core.hooks.cusp_monitor()
    assert m.stop is None and m.records[-1].get("withdrawn") is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_an_end_stall_whose_drive_turns_into_a_wait_at_the_first_byte_is_withdrawn(monkeypatch):
    """Codex PR-b round 21 P2: the stall's own tick passes the send's checks, its DRIVE is queued and the clock then
    runs past the slow-tick bound before the first byte -- the transmit swaps in the wait frame and the end stall is
    not confirmed; the arrival comes the normal way."""
    from real_loop_rig import MS

    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    done = inject(r, monkeypatch, "end_stall", phase="return_home",
                  when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 0.04)
    orig = r.loop._auto_drive  # noqa: SLF001
    late = []

    def auto_drive(*a, **kw):
        if done and not late:
            late.append(True)
            r.tick_cost_ns = 41 * MS  # queued at the decision, judged at the first byte 41 ms later
        return orig(*a, **kw)
    monkeypatch.setattr(r.loop, "_auto_drive", auto_drive)
    detect_tick(r, done)
    r.tick_cost_ns = 0
    assert late
    m = r.core.hooks.cusp_monitor()
    assert m.stop is None and m.records[-1].get("withdrawn") is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_an_end_stall_on_a_tick_the_obstacle_permission_zeroes_without_a_hold_is_withdrawn(monkeypatch):
    """Codex PR-b round 22 P2: the permission's own zero (``occupied`` at the path-blocked bound, no motion hold) on
    the stall's tick -- that stand is the obstacle side's, so the end stall is not confirmed; the arrival comes the
    normal way."""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    done = inject(r, monkeypatch, "end_stall", phase="return_home",
                  when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 0.04)
    orig = r.core.permission
    zeroed = []

    def permission(*a, **kw):
        p = orig(*a, **kw)
        if done and not zeroed:
            zeroed.append(True)
            p.requested_speed, p.allowed, p.obstacle_hold = 0.0, 0.0, False  # the occupied zero, no hold
        return p
    monkeypatch.setattr(r.core, "permission", permission)
    detect_tick(r, done)
    assert zeroed
    m = r.core.hooks.cusp_monitor()
    assert m.stop is None and m.records[-1].get("withdrawn") is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_cusp_no_progress_decided_on_a_tick_the_permission_holds_is_withdrawn(monkeypatch):
    """Codex PR-b round 23 P2: a cusp ``no_progress`` on a transport tick the motion hold turns into a wait is not
    confirmed (no 5 s stand, no replan from it); the mission completes."""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    done = inject(r, monkeypatch, "no_progress", when=lambda r_: r_.core.trackers["transport"].remaining_to_goal_m() < 0.4,
                  motion_hold="obstacle_limit")
    detect_tick(r, done)
    m = r.core.hooks.cusp_monitor()
    assert m.stop is None and m.records[-1].get("withdrawn") is True
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete") and r.stop_asked == []


def test_a_truck_held_by_the_leg_ends_slack_short_of_a_cusp_is_stopped_after_the_end_watch_and_replanned(monkeypatch):
    """8.1 (docs/plans/2026-12-08-real-leg-end-creep.md; keep_81_f4 held 520 s): the possible-motion hold decided by
    the leg end's slack is not the obstacle side's -- 3 cm short of the cusp (outside the 8 mm arrival) it holds the
    truck; after END_HOLD_S the watch stops it (``end_hold``), the loop stands, warns and replans; the new path
    completes."""
    from forklift_core.live.real_cusp import END_HOLD_S

    r = transport_cusp(yaw_c=0.0)
    orig = r.core.permission
    held = []

    def permission(t, *a, **kw):
        p = orig(t, *a, **kw)
        trk = r.core.trackers.get("transport")
        if (r.core.ms.phase == "transport" and r.core.stop_replans_used == 0 and r.core.stop_need is None
                and int(trk.leg_index) == 0 and float(trk.leg_remaining_m()) < 0.03):
            # as the real core answers (Codex 8.1 impl round 1 P2-1): a request decided by the slack's hold; the zero
            # request of the watch's own stop is asked both ways without the slack -- direction_unsure, no end hold
            p.requested_speed, p.allowed, p.obstacle_hold = 0.0, 0.0, True
            if float(a[2]) != 0.0:
                held.append(t)
                r.core.state["motion_hold"] = "measured_over_allowed"
                r.core.end_hold_t = float(t)
            else:
                p.why = "direction_unsure"
                r.core.state["motion_hold"] = "direction_unsure"
                r.core.end_hold_t = None
        return p
    monkeypatch.setattr(r.core, "permission", permission)
    run_until(r, lambda rec: stop_of(r) is not None)
    stop = stop_of(r)
    assert stop["reason"] == "no_progress" and stop["end_hold"] is True, stop
    assert stop["t"] - held[0] >= END_HOLD_S - 0.05
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    kinds = [w for w in warnings(r, "cusp_off_tolerance") if w.get("reason") == "no_progress"]
    assert kinds and kinds[0].get("replan_asked") is True and kinds[0].get("end_hold") is True


def test_a_final_end_stall_of_the_end_watch_stands_a_second_from_its_stop_before_its_arrival(monkeypatch):
    """Codex 8.1 impl round 1 P2-3: the end watch stops a truck that has already stood its second -- the arrival is not
    confirmed on the stop's own tick; it stands a second from the stop, as every final end stall does. (A standing
    truck's zero request asks no permission where the permission acts, before 8.1 as now: the arrival moves no wheel,
    the next leg's request asks it.)"""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    orig = r.core.permission
    asked = []

    def permission(t, *a, **kw):
        p = orig(t, *a, **kw)
        if r.core.ms.phase == "return_home":
            asked.append(float(t))
            if r.core.trackers["return_home"].remaining_to_goal_m() < 0.03 and float(a[2]) != 0.0:
                p.requested_speed, p.allowed, p.obstacle_hold = 0.0, 0.0, True
                r.core.state["motion_hold"] = "measured_over_allowed"
                r.core.end_hold_t = float(t)
        return p
    monkeypatch.setattr(r.core, "permission", permission)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    stops = [s for s in r.core.hooks.cusp_monitor().records if s.get("reason") == "end_stall" and s.get("end_hold")]
    rows = warnings(r, "endpoint_off_tolerance")
    assert stops and rows and rows[-1]["phase"] == "return_home", (stops, rows)
    assert rows[-1]["time_s"] - stops[-1]["t"] >= 1.0 - 1e-6, (stops[-1], rows[-1])
    assert asked and max(asked) < stops[-1]["t"]  # held by the slack up to the watch's stop


@pytest.mark.parametrize("why", ["occupied", "direction_unsure"])
def test_a_final_transport_end_stall_does_not_arrive_while_the_delivery_straights_cap_refuses_an_occupied_cell(
        monkeypatch, why):
    """Codex 8.1 impl round 2 P2-2: the end watch stops the transport at its final end; while the loop's C1 cap still
    refuses an occupied cell ahead, the stand to the arrival (and the lowering) starts over -- it arrives a second
    after the last refusal."""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    orig = r.core.permission
    refused = []

    def permission(t, *a, **kw):
        p = orig(t, *a, **kw)
        if r.core.ms.phase == "transport" and r.core.trackers["transport"].remaining_to_goal_m() < 0.03:
            stop_ = stop_of(r)
            if stop_ is not None and stop_.get("reason") == "end_stall" and stop_["t"] < float(t) < stop_["t"] + 0.6:
                p.requested_speed, p.allowed, p.obstacle_hold, p.why = 0.0, 0.0, True, why
                # Codex 8.1 impl round 3 P2-1: the occupied arc refusing one way, the other way's unsure answer the
                # final reason -- the refusal is the traced evidence, not the reason's string
                r.core._limit_trace = {"hold": True, "decided_by": 0, "questions": [  # noqa: SLF001
                    {"asked_mps": 0.02085, "answer": {"branch": "stop_arc", "arc_blocked": "occupied",
                                                      "arc_limit": 0.01857}}]}
                refused.append(float(t))
            elif stop_ is None and float(a[2]) != 0.0:
                p.requested_speed, p.allowed, p.obstacle_hold = 0.0, 0.0, True
                r.core.state["motion_hold"] = "measured_over_allowed"
                r.core.end_hold_t = float(t)
        return p
    monkeypatch.setattr(r.core, "permission", permission)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    rows = [w for w in warnings(r, "endpoint_off_tolerance") if w.get("phase") == "transport"]
    assert refused and rows, (refused[:3], rows)
    assert rows[0]["time_s"] - max(refused) >= 1.0 - 1e-6, (max(refused), rows[0])


def test_a_stops_replan_searches_at_the_limit_alone_the_legs_before_it_kept_their_room():
    """Codex 2026-12-17 P2: the need ends after ten seconds; a first try with steering room in front of the search may use
    them up, so a stopped truck's way is searched for at the full limit at once."""
    import dataclasses

    r = transport_cusp()
    o = r.core.options
    o.planner_config = o.travel_config = dataclasses.replace(o.planner_config, margin_ratio=0.9)
    asked, request = [], r.core._request  # noqa: SLF001
    r.core._request = lambda site, name, payload, *a, **k: (asked.append((site, payload)), request(site, name, payload, *a, **k))[1]  # noqa: E501,SLF001
    run_until(r, lambda rec: any(site == "stop_replan" for site, _ in asked))
    (payload,) = [p for site, p in asked if site == "stop_replan"]
    configs = [*(c for c in (*payload["args"], *payload["tight_args"]) if hasattr(c, "margin_ratio")),
               payload["kwargs"]["travel_config"], payload["tight_kwargs"]["travel_config"]]
    assert len(configs) == 4 and all(c.margin_ratio is None for c in configs)
    assert o.planner_config.margin_ratio == 0.9


def test_a_place_is_where_the_truck_said_it_stopped_whatever_the_hold_released_after_it(monkeypatch):
    """Codex review 2026-12-18: counted before the release and kept after it, a 3 cm correction let a third replan of
    one place through."""
    r = transport_cusp()
    run_until(r, lambda rec: r.core.stop_need is not None)
    stopped = tuple(float(v) for v in r.core.hooks.rear())
    submit = r.core._stop_replan_submit  # noqa: SLF001
    monkeypatch.setattr(r.core, "_stop_replan_submit",  # the release moved the pose by 3 cm before the asking
                        lambda t, rear, sn: submit(t, (float(rear[0]) + 0.03, float(rear[1]), float(rear[2])), sn))
    run_until(r, lambda rec: r.core.stop_replans_used == 1)
    assert r.core.stop_replans_at == [("transport", *stopped[:2])]


def test_an_end_stall_arrival_says_so_with_the_swing_creep_on(monkeypatch):
    """docs/plans/2026-12-18-swing-creep.md (Codex impl round 1 P2-4): the endpoint warning of an end stall names it
    (``end_stall``) when the option is on -- its arrival is otherwise a plain off-tolerance stop; off, the row is as
    it was."""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True,
                     core_options={**ON, "real_swing_creep": True}))
    inject(r, monkeypatch, "end_stall", phase="return_home",
           when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 0.04)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert [(w["phase"], w.get("end_stall")) for w in warnings(r, "endpoint_off_tolerance")] == [("return_home", True)]
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    inject(r, monkeypatch, "end_stall", phase="return_home",
           when=lambda r_: r_.core.trackers["return_home"].remaining_to_goal_m() < 0.04)
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert ["end_stall" in w for w in warnings(r, "endpoint_off_tolerance")] == [False]


NEAR_TRY = {"far": "invalid_goal", "far_tight": None, "near": "expansion_limit", "near_tight": None, "late": False,
            "ladder": [["expansion_limit", 12000, 12000]]}


def test_a_live_leg_whose_near_try_failed_too_says_so_in_the_missions_result():
    """Mock day 30125: five live transport plans said invalid_goal while the near search ran out; the result keeps what
    each try ended with (``live_leg_tries``), the end reason as before."""
    r = transport_cusp()
    asked = []

    def leg(rear):
        asked.append(rear)
        if len(asked) == 1:
            return no_path(None)
        return CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.0)

    r.live_legs = {"transport": leg}
    r.answer_extras = [{"near_try": NEAR_TRY}]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    rows = r.loop.session.results[-1]["live_leg_tries"]  # moved out of the core's state at the mission's end
    assert len(rows) == 1 and rows[0]["phase"] == "transport" and rows[0]["status"] == "no_path"
    assert rows[0]["near_try"] == NEAR_TRY and "live_leg_tries" not in r.core.state


def test_a_stop_replans_answer_keeps_its_near_try():
    r = transport_cusp()
    r.stop_answers = [no_path]
    run_until(r, lambda rec: r.core.stop_need is not None)
    r.answer_extras = [{"near_try": NEAR_TRY}]
    run_until(r, lambda rec: len(r.stop_asked) == 2 or r.core.commands.status in ENDED)
    answers = r.core.state["stop_replans"][0]["answers"]
    assert answers[0]["status"] == "no_path" and answers[0]["near_try"] == NEAR_TRY
    assert all("near_try" not in a for a in answers[1:])


def test_a_carry_with_no_way_yet_goes_on_looking_while_it_stands(monkeypatch):
    """docs/plans/2026-12-24-c-start-without-carry.md (lead 2026-12-24): no way found with the load lifted ends nothing and
    calls nobody -- asked again each second, shown from the fifth on -- and the carry goes on when there is one."""
    r = transport_cusp()
    asked = []

    def leg(rear):
        asked.append(r.now)
        return no_path(None) if len(asked) <= 9 else CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.0)

    r.live_legs = {"transport": leg}
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete") and len(asked) == 10
    rows = warnings(r, "leg_search_goes_on")
    assert [(w["phase"], w["tries"], w["status"]) for w in rows] == [("transport", 5, "no_path")]


def unsearched(r):
    """The rig's plan with its transport and return left unsearched, as C's start asks them."""
    for leg in (r.plan.transport, r.plan.return_home):
        leg.status = "not_searched"
    return r


def test_an_unsearched_leg_is_never_followed_while_its_search_goes_on(monkeypatch):
    """Codex on docs/plans/2026-12-24-c-start-without-carry.md: between two tries the placeholder line is no path -- the
    follower does not run on it (no arrival, no steering), and no goal hold of the SLAM begins for its short length."""
    r = unsearched(transport_cusp())
    core, followed, held, asked = r.core, [], [], {"transport": 0, "return_home": 0}
    follow, hold = core.follow, core.hold_slam

    def no_line(*a, **k):
        followed.append(core.paths[core.ms.phase].status)
        return follow(*a, **k)

    def noted(*a, **k):
        held.append(core.paths[core.ms.phase].status)
        return hold(*a, **k)

    def leg(phase, path):
        def ask_(rear):
            asked[phase] += 1
            return no_path(None) if asked[phase] <= 3 else path(rear)
        return ask_

    monkeypatch.setattr(core, "follow", no_line)
    monkeypatch.setattr(core, "hold_slam", noted)
    r.live_legs = {"transport": leg("transport", lambda rear: CuspPath(float(rear[0]), 1.4, 1.5, -1, yaw_c=0.0)),
                   "return_home": leg("return_home", lambda rear: Path_(float(rear[0]), 0.0, -1))}
    run_until(r, lambda rec: core.commands.status in ENDED)
    assert (core.commands.status, core.commands.end_reason) == ("done", "complete")
    assert asked == {"transport": 4, "return_home": 4}
    assert "not_searched" not in followed and "not_searched" not in held


def test_a_correction_at_the_carry_s_start_asks_no_second_search_for_an_unsearched_leg(monkeypatch):
    """Codex on the same: the release's own replan ends the mission on its first failure; an unsearched leg is planned
    from the released pose anyway."""
    r = unsearched(transport_cusp())
    monkeypatch.setattr(r.core.slam["tracker"], "release", lambda *a, **k: (0.03, 0.0) if not setattr(
        r.core.slam["tracker"], "mode", "tracking") else None)
    sites, request = [], r.core._request
    monkeypatch.setattr(r.core, "_request", lambda site, *a, **k: (sites.append(site), request(site, *a, **k)))
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [site for site in sites if site in ("release", "live_leg")] == ["live_leg"] * 2


def ahead_of(r, kind="transport"):
    return [(n + 1, payload) for n, (name, payload) in enumerate(r.jobs.submitted)
            if name == "leg_ahead" and payload["leg"]["kind"] == kind]


@pytest.mark.parametrize("known", (False, True), ids=("unsearched", "in_the_first_plan"))
def test_the_carry_is_asked_on_the_way_to_the_pallet_and_the_truck_waits_for_nothing(known):
    """docs/plans/2026-12-24-carry-ahead.md: once, from the extract's end; the carry's own request names it. One the first
    plan had is planned again at its start as well: 55 to 110 s of standing on a slow computer (mock day, 2026-12-25)."""
    r = transport_cusp(yaw_c=0.0)
    r = r if known else unsearched(r)
    run_until(r, lambda rec: bool(ahead_of(r)))
    (job, payload), = ahead_of(r)
    assert r.core.ms.phase == "approach" and r.core.pending is None
    run_until(r, lambda rec: r.core.ms.phase == "insert")  # not answered yet: driven to the pallet all the same
    assert len(ahead_of(r)) == 1 and not r.core._wait_open()
    leg, end = payload["leg"], r.core.paths["extract"].poses[-1]
    assert leg["kind"] == "transport" and (leg["args"][1].x_m, leg["args"][1].y_m) == (float(end[0]), float(end[1]))
    r.jobs.answers[job] = (True, {"status": "success", "wall_s": 6.0})
    r.answer_extras = [{"ahead": "taken"}]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert (r.core.commands.status, len(ahead_of(r))) == ("done", 1)
    legs = [p for name, p in r.jobs.submitted if name == "leg"]
    assert [p.get("ahead") for p in legs if p["kind"] == "transport"] == [payload["tag"]]
    if not known:
        back = ahead_of(r, "return")[-1][1]
        assert [p["ahead"] for p in legs if p["kind"] == "return"] == [back["tag"]] != [payload["tag"]]
    row = r.loop.session.results[-1]["carry_ahead"]
    assert (row["status"], row["wall_s"], row["used"]) == ("success", 6.0, "taken")


def test_a_carry_never_driven_is_not_asked_ahead():
    r = unsearched(transport_cusp(yaw_c=0.0))
    r.core.options.s10_stop_at_lift = True
    run_until(r, lambda rec: r.core.ms.phase == "lift" or r.core.commands.status in ENDED)
    assert not ahead_of(r)


def test_a_plan_somebody_waits_for_does_not_stand_behind_the_one_ahead():
    r = unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r)))
    (job, _), = ahead_of(r)
    r.core._request("withdraw", "withdraw", {}, r.now / 1e9, (0.0, 0.0, 0.0), None, {"stage": "before_lower"})
    assert r.jobs.discarded == [job] and r.core.aheads["transport"].row["status"] == "discarded"


def test_nothing_is_looked_for_ahead_between_two_tries_of_a_plan_the_truck_stands_for():
    """Codex: the next try would have to end that search first, and the worker with it."""
    r = unsearched(transport_cusp(yaw_c=0.0))
    r.core.stop_need = need = {"phase": "approach"}
    held = r.core._stop_need_owned
    r.core._stop_need_owned = lambda t: False
    for _ in range(5):
        r.core._carry_ahead(r.now / 1e9)
    assert r.core.stop_need is need and not ahead_of(r)
    r.core.stop_need, r.core._stop_need_owned = None, held
    run_until(r, lambda rec: bool(ahead_of(r)))


def test_a_carry_not_found_is_looked_for_again_in_the_approach_alone_and_the_way_back_meanwhile():
    """Codex: one begun again as the forks go in may still run when the truck stands for the carry."""
    r = return_unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r)))
    (job, _), = ahead_of(r)
    r.jobs.answers[job] = (True, {"status": "no_path", "wall_s": 1.0})
    run_until(r, lambda rec: bool(ahead_of(r, "return")))
    assert r.core.ms.phase == "approach" and len(ahead_of(r)) == 1
    answer_ahead(r, "success")
    r.core.aheads["transport"].ended -= 60.0
    run_until(r, lambda rec: len(ahead_of(r)) == 2)
    assert r.core.ms.phase == "approach"

    def never(rec):
        r.jobs.answers.setdefault(ahead_of(r)[-1][0], (True, {"status": "no_path", "wall_s": 1.0}))
        return r.core.ms.phase == "insert"
    run_until(r, never)
    r.tick()
    r.core.aheads["transport"].ended -= 60.0
    tried = len(ahead_of(r))
    run_until(r, lambda rec: r.core.ms.phase == "lift")
    assert len(ahead_of(r)) == tried


def test_a_pause_in_the_insert_ends_the_search_ahead_and_the_resumed_one_asks_its_own():
    """Codex: the paused mission's search went on in the worker, and the resumed one's stood behind it."""
    r = unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r)))
    (job, first), = ahead_of(r)
    r.core.commands.mission_gen += 1  # what a pause does to it
    r.tick()
    assert r.jobs.discarded == [job]
    (_, _), (_, second) = ahead_of(r)
    assert second["tag"][0] == first["tag"][0] + 1 and r.core.aheads["transport"].row.get("status") is None


def test_a_carry_planned_ahead_is_not_taken_from_farther_off_than_a_plan_may_be(monkeypatch):
    """Codex: 19 mm when asked and 19 mm more when taken; the drift allowed is counted from the path's own start."""
    r = unsearched(transport_cusp(yaw_c=0.0))
    off, dropped, drop = [0.03, 0.0], [], r.core._drop
    monkeypatch.setattr(r.core, "_drop", lambda p, t, why, **k: (dropped.append((p.site, why)), drop(p, t, why, **k)))
    r.live_legs = {**r.live_legs, "transport": lambda rear: CuspPath(float(rear[0]) + (off.pop(0) if off else 0.0), 1.4, 1.5,
                                                                    -1, yaw_c=0.0)}
    r.answer_extras = [{"ahead": "taken"}, {"ahead": "start"}]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.status == "done"
    assert dropped == [("live_leg", "drift")]
    assert r.loop.session.results[-1]["carry_ahead"]["used"] == "start"


# --- docs/plans/2026-12-25-return-ahead.md -----------------------------------------------------------------------------
def return_unsearched(r):
    r.plan.return_home.status = "not_searched"
    r.warned = []
    r.core.hooks.warn = lambda t, kind, values, key=None: r.warned.append((kind, r.core.ms.phase, values, key))
    return r


def answer_ahead(r, status, wall_s=3.0):
    r.jobs.answers[ahead_of(r, "return")[-1][0]] = (True, {"status": status, "wall_s": wall_s})


def test_a_way_found_ahead_goes_along_with_the_legs_own_request_and_outlives_the_worker():
    r = unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r)))
    (job, payload), = ahead_of(r)
    way = {"result": SimpleNamespace(success=True, status="success")}
    r.jobs.answers[job] = (True, {"status": "success", "wall_s": 6.0, "answer": way})
    r.tick()
    r.jobs.restarts = 1  # a plan the truck waited for ended another search
    r.answer_extras = [{"ahead": "taken"}]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.status == "done" and len(ahead_of(r)) == 1
    leg = next(p for name, p in r.jobs.submitted if name == "leg" and p["kind"] == "transport")
    assert leg["ahead"] == payload["tag"] and leg["ahead_answer"] is way
    assert "answer" not in r.loop.session.results[-1]["carry_ahead"]


def test_the_way_back_is_looked_for_once_the_carry_is_driven_and_named_when_it_is_driven():
    r = return_unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r, "return")))
    (_, payload), = ahead_of(r, "return")
    assert r.core.ms.phase == "transport" and r.core.pending is None and len(ahead_of(r)) == 1
    start, end = payload["leg"]["args"][1], r.core.paths["withdraw"].poses[-1]
    assert (start.x_m, start.y_m) == (float(end[0]), float(end[1]))
    answer_ahead(r, "success")
    r.answer_extras = [{"ahead": "taken"}]
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    assert r.core.commands.status == "done"
    legs = [p for name, p in r.jobs.submitted if name == "leg"]
    assert [p.get("ahead") for p in legs][1] == ahead_of(r, "return")[-1][1]["tag"]
    row = r.loop.session.results[-1]["return_ahead"]
    assert (row["status"], row["used"]) == ("success", "taken")
    assert not [w for w in r.warned if w[0] == "return_not_found_yet"]


def test_a_way_back_not_found_is_looked_for_again_and_the_pallet_is_put_down_all_the_same():
    """Lead 2026-12-25: until the pallet is down the truck goes on; the page says that the way back is still looked for."""
    r = return_unsearched(transport_cusp(yaw_c=0.0))
    seen = set()

    def none_yet(rec):
        for job, _ in ahead_of(r, "return"):
            if job not in seen and r.core.ms.phase != "return_home":
                seen.add(job)
                r.jobs.answers[job] = (True, {"status": "no_path", "wall_s": 1.0})
        return r.core.commands.status in ENDED
    run_until(r, none_yet)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert len(seen) >= 3
    told = [w for w in r.warned if w[0] == "return_not_found_yet"]
    assert told and {w[1] for w in told} == {"lower"} and len({w[3] for w in told}) == 1


def test_a_worker_started_anew_has_forgotten_the_way_and_is_asked_again():
    r = return_unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r, "return")))
    answer_ahead(r, "success")
    for _ in range(5):
        r.tick()
    assert len(ahead_of(r, "return")) == 1
    r.jobs.restarts = 1
    r.tick()
    assert len(ahead_of(r, "return")) == 2


def test_a_plan_the_truck_waits_for_ends_the_search_for_the_way_back_and_it_is_asked_again_later():
    r = return_unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r, "return")))
    (job, _), = ahead_of(r, "return")
    r.core._request("withdraw", "withdraw", {}, r.now / 1e9, (0.0, 0.0, 0.0), None, {"stage": "before_lower"})
    assert r.jobs.discarded[-1] == job
    r.core._drop(r.core.pending, r.now / 1e9, "test", count=False)
    t0 = r.now
    run_until(r, lambda rec: len(ahead_of(r, "return")) == 2)
    assert (r.now - t0) / 1e9 >= r.core.AHEAD_AGAIN_S - 0.1


def test_a_search_still_going_on_from_where_the_truck_does_not_stand_is_not_waited_for():
    """Codex: 3 cm off, its answer could not be used and the worker had to end it first."""
    r = return_unsearched(transport_cusp(yaw_c=0.0))
    run_until(r, lambda rec: bool(ahead_of(r, "return")))
    (job, payload), = ahead_of(r, "return")
    x, y, yaw = r.core.aheads["return_home"].row["start"]
    assert r.core._ahead_tag("return_home", (x + 0.01, y, yaw)) == {"ahead": payload["tag"]}
    ahead = lambda d, w=0.0: (x + d * np.cos(yaw) - w * np.sin(yaw), y + d * np.sin(yaw) + w * np.cos(yaw), yaw)  # noqa: E731
    assert r.core._ahead_tag("return_home", ahead(0.03)) == {"ahead": payload["tag"]}  # its way is begun there
    assert r.core._ahead_tag("return_home", ahead(0.0, 0.03)) == {} == r.core._ahead_tag("return_home", ahead(0.12))
    r.core._request("live_leg", "leg", {}, r.now / 1e9, ahead(0.12), None, {"leg": "return_home"})
    # the carry's own search, never answered here, ended where the truck asked for the carry
    assert r.jobs.discarded == [ahead_of(r)[0][0], job]


def test_a_search_for_the_way_back_only_just_begun_is_not_told_as_not_found():
    """Mock rah1 (ws1 32700): the put-down moved the way's start, the new search was 0.3 s old and the page said not found."""
    r = return_unsearched(transport_cusp(yaw_c=0.0))
    known = {"status": "success"}

    def answer(rec):
        for job, _ in ahead_of(r, "return"):
            r.jobs.answers.setdefault(job, (True, {**known, "wall_s": 1.0}))
        if r.core.ms.phase == "lower" and known:
            known.clear()
            row = r.core.aheads["return_home"].row
            row["start"] = [v + 0.05 for v in row["start"]]  # asked anew from here on
        return r.core.ms.phase == "lower"
    run_until(r, answer)
    for _ in range(3):
        r.tick()
    a = r.core.aheads["return_home"]
    assert r.core.ms.phase == "lower" and a.row.get("status") is None and a.row["tries"] == 2
    assert not [w for w in r.warned if w[0] == "return_not_found_yet"]
    a.lacking -= r.core.AHEAD_AGAIN_S
    r.tick()
    assert [w[1] for w in r.warned if w[0] == "return_not_found_yet"] == ["lower"]


@pytest.mark.parametrize("seen", [False, True])
def test_an_extract_held_near_its_end_by_what_nobody_has_seen_ends_there_and_the_load_goes_on(monkeypatch, seen):
    """docs/plans/2026-12-27-insert-from-near.md (mock r1_d0_055b): 3.3 cm before the extract's end the stop arc met
    cells never seen, and the stage stood there until it timed out. The end watch ends it where the truck stands, warned;
    the transport goes on, whatever comes into view behind it meanwhile (Codex). Something seen there from the start
    (``seen``) is waited for as before."""
    r = straight(Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON))
    orig = r.core.permission

    def permission(t, *a, **kw):
        p = orig(t, *a, **kw)
        if r.core.ms.phase == "extract" and r.core.trackers["extract"].remaining_to_goal_m() < 0.035:
            p.requested_speed, p.allowed, p.obstacle_hold, p.why = 0.0, 0.0, True, "measured_over_allowed"
            r.core.state["motion_hold"] = "measured_over_allowed"
            stop = r.core.hooks.cusp_monitor().stop
            now = seen or (stop is not None and float(t) > stop["t"])  # comes into view once the stop is decided
            r.core._limit_trace = {"questions": [{"asked_mps": 0.0168, "direction": -1, "answer": {  # noqa: SLF001
                "branch": "stop_arc", "arc_blocked": "occupied" if now else "unknown", "arc_limit": 0.0157,
                "path_blocked": None, "reached_end": True}}]}
            r.core.end_hold_t = float(t) if r.core._unknown_past_end() else None  # noqa: SLF001
        return p
    monkeypatch.setattr(r.core, "permission", permission)
    if seen:  # the way out's time only warns now (2026-12-28): it stands for what is there
        run_until(r, lambda rec: r.core.ms.phase == "extract")
        r.tick(3500)
        assert (r.core.commands.status, r.core.ms.phase) == ("running", "extract")
        assert not [w for w in warnings(r, "endpoint_off_tolerance") if w["phase"] == "extract"]
        return
    run_until(r, lambda rec: r.core.commands.status in ENDED)
    rows = [w for w in warnings(r, "endpoint_off_tolerance") if w["phase"] == "extract"]
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    stop, = [s for s in r.core.hooks.cusp_monitor().records if s.get("phase") == "extract"]
    assert stop["reason"] == "end_stall" and stop["end_hold"] is True
    assert len(rows) == 1 and rows[0]["way_left_m"] <= 0.036 and rows[0]["time_s"] - stop["t"] >= 1.0 - 1e-6
    assert r.stop_asked == []


def test_the_way_home_is_asked_for_as_near_to_a_wall_as_a_mission_may_begin(monkeypatch):
    """Scenario round of 2026-12-30: set off 30 cm beside a wall, home was refused 26 times over 22 min."""
    r, asked = return_cusp(0.15), []
    orig = r.core._request
    monkeypatch.setattr(r.core, "_request", lambda site, name, payload, *a, **k: asked.append((site, payload)) or orig(site, name, payload, *a, **k))
    run_until(r, lambda rec: any(site == "stop_replan" for site, _ in asked))
    kinds = {(site, p["kind"]): p.get("begins") for site, p in asked if site in ("live_leg", "stop_replan")}
    assert kinds[("stop_replan", "return")] is True and kinds.get(("live_leg", "return"), True) is True
    assert not any(begins for (_, kind), begins in kinds.items() if kind == "transport")
