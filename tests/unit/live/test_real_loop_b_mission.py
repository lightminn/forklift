"""10b-2 (docs/plans/2026-12-06-recognition-bc-open.md): the B approach-only mission in the rig -- kind per submit,
B's own start reference, the bound operator confirmation, ``plan_approach``, the approach-only install, the end
``done / approach_only_done`` and A's speed cap."""

import math
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import Disarm, Drive, Mode

from real_loop_rig import Plan
from test_real_loop_console import ask
from test_real_loop_recognition import PID, b_registered, rig, submit_


def run_until(r, cond, limit=4000):
    for _ in range(limit):
        r.tick()
        if cond():
            return
    raise AssertionError(f"not reached: phase {r.core.ms.phase} status {r.core.commands.status} "
                         f"end {r.core.commands.end_reason} permit {r.permit.state}")


def confirm(r, reg, **extra):
    st = r.loop.real_status(r.now)
    bc = st["b_confirm"]
    assert bc and bc["pallet_id"] == PID and isinstance(bc["key"], str), bc
    if bc.get("relook") is True:  # c-relook 2.2: as the console, the shown relook moves are confirmed with it
        extra.setdefault("relook", True)
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=st["still_serial"], b_key=bc["key"], **extra)
    assert ok["t"] == "ack" and ok["scope"] == "approach", ok
    return ok


LENS_TO_TIP = 0.33  # the measured chassis with the nominal mount (fork tip 0.95, lens 0.619 in base_link)


def b_rig(**kw):
    """The recognition rig with the bundled shape (0.30 x 0.42 m) and the lens 0.33 m behind the fork tip; the fake
    worker answers B with a straight approach to the stand of the registered pose."""
    from types import SimpleNamespace

    from forklift_core.live import real_run as rr

    # the production adoption hook of an operating run (Codex 10b-2 impl round 1 P1-1), not the rig's no-op
    kw.setdefault("started_of", lambda geometry: rr._case_a_started(SimpleNamespace(  # noqa: SLF001
        cfg=SimpleNamespace(start_rear=(0.0, 0.0, 0.0), check_pallet_pose=(3.0, 0.0, 0.0)), geometry=geometry)))
    r = rig(**kw)
    g = r.core.geometry
    r.loop.recognition.s.camera_xy = (g.axle_to_fork_tip_m - 0.2 - LENS_TO_TIP, 0.0)
    for kind in list(r.core.targets.shapes):
        r.core.targets.shapes[kind] = (0.30, 0.42)
    stand_off = g.axle_to_fork_tip_m + 0.15 + 0.8 - LENS_TO_TIP
    r.stand_x = r.ranges.rows[PID][0].x - stand_off
    r.plan = Plan(approach_to=r.stand_x)
    return r


def far_rig(more_m=2.0, late=True):
    """The pallet ``more_m`` farther, so B's way (about 2.2 m) is longer than a hold may go; the real SLAM tracker."""
    from dataclasses import replace

    r = b_rig(rig_kw={"reloc": True, "core_options": {"known_approach_late_hold": late}})
    r.reads.ahead += more_m
    s = r.loop.recognition.s
    s.decision = {**s.decision, "b_distance_max_m": s.decision["b_distance_max_m"] + more_m}
    at, *rest = r.ranges.rows[PID]
    r.ranges.rows[PID] = (replace(at, x=at.x + more_m), *rest)
    r.stand_x += more_m
    r.plan = Plan(approach_to=r.stand_x)
    return r


def drive_drifting(r, drift_m=0.0002):
    """B's drive with the wheels reading short by ``drift_m`` a tick, which the SLAM's correction makes up: per tick
    (hold mode, the applied correction, the rear in the map, the odometry, what is left of the way)."""
    rows = []
    for _ in range(6000):
        r.tick()
        if r.core.ms is not None and r.core.ms.phase == "approach" and r.loop._rear_now is not None:  # noqa: SLF001
            r.slam.correction = (r.slam.correction[0] + drift_m, 0.0, 0.0)
            rows.append((r.tracker.mode, tuple(r.tracker.applied[0]), tuple(r.loop._rear_now),  # noqa: SLF001
                         tuple(r.loop.odom_pose), r.core.trackers["approach"].remaining_to_goal_m(),
                         r.tracker.hold_travel_m))
        if ended(r):
            return rows
    raise AssertionError((stages(r), rows[-1:]))


def b_ready(r):
    reg = b_registered(r)
    confirm(r, reg)
    return reg


def b_submitted(r):
    reg = b_ready(r)
    reply = submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])
    assert reply["t"] == "ack", reply
    return reg


def say_submit(r, reg, ticks=5):
    """A submit's refusal: the arbiter's reject reason at receipt, or the reason the preparation ended it with."""
    rid = r.say("mission_submit", pallet_id=PID, destination_id="D-S10", targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"])
    for _ in range(ticks):
        r.tick()
        for m in r.console_out:
            if m.get("request_id") == rid and m.get("t") == "reject":
                return m["reason"]
        if r.core.commands.status in ("cancelled", "failed"):
            return r.core.commands.end_reason
    return None


def ended(r):
    return r.core.commands.status in ("done", "failed", "cancelled", "recovery_required")


def stages(r):
    return [e["to"] for e in r.core.state["transitions"]]


def test_a_b_submit_is_accepted_planned_approach_only_and_ends_done_once():
    r = b_rig()
    events = []
    r.loop.events = events.append
    kept = []
    restore_ = r.core.baseline.restore

    def keeping(core):  # the mission's keys handed to the record at its end (reset after: Codex round 1 P3)
        out = restore_(core)
        kept.append(out)
        return out

    r.core.baseline.restore = keeping
    reg = b_submitted(r)
    run_until(r, lambda: ended(r))
    b_state = next(k["state"]["b_approach"] for k in kept if "b_approach" in k.get("state", {}))
    assert "b_approach" not in r.core.state
    cmds = r.core.commands
    assert (cmds.status, cmds.end_reason) == ("done", "approach_only_done"), (cmds.status, cmds.end_reason)
    assert stages(r) == ["approach", "approach_stopped"]
    jobs = [name for name, _ in r.jobs.submitted]
    assert "plan_approach" in jobs and "plan_transport" not in jobs
    assert set(r.core.paths) == {"approach"} and set(r.core.trackers) == {"approach"}
    assert b_state["kind"] == "B" and "arrival" in b_state
    (ev,) = [e for e in events if e.get("t") == "b_mission"]
    assert ev["register_serial"] == reg["register_serial"] and ev["b"]["c_stop_nominal_m"] == pytest.approx(0.8)
    # the planner stops the lens as far out as the (possibly moved) stand puts it (round 5 P2)
    assert ev["b"]["c_stop_distance_m"] == pytest.approx(0.8 + ev["b"]["stand_moved_back_m"])
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    results = r.loop.session.results
    assert [(e["outcome"], e["reason"]) for e in results] == [("done", "approach_only_done")]


def test_b_never_waits_for_a_d5_first_frame_or_builds_a_pocket_check():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: ended(r))
    assert r.core.pocket.get("check") is None
    assert "first_frame" not in r.core.state.get("pocket_check", {})


def test_nothing_moves_after_the_approach_only_end():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: ended(r))
    k = len(r.transport.sent)
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    sent = [m for _, _, _, m in r.transport.sent[k:]]
    drives = [m for m in sent if isinstance(m, Drive)]
    assert all(m.left_wheel_rad_s == 0.0 == m.right_wheel_rad_s for m in drives)
    assert any(isinstance(m, Disarm) for _, _, _, m in r.transport.sent[k - 1:]) or r.mcu.mode == Mode.DISARMED


def test_a_step_nearer_to_read_is_at_015_where_its_stop_fits_and_the_file_takes_it_back(tmp_path):
    """Lead 2026-12-30: 0.15 m/s on the short moves nearer the pallet alone, as far as the stop from it fits the outline and
    the confirmed area at every place (the write check's own question); the move back and the off file keep the low speed."""
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.core.mission_kind == "B")
    loop, read = r.loop, r.loop._b_read_at
    low, near = loop._b_speed_cap(), loop.NEAR_STEP_MPS
    assert low < near == 0.15 < loop.max_speed_mps
    loop._b_sweep_at = lambda v: None
    for step, cap in ((0.1, near), (-0.1, low)):
        loop.frozen.b["relook_m"] = step
        assert loop._speed_cap() == pytest.approx(cap)
    loop.frozen.b["relook_m"] = 0.1
    for room in (0.0, low, 0.08, 0.11, near):
        loop._b_sweep_at = lambda v, room=room: None if v <= read(room) + 1e-9 else "b_sweep_bound"
        cap = loop._speed_cap()
        assert low <= cap <= max(low, room) + 1e-9 and cap >= room - (near - low) / 8 - 1e-9, room
    loop._b_sweep_at = lambda v: None
    loop.slow_steps_file = tmp_path / "slow_near_steps"
    assert loop._speed_cap() == pytest.approx(near)
    loop.slow_steps_file.touch()
    loop.frozen = replace(loop.frozen)  # the next move reads the file, not the one on the way
    assert loop._speed_cap() == pytest.approx(low)


def test_b_drives_at_the_sessions_cap_where_its_stop_fits_and_slower_where_it_does_not():
    """Lead 2026-12-24: 0.06 m/s at the pallet alone. On the way B takes the fastest speed whose stop still fits
    (``_b_sweep_at``, what the write check asks), so none of its pieces is refused for its speed."""
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.core.mission_kind == "B")
    loop, read = r.loop, r.loop._b_read_at
    low, full, sweep = loop._b_speed_cap(), loop.max_speed_mps, loop._b_sweep_at
    assert loop._speed_cap() == pytest.approx(full) and full > low
    for room in (0.0, low, 0.08, 0.11, full):  # the fastest speed whose stop fits here
        loop._b_sweep_at = lambda v, room=room: None if v <= read(room) + 1e-9 else "b_sweep_bound"
        cap = loop._speed_cap()
        assert low <= cap <= max(low, room) + 1e-9 and cap >= room - (full - low) / 8 - 1e-9, room
    loop._b_sweep_at = lambda v: None
    loop._b_sweep_at, before = sweep, len(r.transport.sent)
    run_until(r, lambda: ended(r), limit=4000)
    radius = r.loop.kin.cfg.wheel_radius_m[0]
    sent = [abs(m.left_wheel_rad_s + m.right_wheel_rad_s) / 2 * radius for _, _, _, m in r.transport.sent[before:]
            if isinstance(m, Drive)]
    assert low * 1.3 < max(sent) <= full * 1.01

def test_a_b_submit_needs_the_bound_approach_confirmation_even_with_the_bypass():
    r = b_rig()
    on, _ = ask(r, "check_bypass", check="operator_start", on=True)
    assert on["t"] == "ack"
    r.tick()
    reg = b_registered(r)
    assert say_submit(r, reg) == "operator_start_unconfirmed"  # the bypass skips the receipt check, not this one


def test_a_re_registration_needs_a_new_confirmation():
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    reg2 = b_registered(r)  # observed and registered again at the same pose: a new serial
    assert reg2["register_serial"] != reg["register_serial"]
    assert say_submit(r, reg2) == "not_ready:operator_start:unconfirmed"  # the old one was for serial 1


def test_b_off_its_own_start_is_warned_and_goes_on():
    """B's reference is the range's b_observe_rear (the rig: the stand pose), not the tape start. Hardware-day review 18
    (lead 2026-12-08): 0.11 m off it is one ``start_off_mission`` warning (case B, the residual and the tolerance) and
    the mission goes on."""
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    rec, ref = r.loop.recognition, r.loop.recognition.b_start_rear
    # the start reference alone moved (moving the range row would change B's geometry: b_geometry_changed)
    rec.b_start_rear = lambda pid: None if ref(pid) is None else (ref(pid)[0] - 0.11, ref(pid)[1], ref(pid)[2])
    assert say_submit(r, reg) is None
    assert r.core.commands.status in ("accepted", "preparing", "running"), r.core.commands.end_reason
    w = [x for x in r.loop.warnings if x["kind"] == "start_off_mission"]
    assert len(w) == 1, w
    assert w[0]["case"] == "B" and w[0]["start_m"] == pytest.approx(0.11, abs=1e-6) and w[0]["tol_m"] == 0.10


def test_b_without_its_start_reference_is_refused():
    """Review 18: a missing reference (or pose) still refuses -- nothing to measure the residual from."""
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    r.loop.recognition.b_start_rear = lambda pid: None
    assert say_submit(r, reg) == "not_at_start"
    assert not [x for x in r.loop.warnings if x["kind"] == "start_off_mission"]


def test_a_c_registration_submit_stays_closed_with_the_switch_shut(monkeypatch):
    from forklift_core.live import real_recognition as rreco

    monkeypatch.setattr(rreco, "C_MISSION_OPEN", False)  # 10b-3b-2 opened C; the switch still closes it
    r = b_rig()
    reg = b_registered(r)
    rec = r.loop.recognition
    o = rec.origin[PID]
    o.stage = "C"
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["reason"] == \
        "c_mission_not_open"


def test_missing_b_clearance_refuses_the_preparation():
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    r.loop.recognition.s.b_bounds = None
    assert say_submit(r, reg) == "b_inputs:clearance_unknown"  # round 2 P3: under the head with a text


# --- 10b-2 bounds in the loop -------------------------------------------------------------------------------------------
def test_the_b_mission_record_says_the_localization_bound_is_unqualified():
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    r.tick(2)
    (ev,) = [e for e in events if e.get("t") == "b_mission"]
    assert "slam_bound_unqualified" in ev["warnings"]
    assert ev["b"]["hull"] and ev["b"]["area"] and ev["b"]["bounds"]["cross_track_max_m"] == 0.10


@pytest.mark.parametrize("limit", [0.0, 0.06])
def test_the_way_to_the_stand_is_asked_at_the_permissions_clearance_too_with_its_option(limit):
    r = b_rig(rig_kw={"core_options": {"real_permit_clearance_m": limit}})
    b_submitted(r)
    r.tick(2)
    p = [p for name, p in r.jobs.submitted if name == "plan_approach"][-1]
    assert p["kwargs"].get("permit_clearance_m") == (limit or None)


def test_the_search_is_asked_for_the_reach_the_adoption_asks_for():
    """The search's rectangle is grown by what the stop's reach is more than its clearance; the adoption's, the gate's and
    the record's stay the range rectangle itself (HIL 2026-12-23: a turned pallet's way was found, then refused)."""
    from forklift_core.planning import b_approach as ba
    from forklift_core.planning.geometry import Rectangle

    r = b_rig()
    b_submitted(r)
    r.tick(2)
    b = r.loop.frozen.b
    p = [p for name, p in r.jobs.submitted if name == "plan_approach"][-1]
    asked, hull = p["kwargs"]["pickup_obstacle"], Rectangle(*b["hull"])
    clearance = min(r.core.options.planner_config.clearance_m, (b["c_stop_distance_m"] - b["lens_to_fork_tip_m"]) / 2)
    assert asked == ba.search_hull(hull, b["hull_reach_m"], clearance)
    grown = asked.length_m - hull.length_m
    assert grown == pytest.approx(2 * max(0.0, b["hull_reach_m"] + ba.HULL_REACH_ROOM_M - clearance))


def test_a_stand_too_near_the_range_rectangle_is_b_fork_clearance():
    r = b_rig()
    r.plan = Plan(approach_to=r.stand_x + 0.15)  # the planned end 0.15 m past the stand: the tips at the rectangle
    assert say_submit(r, b_ready(r), ticks=8) == "b_fork_clearance"
    assert r.permit.state != ra.DRIVING


class Detour(Plan):
    """A plan whose first pose lies 1 m behind the start (on the same line): outside the confirmation's envelope,
    yet one the rig's truck follows from where it stands."""

    def __init__(self, approach_to):
        super().__init__(approach_to=approach_to)
        self.approach.poses[0, 0] = -1.0


def test_a_plan_outside_the_confirmed_area_is_refused_then_runs_once_its_preview_is_confirmed():
    r = b_rig()
    r.plan = Detour(r.stand_x)
    assert say_submit(r, b_ready(r), ticks=8) == "b_plan_changed"
    prev = r.loop.real_status(r.now)["b_preview"]
    assert prev and prev["pallet_id"] == PID and len(prev["hash"]) == 16
    # the operator reviews the shown plan and confirms it by its hash; the resubmit adopts and ends done
    reg = b_registered(r)
    confirm(r, reg, b_preview=prev["hash"])
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["t"] == "ack"
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")


def test_a_preview_confirmed_for_another_plan_does_not_open_this_one():
    r = b_rig()
    r.plan = Detour(r.stand_x)
    assert say_submit(r, b_ready(r), ticks=8) == "b_plan_changed"
    reg = b_registered(r)
    st = r.loop.real_status(r.now)
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=st["still_serial"],
                b_key=st["b_confirm"]["key"], b_preview="0" * 16)
    assert ok["t"] == "reject" and ok["reason"] == "b_preview_changed", ok


def test_a_sweep_reaching_the_rectangle_stops_the_moving_frame():
    r = b_rig()
    r.plan = Plan(approach_to=r.stand_x)
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.loop.frozen is not None)
    fz = r.loop.frozen
    fp = r.core.geometry.unloaded_footprint
    tip = r.loop._rear_now[0] + fp.front_m
    hull = (tip + 0.005 + 0.25, 0.0, 0.5, 1.0, 0.0)  # its near face 5 mm ahead of the tips
    r.loop.frozen = type(fz)(**{**fz.__dict__, "b": {**fz.b, "hull": hull}})
    run_until(r, lambda: ended(r))
    assert r.core.commands.end_reason != "approach_only_done"
    assert any("b_sweep_bound" in str(getattr(rec, "reason", "")) for rec in r.loop.records), \
        [getattr(rec, "reason", None) for rec in r.loop.records[-5:]]


def _reads_fast(r, when):
    """The wheels read 0.5 m/s, a stop that fits nowhere here, on every write ``when(the axle's x)`` says so."""
    loop, had = r.loop, r.loop._b_motion_mps  # noqa: SLF001
    loop._b_motion_mps = lambda booked: 0.5 if when(float(loop._rear_now[0])) else had(booked)  # noqa: SLF001


def test_a_stop_that_does_not_fit_for_the_reading_of_a_moment_holds_the_approach_and_it_goes_on():
    """Lead 2026-12-25: the insert goes on where only the speed of a moment does not fit; the approach ended there."""
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.loop.frozen is not None and r.loop._rear_now is not None)
    rows, events = [], r.loop.events
    r.loop.events = lambda e: (rows.append(e), None if events is None else events(e))[1]
    x0, left = float(r.loop._rear_now[0]), [40]  # noqa: SLF001

    def when(x):
        if x < x0 + 0.05 or left[0] <= 0:
            return False
        left[0] -= 1
        return True

    _reads_fast(r, when)
    run_until(r, lambda: ended(r), limit=8000)
    assert r.core.commands.end_reason == "approach_only_done", r.core.commands.end_reason
    assert left[0] == 0 and [e for e in rows if e["t"] == "gate" and e["verdict"] == "wait:approach_speed:wait"]
    assert "b_over_speed" not in r.core.state  # never into the next mission
    got = [e for e in rows if e["t"] == "mission_result"][-1]["b_over_speed"]
    assert 1 <= got["held"] <= r.loop.INSERT_HOLDS_END and got["most_mps"] == pytest.approx(0.5)


def test_without_a_sample_to_hold_at_the_approach_ends_as_before():
    """Codex 2026-12-25: a held tick without a STATE sends no zero frame, and the board drives on at its last command."""
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.loop.frozen is not None and r.loop._rear_now is not None)
    x0 = float(r.loop._rear_now[0])  # noqa: SLF001
    _reads_fast(r, lambda x: x >= x0 + 0.05)
    had, asked = r.loop._hold_sample, []  # noqa: SLF001

    def none_when_fast(*a):
        asked.append(1)
        return (None, "no_state") if float(r.loop._rear_now[0]) >= x0 + 0.05 else had(*a)  # noqa: SLF001

    r.loop._hold_sample = none_when_fast  # noqa: SLF001
    run_until(r, lambda: ended(r), limit=8000)
    assert asked and r.core.commands.end_reason != "approach_only_done"
    assert not (r.core.state.get("b_over_speed") or {}).get("held")


@pytest.mark.parametrize("bypass", [(), ("f1",)])
def test_an_approach_held_again_and_again_in_one_place_ends_as_before(bypass):
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.loop.frozen is not None and r.loop._rear_now is not None)
    x0, asked, events = float(r.loop._rear_now[0]), [], r.loop.events  # noqa: SLF001
    here = lambda: (r.core.state.get("b_over_speed") or {}).get("here", 0)  # noqa: E731
    results, cap = [], r.loop._speed_cap  # noqa: SLF001

    def with_bypass():
        r.loop._tick_bypass = frozenset({*r.loop._tick_bypass, *bypass})  # noqa: SLF001
        return cap()

    r.loop._speed_cap = with_bypass  # noqa: SLF001
    r.loop.events = lambda e: (asked.append((here(), r.loop._speed_cap())) if e["t"] == "frame_queued" and e["purpose"] == "drive" else None,
                               results.append(e) if e["t"] == "mission_result" else None,
                               None if events is None else events(e))[2]
    _reads_fast(r, lambda x: x >= x0 + 0.05)
    run_until(r, lambda: ended(r), limit=8000)
    assert r.core.commands.end_reason != "approach_only_done"
    assert any("b_sweep_bound" in str(getattr(rec, "reason", "")) for rec in r.loop.records)
    assert results[-1]["b_over_speed"]["here"] == r.loop.INSERT_HOLDS_END + 1
    push = r.loop.INSERT_HOLDS_PUSH
    assert min(v for n, v in asked if 0 < n < push) > r.loop.INSERT_SLOW_MPS == max(v for n, v in asked if n >= push)


def _back_and_across():
    """Back 0.6 m straight, then forward over the same ground at a slant: the two legs cross 0.3 m behind the start."""
    back = np.column_stack([-np.linspace(0.0, 0.6, 13), np.zeros(13), np.zeros(13)])
    yaw = math.radians(20.0)
    on = np.linspace(0.04, 0.8, 20)
    fwd = np.column_stack([-0.6 + on * math.cos(yaw), -0.1092 + on * math.sin(yaw), np.full(20, yaw)])
    return np.vstack([back, fwd]), np.r_[-np.ones(13, int), np.ones(20, int)]


@pytest.mark.parametrize("leg, rear, off", [
    (0, (-0.30, 0.0004, 0.004), False),  # on the leg driven; the later leg's segment is nearer there, 20 deg turned
    (0, (-0.30, 0.0004, math.radians(20.0)), True),  # turned as that later leg is: not on the leg driven
    (0, (-0.30, 0.12, 0.0), True),
    (1, (-0.30, 0.0004, math.radians(20.0)), False),
    (1, (-0.30, 0.0004, 0.004), True),
])
def test_bs_off_path_is_judged_on_the_leg_it_drives(leg, rear, off):
    """A way that passes the same ground twice: the nearest segment of the whole path was another leg's, and a truck on
    its path was ended ``b_off_path`` 4 cm after it set off (HIL 2026-12-23, a pallet turned 25 deg)."""
    from forklift_core.live.real_loop import RealLoop

    poses, directions = _back_and_across()
    tracker = SimpleNamespace(leg_index=leg, leg_start_index=(0, 12)[leg], leg_end_index=(12, 32)[leg])
    loop = SimpleNamespace(frozen=SimpleNamespace(b={"bounds": {"cross_track_max_m": 0.10, "heading_max_deg": 5.0}}),
                           core=SimpleNamespace(paths={"approach": SimpleNamespace(poses=poses, directions=directions)},
                                                trackers={"approach": tracker}))
    loop._b_deviation = lambda r: RealLoop._b_deviation(loop, r)  # noqa: SLF001
    assert RealLoop._b_off_path(loop, rear) is off  # noqa: SLF001


def test_held_from_its_start_a_long_way_ends_on_the_holds_limit():
    r = far_rig(late=False)
    b_submitted(r)
    rows = drive_drifting(r)
    assert rows[-1][4] > 0.3 and rows[-1][5] > ra.HOLD_MAX_M - 0.05, rows[-1]
    assert r.core.commands.status != "done"


def test_b_follows_the_map_to_its_last_straight_and_its_place_does_not_jump_as_the_hold_begins():
    """Lead 2026-12-23: the wheels alone only for the last straight, no jump of the truck's place where that begins."""
    r = far_rig()
    b_submitted(r)
    rows = drive_drifting(r)
    assert r.core.commands.status == "done", r.core.commands.end_reason
    k = next(i for i, row in enumerate(rows) if row[0] == "holding")
    assert rows[k][4] == pytest.approx(0.70, abs=0.03)  # (its own figure, not A's 0.80 m straight and its lead)
    assert rows[k - 1][1][0] > 0.05  # the map's corrections were followed on the way
    a_scan_m = 0.0002 * 12  # what the correction gains between two scans' answers
    for was, now in zip(rows[:k + 1], rows[1:k + 2]):  # the hold's first tick and the one after it among them
        went = math.dist(was[3][:2], now[3][:2])
        assert math.dist(was[2][:2], now[2][:2]) <= went + a_scan_m, (was, now)
        assert abs(math.remainder(now[2][2] - was[2][2], math.tau)) < 1e-3
    held = [row for row in rows[k:] if row[0] == "holding"]
    assert {row[1] for row in held} == {rows[k][1]}  # nothing newer goes in until it is over
    assert max(row[5] for row in held) < 0.8 < ra.HOLD_MAX_M


@pytest.mark.parametrize("more_m, close, whole", [(0.3, True, True), (1.2, True, True), (0.3, False, False), (2.0, True, False),
                                                  (0.3, "reads", True)])
def test_a_short_way_close_beside_another_pallet_is_driven_on_one_correction(more_m, close, whole):
    """Codex PR 1110 round 2 P1: a passing 30 mm correction taken just before the hold steered a fork into a pallet 27 mm
    beside the lane. A way short enough for the hold keeps the correction it was planned on, as before; a longer one
    could not be driven so at all. ``reads``: the straight back to read from, 1.4 cm steered after (mock o1_d0_065)."""
    r = far_rig(more_m)
    got = r.plan
    r.b_answer = {"warnings": ["other_pallet_close"] if close is True else []}
    if close == "reads":
        r.b_answer["back_off"] = {"reads": True, "length_m": 0.3}
        r.core._b_back_from_here = lambda value: value  # noqa: SLF001 -- the rig's way is forward
    b_submitted(r)
    rows = drive_drifting(r)
    assert r.core.commands.status == "done", (r.core.commands.end_reason, got.approach.length_m)
    first = rows[1]
    assert (first[0] == "holding") is whole, first
    assert r.core.b_held_whole is whole
    assert (len({row[1] for row in rows[1:]}) == 1) is whole


def test_after_a_long_way_the_handoffs_face_is_where_the_map_has_the_pallet():
    """The face B read is kept in the odometry of then: C's window (0.10 m) about it would be off by the way's drift."""
    from forklift_core.live import recognition_worker as rw

    r = far_rig()
    b_submitted(r)
    reg = r.loop.recognition.registration
    in_map = rw.compose(reg.correction, reg.candidate.face_odom)
    drive_drifting(r)
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    h = r.loop.recognition.handoff
    now = tuple(r.tracker.applied[0])
    assert now[0] - reg.correction[0] > 0.10
    assert rw.compose(now, h["b_face_odom"]) == pytest.approx(in_map, abs=1e-9)
    base = rw.base_pose(h["end_odom_rear"], r.loop.rear_offset_m or r.loop.recognition.s.rear_offset_m)
    assert rw.compose(base, h["b_face_base"]) == pytest.approx(h["b_face_odom"], abs=1e-9)


def test_leaving_bs_cross_track_bound_ends_the_mission_b_off_path():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and "approach" in r.core.paths)
    r.core.paths["approach"].poses[:, 1] += 0.15  # the truck now 0.15 m beside the path it follows
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "b_off_path")


# --- 10b-2 decision 2: the per-write identity check, the first-drive proof and the in-memory handoff ------------------
def gate_refused(events, prefix):
    return [e for e in events if e.get("t") == "gate" and str(e.get("verdict", "")).startswith(prefix)]


def moving_drives(r, k=0):
    return [m for _, _, _, m in r.transport.sent[k:]
            if isinstance(m, Drive) and (m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0)]


def test_a_camera_lost_after_the_preparation_refuses_the_arm_and_nothing_moves():
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None)
    r.ring.valid = False  # the camera generation ended between the preparation and the ARM
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    assert gate_refused(events, "rec_write:camera_changed"), [e["verdict"] for e in events if e.get("t") == "gate"]
    assert "rec_write:camera_changed" in str(r.core.commands.end_reason)
    assert not moving_drives(r)


def test_a_geometry_failing_at_the_write_refuses_at_the_gate():
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None)
    rec_ = r.loop.recognition
    full = rec_.registration_why
    # the geometry fails only at the write's own instant (the readiness, judged earlier, still passed it)
    rec_.registration_why = lambda view, token=True, stop=True: full(view) if token else "b_range_out"
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    assert gate_refused(events, "rec_write:b_range_out"), [e["verdict"] for e in events if e.get("t") == "gate"]
    assert not moving_drives(r)


def test_the_second_moving_frame_waits_for_the_first_ones_state_proof():
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: ended(r))
    fd = r.loop._first_drive  # noqa: SLF001
    assert fd is not None and fd["proven"] is True and fd["mission_id"] == r.core.commands.mission_id
    moving = [(ns, seq) for ns, kind, seq, m in r.transport.sent
              if isinstance(m, Drive) and (m.left_wheel_rad_s != 0.0 or m.right_wheel_rad_s != 0.0)]
    assert moving[0][1] == fd["seq"] and moving[1][0] >= fd["proven_ns"]


def test_the_state_that_names_the_first_moving_frame_lets_the_next_one_out():
    """Truck 2026-12-28, 15 of a run's 27 re-ARMs: STATEs come several at once at the Jetson's 40 ms tick, one time for all,
    so none came "after" the one naming the first frame -- the next was dropped, and the board let go after 60 ms."""
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    run_until(r, lambda: r.loop.book.confirmed is not None and r.loop.book.confirmed.seq == fd["seq"])
    assert fd["proven"] is True
    run_until(r, lambda: ended(r))
    assert "first_drive_wait:drop" not in [e["verdict"] for e in events if e.get("t") == "gate"]


def test_a_first_drive_never_proven_before_its_expiry_ends_the_mission_stop_ended():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    # no STATE ever names it (a sequence the MCU never applied) and its validity has passed
    fd.update(proven=False, seq=0xFFFF, expires_ns=r.now - 1)
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "stop_ended")


def waits_before_the_proof(r, monkeypatch, times=1, ticks=1):
    """Mock day 2026-12-26: the map ``ticks`` ticks too old right after a moving frame no STATE has named yet, for the
    first ``times`` such frames. {seq: (the clock at its first such tick, the record of that frame)}"""
    layer, confirm_, held = r.core.obstacle["layer"], r.loop.book.on_state, {}

    def due():
        fd = r.loop._first_drive  # noqa: SLF001
        if fd is None or fd["proven"] or len(held) >= times and fd["seq"] not in held:
            return False
        return r.now - held.setdefault(fd["seq"], (r.now, fd))[0] < ticks * r.step_ns
    # the board's word on that frame comes after those ticks, as over the wire
    r.loop.book.on_state = lambda state, rx_ns: None if due() else confirm_(state, rx_ns)
    monkeypatch.setattr(layer, "limit", lambda *a, **kw: (0.0, "scan_stale") if due() else (math.inf, "ok"))
    return held


@pytest.mark.parametrize("times, ticks", [(1, 1), (3, 1), (1, 5)])
def test_a_tick_without_a_fresh_scan_before_the_first_drives_proof_does_not_end_the_mission(monkeypatch, times, ticks):
    r = b_rig()
    held, events = waits_before_the_proof(r, monkeypatch, times, ticks), []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: ended(r))
    assert len(held) == times
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    fd = r.loop._first_drive  # noqa: SLF001
    assert fd["proven"] is True and fd["seq"] not in held
    assert fd["odom"] == next(iter(held.values()))[1]["odom"]  # judged against the same stand
    again = [e for e in events if e.get("t") == "first_drive_again"]
    assert [e["before"] for e in again] == list(held) and again[-1]["seq"] == fd["seq"]


def test_no_second_moving_frame_goes_out_before_the_board_names_the_wait(monkeypatch):
    """Codex 2026-12-26: the first frame may still be on its way."""
    r = b_rig()
    held = waits_before_the_proof(r, monkeypatch)
    b_submitted(r)
    run_until(r, lambda: bool(held))
    (first, (_, fd)), = held.items()
    confirm_, r.loop.book.on_state = r.loop.book.on_state, lambda state, rx_ns: None
    n = len(moving_drives(r))
    r.tick(3)
    assert fd["superseded"] and len(moving_drives(r)) == n
    r.loop.book.on_state = confirm_
    run_until(r, lambda: ended(r))
    assert r.core.commands.end_reason == "approach_only_done" and len(moving_drives(r)) > n


@pytest.mark.parametrize("back", [False, True])
def test_a_truck_moved_off_during_that_wait_still_ends_the_mission(monkeypatch, back):
    r = b_rig()
    held = waits_before_the_proof(r, monkeypatch, ticks=6)
    b_submitted(r)
    run_until(r, lambda: bool(held) and next(iter(held.values()))[1]["superseded"])
    loop, fd, n = r.loop, next(iter(held.values()))[1], len(moving_drives(r))
    x, y, yaw = fd["odom"]
    if back:  # one STATE 14 mm off, the next ones where it stood
        pose_, loop.odom_pose = loop.odom_pose, (x + 0.014, y, yaw)
        loop._fd_on_state(SimpleNamespace(lift_m=fd["lift"]), r.now + 60_000_000)  # noqa: SLF001
        loop.odom_pose = pose_
    else:
        fd["odom"] = (x - 0.014, y, yaw)
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    assert r.core.commands.end_reason == "stop_ended" and len(moving_drives(r)) == n


def test_a_first_drive_still_open_after_a_wait_starts_over_and_never_waits_for_a_lost_operator(monkeypatch):
    """Codex 2026-12-26: the next frame passed by the gate, no byte of it out."""
    r = b_rig()
    held = waits_before_the_proof(r, monkeypatch)
    b_submitted(r)
    run_until(r, lambda: bool(held))
    loop = r.loop
    loop._fd_pending, loop._first_drive = {**loop._first_drive, "again": True}, None  # noqa: SLF001
    assert loop._starts_over() and not loop._operator_may_wait(loop.link.a.lease)  # noqa: SLF001


def test_the_b_end_leaves_an_in_memory_handoff_after_disarm_and_a_new_registration_clears_it():
    r = b_rig()
    reg = b_submitted(r)
    run_until(r, lambda: ended(r))
    assert r.loop.real_status(r.now)["recognition_handoff"] is None  # not before the DISARM is confirmed
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    h = r.loop.real_status(r.now)["recognition_handoff"]
    assert h["pallet_id"] == PID and h["b_register_serial"] == reg["register_serial"]
    assert h["warnings"] == ["handoff_not_durable"] and len(h["end_odom_rear"]) == 3 and len(h["b_face_base"]) == 3
    gen = h["handoff_gen"]
    r.loop.recognition.note_origin(PID, "A", reg["register_serial"] + 1, reg["targets_revision"])
    r.tick()
    assert r.loop.real_status(r.now)["recognition_handoff"] is None
    assert r.loop.recognition.handoff_gen > gen


def test_a_failed_b_leaves_no_handoff():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and "approach" in r.core.paths)
    r.core.paths["approach"].poses[:, 1] += 0.15
    run_until(r, lambda: ended(r))
    run_until(r, lambda: r.permit.state == ra.LATCHED)
    r.tick(50)
    assert r.loop.real_status(r.now)["recognition_handoff"] is None


def test_a_lease_lost_during_the_recognition_check_keeps_the_frame_back():
    """Codex 10b-2 impl round 1 P1-3: the stop, deadline, lease and expiry are judged again after the hook."""
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None)
    valid_ = r.ring.token_valid

    def stops_while_reading(token, now_ns):
        if r.loop._rec_checked:  # noqa: SLF001 -- the gate's own read (the readiness reads the token too)
            r.loop._lease_valid = lambda ns: False  # noqa: SLF001 -- the lease runs out while the gate reads it
        return valid_(token, now_ns)

    r.ring.token_valid = stops_while_reading
    run_until(r, lambda: gate_refused(events, "lease_expired") or ended(r) or r.permit.state == ra.LATCHED, 600)
    assert gate_refused(events, "lease_expired"), [e["verdict"] for e in events if e.get("t") == "gate"]
    # the piece whose check saw the lease go is the one refused: the first moving DRIVE never went out
    assert [e["kind"] for e in events if e.get("t") == "gate" and e["verdict"].startswith("lease_expired")][0] \
        == "DRIVE"
    assert not moving_drives(r)


def test_a_lift_excursion_before_the_proof_ends_the_attempt_even_if_a_later_sample_is_back():
    """Codex 10b-2 impl round 1 P1-4: every STATE before the proof is judged; a violation is latched."""
    from types import SimpleNamespace

    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    fd["proven"] = False
    r.loop._fd_on_state(SimpleNamespace(lift_m=fd["lift"] + 0.04), r.now)  # noqa: SLF001
    r.loop._fd_on_state(SimpleNamespace(lift_m=fd["lift"]), r.now)  # noqa: SLF001 -- back in tolerance
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "stop_ended")


def test_a_first_frame_that_never_left_does_not_start_the_watch():
    """Codex 10b-2 impl round 1 P2-1: a gate pass with no byte out (EAGAIN) is no first DRIVE."""
    r = b_rig()
    loop = r.loop
    loop._fd_pending = {"mission_id": "m", "seq": 4242, "boot": 1, "arm_gen": 1, "expires_ns": 0,  # noqa: SLF001
                        "speed_mps": 0.06, **loop._fd_snapshot()}  # noqa: SLF001
    loop._written_now = []  # noqa: SLF001
    if hasattr(loop.transport, "first_byte_ns"):
        loop.transport.first_byte_ns.pop(4242, None)
    loop._first_drive_started()  # noqa: SLF001
    assert loop._first_drive is None and loop._fd_pending is not None  # noqa: SLF001
    loop._written_now = [4242]  # noqa: SLF001 -- now it went out
    loop._first_drive_started()  # noqa: SLF001
    assert loop._first_drive["seq"] == 4242 and loop._fd_pending is None  # noqa: SLF001


def test_the_second_frame_is_deferred_without_a_hold_frame():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: ended(r))
    fd = r.loop._first_drive  # noqa: SLF001
    assert fd["proven"] and not fd["superseded"] and fd["violated"] is None
    assert not any(str(getattr(rec, "reason", "")) == "first_drive_wait" for rec in r.loop.records)


def test_a_published_handoff_ends_with_an_odometry_break():
    """Codex 10b-2 impl round 1 P2-3: the row lives only while the odometry it was taken in lasts."""
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    gen = r.loop.recognition.handoff_gen
    r.loop.odom_gen += 1  # a reboot or a lost sample stream
    r.tick()
    assert r.loop.real_status(r.now)["recognition_handoff"] is None and r.loop.recognition.handoff_gen > gen


def test_b_arrives_under_the_real_permission_layer():
    """Codex 10b-2 impl round 1 P2-4: the clear-path end allowance reaches B (no pocket check), so the layer's stop at
    the path end does not hold the truck short of the tracker's arrival tolerance."""
    r = b_rig(rig_kw={"real_layer": True})
    asked = []
    slack_ = r.core._end_slack  # noqa: SLF001

    def asking(tracker, rear):
        asked.append(r.core.ms.phase)
        return slack_(tracker, rear)

    r.core._end_slack = asking  # noqa: SLF001
    reg = b_registered(r)
    got = r.loop._b_inputs_for(PID)  # noqa: SLF001
    # the real stop model's reach moves the stand back (round 4 P2): the rig's planner aims at the moved stand
    assert "b_stand_moved_back" in got["warnings"] and got["stand_moved_back_m"] > 0.0
    r.plan = Plan(approach_to=got["stand"][0])
    confirm(r, reg)
    assert submit_(r, reg["targets_revision"], register_serial=reg["register_serial"])["t"] == "ack"
    run_until(r, lambda: ended(r), limit=8000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    assert asked and set(asked) == {"approach"}  # the layer was given the end allowance on B's approach


def test_a_stop_asserted_during_a_later_pieces_check_keeps_that_piece_back():
    """Codex 10b-2 impl round 2 P1-1: after the first DRIVE's proof every moving B piece still gets a fresh final
    verdict after its recognition check (the hold check takes time too)."""
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: (r.loop._first_drive or {}).get("proven"))  # noqa: SLF001
    k = len(r.transport.sent)
    check_ = r.loop._recognition_write_check  # noqa: SLF001

    def checking(frame, limit_ns):
        out = check_(frame, limit_ns)
        if frame.kind == "DRIVE":
            r.loop._lease_valid = lambda ns: False  # noqa: SLF001 -- the lease runs out while the check ran
        return out

    r.loop._recognition_write_check = checking  # noqa: SLF001
    run_until(r, lambda: gate_refused(events, "lease_expired") or ended(r), 600)
    assert gate_refused(events, "lease_expired"), [e["verdict"] for e in events if e.get("t") == "gate"]
    assert not moving_drives(r, k)


def test_an_intervening_pose_excursion_before_the_proof_ends_the_attempt():
    """Codex 10b-2 impl round 2 P1-2: position and heading are latched per STATE too, not only the lift."""
    from types import SimpleNamespace

    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    loop = r.loop
    fd = loop._first_drive  # noqa: SLF001
    fd["proven"] = False
    pose_ = loop.odom_pose
    loop.odom_pose = (pose_[0] + 0.04, pose_[1], pose_[2] + 0.04)  # one STATE 40 mm and 40 mrad off
    loop._fd_on_state(SimpleNamespace(lift_m=fd["lift"]), int(fd["first_byte_ns"]))  # noqa: SLF001
    loop.odom_pose = pose_  # the next one back in tolerance
    loop._fd_on_state(SimpleNamespace(lift_m=fd["lift"]), int(fd["first_byte_ns"]))  # noqa: SLF001
    assert fd["violated"] == "pose_moved"
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "stop_ended")


def test_the_lift_still_tolerance_is_the_ports():
    r = b_rig()
    from forklift_core.plant.port import LIFT_STILL_M

    assert r.loop._fd_lift_tol() == float(getattr(r.loop.port, "lift_still_m", LIFT_STILL_M) or LIFT_STILL_M)  # noqa: SLF001
    assert r.loop._fd_lift_tol() <= 0.003  # noqa: SLF001


def test_one_eagain_on_the_first_moving_frame_does_not_end_b():
    """Codex 10b-2 impl round 2 P2-1: a first moving frame that met EAGAIN (no byte out) and its replacement are
    judged against the pre-write baseline; the watch starts only when a byte goes out."""
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None)
    # after the ARM and its arming zero went out: only the first moving frame meets the EAGAIN
    run_until(r, lambda: any(k_ == "ARM" for _, k_, _, _ in r.transport.sent)
              and any(isinstance(m, Drive) for _, _, _, m in r.transport.sent))
    r.transport.eagain = {"DRIVE"}
    run_until(r, lambda: r.loop._fd_pending is not None)  # noqa: SLF001
    assert r.loop._first_drive is None and not moving_drives(r)  # noqa: SLF001
    r.tick()
    r.transport.eagain = set()
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")


def test_a_preview_of_other_geometry_is_not_published():
    """Codex 10b-2 impl round 2 P2-3: only a preview made for the current B registration and its geometry is in the
    status -- a stale one (geometry changed since, or an A registration now) never reaches the console."""
    r = b_rig()
    r.plan = Detour(r.stand_x)
    assert say_submit(r, b_ready(r), ticks=8) == "b_plan_changed"
    st = r.loop.real_status(r.now)
    assert st["b_preview"] is not None and r.core.b_preview["b_key"] == st["b_confirm"]["key"]
    r.core.b_preview["b_key"] = "0" * 16  # the registration's geometry moved on since the preview was made
    assert r.loop.real_status(r.now)["b_preview"] is None


def test_the_preview_area_is_grown_by_the_transmit_stopping_reach():
    """Codex 10b-2 impl round 2 P2-4: the frozen preview area covers the planned outline plus the reach the per-piece
    sweep uses at the B speed (cap plus slack), so a confirmed preview never meets b_sweep_bound at its extremum."""
    from forklift_core.planning import b_approach as ba
    from forklift_core.planning.geometry import Rectangle

    r = b_rig()
    r.plan = Detour(r.stand_x)
    assert say_submit(r, b_ready(r), ticks=8) == "b_plan_changed"
    reach = ba.sweep_reach(r.core.geometry.unloaded_footprint,
                           speed_mps=r.loop._b_speed_cap() + r.loop.B_PREVIEW_SPEED_SLACK_MPS,  # noqa: SLF001
                           **r.loop._b_stop_model())  # noqa: SLF001
    assert reach > 0.0
    area = Rectangle(*r.loop.real_status(r.now)["b_confirm"]["area"])
    poses = r.plan.approach.poses
    bare = ba.widened_area(area, poses, r.core.geometry.unloaded_footprint)
    wide = Rectangle(*r.core.b_preview["area"])
    fp = r.core.geometry.unloaded_footprint
    assert ba.path_inside(poses, fp, wide, margin_m=reach - 1e-6)  # the outline plus the reach, everywhere
    assert not ba.path_inside(poses, fp, bare, margin_m=reach - 1e-6)  # the bare widening fell short at the detour


def test_a_relocalization_before_the_publish_drops_the_pending_b_end():
    """Codex 10b-2 impl round 2 P2-5: the pending row is bound to the relocalization it was made under."""
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: ended(r))
    assert r.loop._b_done is not None  # noqa: SLF001
    import dataclasses

    view_ = r.loop._rec_view  # noqa: SLF001
    r.loop._rec_view = lambda ns: dataclasses.replace(view_(ns), reloc_key=("moved", 1))  # noqa: SLF001 -- relocalized
    r.tick(300)
    assert r.loop.real_status(r.now)["recognition_handoff"] is None and r.loop._b_done is None  # noqa: SLF001


def test_the_handoff_face_is_in_base_link_at_the_settled_pose():
    """Codex 10b-2 impl round 2 P2-5: the face is transformed by the base_link pose, not the rear axle's."""
    from forklift_core.live import recognition_worker as rw

    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    h = r.loop.real_status(r.now)["recognition_handoff"]
    off = r.loop.rear_offset_m if r.loop.rear_offset_m is not None else r.loop.recognition.s.rear_offset_m
    assert off != 0.0
    face = tuple(r.loop.recognition.registration.candidate.face_odom)
    want = rw.compose(rw.inverse(rw.base_pose(h["end_odom_rear"], off)), face)
    assert h["b_face_base"] == pytest.approx(list(want))
    wrong = rw.compose(rw.inverse(tuple(h["end_odom_rear"])), face)
    assert abs(h["b_face_base"][0] - wrong[0]) > 0.05


def eagain_first_moving_frame(r):
    """Up to the first moving frame's gate pass that met EAGAIN (no byte out; the pending baseline taken)."""
    b_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None)
    run_until(r, lambda: any(k_ == "ARM" for _, k_, _, _ in r.transport.sent)
              and any(isinstance(m, Drive) for _, _, _, m in r.transport.sent))
    r.transport.eagain = {"DRIVE"}
    run_until(r, lambda: r.loop._fd_pending is not None)  # noqa: SLF001


def test_an_excursion_while_the_first_frame_waits_on_eagain_keeps_its_replacement_back():
    """Codex 10b-2 impl round 3 P1: every STATE before any byte went out is judged against the pending baseline at
    the still tolerances, latched across the sequence replacement."""
    from types import SimpleNamespace

    r = b_rig()
    events = []
    r.loop.events = events.append
    eagain_first_moving_frame(r)
    pend = r.loop._fd_pending  # noqa: SLF001
    r.loop._fd_on_state(SimpleNamespace(lift_m=pend["lift"] + 0.04), r.now)  # noqa: SLF001 -- one read: out ...
    r.loop._fd_on_state(SimpleNamespace(lift_m=pend["lift"]), r.now)  # noqa: SLF001 -- ... and back
    assert pend["violated"] == "lift_moved"
    r.transport.eagain = set()
    run_until(r, lambda: ended(r) or r.permit.state == ra.LATCHED)
    assert gate_refused(events, "rec_write:stop_ended"), [e["verdict"] for e in events if e.get("t") == "gate"]
    assert not moving_drives(r)


def test_a_reused_sequence_with_an_old_write_does_not_start_the_watch():
    """Codex 10b-2 impl round 3 P2: progress is a write newer than the entry the sequence had when this frame was
    queued -- a wrapped sequence's old write is not this frame's byte."""
    r = b_rig()
    loop = r.loop
    loop.transport.last_write_ns = {4242: 100}  # an older frame of the same sequence number
    loop._fd_pending = {"mission_id": "m", "seq": 4242, "boot": 1, "arm_gen": 1, "expires_ns": 0,  # noqa: SLF001
                        "speed_mps": 0.06, "violated": None, "lw_before": loop._last_write_of(4242),  # noqa: SLF001
                        **loop._fd_snapshot()}  # noqa: SLF001
    loop._written_now = []  # noqa: SLF001
    loop._first_drive_started()  # noqa: SLF001
    assert loop._first_drive is None  # noqa: SLF001
    loop.transport.last_write_ns[4242] = 200  # this frame's own first write
    loop._first_drive_started()  # noqa: SLF001
    assert loop._first_drive["seq"] == 4242  # noqa: SLF001


def test_adoption_checks_the_outline_with_the_stopping_reach():
    """Codex 10b-2 impl round 3 P2: a plan inside the bare area but within the sweep's reach of its edge becomes a
    preview at adoption (never a b_sweep_bound mid-run)."""
    import numpy as np
    from types import SimpleNamespace

    r = b_rig()
    fp = r.core.geometry.unloaded_footprint
    poses = np.array([[0.0, 0.0, 0.0], [0.5, 0.0, 0.0]])
    length = fp.front_m + fp.rear_m + 0.5 + 0.04  # 20 mm of room at each end
    area = [0.25 + (fp.front_m - fp.rear_m) / 2, 0.0, length, 2 * fp.half_width_m + 0.04, 0.0]
    b = {"hull": [5.0, 0.0, 0.5, 0.5, 0.0], "area": area, "bounds": {"stop_error_m": 0.03}}
    plan = SimpleNamespace(approach=SimpleNamespace(poses=poses))
    assert r.core._b_adoption_refusal(plan, {"b": {**b, "stop_reach_m": 0.0}}) is None  # noqa: SLF001
    assert r.core._b_adoption_refusal(plan, {"b": {**b, "stop_reach_m": 0.05}}) == "b_plan_changed"  # noqa: SLF001


def test_one_press_takes_another_way_inside_the_area_already_drawn_and_never_draws_it_smaller():
    """The slowed mock day of 2026-12-25: every search gave a way of its own, the one press drew each anew (seven times,
    24 s) and took none but the very one drawn last. Without the one press the way itself is what was confirmed."""
    import numpy as np
    from types import SimpleNamespace

    r = b_rig()
    fp = r.core.geometry.unloaded_footprint
    b = {"hull": [9.0, 0.0, 0.5, 0.5, 0.0], "area": [1.0, 0.0, 6.0, 2 * fp.half_width_m + 0.2, 0.0],
         "bounds": {"stop_error_m": 0.03}, "stop_reach_m": 0.05}

    def ask_(aside, **more):
        poses = np.array([[0.0, 0.0, 0.0], [0.5, aside, 0.0], [1.0, 0.0, 0.0]])
        return r.core._b_adoption_refusal(SimpleNamespace(approach=SimpleNamespace(poses=poses)),  # noqa: SLF001
                                          {"b": {**b, **more}})

    assert ask_(0.5) == "b_plan_changed"
    first = r.core.b_preview
    drawn = {"preview_ok": first["hash"], "preview_area": first["area"]}
    assert ask_(0.5, **drawn) is None
    assert ask_(0.4, **drawn) == "b_plan_changed"  # confirmed way by way
    assert ask_(0.4, **drawn, goes_on=True) is None
    # outside: with the one press taken too, the area drawn around it and over what was drawn before (mock e1_d_130: short
    # turns gave another way each time, four in 171 s, and the person was called)
    inputs = {"b": {**b, **drawn, "goes_on": True}}
    poses = np.array([[0.0, 0.0, 0.0], [0.5, -0.4, 0.0], [1.0, 0.0, 0.0]])
    assert r.core._b_adoption_refusal(SimpleNamespace(approach=SimpleNamespace(poses=poses)), inputs) is None  # noqa: SLF001
    both = {"preview_ok": first["hash"], "preview_area": inputs["b"]["preview_area"]}
    assert ask_(-0.4, **both, goes_on=True) is None and ask_(0.5, **both, goes_on=True) is None


def test_the_confirmed_area_includes_the_stopping_reach():
    r = b_rig()
    reg = b_ready(r)
    loop = r.loop
    pal_ = r.core.targets.pallets[reg["pallet_id"]] if isinstance(reg, dict) and "pallet_id" in reg else None
    got = loop._b_inputs_for(PID)  # noqa: SLF001
    assert got["stop_reach_m"] == pytest.approx(loop._b_preview_reach()) and got["stop_reach_m"] > 0.0  # noqa: SLF001
    loop._b_preview_reach = lambda: 0.0  # noqa: SLF001
    bare = loop._b_inputs_for(PID)  # noqa: SLF001
    assert got["area"][3] == pytest.approx(bare["area"][3] + 2 * got["stop_reach_m"])
    assert got["key"] != bare["key"]
    del pal_


def test_the_camera_is_judged_at_the_latest_permitted_byte_time():
    """Codex 10b-2 impl round 3 P2: the token's horizon is the latest permitted byte time (the verdict cutoff plus the
    write allowance) -- a receive gap that runs out between the two refuses the write."""
    from forklift_core.live.real_loop import EVIDENCE_READ_MAX_S, WRITE_ALLOWANCE_S

    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None)
    allowance = int(WRITE_ALLOWANCE_S * 1e9)
    gap_end = []  # the stream's gap runs out half an allowance after the verdict cutoff of the write being checked
    reads = []
    clock_ = r.loop.clock

    def reading():
        v = clock_()
        reads.append(int(v))
        return v

    r.loop.clock = reading
    check_ = r.loop._recognition_write_check  # noqa: SLF001

    def checking(frame, limit_ns):
        # the gate's ``ns`` is its clock read plus the evidence read bound (the rig's clock holds still in a tick);
        # its verdict cutoff is ns - allowance, the latest byte time ns
        gap_end.append(reads[-1] + int(EVIDENCE_READ_MAX_S * 1e9) - allowance // 2)
        return check_(frame, limit_ns)

    rec_ = r.loop.recognition
    ok_ = rec_.token_ok

    def bounded(token, now_ns, horizon_ns=None):
        if r.loop._rec_checked and gap_end and horizon_ns is not None and horizon_ns > gap_end[-1]:  # noqa: SLF001
            return False
        return ok_(token, now_ns, horizon_ns)

    r.loop._recognition_write_check = checking  # noqa: SLF001
    rec_.token_ok = bounded
    run_until(r, lambda: r.permit.state == ra.LATCHED or ended(r))
    assert gate_refused(events, "rec_write:camera_changed"), [e["verdict"] for e in events if e.get("t") == "gate"]
    assert not moving_drives(r)


def test_the_handoff_names_the_run_and_the_result_keeps_the_b_record():
    """Codex 10b-2 impl round 3 P3, round 4 P3: the executor's run id (as in the run record) and the epoch apart."""
    r = b_rig()
    r.loop.run_id = "run-7"  # set by tools/real_autonomy.py after the assembly
    b_submitted(r)
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    h = r.loop.real_status(r.now)["recognition_handoff"]
    assert h["run_id"] == "run-7" and h["session_epoch"] == r.loop.link.a.session_epoch
    res = r.loop.session.results[-1]
    assert res["b_approach"]["kind"] == "B" and "arrival" in res["b_approach"]


def test_a_partial_first_frame_keeps_the_still_tolerance_until_written_whole():
    """Codex 10b-2 impl round 4 P1: the MCU cannot act on a part of a frame -- before it is written whole every STATE
    is judged at the still tolerances (no motion allowance), and a violation is latched through its continuation."""
    from types import SimpleNamespace

    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop.frozen is not None)
    run_until(r, lambda: any(k_ == "ARM" for _, k_, _, _ in r.transport.sent)
              and any(isinstance(m, Drive) for _, _, _, m in r.transport.sent))
    r.transport.stall = True  # the next frame's first bytes only
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    assert fd["whole_ns"] is None
    pose_ = r.loop.odom_pose
    r.loop.odom_pose = (pose_[0] + 0.0105, pose_[1], pose_[2])  # 10.5 mm out, within a motion allowance
    r.loop._fd_on_state(SimpleNamespace(lift_m=fd["lift"]), int(fd["first_byte_ns"]) + 50_000_000)  # noqa: SLF001
    r.loop.odom_pose = pose_
    assert fd["violated"] == "pose_moved"
    assert r.loop._fd_moved(fd)  # noqa: SLF001 -- the continuation is judged against the latch


def test_the_stand_moves_back_to_clear_the_hull_by_the_standing_reach():
    """Codex 10b-2 impl round 4 P2: the fork clearance at the stand covers the sweep's reach at the standing bound
    (warned, never refused), and adoption checks every pose against the hull at that reach."""
    import numpy as np
    from types import SimpleNamespace

    from forklift_core.planning import b_approach as ba
    from forklift_core.planning.geometry import Pose2D, Rectangle

    r = b_rig()
    b_registered(r)
    loop = r.loop
    loop._b_hull_reach = lambda: 0.0  # noqa: SLF001
    plain = loop._b_inputs_for(PID)  # noqa: SLF001
    loop._b_hull_reach = lambda: 0.30  # noqa: SLF001
    moved = loop._b_inputs_for(PID)  # noqa: SLF001
    fp = r.core.geometry.unloaded_footprint
    hull = Rectangle(*moved["hull"])
    assert "b_stand_moved_back" in moved["warnings"] and "b_stand_moved_back" not in plain["warnings"]
    assert ba.fork_clearance(Pose2D(*moved["stand"]), fp, hull) >= 0.30
    assert moved["stand"][0] < plain["stand"][0] and moved["key"] != plain["key"]
    poses = np.array([[plain["stand"][0] - 0.5, 0.0, 0.0], list(plain["stand"])])
    b = {**plain, "hull_reach_m": 0.30}
    plan = SimpleNamespace(approach=SimpleNamespace(poses=poses))
    assert r.core._b_adoption_refusal(plan, {"b": b}) == "b_fork_clearance"  # noqa: SLF001


def test_a_state_acquired_before_the_frame_was_whole_keeps_the_still_tolerance_even_if_delivered_after():
    """Codex 10b-2 impl round 5 P1: a buffered STATE whose earliest acquisition (receipt less its delay bound) is not
    past the write's completion is judged at the still tolerance."""
    from types import SimpleNamespace

    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    fd["proven"], fd["violated"] = False, None
    fd["whole_ns"] = whole = int(fd["first_byte_ns"]) + 5_000_000
    st = SimpleNamespace(lift_m=fd["lift"], boot_id=1, mcu_time_us=123)
    r.loop._sample_delay[(1, 123)] = (whole + 20_000_000, 0.045)  # noqa: SLF001 -- delivered 20 ms after, 45 ms bound
    pose_ = r.loop.odom_pose
    r.loop.odom_pose = (fd["odom"][0] + 0.0105, fd["odom"][1], fd["odom"][2])
    r.loop._fd_on_state(st, whole + 20_000_000)  # noqa: SLF001
    assert fd["violated"] == "pose_moved"
    fd["violated"] = None  # the same excursion on a sample surely taken after the write: within the allowance
    r.loop._sample_delay[(1, 124)] = (whole + 80_000_000, 0.045)  # noqa: SLF001
    r.loop._fd_on_state(SimpleNamespace(lift_m=fd["lift"], boot_id=1, mcu_time_us=124), whole + 80_000_000)  # noqa: SLF001
    r.loop.odom_pose = pose_
    assert fd["violated"] is None


def test_the_planner_stop_is_the_moved_stands():
    """Codex 10b-2 impl round 5 P2: the effective lens stop the planner gets puts its end on the confirmed stand."""
    r = b_rig()
    b_registered(r)
    loop = r.loop
    loop._b_hull_reach = lambda: 0.30  # noqa: SLF001
    got = loop._b_inputs_for(PID)  # noqa: SLF001
    assert got["stand_moved_back_m"] > 0.0
    assert got["c_stop_distance_m"] == pytest.approx(got["c_stop_nominal_m"] + got["stand_moved_back_m"])
    g = r.core.geometry
    stand_off = g.axle_to_fork_tip_m + 0.30 / 2 + got["c_stop_distance_m"] - got["lens_to_fork_tip_m"]
    pal = r.core.targets.pallets[PID].pose
    assert got["stand"][0] == pytest.approx(pal.x_m - stand_off, abs=1e-6)


def test_the_hull_reach_is_sized_for_a_valid_moving_reading():
    """Codex 10b-2 impl round 5 P2: the cap plus the slack (0.081 m/s seen at a 45 ms delay bound is under it)."""
    r = b_rig()
    assert r.loop._b_hull_reach() < r.loop._b_preview_reach()  # noqa: SLF001 -- the way there may be driven faster
    assert r.loop._b_speed_cap() + r.loop.B_PREVIEW_SPEED_SLACK_MPS >= 0.081  # noqa: SLF001


def test_the_confirmation_sizes_bs_reach_by_bs_own_cap():
    """Codex 10b-2 impl round 6 P2: before any B mission runs, the confirmation's reach at the pallet is B's low cap's,
    and the area's is the session cap's, the fastest B may drive on its way (lead 2026-12-24)."""
    from forklift_core.planning import b_approach as ba

    r = b_rig()
    loop = r.loop
    loop.max_speed_mps = 0.15
    assert loop.core.mission_kind != "B" and loop._speed_cap() == pytest.approx(0.15)  # noqa: SLF001
    for cap, got in ((0.15, loop._b_preview_reach()), (loop.declared_speed_mps, loop._b_hull_reach())):  # noqa: SLF001
        assert got == pytest.approx(ba.sweep_reach(
            r.core.geometry.unloaded_footprint, speed_mps=loop._b_read_at(cap), **loop._b_stop_model()))  # noqa: SLF001
    # the slack over what is driven: a reading of 0.264 m/s was seen at 0.210 (Codex 2026-12-24)
    assert loop._b_read_at(0.06) == pytest.approx(0.12) and loop._b_read_at(0.20) == pytest.approx(0.288)  # noqa: SLF001


def test_the_b_stop_model_turns_from_the_measured_steering():
    """Codex #869 r4 P1-1: B's stop model covers the measured steering to AUTO's command ends with the response and
    the backlash -- a q left at 30 deg by a manual drive is turned from -- and the whole map without a trusted q."""
    import dataclasses

    from forklift_core.live.real_loop import STEER_RESPONSE_NOMINAL_RAD
    from forklift_core.mcu_link.messages import FaultFlag
    from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD

    loop = b_rig().loop
    steering = loop.kin.cfg.steering
    auto = [steering.angle(k) for k in loop.kin.cfg.auto_command_curvature_range]
    full = max(abs(k) for k in steering.curvature_range)
    base = loop.host._state  # noqa: SLF001
    assert base is not None
    margin = STEER_RESPONSE_NOMINAL_RAD + STEERING_BACKLASH_RAD
    for q, want in ((0.0, steering.curvature_bound(auto, margin)), (0.53, steering.curvature_bound([0.53], margin))):
        loop.host._state = dataclasses.replace(base, steering_rad=q)  # noqa: SLF001
        got = loop._b_stop_model()["kappa_max_inv_m"]  # noqa: SLF001
        assert got == pytest.approx(want) and got < full, (q, got)
    loop.host._state = dataclasses.replace(base, steering_rad=0.0,  # noqa: SLF001
                                           fault_flags=FaultFlag(int(base.fault_flags) | FaultFlag.STEER_SENSOR_INVALID))
    assert loop._b_stop_model()["kappa_max_inv_m"] == pytest.approx(full)  # noqa: SLF001
    loop.host._state = None  # noqa: SLF001
    assert loop._b_stop_model()["kappa_max_inv_m"] == pytest.approx(full)  # noqa: SLF001
    loop.host._state = base  # noqa: SLF001
    assert loop._b_stop_model(mechanical=True)["kappa_max_inv_m"] == pytest.approx(full)  # noqa: SLF001


def test_a_first_moving_frame_too_late_to_be_written_is_only_asked_again():
    """UBAI 2026-12-23: the first moving DRIVE met one late write; no byte of it went out, yet the stand counted as over
    from its decision on, and the next tick's frame ended B (``rec_write:stop_changed``)."""
    r = b_rig()
    events = []
    r.loop.events = events.append
    b_submitted(r)
    late = []

    class LateOnce(dict):
        """The clock 6 ms on at the first moving frame's own check, once (test_a_write_later_than_the_bound_is_held)."""

        def get(self, key, default=None):
            f = next((f for f in r.loop.book.frames if f.seq == key), None)
            if f is not None and f.kind == "drive" and f.speed_mps and not late:
                late.append(key)
                r.tick_cost_ns = 6 * 1_000_000
            return super().get(key, default)

    r.loop._binding = LateOnce(r.loop._binding)  # noqa: SLF001
    run_until(r, lambda: bool(late))
    r.tick_cost_ns = 0
    assert gate_refused(events, "write_late") and not moving_drives(r)
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")


@pytest.mark.parametrize("which", ("first", "moving"))
def test_a_first_frame_whose_evidence_was_slow_lets_go_and_the_way_goes_on(which):
    """The loaded HIL of 2026-12-30: the evidence of the first frame after the ARM took more than 5 ms to read. The truck let
    go to start over, and half a second later the new start ended B (``rec_write:stop_changed``): the frame no byte of which went
    out still counted as a motion since the look."""
    r = b_rig()
    events, late, ready = [], [], r.loop._ready  # noqa: SLF001
    r.loop.events = events.append
    b_submitted(r)

    def slow(ns, kind, **kw):
        f = r.loop.book.frames[-1] if r.loop.book.frames else None
        if kw.get("observed_ns") is not None and not late and f is not None and f.kind == "drive" \
                and r.permit.state in (ra.ARMING, ra.READY, ra.DRIVING) and (which == "first" or f.speed_mps):
            late.append(f.seq)
            r.now += 6 * 1_000_000
        return ready(ns, kind, **kw)

    r.loop._ready = slow  # noqa: SLF001
    run_until(r, lambda: bool(late))
    assert gate_refused(events, "evidence_slow") and not moving_drives(r)
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")


def test_how_a_b_is_driven_is_settled_as_its_plan_is_taken():
    """Codex PR 1110 round 3: a stop's replan, shorter than what one hold takes, turned a B that had followed the map
    into a held one, and its end kept the wheels' place of the pallet."""
    r = far_rig(2.0)
    r.b_answer = {"warnings": ["other_pallet_close"]}
    b_submitted(r)
    run_until(r, lambda: r.core.ms is not None and r.core.ms.phase == "approach")
    assert r.core.late_approach_hold() and not r.core.b_held_whole
    r.core.paths["approach"] = Plan(approach_to=0.9).approach
    assert r.core.late_approach_hold()
