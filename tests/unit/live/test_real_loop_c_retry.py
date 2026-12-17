"""10b-3b-3 (docs/plans/2026-12-06-recognition-bc-open.md "3b-3 ... As to be built", R7): a C mission whose SLAM hold
expires before the insert (cargo free) ends ``cancelled / hold_expired_before_insert`` wherever the expiry was found;
once the truck stands again a retry record is issued, bound to the one relocalization that follows, and the same C is
registered again from its ``face_odom`` under the new correction with its frozen ``c_region`` -- at most
``C_HOLD_RETRIES`` times; a move, an odometry break, a second relocalization or a field recovery drops it."""

import dataclasses

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_loop as rl
from forklift_core.live import recognition_worker as rw

from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_mission import c_open, c_rig, c_submitted  # noqa: F401 -- c_open is a fixture
from test_real_loop_recognition import PID, ask, submit_

assert c_open  # the fixture, imported for its name


def retry_rig():
    return c_rig(rig_kw={"reloc": True, "real_layer": True})


def expire_at_the_stand(r):
    """The transition check finds the hold past its limit (the stand's own check, R2)."""
    orig = r.loop.c_transition_check

    def expired(t):
        r.loop.hold_limit_now = lambda: -1.0
        try:
            return orig(t)
        finally:
            del r.loop.hold_limit_now
            r.loop.c_transition_check = orig

    r.loop.c_transition_check = expired


def ended_with(r, reason):
    run_until(r, lambda: ended(r), limit=8000)
    run_until(r, lambda: r.loop.session.results, limit=400)
    got = [(e["outcome"], e["reason"]) for e in r.loop.session.results]
    assert got[-1] == ("cancelled", reason), (got, stages(r))
    assert r.core.field_recovery is None


def relocalize_here(r):
    """The operator's relocalization where the truck stands (Codex plan r1 P2-1): the existing confirmation, no
    start-pose bypass -- the C hold's own generation closes mid-field."""
    gen = r.core.relocalize_generation()
    assert gen is not None
    r.tick(5)
    reply, _ = ask(r, "relocalize_confirm", generation=gen)
    assert reply["t"] == "ack", reply
    run_until(r, lambda: r.core.relocalize_generation() is None, limit=400)
    r.tick(5)


def events_of(r):
    got = []
    r.loop.recognition._emit = got.append  # noqa: SLF001
    return got


def retry_submit(r):
    """The operator's rearm after the latch, then the retry registration's confirmation and submit by its serial (the
    existing C confirmation, not a new step)."""
    if r.arbiter.mode == "STOPPED":
        reply, _ = ask(r, "rearm")
        r.tick(3)
        assert reply["t"] == "ack" and r.arbiter.mode == "PAUSED", reply
    reg = r.loop.recognition.registration
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg.targets_revision,
                register_serial=reg.register_serial, still_serial=still)
    assert ok["t"] == "ack" and ok["stage"] == "C", ok
    return submit_(r, reg.targets_revision, register_serial=reg.register_serial)


def test_a_hold_expiry_at_the_stand_relocalized_there_retries_the_same_c_into_the_pocket(c_open):
    r = retry_rig()
    first = c_submitted(r)
    rec_ = r.loop.recognition
    root = rec_.registration
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    # issued only once the stand is measured after the end, never at the end itself
    run_until(r, lambda: (rec_.c_retry or {}).get("state") == "standing", limit=400)
    rt = rec_.c_retry
    assert rt["count"] == 1 and rt["root_serial"] == first["register_serial"] and rt["bound_reloc_gen"] is None
    assert rt["cause"]["where"] == "transition"
    assert rec_.registration_why(r.loop._rec_view(r.now)) is not None  # not before the relocalization
    events = events_of(r)
    relocalize_here(r)
    rt = rec_.c_retry
    assert rt is not None and rt["bound_reloc_gen"] == r.loop.reloc_gen
    reg = rec_.registration
    assert reg.register_serial > first["register_serial"] and reg.targets_revision > root.targets_revision
    assert reg.candidate is root.candidate and reg.extra["c_retry"] == {"root_serial": first["register_serial"],
                                                                        "count": 1}
    assert reg.extra["c_region"]["rect"] == root.extra["c_region"]["rect"]  # frozen with the root registration
    assert reg.extra["c_region"]["register_serial"] == reg.register_serial
    assert rec_.origin[PID].stage == "C" and rec_.origin[PID].register_serial == reg.register_serial
    assert "c_hold_retry" in rec_.registration_warnings(r.loop._rec_view(r.now))
    assert rec_.registration_why(r.loop._rec_view(r.now)) is None
    assert any(e.get("t") == "c_retry_registered" for e in events)
    shown = r.loop.real_status(r.now)["c_retry"]
    assert shown["record"]["state"] == "bound" and shown["record"]["register_serial"] == reg.register_serial
    assert shown["max"] == rl.C_HOLD_RETRIES
    sub = retry_submit(r)
    assert sub["t"] == "ack", sub
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert" and r.core.mission_kind == "C", r.core.commands.end_reason


def test_the_first_c_submit_before_the_relocalization_is_refused(c_open):
    r = retry_rig()
    c_submitted(r)
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=400)
    reg = r.loop.recognition.registration
    sub = submit_(r, reg.targets_revision, register_serial=reg.register_serial)
    assert sub["t"] == "reject", sub


@pytest.mark.parametrize("where", ["rec_write", "readiness"])
def test_a_send_path_hold_expiry_before_the_insert_is_the_same_end_and_the_record_waits_for_the_stand(c_open, where):
    """R7 (re-review 3 P2, re-review 4 P2): the send paths keep their immediate DISARM and end; the C before the
    transition records ``hold_expired_before_insert``; the retry record waits for the stand measured after it."""
    r = retry_rig()
    if where == "rec_write":
        # the readiness's SLAM checks bypassed, so the recognition write gate (whatever the bypass) finds it
        reply, _ = ask(r, "check_bypass", check="slam", on=True)
        assert reply["t"] == "ack", reply
        r.tick(3)
    c_submitted(r)
    run_until(r, lambda: r.loop._moved_for == r.core.commands.mission_id, limit=6000)  # noqa: SLF001
    assert r.core.ms.phase == "approach"
    sl_ = r.loop.evidence.slam
    # the hold over its limit as the evidence reports it (the SLAM tracker's own limit untouched, so its pose read does
    # not raise first): with the slam bypass the recognition write gate finds it, without it the readiness does
    r.loop.evidence.slam = lambda ns: dataclasses.replace(sl_(ns), mode="holding", hold_travel_m=50.0,
                                                          hold_mission_gen=r.loop.evidence.mission_gen(ns))
    run_until(r, lambda: r.loop.permit.state == ra.LATCHED, limit=400)
    assert r.loop.permit.state == ra.LATCHED  # the DISARM is immediate, as today
    run_until(r, lambda: r.loop.session.results, limit=400)
    assert [(e["outcome"], e["reason"]) for e in r.loop.session.results] == [
        ("cancelled", "hold_expired_before_insert")], stages(r)
    pend = r.loop.recognition.c_retry
    assert pend is not None and pend["state"] == "pending"  # not issued at the end itself
    assert pend["cause"]["where"] == ("rec_write" if where == "rec_write" else "readiness")
    r.loop.evidence.slam = sl_
    run_until(r, lambda: r.loop.recognition.c_retry["state"] == "standing", limit=800)
    assert r.loop.stand_since_ns is not None and r.loop.recognition.c_retry["stand_odom_rear"] is not None


def test_a_move_off_the_records_stand_drops_it_and_the_c_goes_back_to_b(c_open):
    r = retry_rig()
    c_submitted(r)
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=400)
    events = events_of(r)
    x, y, yaw = r.loop.recognition.c_retry["stand_odom_rear"]
    r.loop.recognition.c_retry["stand_odom_rear"] = (x - rw.D5_STILL_M * 2, y, yaw)
    r.tick()
    assert r.loop.recognition.c_retry is None
    assert any(e.get("t") == "c_retry_cleared" and e.get("why") == "parent_moved" for e in events)
    assert r.loop.recognition.registration_why(r.loop._rec_view(r.now)) == "parent_invalid"
    # and the generation no longer closes mid-field: the tape start is asked again (back to B)
    assert not r.loop._c_retry_in_place(r.core.relocalize_generation())  # noqa: SLF001


def test_an_odometry_break_drops_the_record(c_open):
    r = retry_rig()
    c_submitted(r)
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=400)
    events = events_of(r)
    r.loop.odom_gen += 1
    r.tick()
    assert r.loop.recognition.c_retry is None
    assert any(e.get("t") == "c_retry_cleared" and e.get("why") == "odometry_broken" for e in events)


def test_a_second_relocalization_drops_the_bound_record(c_open):
    r = retry_rig()
    c_submitted(r)
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=400)
    relocalize_here(r)
    assert r.loop.recognition.c_retry["bound_reloc_gen"] is not None
    events = events_of(r)
    r.core.require_relocalization(r.loop._t(r.now), "test")  # noqa: SLF001
    r.tick(3)
    assert r.loop.recognition.c_retry is None
    assert any(e.get("t") == "c_retry_cleared" and e.get("why") == "relocalized" for e in events)
    assert r.loop.recognition.registration_why(r.loop._rec_view(r.now)) is not None


def test_past_the_cap_no_record_is_issued(c_open, monkeypatch):
    """The cap counts per root registration; with no retry left the first expiry already exhausts it."""
    monkeypatch.setattr(rl, "C_HOLD_RETRIES", 0)
    r = retry_rig()
    c_submitted(r)
    events = events_of(r)
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    r.tick(60)
    assert r.loop.recognition.c_retry is None
    assert any(e.get("t") == "c_retry_exhausted" for e in events)


def test_an_expiry_inside_the_insert_takes_the_field_recovery_and_leaves_no_record(c_open):
    r = retry_rig()
    c_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "insert" or ended(r), limit=8000)
    assert r.core.ms.phase == "insert"
    r.loop._emergency(r.now, "send:slam:hold_too_long")  # noqa: SLF001
    run_until(r, lambda: r.loop.session.results, limit=400)
    assert r.loop.session.results[-1]["outcome"] == "recovery_required"
    r.tick(60)
    assert r.loop.recognition.c_retry is None


def test_a_hold_raised_inside_the_slam_pose_read_is_the_same_end(c_open):
    """Codex plan r1 P2-2: the tracker's own raise (``LocalizationStale ... while holding``) on the approach."""
    from forklift_core.localization.slam_pose import LocalizationStale

    r = retry_rig()
    c_submitted(r)
    run_until(r, lambda: r.loop._moved_for == r.core.commands.mission_id, limit=6000)  # noqa: SLF001
    orig = r.core.hooks.slam_rear

    def raising(t):
        raise LocalizationStale("dead reckoning 0.80 m while holding")

    r.core.hooks.slam_rear = raising
    run_until(r, lambda: r.loop.permit.state == ra.LATCHED, limit=50)
    r.core.hooks.slam_rear = orig
    run_until(r, lambda: r.loop.session.results, limit=400)
    assert r.loop.session.results[-1]["reason"] == "hold_expired_before_insert"
    assert r.loop.recognition.c_retry["cause"]["where"] == "slam_rear"


def test_the_ends_generation_superseded_before_it_closes_drops_the_record(c_open):
    """Codex plan r1 P2-3: only the generation the end opened binds the record."""
    r = retry_rig()
    c_submitted(r)
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=400)
    events = events_of(r)
    r.core.cargo.relocalize_required = r.core.relocalize_generation() + 5  # another generation in its place
    r.tick(3)
    assert r.loop.recognition.c_retry is None
    assert any(e.get("t") == "c_retry_cleared" and e.get("why") == "relocalized" for e in events)


def test_a_state_off_the_stand_inside_one_read_drops_the_record(c_open):
    """Codex plan r1 P2-4: the record's span takes every STATE, as the B handoff's -- an out-and-back between ticks."""
    r = retry_rig()
    c_submitted(r)
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=400)
    r.loop._c_retry_span["bad"] = True  # noqa: SLF001 -- a STATE out of the span, noted by _span_note
    r.tick()
    assert r.loop.recognition.c_retry is None


def test_the_retry_keeps_the_confirmed_rectangle_and_draws_the_outline_under_the_new_correction(c_open):
    """Codex plan r1 P2-5: the confirmed / exempted ``rect`` is the root's; the planner's ``pose_rect`` is the
    face under the correction the record bound."""
    from forklift_core.live import c_region as cr
    from forklift_core.live.recognition_worker import compose

    r = retry_rig()
    c_submitted(r)
    rec_ = r.loop.recognition
    root = rec_.registration.extra["c_region"]
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (rec_.c_retry or {}).get("state") == "standing", limit=400)
    relocalize_here(r)
    reg = rec_.registration
    got = reg.extra["c_region"]
    assert got["rect"] == root["rect"] and r.loop._register_region["region"] == list(root["rect"])  # noqa: SLF001
    face = compose(tuple(reg.correction), reg.candidate.face_odom)
    err = root["pose_error"]
    want = cr.pose_rect(face, float(reg.result.frozen.deck_depth_m), float(rec_.s.spec.deck_width_m),
                        lateral_m=err[0], along_m=err[1], yaw_rad=err[2])
    assert got["pose_rect"] == pytest.approx(list(want), abs=1e-12)
    assert got["correction"] == root["correction"]  # the allowance's reference stays the root's (r2 P2-5)



def _to_standing(r):
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=400)


def test_a_tape_declaration_closing_the_generation_drops_the_record(c_open):
    """Codex 3b-3 r2 P2-1: only a confirmation where the truck stands binds; the declaration seeds the tape start."""
    r = retry_rig()
    c_submitted(r)
    _to_standing(r)
    events = events_of(r)
    gen = r.core.relocalize_generation()
    reply, _ = ask(r, "relocalize_declare", generation=gen)
    assert reply["t"] == "ack", reply
    run_until(r, lambda: r.core.relocalize_generation() is None, limit=400)
    r.tick(3)
    assert r.loop.recognition.c_retry is None
    assert any(e.get("t") == "c_retry_cleared" and e.get("why") == "declared" for e in events)
    assert r.loop.recognition.registration_why(r.loop._rec_view(r.now)) == "parent_invalid"


def test_a_retry_cancelled_before_it_moves_leaves_no_new_record(c_open):
    """Codex 3b-3 r2 P2-2: an immediate cancel keeps the last end's reason; no hold mark of this mission, no retry and
    no relocalization asked."""
    r = retry_rig()
    c_submitted(r)
    _to_standing(r)
    relocalize_here(r)
    assert retry_submit(r)["t"] == "ack"
    r.tick()
    reply, _ = ask(r, "mission_cancel")
    run_until(r, lambda: r.core.commands.status not in rl.RealLoop.MISSION_ACTIVE, limit=400)
    r.tick(30)
    assert r.loop.recognition.c_retry is None and r.core.relocalize_generation() is None


def test_another_stop_after_the_hold_was_seen_is_not_a_hold_end(c_open):
    """Codex 3b-3 r2 P2-3: the mark belongs to the stop adopted -- a console DISARM after the hold was read ends the
    mission as that DISARM."""
    r = retry_rig()
    c_submitted(r)
    run_until(r, lambda: r.loop._moved_for == r.core.commands.mission_id, limit=6000)  # noqa: SLF001
    r.loop._c_hold_mark("readiness", "slam:hold_too_long")  # noqa: SLF001 -- read, then another stop adopted
    r.loop._emergency(r.now, "console_disarm")  # noqa: SLF001
    run_until(r, lambda: r.loop.session.results, limit=400)
    assert r.loop.session.results[-1]["reason"] == "real:console_disarm"
    r.tick(30)
    assert r.loop.recognition.c_retry is None


def test_a_correction_moved_after_the_retry_submit_keeps_the_start(c_open):
    """Codex 3b-3 r2 P2-4 (r3 P3): the gates after the submit project the record's odometry stand with the correction
    now -- the first C expires on the approach, and the retry's own first moving DRIVE goes out after a 2 cm move."""
    r = retry_rig()
    c_submitted(r)
    run_until(r, lambda: r.loop._moved_for == r.core.commands.mission_id, limit=6000)  # noqa: SLF001
    first_mid = r.core.commands.mission_id
    sl_ = r.loop.evidence.slam
    r.loop.evidence.slam = lambda ns: dataclasses.replace(sl_(ns), mode="holding", hold_travel_m=50.0,
                                                          hold_mission_gen=r.loop.evidence.mission_gen(ns))
    run_until(r, lambda: r.loop.session.results, limit=400)
    r.loop.evidence.slam = sl_
    assert r.loop.session.results[-1]["reason"] == "hold_expired_before_insert"
    run_until(r, lambda: (r.loop.recognition.c_retry or {}).get("state") == "standing", limit=800)
    relocalize_here(r)
    assert retry_submit(r)["t"] == "ack"
    retry_mid = r.core.commands.mission_id
    assert retry_mid != first_mid
    cx, cy, cyaw = r.slam.correction
    r.slam.correction = (cx + 0.04, cy, cyaw)  # SLAM moves the map 4 cm (past the stand's width) under a truck that stands
    run_until(r, lambda: r.tracker.applied[0] == r.slam.correction, limit=50)
    run_until(r, lambda: r.loop._moved_for == retry_mid or ended(r), limit=6000)  # noqa: SLF001
    assert r.loop._moved_for == retry_mid, r.core.commands.end_reason  # noqa: SLF001 -- past every start gate


def test_the_count_runs_one_two_then_exhausted_on_the_same_root(c_open):
    """Codex 3b-3 r2 P3: the lineage through two retries, then back to B."""
    r = retry_rig()
    first = c_submitted(r)
    rec_ = r.loop.recognition
    events = events_of(r)
    for n in (1, 2):
        _to_standing(r)
        assert rec_.c_retry["count"] == n and rec_.c_retry["root_serial"] == first["register_serial"]
        relocalize_here(r)
        assert rec_.registration.extra["c_retry"] == {"root_serial": first["register_serial"], "count": n}
        assert retry_submit(r)["t"] == "ack"
    expire_at_the_stand(r)
    ended_with(r, "hold_expired_before_insert")
    r.tick(60)
    assert rec_.c_retry is None and rec_.c_retry_last["why"] == "exhausted"
    assert any(e.get("t") == "c_retry_exhausted" and e.get("count") == 2 for e in events)
    assert r.loop.real_status(r.now)["c_retry"]["last"]["why"] == "exhausted"
