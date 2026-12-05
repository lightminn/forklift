"""10b-2 (docs/plans/2026-12-06-recognition-bc-open.md): the B approach-only mission in the rig -- kind per submit,
B's own start reference, the bound operator confirmation, ``plan_approach``, the approach-only install, the end
``done / approach_only_done`` and A's speed cap."""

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
    assert ev["register_serial"] == reg["register_serial"] and ev["b"]["c_stop_distance_m"] == pytest.approx(0.8)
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


def test_b_runs_at_as_supervised_cap():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.core.ms.phase == "approach" and r.core.mission_kind == "B")
    assert r.loop._speed_cap() == pytest.approx(min(r.loop.max_speed_mps, r.loop.declared_speed_mps))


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


def test_b_is_refused_off_its_own_start_and_accepted_at_it():
    """B's reference is the range's b_observe_rear (the rig: the stand pose), not the tape start."""
    r = b_rig()
    reg = b_registered(r)
    confirm(r, reg)
    row = r.ranges.rows[PID]
    off = (row[2][0] - 0.11, row[2][1], row[2][2])
    r.ranges.rows[PID] = (row[0], row[1], off)
    assert say_submit(r, reg) == "not_at_start"


def test_a_c_registration_submit_stays_closed():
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
    assert say_submit(r, reg) == "clearance_unknown"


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


def test_a_first_drive_never_proven_before_its_expiry_ends_the_mission_stop_ended():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    # no STATE ever names it (a sequence the MCU never applied) and its validity has passed
    fd.update(proven=False, seq=0xFFFF, expires_ns=r.now - 1)
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "stop_ended")


def test_a_zero_frame_before_the_first_drives_proof_ends_the_mission_first_drive_unproven():
    r = b_rig()
    b_submitted(r)
    run_until(r, lambda: r.loop._first_drive is not None)  # noqa: SLF001
    fd = r.loop._first_drive  # noqa: SLF001
    fd["proven"], fd["superseded"] = False, True  # a HOLD or a safety stop went out before the STATE proof
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("failed", "first_drive_unproven")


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
    b_submitted(r)
    run_until(r, lambda: ended(r), limit=8000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    assert asked and set(asked) == {"approach"}  # the layer was given the end allowance on B's approach
