"""10b-3a (docs/plans/2026-12-06-recognition-bc-open.md): C observe and register on the B end's handoff -- the handoff's
validity at the request (same relocalization and odometry, the stand unbroken, the truck where B left it, B's openings
seen through), the C window around B's face, the C registration (stage C, B's serial as parent, scope insert) with the
handoff checked again inside the lock, and a C replaced from the same handoff. The C submit stays closed."""

from forklift_core.live import real_recognition as rr
from forklift_core.live import recognition_worker as rw

from test_real_loop_recognition import PID, ask, b_registered, rig, set_correction, status, submit_


def handoff_(r, reg, **over):
    """The handoff row the loop publishes at the B end (real_loop._b_handoff_tick), at the current MCU stand, with
    its own span (10b-3a: Codex impl round 1 P2-3) and B's face frozen in odom (plan check P2)."""
    rec = r.loop.recognition
    view = r.loop._rec_view(r.now)  # noqa: SLF001
    b_face_odom = list(rec.registration.candidate.face_odom)
    base = rw.base_pose(tuple(r.loop.odom_pose), rec.s.rear_offset_m)
    h = {"pallet_id": PID, "b_register_serial": reg["register_serial"], "b_candidate_id": reg["candidate_id"],
         "b_openings_through": True, "odom_gen": r.loop.odom_gen, "handoff_gen": rec.handoff_gen, "t": 0.0,
         "reloc_key": list(view.reloc_key), "end_odom_rear": list(r.loop.odom_pose),
         "b_face_base": list(rw.compose(rw.inverse(base), tuple(b_face_odom))), "b_face_odom": b_face_odom,
         "run_id": "run", "session_epoch": 1, "stand_since_ns": r.loop.stand_since_ns,
         "warnings": ["handoff_not_durable"]}
    h.update(over)
    rec.handoff = h
    lift = float(r.loop.samples[-1].state.lift_m)
    r.loop._handoff_span = {"pose": tuple(r.loop.odom_pose), "lo": lift, "hi": lift, "bad": False}  # noqa: SLF001
    return h


N_C = 4  # the rig's C window: not B's 3, so a test can tell which count reached the worker (round 1 P3)


def c_ready(r):
    reg = b_registered(r)
    s = r.loop.recognition.s
    s.n_c, s.decision = N_C, {**s.decision, "n_c_frames": N_C}
    handoff_(r, reg)
    return reg


def observe_c(r, ticks=8):
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(ticks)
    return reply, status(r)


def c_candidate(r):
    _, st = observe_c(r)
    assert st["observe"]["status"] == "c_result", st
    (c,) = [c for c in st["candidates"] if c["stage"] == "C"]
    return c


# --- the request -----------------------------------------------------------------------------------------------------
def test_c_needs_the_b_ends_handoff():
    r = rig()
    b_registered(r)
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] == "no_handoff"


def test_c_observes_n_c_frames_around_bs_face_and_gives_one_c_candidate_with_bs_serial_as_parent():
    r = rig()
    reg = c_ready(r)
    reply, st = observe_c(r)
    assert reply["stage"] == "C" and reply["n"] == N_C != r.loop.recognition.s.n_b
    assert st["observe"]["status"] == "c_result" and st["observe"]["have"] == N_C  # round 1 P3
    c = next(c for c in st["candidates"] if c["stage"] == "C")
    cand = r.loop.recognition.table.get(c["candidate_id"], now_ns=r.now)
    assert cand.parent_serial == reg["register_serial"] and cand.openings_through


def test_c_on_another_pallet_than_the_handoffs_is_refused():
    r = rig()
    reg = c_ready(r)
    r.loop.recognition.handoff["pallet_id"] = "P-other"
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] == "handoff_pallet_mismatch"
    assert r.loop.recognition.handoff is not None and reg


def test_a_truck_moved_off_bs_end_is_parent_moved_and_drops_the_handoff():
    r = rig()
    reg = c_ready(r)
    x, y, yaw = r.loop.recognition.handoff["end_odom_rear"]
    r.loop.recognition.handoff["end_odom_rear"] = [x - rw.D5_STILL_M * 2, y, yaw]
    events = []
    r.loop.recognition._emit = events.append  # noqa: SLF001
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] == "parent_moved"
    assert r.loop.recognition.handoff is None
    assert any(e.get("t") == "handoff_cleared" and e.get("why") == "parent_moved" for e in events) and reg


def test_a_stand_that_began_after_bs_end_is_parent_moved():
    """The loop's guard drops it before the request (Codex 10b-3a impl round 1 P2-3): the MCU stand, not the stop."""
    r = rig()
    c_ready(r)
    events = []
    r.loop.recognition._emit = events.append  # noqa: SLF001
    r.loop.recognition.handoff["stand_since_ns"] -= 1
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] == "no_handoff"
    assert r.loop.recognition.handoff is None
    assert any(e.get("t") == "handoff_cleared" and e.get("why") == "parent_moved" for e in events)


def test_a_new_observation_stop_alone_keeps_the_handoff():
    """P2-3: a SLAM freshness loss restarts the observation stop, not the MCU stand; the handoff stays."""
    r = rig()
    c_ready(r)
    rec = r.loop.recognition
    real = rec.tracker.t_start
    rec.tracker.t_start = lambda stop: (real(stop) or 0) + 1
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID)
    assert reply["t"] == "ack", reply
    assert rec.handoff is not None


def test_the_handoff_span_drops_it_on_the_tick_it_goes_out():
    """P2-3 / plan tests: 6 mm from B's end is out (``_span_out``: past D5_STILL_M / 2), 5 mm is in; an excursion
    latched before the truck came back still drops it -- on the tick, before any request."""
    for dx, kept in ((0.005, True), (0.006, False)):
        r = rig()
        c_ready(r)
        x, y, h = r.loop._handoff_span["pose"]  # noqa: SLF001
        r.loop._handoff_span["pose"] = (x - dx, y, h)  # noqa: SLF001  -- the truck dx ahead of the span's start
        r.tick(1)
        assert (r.loop.recognition.handoff is not None) is kept, dx
    # out and back through what every STATE calls (``_span_note``; impl round 2 P3): 6 mm out, then back
    r = rig()
    c_ready(r)
    loop = r.loop
    pose_, lift = loop.odom_pose, float(loop.samples[-1].state.lift_m)
    loop.odom_pose = (pose_[0] + 0.006, pose_[1], pose_[2])
    loop._span_note(lift, False)  # noqa: SLF001
    loop.odom_pose = pose_
    loop._span_note(lift, False)  # noqa: SLF001
    assert loop.recognition.handoff is not None  # the guard has not run yet
    r.tick(1)
    assert loop.recognition.handoff is None


def test_another_relocalization_or_odometry_gives_no_c():
    """The loop drops such a handoff on its tick (odometry_broken / relocalized); the request checks it again."""
    for key, value in (("odom_gen", 10**6), ("reloc_key", ["other", None])):
        r = rig()
        reg = c_ready(r)
        r.loop.recognition.handoff[key] = value
        assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] in ("no_handoff", "parent_moved")
        assert r.loop.recognition.handoff is None
        rec = r.loop.recognition
        handoff_(r, reg, **{key: value})
        stop = rec.tracker.current()
        assert rec._c_request_why(PID, r.loop._rec_view(r.now), r.loop.odom_gen, stop) == "parent_moved"  # noqa: SLF001
        assert rec.handoff is None


def test_b_without_its_openings_seen_through_gives_no_c():
    r = rig()
    c_ready(r)
    r.loop.recognition.handoff["b_openings_through"] = False
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] == "b_openings_not_through"


def test_no_face_near_bs_is_c_unresolved_and_nothing_registrable():
    r = rig()
    c_ready(r)
    r.reads.ahead = 1.75 + 0.2  # outside the c_search window (0.10 m) around B's face
    _, st = observe_c(r)
    assert st["observe"]["status"] == "c_unresolved"
    assert not [c for c in st["candidates"] if c["stage"] == "C"]


# --- the registration ------------------------------------------------------------------------------------------------
def test_c_registers_as_stage_c_with_scope_insert_and_keeps_the_handoff():
    r = rig()
    reg = c_ready(r)
    gen = r.loop.recognition.handoff_gen
    c = c_candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack", reply
    assert reply["stage"] == "C" and reply["scope"] == "insert" and reply["register_serial"] > reg["register_serial"]
    assert reply["parent_serial"] == reg["register_serial"]
    assert "handoff_not_durable" in reply["warnings"]
    rec = r.loop.recognition
    assert rec.origin[PID].stage == "C" and rec.registration.stage == "C"
    assert rec.handoff is not None and rec.handoff_gen == gen  # kept: a C may be replaced from the same handoff


def test_the_handoff_is_checked_again_at_the_registration():
    r = rig()
    c_ready(r)
    c = c_candidate(r)
    r.loop.recognition.invalidate_handoff("test")
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == "parent_invalid"


def test_a_c_observed_under_an_older_handoff_is_parent_invalid():
    r = rig()
    reg = c_ready(r)
    c = c_candidate(r)
    r.loop.recognition.invalidate_handoff("test")
    handoff_(r, reg)  # a new handoff (another generation)
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == "parent_invalid"


def test_a_c_is_replaced_from_the_same_handoff_before_its_submit():
    r = rig()
    c_ready(r)
    first = c_candidate(r)
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=first["candidate_id"])[0]["t"] == "ack"
    second = c_candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=second["candidate_id"])
    assert reply["t"] == "ack" and reply["stage"] == "C"


def test_an_a_or_b_registration_still_ends_the_handoff():
    r = rig()
    reg = c_ready(r)
    r.loop.recognition.note_origin(PID, "B", reg["register_serial"] + 1, reg["targets_revision"])
    assert r.loop.recognition.handoff is None


def test_the_c_submit_stays_closed_until_10b_3b():
    r = rig()
    c_ready(r)
    c = c_candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert submit_(r, reply["targets_revision"], register_serial=reply["register_serial"])["reason"] == \
        "c_mission_not_open"


def test_after_a_real_b_mission_c_observes_from_its_handoff_and_registers():
    from test_real_loop_b_mission import b_rig, b_submitted, ended, run_until

    r = b_rig()
    reg = b_submitted(r)
    run_until(r, lambda: ended(r))
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    h = r.loop.recognition.handoff
    r.loop.recognition.s.n_c = 3
    r.reads.ahead, r.reads.side, r.reads.yaw = h["b_face_base"]  # the camera sees the face where B left it
    c = c_candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and reply["stage"] == "C" and reply["parent_serial"] == reg["register_serial"]


# --- Codex 10b-3a impl round 1: blockage refuses, drift warns, rivals refuse ------------------------------------------
def _reads_with(r, extra_of_frame):
    """The rig's confirmed face each frame plus ``extra_of_frame(k)`` entries (base_link)."""
    from forklift_core.perception import bundled_decision as bd

    def read(frames, spec, stage, params, through):
        e = bd.Entry(r.reads.ahead, r.reads.side, r.reads.yaw, "confirmed_shape", (), True, r.reads.ahead)
        return [bd.FrameRead((e, *extra_of_frame(k))) for k in range(len(frames))]

    r.loop.recognition.worker = rr.SyncWorker(read=read)


def test_a_blocked_read_of_cs_face_refuses_its_registration():
    """P1-1: two clean reads and one blocked read of the same face -- the row and the register say opening_blocked."""
    from forklift_core.perception import bundled_decision as bd

    r = rig()
    c_ready(r)
    blocked = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 1.75, blocked=True)
    _reads_with(r, lambda k: (blocked,) if k == 0 else ())
    c = c_candidate(r)
    assert not c["registrable"] and c["why"] == "opening_blocked"
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "reject" and reply["reason"] == "opening_blocked"


def test_a_c_drift_is_a_warning_on_the_row_and_the_ack():
    """P2-2: a 20 mm correction after the commit registers, warned correction_moved."""
    r = rig()
    c_ready(r)
    c = c_candidate(r)
    set_correction(r, (0.0, 0.02, 0.0))
    r.tick(1)
    row = next(x for x in status(r)["candidates"] if x["candidate_id"] == c["candidate_id"])
    assert "correction_moved" in row["warnings"]
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and "correction_moved" in reply["warnings"], reply


def test_a_persistent_rival_in_the_range_refuses_c():
    """P1-2: a second face 140 mm to the side in every frame, its pallet centre in the range: c_ambiguous."""
    from forklift_core.perception import bundled_decision as bd

    r = rig()
    c_ready(r)
    rival = bd.Entry(1.75, 0.14, 0.0, "unconfirmed", ("spec_provisional",), True, 1.75)
    _reads_with(r, lambda k: (rival,))
    _, st = observe_c(r)
    assert st["observe"]["status"] == "c_ambiguous"
    assert not [x for x in st["candidates"] if x["stage"] == "C"]


# --- Codex 10b-3a impl round 2 ---------------------------------------------------------------------------------------
def test_a_c_result_whose_handoff_went_while_it_computed_is_not_committed():
    """P2-1: the handoff dropped between the freeze and the commit -- the result ends parent_invalid, no row."""
    r = rig()
    c_ready(r)
    rec = r.loop.recognition
    rec.worker = rr.SyncWorker(read=lambda *a: (rec.invalidate_handoff("test"), r.reads(*a))[1])
    reply, _ = ask(r, "recognize", stage="C", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(8)
    st = status(r)
    assert st["observe"]["status"] == "parent_invalid"
    assert not [x for x in st["candidates"] if x["stage"] == "C"]


def test_a_rival_brought_into_the_range_by_a_correction_warns_on_the_row_and_the_ack():
    """P2-2: a one-frame rival 160 mm aside enters the range after a 20 mm correction: c_competitor_seen."""
    from forklift_core.perception import bundled_decision as bd

    r = rig()
    c_ready(r)
    rival = bd.Entry(1.75, 0.16, 0.0, "unconfirmed", ("spec_provisional",), True, 1.75)
    _reads_with(r, lambda k: (rival,) if k == 0 else ())
    c = c_candidate(r)
    assert "c_competitor_seen" not in c["warnings"]
    set_correction(r, (0.0, -0.02, 0.0))
    r.tick(1)
    row = next(x for x in status(r)["candidates"] if x["candidate_id"] == c["candidate_id"])
    assert "c_competitor_seen" in row["warnings"]
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and "c_competitor_seen" in reply["warnings"], reply


# --- Codex 10b-3a impl round 3 ---------------------------------------------------------------------------------------
def test_the_rival_warning_follows_the_projected_verdict():
    """P3: a one-frame rival 140 mm aside is c_competitor_seen at the freeze; a correction taking it out of the range
    and the window drops the warning from the row (the observation's flag stays in the record)."""
    from forklift_core.perception import bundled_decision as bd

    r = rig()
    c_ready(r)
    rival = bd.Entry(1.75, 0.14, 0.0, "unconfirmed", ("spec_provisional",), True, 1.75)
    _reads_with(r, lambda k: (rival,) if k == 0 else ())
    c = c_candidate(r)
    assert "c_competitor_seen" in c["warnings"] and "c_competitor_seen" in c["flags"]
    set_correction(r, (0.0, 0.02, 0.0))
    r.tick(1)
    row = next(x for x in status(r)["candidates"] if x["candidate_id"] == c["candidate_id"])
    assert "c_competitor_seen" not in row["warnings"]
