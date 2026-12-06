"""10b-3a (docs/plans/2026-12-06-recognition-bc-open.md): C observe and register on the B end's handoff -- the handoff's
validity at the request (same relocalization and odometry, the stand unbroken, the truck where B left it, B's openings
seen through), the C window around B's face, the C registration (stage C, B's serial as parent, scope insert) with the
handoff checked again inside the lock, and a C replaced from the same handoff. The C submit stays closed."""

from forklift_core.live import recognition_worker as rw

from test_real_loop_recognition import PID, ask, b_registered, rig, status, submit_


def handoff_(r, reg, **over):
    """The handoff row the loop publishes at the B end (real_loop._b_handoff_tick), at the current stand."""
    rec = r.loop.recognition
    stop = rec.tracker.current()
    view = r.loop._rec_view(r.now)  # noqa: SLF001
    h = {"pallet_id": PID, "b_register_serial": reg["register_serial"], "b_candidate_id": reg["candidate_id"],
         "b_openings_through": True, "odom_gen": r.loop.odom_gen, "handoff_gen": rec.handoff_gen, "t": 0.0,
         "reloc_key": list(view.reloc_key), "end_odom_rear": list(r.loop.odom_pose), "b_face_base": [1.75, 0.0, 0.0],
         "run_id": "run", "session_epoch": 1, "stand_since_ns": rec.tracker.t_start(stop),
         "warnings": ["handoff_not_durable"]}
    h.update(over)
    rec.handoff = h
    return h


def c_ready(r):
    reg = b_registered(r)
    r.loop.recognition.s.n_c = 3  # the rig's short C window (n_c_frames 3)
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
    assert reply["stage"] == "C" and reply["n"] == r.loop.recognition.s.n_c
    assert st["observe"]["status"] == "c_result"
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
    r = rig()
    c_ready(r)
    r.loop.recognition.handoff["stand_since_ns"] -= 1
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] == "parent_moved"
    assert r.loop.recognition.handoff is None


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
