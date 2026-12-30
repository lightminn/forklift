"""10b-3a (docs/plans/2026-12-06-recognition-bc-open.md): C observe and register on the B end's handoff -- the handoff's
validity at the request (same relocalization and odometry, the stand unbroken, the truck where B left it, B's openings
seen through), the C window around B's face, the C registration (stage C, B's serial as parent, scope insert) with the
handoff checked again inside the lock, and a C replaced from the same handoff. The C submit stays closed."""

import json
import pytest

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


def c_grid():
    """A real-layer-like grid for the C region's raster margin (10b-3a-ii): 50 mm cells, 3 s kept, 10 mm range bound."""
    from forklift_core.perception.obstacle_grid import AgeErrorTable, GridConfig

    table = AgeErrorTable((0.0, 1.0, 3.0), (0.005, 0.010, 0.020), (0.001, 0.002, 0.004))
    return GridConfig(-10.0, 10.0, -10.0, 10.0, table, resolution_m=0.05, occupied_max_age_s=3.0, sensor_bound_m=0.010)


def c_ready(r, *, fit=True, grid=True):
    reg = b_registered(r)
    s = r.loop.recognition.s
    s.n_c, s.decision = N_C, {**s.decision, "n_c_frames": N_C}
    if grid:  # grid=False: the one the loop took from its real layer
        r.loop.c_grid = (c_grid(), 0.25)  # 10b-3a-ii: the real layer's grid and LiDAR offset
    if fit:
        from forklift_core.live import fork_trial as ft

        s.fork_blades = ft.NOMINAL_REAL_FORK["blades"]
        s.fork_fit = ft.nominal_result(ft.estimated_walls_m(0.42, 0.19, 0.045), deck_width_m=0.42,
                                       blades=s.fork_blades, reach_m=0.2, walls_provenance="estimate",
                                       fork_provenance="nominal", row_grid=(0.19, 0.045))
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


@pytest.mark.parametrize("breaks", [False, True])
def test_cs_look_is_begun_with_its_first_frame_about_the_place_it_ends_up_read_for(breaks):
    """docs/plans/2026-12-30-pallet-read-time.md: what the reader is told ahead is what the worker asks of it in the end."""
    import dataclasses

    from forklift_core.perception.bundled_recognition import BundledParams

    class Ahead:
        def __init__(self):
            self.begun, self.drops = [], 0

        def begin(self, *a):
            self.begun.append(a)
            if breaks:
                raise RuntimeError

        def drop(self):
            self.drops += 1

    r = rig()
    c_ready(r)
    s, asked = r.loop.recognition.s, []
    s.params, s.read_ahead, real = BundledParams(whole_frames=3), Ahead(), r.reads.__call__
    s.worker._read = lambda *a: (asked.append(a), real(*a))[1]  # noqa: SLF001
    _, st = observe_c(r)
    assert st["observe"]["status"] == "c_result"
    ((_t, n, params, through),), (frames, _spec, stage, told, said) = s.read_ahead.begun, asked[-1]
    assert stage == "C" and n == N_C == len(frames) and (params, through) == (told, said) and params.look_at is not None
    assert s.read_ahead.drops
    observe_c(r)
    assert len(s.read_ahead.begun) == 2  # once a look
    s.params = dataclasses.replace(s.params, whole_frames=0)
    observe_c(r)
    assert len(s.read_ahead.begun) == 2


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


def test_a_stand_not_shown_for_a_moment_keeps_the_handoff():
    """UBAI 1174251: STATEs come 0.5 s late begin another MCU stand where the truck stood all the while. Whether it moved is told
    by the handoff's own span, which every STATE goes through."""
    r = rig()
    c_ready(r)
    r.loop.stand_since_ns = None
    r.tick(3)
    assert r.loop.stand_since_ns != r.loop.recognition.handoff["stand_since_ns"]
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["t"] == "ack"


def test_a_read_taken_before_the_stand_was_not_shown_for_a_moment_is_registered():
    """Codex: a valid C waiting for its registration ended ``stop_changed`` with its handoff intact."""
    r = rig()
    c_ready(r)
    c = c_candidate(r)
    r.loop.stand_since_ns = None
    r.loop._span_base["bad"] = True  # noqa: SLF001
    r.tick(3)
    (now,) = [x for x in status(r)["candidates"] if x["candidate_id"] == c["candidate_id"]]
    assert now["registrable"] is True and now["why"] is None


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


def test_b_without_its_openings_seen_through_opens_a_low_confidence_c_that_warns_and_registers():
    """Plan 2026-12-07 (lead (i-b)): an unverified B handoff no longer refuses C; C reads with the inherited
    b_openings_unverified, so it is low confidence, warns, and still registers for insertion (the user's rule: try to
    the end, warnings and a record)."""
    r = rig()
    reg = c_ready(r)
    r.loop.recognition.handoff["b_openings_through"] = False
    got = []
    r.loop.events = got.append
    c = c_candidate(r)
    assert c["registrable"] and c["confidence"] == "low" and "b_openings_unverified" in c["warnings"]
    ended = [e for e in got if e.get("t") == "recognition_observed"]
    assert ended and "b_openings_unverified" in ended[-1]["warnings"]
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and reply["stage"] == "C" and reply["scope"] == "insert", reply
    assert reply["parent_serial"] == reg["register_serial"] and "b_openings_unverified" in reply["warnings"]
    registered = [e for e in got if e.get("t") == "recognition_registered"]
    assert registered and "b_openings_unverified" in registered[-1]["warnings"]


def test_the_unverified_warning_rides_without_a_correction_and_on_every_c_end():
    """Codex impl round 4 P2-1: b_openings_unverified is the frozen handoff's fact -- the row keeps it while the map
    correction is lost, and an observation that ends without a C result (here c_unresolved) records it too."""
    r = rig()
    c_ready(r)
    r.loop.recognition.handoff["b_openings_through"] = False
    got = []
    r.loop.events = got.append
    c = c_candidate(r)
    rec = r.loop.recognition
    cand = rec.table.get(c["candidate_id"], now_ns=r.now)
    res = rec._results[c["candidate_id"]]  # noqa: SLF001
    lost = rr.View(**{**r.loop._rec_view(r.now).__dict__, "correction": None})  # noqa: SLF001
    assert "b_openings_unverified" in rec.candidate_warnings(cand, res, lost)
    r.reads.ahead = 1.75 + 0.2  # outside the C window: c_unresolved
    _, st = observe_c(r)
    assert st["observe"]["status"] == "c_unresolved"
    assert "b_openings_unverified" in st["observe"]["result_warnings"]
    ended = [e for e in got if e.get("t") == "recognition_observed"]
    assert ended[-1]["status"] == "c_unresolved" and "b_openings_unverified" in ended[-1]["warnings"]


def test_the_record_says_where_a_looks_time_went():
    """The truck 2026-12-28 23:10: 37 looks of 6-19 s, and no row said that all but one second of it was the computing."""
    import dataclasses

    r = rig()
    got: list = []
    r.loop.events = got.append
    c_ready(r)
    worker = r.loop.recognition.worker  # the rig's: it reads no clock, so its rows have no ``compute``
    poll = worker.poll
    worker.poll = lambda: [dataclasses.replace(res, took_ns=(8_200_000_000, 8_000_000_000)) for res in poll()]
    _, st = observe_c(r)
    b_row, row = (next(e for e in reversed(got) if e.get("t") == "recognition_observed" and e["stage"] == k) for k in "BC")
    took = row["took_ms"]
    assert set(took) == {"all", "wait", "frames", "hand", "answer", "compute", "read"}
    assert took["wait"] >= 0.0 and took["frames"] > 0.0 and (took["compute"], took["read"]) == (8200.0, 8000.0)
    assert took["all"] == pytest.approx(took["wait"] + took["frames"] + took["hand"] + took["answer"], abs=0.5)
    assert isinstance(row["ns"], int) and row["ns"] > b_row["ns"]
    json.dumps(row, allow_nan=False)
    assert "took_ms" not in st["observe"]  # the record's alone
    # one whose computing failed: how long that took is told too
    worker.poll = lambda: [dataclasses.replace(res, status="error:ValueError", took_ns=(9_000_000, 7_000_000)) for res in poll()]
    observe_c(r)
    row = [e for e in got if e.get("t") == "recognition_observed"][-1]
    assert row["status"] == "worker_failed" and (row["took_ms"]["compute"], row["took_ms"]["read"]) == (9.0, 7.0)


def test_a_look_without_enough_frames_says_how_long_it_waited():
    r = rig()
    got: list = []
    r.loop.events = got.append
    c_ready(r)
    side = r.loop.recognition
    side._ctx, side.observe, side._now_ns = {"asked_ns": 1_000_000_000}, {"observe_id": 9, "stage": "C"}, 4_500_000_000  # noqa: SLF001
    side._end("failed")  # noqa: SLF001
    assert got[-1]["t"] == "recognition_observed" and got[-1]["took_ms"] == {"all": 3500.0}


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


def test_the_c_submit_stays_closed_with_the_switch_shut(monkeypatch):
    from forklift_core.live import real_recognition as rreco

    monkeypatch.setattr(rreco, "C_MISSION_OPEN", False)  # 10b-3b-2 opened C; the switch still closes it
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
    r.loop.c_grid = (c_grid(), 0.25)  # 10b-3a-ii: the real layer's grid for the C region
    r.reads.ahead, r.reads.side, r.reads.yaw = h["b_face_base"]  # the camera sees the face where B left it
    c = c_candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and reply["stage"] == "C" and reply["parent_serial"] == reg["register_serial"]


def test_after_a_real_b_mission_whose_openings_were_blocked_c_still_registers_low_with_the_warning():
    """Plan 2026-12-07 (Codex round 2 P2-2): B registered with a blocked member -> the handoff real_loop publishes
    says not through -> C observes, low confidence, and pallet_register gives scope insert with the warning."""
    from test_real_loop_b_mission import b_rig, b_submitted, ended, run_until

    r = b_rig()
    r.reads.b_blocked = True
    reg = b_submitted(r)
    assert "b_opening_blocked" in reg["warnings"]
    run_until(r, lambda: ended(r))
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    h = r.loop.recognition.handoff
    assert h["b_openings_through"] is False
    r.loop.recognition.s.n_c = 3
    r.loop.c_grid = (c_grid(), 0.25)
    r.reads.ahead, r.reads.side, r.reads.yaw = h["b_face_base"]
    c = c_candidate(r)
    assert c["confidence"] == "low" and "b_openings_unverified" in c["warnings"]
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and reply["stage"] == "C" and reply["scope"] == "insert", reply
    assert reply["confidence"] == "low" and "b_openings_unverified" in reply["warnings"]


# --- Codex 10b-3a impl round 1: blockage refuses, drift warns, rivals refuse ------------------------------------------
def _reads_with(r, extra_of_frame):
    """The rig's confirmed face each frame plus ``extra_of_frame(k)`` entries (base_link)."""
    from forklift_core.perception import bundled_decision as bd

    def read(frames, spec, stage, params, through):
        e = bd.Entry(r.reads.ahead, r.reads.side, r.reads.yaw, "confirmed_shape", (), True, r.reads.ahead)
        return [bd.FrameRead((e, *extra_of_frame(k))) for k in range(len(frames))]

    r.loop.recognition.worker = rr.SyncWorker(read=read)


def test_a_blocked_read_of_cs_face_refuses_its_registration():
    """P1-1, by most of the reads since the plan 2026-12-21 2.3: the row and the register say opening_blocked."""
    from forklift_core.perception import bundled_decision as bd

    r = rig()
    c_ready(r)
    blocked = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 1.75, blocked=True)
    _reads_with(r, lambda k: (blocked,))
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


# --- 10b-3a-ii: the frozen C region and the nominal budget -----------------------------------------------------------
def c_registered(r, **kw):
    reg = c_ready(r, **kw)
    c = c_candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    return reg, c, reply


def test_a_c_registration_freezes_its_region_as_the_one_confirmation_rectangle():
    """The rectangle registered, shown (register_region, c_confirm) and recorded is the C region -- the outline under
    the pose error grown by the rasterizer's margin -- never d5_region(pose) (Codex plan P2)."""
    from forklift_core.live import c_region as cr

    r = rig()
    got: list = []
    r.loop.events = got.append
    _, _, reply = c_registered(r)
    assert reply["t"] == "ack", reply
    rec = r.loop.recognition
    frozen = rec.registration.extra["c_region"]
    st = r.loop.real_status(r.now)
    assert st["register_region"]["kind"] == "c_region" and st["register_region"]["region"] == frozen["rect"]
    assert reply["region"] == frozen["rect"] and reply["c_region"]["register_serial"] == reply["register_serial"]
    cc = st["c_confirm"]
    assert cc["region"] == frozen["rect"] and cc["register_serial"] == reply["register_serial"]
    # the region holds the registered outline grown by the pose error and the raster margin
    pose_rect = frozen["pose_rect"]
    assert frozen["rect"] == pytest.approx(list(cr.grow(pose_rect, frozen["raster"]["margin_m"])))
    assert pose_rect[2] > 0.30 and pose_rect[3] > 0.42  # the outline grown by the face pose's error
    assert frozen["allowance"][0] >= cr.DRIFT_FLOOR_M and frozen["allowance"][2] >= cr.DRIFT_FLOOR_RAD
    ev = [e for e in got if e.get("t") == "recognition_registered" and e.get("stage") == "C"][-1]
    assert ev["c_region"]["rect"] == frozen["rect"]


def test_the_c_warnings_ride_the_registration_and_never_refuse():
    r = rig()
    _, _, reply = c_registered(r)
    assert reply["t"] == "ack", reply
    for w in ("fork_trial_nominal", "fork_fit_estimated", "fork_config_unmeasured"):
        assert w in reply["warnings"], reply["warnings"]
    budget = r.loop.real_status(r.now)["c_confirm"]["budget"]
    assert budget["m_eff_m"] == pytest.approx(0.045)
    assert ("d7_budget" in reply["warnings"]) is (budget["fits"] is False)
    assert set(reply["warnings"]) <= set(r.loop.real_status(r.now)["recognition"]["registration"]["warnings"])


def test_without_a_fit_the_budget_warns_d7_budget_and_the_c_still_registers():
    r = rig()
    _, _, reply = c_registered(r, fit=False)
    assert reply["t"] == "ack" and "d7_budget" in reply["warnings"], reply
    assert "fork_fit" in r.loop.real_status(r.now)["c_confirm"]["budget"]["missing"]


def test_the_c_observation_record_carries_each_members_blocked_share():
    """Design 6.5 (user 2026-12-07): the ``recognition_observed`` C row keeps, per member, its frame and per opening the
    observed rays, the blocked share, the densest block and the lane bins -- the hardware day's distribution, refused
    or not; a B row has none."""
    from forklift_core.perception import bundled_decision as bd

    r = rig()
    got: list = []
    r.loop.events = got.append
    c_ready(r)
    lanes = tuple((40, 2 if k == 3 else 0) for k in range(8))
    ops = ((900, 0.0123, 2, lanes), (0, None, 0, tuple((0, 0) for _ in range(8))))  # the second opening unseen
    seen = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", (), True, 1.75, blockage=ops)
    _reads_with(r, lambda k: (seen,) if k == 1 else ())
    c = c_candidate(r)
    (row,) = c_observed_rows(got)
    assert row["blocked"] == 0 and row["registrable"] == c["registrable"]
    assert len(row["blockage"]) == row["members"] > 1  # the confirmed reads (no evidence) and the one seen
    (rec,) = [m for m in row["blockage"] if m["openings"]]
    assert rec["frame"] == 1 and rec["blocked"] is False and rec["openings"][1]["share"] is None
    json.dumps(row, allow_nan=False)
    assert rec["openings"][0] == {"observed": 900, "share": 0.0123, "cluster": 2, "lanes": [list(v) for v in lanes]}
    b_rows = [cl for e in got if e.get("t") == "recognition_observed" and e.get("stage") == "B" for cl in e["clusters"]]
    assert b_rows and all(cl["blockage"] == [] for cl in b_rows)


def test_a_refused_c_records_which_member_was_blocked():
    """Design 6.5: the refusal's own member is marked in the record, with its numbers, so the hardware day sees the
    distribution behind each refusal (Codex review P2)."""
    from forklift_core.perception import bundled_decision as bd

    r = rig()
    got: list = []
    r.loop.events = got.append
    c_ready(r)
    ops = ((2009, 201 / 2009, 1, tuple((40, 0) for _ in range(8))), (900, 0.0, 0, tuple((40, 0) for _ in range(8))))
    blocked = bd.Entry(1.75, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 1.75, blocked=True, blockage=ops)
    _reads_with(r, lambda k: (blocked,) if k != 0 else ())  # three of the four frames
    c = c_candidate(r)
    assert not c["registrable"] and c["why"] == "opening_blocked"
    (row,) = c_observed_rows(got)
    marked = [m for m in row["blockage"] if m["blocked"]]
    assert row["blocked"] == len(marked) == 3 and marked[0]["frame"] == 1
    assert marked[0]["openings"][0]["share"] == 201 / 2009


def c_observed_rows(got):
    """The C clusters of the newest ``recognition_observed`` record."""
    ev = [e for e in got if e.get("t") == "recognition_observed" and e.get("stage") == "C"][-1]
    return ev["clusters"]


def test_blades_that_miss_the_walls_refuse_the_c_registration():
    """The row, the observation record and the registration give the same refusal (Codex 3a-ii impl round 1 P2)."""
    from forklift_core.live import fork_trial as ft

    r = rig()
    got: list = []
    r.loop.events = got.append
    c_ready(r)
    s = r.loop.recognition.s
    s.fork_blades = ((0.18625, 0.055), (-0.18625, 0.055))  # EPAL's 0.3725 m into the outer legs
    s.fork_fit = ft.nominal_result(ft.estimated_walls_m(0.42, 0.19, 0.045), deck_width_m=0.42, blades=s.fork_blades,
                                   reach_m=0.2, walls_provenance="estimate", fork_provenance="nominal",
                                   row_grid=(0.19, 0.045))
    c = c_candidate(r)
    assert not c["registrable"] and c["why"] == "m_eff_negative" and not c["suggested"], c
    (row,) = c_observed_rows(got)
    assert not row["registrable"] and row["why"] == "m_eff_negative", row
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["reason"] == "m_eff_negative", reply
    assert r.loop.recognition.origin[PID].stage == "B"  # the targets did not move


def test_without_the_layer_grid_the_c_registration_refuses_c_region_unknown():
    r = rig()
    got: list = []
    r.loop.events = got.append
    c_ready(r)
    r.loop.c_grid = None
    c = c_candidate(r)
    assert not c["registrable"] and c["why"] == "c_region_unknown", c
    (row,) = c_observed_rows(got)
    assert not row["registrable"] and row["why"] == "c_region_unknown", row
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["reason"] == "c_region_unknown", reply
    assert r.loop.recognition.origin[PID].stage == "B"


def test_a_registrable_c_row_turns_refused_when_the_grid_goes():
    """The row is judged now, not at the observation: the same preflight as the registration's."""
    r = rig()
    c_ready(r)
    c = c_candidate(r)
    assert c["registrable"] and c["why"] is None, c
    r.loop.c_grid = None
    (c2,) = [x for x in status(r)["candidates"] if x["stage"] == "C"]
    assert not c2["registrable"] and c2["why"] == "c_region_unknown"


def test_the_c_region_is_drawn_for_the_grid_the_real_layer_gives():
    """Codex 3a-ii impl round 1 P3: the loop's own grid (the real layer's GridConfig and its LiDAR offsets), not one
    a test injects."""
    r = rig(rig_kw={"real_layer": True})
    lay = r.loop.real_layer
    assert r.loop.c_grid is not None and r.loop.c_grid[0] is lay.grid_config
    c_ready(r, grid=False)
    c = c_candidate(r)
    assert c["registrable"], c
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack", reply
    frozen = r.loop.recognition.registration.extra["c_region"]
    assert frozen["sized_for"]["age_s"] == pytest.approx(lay.grid_config.occupied_max_age_s)
    assert frozen["raster"]["margin_m"] > 0.0 and reply["region"] == frozen["rect"]


def test_the_region_stays_frozen_under_a_later_correction():
    r = rig()
    _, _, reply = c_registered(r)
    frozen = list(r.loop.real_status(r.now)["register_region"]["region"])
    set_correction(r, (0.004, -0.003, 0.002))
    r.tick(2)
    st = r.loop.real_status(r.now)
    assert st["register_region"]["region"] == frozen and st["c_confirm"]["region"] == frozen


def test_the_c_confirmation_binds_and_acknowledges_the_c_region_not_the_d5_region():
    r = rig()
    r.loop.d5_region = lambda pose: (pose[0], pose[1], 1.0, 1.0, pose[2])  # a different rectangle for the pose
    _, _, reply = c_registered(r)
    assert reply["t"] == "ack", reply
    frozen = r.loop.recognition.registration.extra["c_region"]["rect"]
    assert reply["region"] == frozen and frozen[2] != 1.0
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reply["targets_revision"],
                register_serial=reply["register_serial"], still_serial=still)
    assert ok["t"] == "ack" and ok["stage"] == "C" and ok["scope"] == "insert", ok
    assert ok["region"] == frozen and r.loop.operator_start.binding["region"] == frozen


def test_a_c_replacement_freezes_its_own_region_with_its_own_serial():
    r = rig()
    _, _, first = c_registered(r)
    r.reads.side = 0.01  # the face read 10 mm aside
    c2 = c_candidate(r)
    second, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c2["candidate_id"])
    assert second["t"] == "ack" and second["register_serial"] > first["register_serial"], second
    st = r.loop.real_status(r.now)
    assert st["c_confirm"]["register_serial"] == second["register_serial"]
    assert st["register_region"]["region"] == second["region"] != first["region"]


def test_the_c_submit_by_its_serial_is_closed_with_the_switch_shut(monkeypatch):
    from types import SimpleNamespace

    from forklift_core.live import real_recognition as rreco

    monkeypatch.setattr(rreco, "C_MISSION_OPEN", False)
    r = rig()
    _, _, reply = c_registered(r)
    sub = SimpleNamespace(pallet_id=PID, register_serial=reply["register_serial"])
    assert r.loop.recognition.submit_refusal(sub) == "c_mission_not_open"
