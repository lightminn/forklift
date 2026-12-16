"""10b-1 (docs/plans/2026-12-04-p8b-real-b-wiring.md 3, 4, 6, 7): the real loop's still-observation path in the rig,
with a fake camera ring and range source -- observe, candidates, the B registration inside the ring's lock, its
confirmation, the submit block and the operating run's observe_only."""

import math
from types import SimpleNamespace

import pytest

from forklift_core.live import real_assembly as asm
from forklift_core.live import real_recognition as rr
from forklift_core.live import recognition_worker as rw
from forklift_core.mission.targets import Pose as TargetPose
from forklift_core.perception import bundled_decision as bd

from real_loop_rig import PALLET, Rig
from test_real_loop_console import ask as console_ask


def ask(r, kind, **kw):
    """The console's ask; a pallet confirmation of a B registration names the geometry the status drew (Codex 10b-2
    impl round 1 P1-2), as the console does."""
    if kind == "operator_start" and "pallet_id" in kw and "b_key" not in kw and r.loop.recognition is not None:
        bc = r.loop.real_status(r.now).get("b_confirm")
        if bc and bc.get("pallet_id") == kw["pallet_id"] and isinstance(bc.get("key"), str):
            kw["b_key"] = bc["key"]
    return console_ask(r, kind, **kw)

MS = 1_000_000
PERIOD = 33 * MS
DEC = {"n_b_frames": 3, "b_cluster_m": 0.05, "b_cluster_deg": 5.0, "b_vote_share": 0.5, "n_c_frames": 3,
       "c_cluster_m": 0.03, "c_cluster_deg": 3.0, "c_vote_share": 0.6667, "c_spread_lateral_m": 0.010,
       "c_spread_along_m": 0.015, "c_spread_deg": 1.5, "c_ambiguous_share": 0.3333, "c_search_half_m": 0.10,
       "c_search_half_deg": 10.0, "range_half_m": 0.15, "range_half_deg": 15.0, "pick_half_m": 0.5,
       "pick_half_deg": 45.0, "b_distance_min_m": 1.5,
       "b_distance_max_m": 2.0}
REAR = 0.2
DEPTH = 0.30
B_BOUNDS = {"tape_tolerance_m": 0.02, "slam_pose_error_m": 0.075, "slam_pose_error_rad": 0.016,
            "slam_pose_error_qualified": False, "cross_track_max_m": 0.10, "heading_max_deg": 5.0,
            "stop_error_m": 0.03, "observed_pose_error_m": 0.10, "observed_pose_error_deg": 15.0}
PID = "P-S10"


class Ring:
    """Frames every 33 ms (10 ms acquisitions) from ``since``; one camera token until ``bump``."""

    def __init__(self):
        self.token, self.valid, self.since, self.on = ("cam", 1), True, 0, True
        self.windows = []

    def window(self, t0, t1, n, min_n=None):
        if not self.on:
            return None
        k = max(math.ceil(t0 / PERIOD), math.ceil(self.since / PERIOD))
        frames = []
        while k * PERIOD + 10 * MS <= t1 and len(frames) < n:
            frames.append((k * PERIOD, k * PERIOD + 10 * MS))
            k += 1
        if not frames or len(frames) < (n if min_n is None else min_n):
            return None
        self.windows.append((t0, t1, tuple(frames)))
        return rr.Window(tuple(frames), self.token, frames[0][0], frames[-1][1], "m1")

    def commit_if_valid(self, token, now_ns, commit):
        if not self.valid or tuple(token) != self.token:
            return False
        commit()
        return True

    def token_valid(self, token, now_ns):
        return self.valid and tuple(token) == self.token


class Ranges:
    def __init__(self):
        self.rows = {}

    def recognition_range(self, pallet_id):
        return self.rows.get(pallet_id)


class Reads:
    """The faces each frame shows, in base_link (``ahead`` m forward, ``side`` m left, ``yaw`` rad)."""

    def __init__(self):
        self.ahead, self.side, self.yaw, self.hook, self.empty = 1.75, 0.0, 0.0, None, False
        self.b_blocked = False  # B's reads carry the registration blockage (plan 2026-12-07: a warning on B)

    def __call__(self, frames, spec, stage, params, through):
        if self.hook is not None:
            self.hook()
        if self.empty:
            return [bd.FrameRead(()) for _ in frames]
        if stage == "C" and through is False:  # read_frame's C under an unverified handoff
            e = bd.Entry(self.ahead, self.side, self.yaw, "unconfirmed", ("b_openings_unverified",), False,
                         self.ahead)
        else:
            e = bd.Entry(self.ahead, self.side, self.yaw, "confirmed_shape", (), True, self.ahead,
                         blocked=stage == "B" and self.b_blocked)
        return [bd.FrameRead((e,)) for _ in frames]


def setup_(ring=None, ranges=None, reads=None, mount=None):
    ring, ranges, reads = ring or Ring(), ranges or Ranges(), reads or Reads()
    mount = mount if mount is not None else {"m": "m1"}
    s = rr.Setup(ring=ring, ranges=ranges, spec=SimpleNamespace(deck_depth_m=DEPTH, deck_width_m=0.42), spec_hash="sh",
                 config_hash="ch", decision=DEC, rear_offset_m=REAR, mount_now=lambda: mount["m"],
                 worker=rr.SyncWorker(read=reads), n_b=3, timeout_ns=2_000 * MS, ttl_ns=60_000 * MS,
                 c_stop_distance_m=0.8, camera_xy=(0.6, 0.0), b_bounds=dict(B_BOUNDS))  # 10b-2: B's plan inputs
    return s, ring, ranges, reads, mount


def rig(*, operating=False, started_of=None, rig_kw=None, **kw):
    s, ring, ranges, reads, mount = setup_(**kw)
    extra = {"no_depth": True} if operating else {}
    if started_of is not None:
        extra["started_of"] = started_of
    extra.update(rig_kw or {})
    r = Rig(real_requests=True, operating=operating, recognition=s, **extra)
    r.start()
    r.console_out.clear()
    if operating:
        r.loop.run_deadline_ns = r.now + int(1000 * 1e9)
    r.tick(30)  # stands
    base = rw.base_pose(r.loop.odom_pose, REAR)
    # the range on the pallet centre the faces 1.75 m ahead register as (face + depth/2)
    ranges.rows[PID] = (bd.Range(base[0] + 1.75 + DEPTH / 2, base[1], base[2], 0.15, 15.0), 4, r.loop.odom_pose)
    r.ring, r.ranges, r.reads, r.mount = ring, ranges, reads, mount
    return r


def status(r):
    return r.loop.real_status(r.now)["recognition"]


def observe(r, ticks=8):
    reply, _ = ask(r, "recognize", stage="B", pallet_id=PID)
    assert reply["t"] == "ack", reply
    r.tick(ticks)
    return reply, status(r)


def candidate(r):
    _, st = observe(r)
    assert st["observe"]["status"] == "candidate", st
    (c,) = st["candidates"]
    return c


def set_correction(r, corr):
    r.tracker.applied = (tuple(corr), 0)


# --- observe ---------------------------------------------------------------------------------------------------------
def test_off_the_run_is_as_before():
    r = Rig(real_requests=True)
    r.start()
    assert r.loop.recognition is None and r.loop.real_status(r.now)["recognition"] is None
    reply, _ = ask(r, "recognize", stage="B", pallet_id=PID)
    assert reply["reason"] == "recognition_off"
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id="B1")
    assert reply["reason"] == "recognition_off"
    reply, _ = ask(r, "pallet_register", pallet_id=PID, pose=list(PALLET))
    assert reply["t"] == "ack" and "register_serial" not in reply  # no serial off a D5 run, as before
    assert r.loop.real_status(r.now)["register_serial"] is None


def test_observe_gives_a_candidate_stored_in_odom_and_shown_on_the_map():
    r = rig()
    reply, st = observe(r)
    assert reply["stage"] == "B" and reply["n"] == 3 and isinstance(reply["observe_id"], int)
    assert st["enabled"] and st["approved"] and not st["observe_only"]
    assert st["observe"]["status"] == "candidate" and st["observe"]["have"] == 3
    (c,) = st["candidates"]
    base = rw.base_pose(r.loop.odom_pose, REAR)
    assert c["face_map"] == pytest.approx([base[0] + 1.75, base[1], base[2]])
    assert c["registrable"] and c["why"] is None and c["stage"] == "B" and c["pallet_id"] == PID


def test_recognize_needs_a_range_and_a_still_truck():
    r = rig()
    r.ranges.rows.clear()
    assert ask(r, "recognize", stage="B", pallet_id=PID)[0]["reason"] == "no_recognition_range"
    r2 = rig()
    r2.loop.permit.state  # noqa: B018 -- disarmed in the rig
    r2.loop._still = lambda now_ns: False  # the truck does not stand any more
    r2.loop.still_since_ns = None
    r2.loop.stand_since_ns = None
    assert ask(r2, "recognize", stage="B", pallet_id=PID)[0]["reason"] == "not_still"


def test_recognize_refuses_c_an_unknown_pallet_and_a_second_one_while_busy():
    r = rig()
    assert ask(r, "recognize", stage="C", pallet_id=PID)[0]["reason"] == "no_handoff"  # 10b-3a: C needs B's end
    assert ask(r, "recognize", stage="B", pallet_id="nope")[0]["reason"] == "unknown_pallet"
    r.ring.on = False  # no window yet: the first one keeps collecting
    assert ask(r, "recognize", stage="B", pallet_id=PID)[0]["t"] == "ack"
    assert ask(r, "recognize", stage="B", pallet_id=PID)[0]["reason"] == "recognition_busy"


def test_ticks_without_a_window_only_run_the_deadline():
    r = rig()
    r.ring.on = False
    observe(r, ticks=20)
    assert status(r)["observe"]["status"] == "observing"
    r.tick(100)  # past the 2 s timeout
    assert status(r)["observe"]["status"] == "frames_short"


def test_frames_start_at_the_observe_request_not_the_stop():
    """Plan 2.1 / 10 (1): a stop that began before the request gives no frame from before it."""
    r = rig()
    t_req = r.now
    observe(r)
    t0, _, frames = r.ring.windows[-1]
    assert t0 >= t_req - r.step_ns and all(f[0] >= t0 for f in frames)
    assert r.loop.recognition.tracker.t_start(r.loop.recognition.tracker.current()) < t0


def test_the_stop_ending_while_collecting_is_stop_ended():
    r = rig()
    r.ring.on = False
    observe(r, ticks=2)
    r.loop.reloc_gen = 7  # a new relocalization key closes the window
    r.tick()
    assert status(r)["observe"]["status"] == "stop_ended"


def test_a_token_gone_before_the_commit_is_camera_changed():
    r = rig()
    r.reads.hook = lambda: setattr(r.ring, "valid", False)  # the camera lost while the worker computed
    _, st = observe(r)
    assert st["observe"]["status"] == "camera_changed" and st["candidates"] == []


def test_a_correction_moved_past_the_drift_while_computing_is_a_warning():
    # plan 2026-12-05 1: drift alone keeps the result and its candidate, with the warning on both
    r = rig()
    r.reads.hook = lambda: set_correction(r, (0.0, 0.0, math.radians(0.6)))
    _, st = observe(r)
    assert st["observe"]["status"] == "candidate" and st["observe"]["result_warnings"] == ["correction_moved"]
    (c,) = st["candidates"]
    assert "correction_moved" in c["warnings"]


# --- the B registration -------------------------------------------------------------------------------------------------
def test_b_registers_the_pallet_centre_under_the_current_correction_inside_the_lock():
    r = rig()
    c = candidate(r)
    set_correction(r, (0.0, 0.012, 0.0))  # 12 mm: within no tolerance of commit_check, still the same candidate
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack", reply
    assert reply["stage"] == "B" and reply["scope"] == "approach" and reply["candidate_id"] == c["candidate_id"]
    pose = r.core.targets.pallets[PID].pose
    base = rw.base_pose(r.loop.odom_pose, REAR)
    assert (pose.x_m, pose.y_m) == pytest.approx((base[0] + 1.75 + DEPTH / 2, base[1] + 0.012))
    assert r.core.targets.pallets[PID].basis == "operator_input"
    reg = status(r)["registration"]
    assert reg["stage"] == "B" and reg["scope"] == "approach" and reg["valid"] and reg["register_serial"] == \
        reply["register_serial"]


def test_a_ring_refusal_leaves_targets_serial_and_confirmation_as_they_were():
    r = rig()
    c = candidate(r)
    rev, serial = r.core.targets.revision, r.loop._register_serial
    r.ring.valid = False
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["reason"] == "camera_changed"
    assert r.core.targets.revision == rev and r.loop._register_serial == serial
    assert r.loop.recognition.origin == {}


def test_candidate_refusals():
    r = rig()
    c = candidate(r)
    r.core.targets.add_pallet("P2", r.core.targets.pallets[PID].kind, TargetPose(*PALLET))
    assert ask(r, "pallet_register", pallet_id="P2", candidate_id=c["candidate_id"])[0]["reason"] == \
        "candidate_pallet_mismatch"
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id="B999")[0]["reason"] == "candidate_unknown"
    rng, rev, rear = r.ranges.rows[PID]
    r.ranges.rows[PID] = (rng, rev + 1, rear)
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == \
        "range_revision_changed"
    r.ranges.rows[PID] = (rng, rev, rear)
    r.mount["m"] = "m2"
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == "mount_changed"


def test_a_c_candidate_without_its_handoff_is_parent_invalid():
    r = rig()
    c = candidate(r)
    rec = r.loop.recognition
    b = next(iter(rec.table))
    cc = rw.Candidate("C9", "C", PID, b.face_odom, b.stop_id, b.token, b.reloc_key, b.correction_at_observation,
                      b.mount_record, 1, 3, True)
    rec.table.add(cc, now_ns=r.now)
    rec._results["C9"] = rec._results[c["candidate_id"]]
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id="C9")[0]["reason"] == "parent_invalid"


def test_the_registered_centre_itself_is_range_checked(monkeypatch):
    """Plan 3.2 (re-review P2-4): a re-vote within 10 mm of the stored candidate does not let a stored centre outside
    the range through -- the very point to be registered is checked."""
    r = rig()
    c = candidate(r)
    rng, rev, rear = r.ranges.rows[PID]
    monkeypatch.setattr(rr.rw, "recheck", lambda cand, res, corr: None)  # the re-vote says 'same'
    res = r.loop.recognition._results[c["candidate_id"]]
    r.loop.recognition._results[c["candidate_id"]] = rw.Result(_moved_range(res, rng), res.status, res.candidates,
                                                               res.proposals_odom)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["reason"] == "outside_recognition_range"


def _moved_range(res, rng):
    import dataclasses

    return dataclasses.replace(res.frozen, range_map=bd.Range(rng.x - 0.151, rng.y, rng.yaw, 0.15, 15.0))


# --- the confirmation, the bypass and the submit -----------------------------------------------------------------------
def b_registered(r):
    c = candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack", reply
    return reply


def test_the_confirmation_binds_the_b_registration_on_a_run_without_d5():
    r = rig()
    assert not r.loop._d5_confirm_required()
    reg = b_registered(r)
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert ok["t"] == "ack" and ok["stage"] == "B" and ok["scope"] == "approach", ok
    b = r.loop.operator_start.binding
    assert b["register_serial"] == reg["register_serial"] and b["scope"] == "approach" and b["stage"] == "B"
    bare, _ = ask(r, "operator_start")
    assert bare["reason"] == "operator_start_needs_registration"


def test_the_start_check_is_not_bypassable_while_a_b_registration_is_current():
    r = rig()
    on, _ = ask(r, "check_bypass", check="operator_start", on=True)
    assert on["t"] == "ack"  # before: bypassable as today
    r.tick()
    b_registered(r)
    assert ask(r, "check_bypass", check="operator_start", on=False)[0]["reason"] == "not_bypassable"
    # the bypass already on does not stand in: the server's check needs the bound confirmation
    assert r.loop.real_status(r.now)["operator_start"] is False
    assert ask(r, "operator_start")[0]["reason"] == "operator_start_needs_registration"


def submit_(r, rev, **kw):
    reply, _ = ask(r, "mission_submit", pallet_id=PID, destination_id="D-S10", targets_revision=rev, **kw)
    return reply


def test_a_b_registration_is_submitted_by_its_serial_only(monkeypatch):
    """10b-2 (plan 1.1): B opens -- classified by the origin and the serial the console showed; C with the switch
    shut stays closed (10b-3b-2 opened it)."""
    monkeypatch.setattr(rr, "C_MISSION_OPEN", False)
    r = rig()
    reg = b_registered(r)
    rec = r.loop.recognition
    sub = SimpleNamespace(pallet_id=PID, register_serial=reg["register_serial"])
    assert rec.submit_refusal(sub) is None and rec.kind_of(sub) == "B"
    assert submit_(r, reg["targets_revision"])["reason"] == "registration_changed"  # no serial: not this one
    stale = SimpleNamespace(pallet_id=PID, register_serial=reg["register_serial"] + 7)
    assert rec.submit_refusal(stale) == "registration_changed" and rec.kind_of(stale) == "stale"
    rec.origin[PID].stage = "C"
    assert rec.submit_refusal(sub) == "c_mission_not_open"
    rec.origin[PID].stage = "B"
    # an A registration of the pallet makes its submit an A one (a new serial on a recognition run)
    a, _ = ask(r, "pallet_register", pallet_id=PID, pose=list(PALLET))
    assert a["register_serial"] == reg["register_serial"] + 1
    r.tick(30)
    assert r.loop.recognition.origin[PID].stage == "A" and r.loop.recognition.registration is None
    assert rec.kind_of(SimpleNamespace(pallet_id=PID, register_serial=None)) == "A"


def test_a_b_submit_overtaken_by_an_a_registration_in_its_batch_never_runs_as_a():
    """Plan 3.4 (independent review P2-2): the B submit and then the A registration at the same pose, in one batch --
    the submit names B's serial and is never read as an A insertion submit (10b-2: it ends registration_changed)."""
    r = rig()
    reg = b_registered(r)
    pose = r.core.targets.pallets[PID].pose
    sid = r.say("mission_submit", pallet_id=PID, destination_id="D-S10", targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"])
    rid = r.say("pallet_register", pallet_id=PID, pose=[pose.x_m, pose.y_m, pose.yaw_rad])
    reasons = []
    for _ in range(4):
        r.tick()
        reasons += [m.get("reason") for m in r.console_out if m.get("request_id") == sid and m.get("t") == "reject"]
        if r.core.commands.status in ("cancelled", "failed"):
            reasons.append(r.core.commands.end_reason)
            break
    assert [m for m in r.console_out if m.get("request_id") == rid][0]["t"] == "ack"
    assert reasons and reasons[0] in ("registration_changed", "not_ready:operator_start:unconfirmed",
                                      "operator_start_unconfirmed"), reasons
    assert r.loop.frozen is None and "plan_transport" not in [n for n, _ in r.jobs.submitted]
    assert r.core.targets.revision == reg["targets_revision"]  # the same pose: the revision did not move


def test_the_preparation_refuses_a_c_registration_too(monkeypatch):
    """The submit check passed by a defect: with the switch shut the preparation still never runs C."""
    monkeypatch.setattr(rr, "C_MISSION_OPEN", False)
    r = rig()
    reg = b_registered(r)
    rec = r.loop.recognition
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert ok["t"] == "ack", ok
    rec.origin[PID].stage = "C"
    rec.submit_refusal = lambda sub: None  # past the submit check, as a defect would let it through
    r.say("mission_submit", pallet_id=PID, destination_id="D-S10", targets_revision=reg["targets_revision"],
          register_serial=reg["register_serial"])
    r.tick()
    cmds = r.core.commands
    assert cmds.status == "cancelled" and cmds.end_reason == "c_mission_not_open" and r.loop.frozen is None


# --- the operating run: observe only -----------------------------------------------------------------------------------
def test_the_operating_run_with_a_setup_registers_b_with_evidence_pending():
    """Plan 2026-12-05 1: a run given a recognition Setup (its feed on) registers B, warned ``evidence_pending``; its
    B/C submit stays refused until 10b-2/3."""
    r = rig(operating=True)
    _, st = observe(r)
    assert not st["observe_only"] and st["approved"] and st["evidence_pending"] and st["observe"]["status"] == \
        "candidate"
    (c,) = st["candidates"]
    assert c["registrable"] and "evidence_pending" in c["warnings"]
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack" and "evidence_pending" in reply["warnings"], reply
    reg = status(r)["registration"]
    assert reg["valid"] and "evidence_pending" in reg["warnings"]
    # case A's own registration and approval stay as they are
    a, _ = ask(r, "pallet_register", pallet_id=PID, pose=list(PALLET))
    assert a["t"] == "ack" and isinstance(a["register_serial"], int)


def test_the_still_span_ends_on_a_move_within_it_with_recognition_on():
    """Plan 7 (off identity's other side): ``_span_moved`` holds with recognition on as on the D5 run."""
    r = rig()
    serial = r.loop._still_serial
    x, y, h = r.loop.odom_pose
    r.loop._span_base["pose"] = (x - 0.02, y, h)
    r.tick()
    assert r.loop._still_serial != serial or r.loop.still_since_ns is None


# --- Codex 10b-1 review round 1 ----------------------------------------------------------------------------------------
def test_a_serial_less_submit_is_classified_at_receipt_not_after_its_batchs_a_registration():
    """Round 1 P1-1: a submit without a serial while the origin is B, then an A registration at the same pose in the
    same batch -- the submit is judged by the origin it was sent under."""
    r = rig()
    b_registered(r)
    pose = r.core.targets.pallets[PID].pose
    sid = r.say("mission_submit", pallet_id=PID, destination_id="D-S10", targets_revision=r.core.targets.revision)
    rid = r.say("pallet_register", pallet_id=PID, pose=[pose.x_m, pose.y_m, pose.yaw_rad])
    r.tick()
    assert [m for m in r.console_out if m.get("request_id") == rid][0]["t"] == "ack"
    sub = [m for m in r.console_out if m.get("request_id") == sid][0]
    assert sub["t"] == "reject" and sub["reason"] == "registration_changed", sub
    assert r.core.commands.status not in ("accepted", "preparing")


def test_a_b_confirmation_is_not_used_by_another_pallets_mission():
    """Round 1 P1-2: P2 registered by A, then P1's B registration confirmed (scope approach); a submit of P2 does not
    take P1's confirmation."""
    r = rig()
    r.core.targets.add_pallet("P2", r.core.targets.pallets[PID].kind, TargetPose(*PALLET))
    a, _ = ask(r, "pallet_register", pallet_id="P2", pose=list(PALLET))
    assert a["t"] == "ack", a
    reg = b_registered(r)
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert ok["t"] == "ack" and ok["scope"] == "approach", ok
    r.say("mission_submit", pallet_id="P2", destination_id="D-S10", targets_revision=r.core.targets.revision)
    r.tick()
    cmds = r.core.commands
    assert r.loop.frozen is None and cmds.end_reason == "operator_start_unconfirmed", (cmds.status, cmds.end_reason)
    assert r.loop.operator_start.binding is not None  # not used up by the other pallet's mission


def test_an_invalid_b_registration_gets_no_confirmation():
    """Round 1 P2-3: the registration gone invalid (the camera token) -- the server does not confirm it."""
    r = rig()
    reg = b_registered(r)
    r.ring.valid = False
    assert status(r)["registration"]["valid"] is False
    still = r.loop.real_status(r.now)["still_serial"]
    no, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert no["reason"] == "camera_changed", no
    assert not r.loop.operator_start.ok(r.lease)


def test_a_range_revision_moved_while_computing_drops_the_result():
    """Round 1 P2-4: the range's revision checked inside the commit."""
    r = rig()

    def bump():
        rng, rev, rear = r.ranges.rows[PID]
        r.ranges.rows[PID] = (rng, rev + 1, rear)

    r.reads.hook = bump
    _, st = observe(r)
    assert st["observe"]["status"] == "range_revision_changed" and st["candidates"] == []


def test_a_range_revision_moved_inside_the_lock_refuses_the_registration_and_voids_a_registration():
    """Round 1 P2-4: the revision checked again under the ring's lock, and in the registration's validity."""
    r = rig()
    c = candidate(r)
    commit_ = r.ring.commit_if_valid

    def bump_then(token, now_ns, commit):
        rng, rev, rear = r.ranges.rows[PID]
        r.ranges.rows[PID] = (rng, rev + 1, rear)
        return commit_(token, now_ns, commit)

    r.ring.commit_if_valid = bump_then
    rev0, serial0 = r.core.targets.revision, r.loop._register_serial
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == \
        "range_revision_changed"
    assert r.core.targets.revision == rev0 and r.loop._register_serial == serial0
    r2 = rig()
    b_registered(r2)
    rng, rev, rear = r2.ranges.rows[PID]
    r2.ranges.rows[PID] = (rng, rev + 1, rear)
    reg = status(r2)["registration"]
    assert reg["valid"] is False and reg["why"] == "range_revision_changed"


def test_a_new_observation_drops_the_pallets_old_candidates():
    """Round 1 P2-5: observing the pallet again discards what the last observation found."""
    r = rig()
    c = candidate(r)
    r.ring.on = False
    assert ask(r, "recognize", stage="B", pallet_id=PID)[0]["t"] == "ack"
    assert status(r)["candidates"] == []
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == \
        "candidate_unknown"


def test_a_lease_change_and_a_field_recovery_drop_the_candidates_and_the_open_observation():
    """Round 1 P2-5: a new console lease is a new operator; the candidate table and an open observation go."""
    import dataclasses

    r = rig()
    candidate(r)
    r.ring.on = False
    assert ask(r, "recognize", stage="B", pallet_id="P-S10")[0]["t"] == "ack"
    r.arbiter.lease = dataclasses.replace(r.arbiter.lease, lease_id="another")
    r.loop.recognition.boundary("another")
    st = status(r)
    assert st["candidates"] == [] and st["observe"]["status"] == "lease_changed"
    assert not r.loop.recognition.busy()
    r2 = rig()
    candidate(r2)
    r2.loop.recognition.discard("field_recovery")
    assert status(r2)["candidates"] == []


def test_the_candidate_row_says_what_the_registration_would():
    """Round 1 P2-6: the status's registrable is the registration's own check (camera, range revision, centre)."""
    r = rig()
    candidate(r)
    r.ring.valid = False
    (c,) = status(r)["candidates"]
    assert not c["registrable"] and c["why"] == "camera_changed"
    r.ring.valid = True
    rng, rev, rear = r.ranges.rows[PID]
    r.ranges.rows[PID] = (rng, rev + 1, rear)
    (c,) = status(r)["candidates"]
    assert not c["registrable"] and c["why"] == "range_revision_changed"


def test_recognition_off_keeps_the_confirmation_reply_and_binding_shape():
    """Round 1 P3: no stage/scope in the D5 run's confirmation when recognition is off."""
    import test_real_loop_u3b2 as u  # noqa: PLC0415

    r = u.rig()
    pid, rev = u.register(r)
    reply, _ = ask(r, "operator_start", pallet_id=pid, targets_revision=rev, register_serial=r.serial,
                   still_serial=u.still(r))
    assert reply["t"] == "ack" and r.loop.recognition is None, reply
    assert "stage" not in reply and "scope" not in reply
    assert "stage" not in r.loop.real_status(r.now)["operator_start_binding"]
    assert "stage" not in r.loop.operator_start.binding and "scope" not in r.loop.operator_start.binding



# --- Codex 10b-1 review round 2 ----------------------------------------------------------------------------------------
def test_the_registered_centre_itself_is_range_checked_for_validity(monkeypatch):
    """Round 2 P2-1: the stored registration's own centre under the current correction, not only the re-vote."""
    r = rig()
    b_registered(r)
    monkeypatch.setattr(rr.rw, "recheck", lambda cand, res, corr: None)  # the re-vote says 'same'
    reg = r.loop.recognition.registration
    rng = r.ranges.rows[PID][0]
    reg.result = rw.Result(_moved_range(reg.result, rng), reg.result.status, reg.result.candidates,
                           reg.result.proposals_odom)
    got = status(r)["registration"]
    assert got["valid"] is False and got["why"] == "outside_recognition_range"


def test_observing_the_pallet_again_voids_its_registration_and_the_confirmation():
    """Round 2 P2-2: a new observation of the registered pallet -- the old registration is not confirmed any more."""
    r = rig()
    reg = b_registered(r)
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert ok["t"] == "ack", ok
    r.ring.on = False
    assert ask(r, "recognize", stage="B", pallet_id=PID)[0]["t"] == "ack"
    assert not r.loop.operator_start.ok(r.lease)
    got = status(r)["registration"]
    assert got["valid"] is False and got["why"] == "observed_again"
    no, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert no["reason"] == "observed_again", no
    assert r.loop.recognition.origin[PID].stage == "B"  # the submit block stays


def test_a_lease_changed_within_the_tick_shows_no_old_candidate():
    """Round 2 P2-3: the status and the registration read the lease at once, not only at the tick head."""
    import dataclasses

    r = rig()
    c = candidate(r)
    r.arbiter.lease = dataclasses.replace(r.arbiter.lease, lease_id="another")
    assert status(r)["candidates"] == []
    r.arbiter.lease = dataclasses.replace(r.arbiter.lease, lease_id=r.lease)
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == \
        "candidate_unknown"


def test_a_result_without_candidates_is_checked_before_it_is_shown():
    """Round 2 P2-4: 'none' is not shown when the range moved while it was computed."""
    r = rig()
    r.reads.empty = True

    def bump():
        rng, rev, rear = r.ranges.rows[PID]
        r.ranges.rows[PID] = (rng, rev + 1, rear)

    r.reads.hook = bump
    _, st = observe(r)
    assert st["observe"]["status"] == "range_revision_changed"
    r2 = rig()
    r2.reads.empty = True
    r2.reads.hook = lambda: setattr(r2.ring, "valid", False)
    _, st = observe(r2)
    assert st["observe"]["status"] == "camera_changed"



# --- Codex 10b-1 review round 3 ----------------------------------------------------------------------------------------
def test_observing_another_pallet_keeps_an_a_confirmation():
    """Round 3 P2-1: the confirmation goes only when it is bound to the recognition registration the observation voids."""
    import test_real_loop_u3b2 as u  # noqa: PLC0415

    s, ring, ranges, reads, mount = setup_()
    r = u.rig(recognition=s)
    r.core.targets.add_pallet("P2", r.core.targets.pallets[PID].kind, TargetPose(*PALLET))
    pid, rev = u.register(r)
    ranges.rows["P2"] = (bd.Range(0.0, 0.0, 0.0, 0.15, 15.0), 1, r.loop.odom_pose)
    ok, _ = ask(r, "operator_start", pallet_id=pid, targets_revision=int(r.core.targets.revision),
                register_serial=r.serial, still_serial=u.still(r))
    assert ok["t"] == "ack", ok
    ring.on = False
    assert ask(r, "recognize", stage="B", pallet_id="P2")[0]["t"] == "ack"
    assert r.loop.operator_start.ok(r.lease)


def test_a_candidate_outside_at_the_freeze_is_judged_on_its_projection_now():
    """Plan 2026-12-05 1 (replacing round 3 P2-2's re-run): the outside face is a low-confidence candidate; its gate
    is judged on the frozen face projected with the current correction -- 4 mm back puts it inside."""
    r = rig()
    rng, rev, rear = r.ranges.rows[PID]
    # the centre 0.151 m beyond the range's edge along x at the freeze: 'none' (outside); 4 mm back at the apply
    r.ranges.rows[PID] = (bd.Range(rng.x - 0.151, rng.y, rng.yaw, 0.15, 15.0), rev, rear)
    r.reads.hook = lambda: set_correction(r, (-0.004, 0.0, 0.0))
    set_correction(r, (0.0, 0.0, 0.0))
    _, st = observe(r)
    assert st["observe"]["status"] == "low_confidence", st["observe"]
    (c,) = st["candidates"]
    assert c["registrable"] and "outside_recognition_range" not in c["flags"]


def test_the_confirmation_shown_follows_the_registrations_validity():
    """Round 3 P2-3: an invalid recognition registration's confirmation is not shown as given."""
    r = rig()
    reg = b_registered(r)
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert ok["t"] == "ack" and r.loop.real_status(r.now)["operator_start"] is True
    r.ring.valid = False
    st = r.loop.real_status(r.now)
    assert st["recognition"]["registration"]["valid"] is False and st["operator_start"] is False



def test_one_status_judges_the_registration_once():
    """Codex round 4 P2: the token lapsing between the two reads of one status cannot show 'confirmed' and 'invalid'
    together -- the registration is judged once per status."""
    r = rig()
    reg = b_registered(r)
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reg["targets_revision"],
                register_serial=reg["register_serial"], still_serial=still)
    assert ok["t"] == "ack", ok
    calls = []
    valid_ = r.ring.token_valid

    def lapse(token, now_ns):
        calls.append(now_ns)
        return valid_(token, now_ns) and len(calls) == 1  # valid at the first read only

    r.ring.token_valid = lapse
    st = r.loop.real_status(r.now)
    assert st["operator_start"] is True and st["recognition"]["registration"]["valid"] is True
