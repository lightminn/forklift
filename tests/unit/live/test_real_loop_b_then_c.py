"""PR-c2 (transport plan, Codex PR-c2 impl round 2 P2): one operating session on the full transport -- B to its stand,
the handoff, C registered there and run to ``complete`` -- whose results are B's ``approach_only_done`` (the session
stays open) and then C's ``complete``, the one ``mission_done``."""

import pytest
from real_loop_rig import Path_, Plan
from test_real_loop_b_mission import b_rig, b_submitted, ended, run_until, stages
from test_real_loop_c_mission import answered_until
from test_real_loop_c_observe import N_C, c_candidate, c_grid
from test_real_loop_recognition import PID, REAR, ask, submit_
from test_real_loop_recovery_core import _real_claim

from forklift_core.live import fork_trial as ft
from forklift_core.live import real_recognition as rreco
from forklift_core.live import real_run as rrun
from forklift_core.live import recognition_worker as rw
from forklift_core.live import recovery_record as rrec
from forklift_core.live.real_loop import mission_done
from forklift_core.live.recovery_writer import RecoveryWriter


@pytest.fixture
def c_open(monkeypatch):
    monkeypatch.setattr(rreco, "C_MISSION_OPEN", True)


def c_at_the_handoff(r):
    """C's observation, registration, confirmation and submit at the stand B's end handed off -- the operator's steps,
    nothing faked about the handoff."""
    s = r.loop.recognition.s
    s.n_c, s.decision = N_C, {**s.decision, "n_c_frames": N_C}
    r.loop.c_grid = (c_grid(), 0.25)
    s.fork_blades = ft.NOMINAL_REAL_FORK["blades"]
    s.fork_fit = ft.nominal_result(ft.estimated_walls_m(0.42, 0.19, 0.045), deck_width_m=0.42, blades=s.fork_blades,
                                   reach_m=0.2, walls_provenance="estimate", fork_provenance="nominal",
                                   row_grid=(0.19, 0.045))
    face_x = float(r.loop.recognition.registration.candidate.face_odom[0])
    r.reads.ahead = face_x - rw.base_pose(tuple(r.loop.odom_pose), REAR)[0]  # the camera sees the face from the stand
    c = c_candidate(r)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack", reply
    approach_to = face_x - r.core.geometry.axle_to_fork_tip_m - 0.30
    r.plan = Plan(approach_to=approach_to, insert_to=approach_to + 0.45)
    # the rig's canned legs end the return at x = 0 (A's start); C starts at B's stand, so its return reverses on
    r.plan.return_home = Path_(approach_to - 0.8, approach_to - 1.3, -1)
    if r.arbiter.mode == "STOPPED":  # B's end latched the authority: the operator rearms first
        rearm, _ = ask(r, "rearm")
        r.tick(3)
        assert rearm["t"] == "ack" and r.arbiter.mode == "PAUSED", rearm
    still = r.loop.real_status(r.now)["still_serial"]
    ok, _ = ask(r, "operator_start", pallet_id=PID, targets_revision=reply["targets_revision"],
                register_serial=reply["register_serial"], still_serial=still)
    assert ok["t"] == "ack" and ok["stage"] == "C", ok
    sub = submit_(r, reply["targets_revision"], register_serial=reply["register_serial"])
    assert sub["t"] == "ack", sub


def test_one_operating_session_runs_b_then_c_at_its_handoff_to_complete(c_open, tmp_path):
    """Plus the exit contract on what the session left: C's insert record (this claim's) closed ``withdrawn`` on
    disk, and the operating verdict on the full transport ``done``, exit 0 (spec PR-c2, Codex impl round 2 P2)."""
    r = b_rig(operating=True, rig_kw={"full_transport": True})
    paths, own = _real_claim(tmp_path, "run-1")
    r.transport.ownership = own  # the operating run's claim (real_run hands the transport its ownership)
    r.transport._guard_args = lambda f: ("autonomy", {}) if f.kind in ("ARM", "DRIVE") else None  # noqa: SLF001
    r.loop.recovery_writer = RecoveryWriter(sync=True)
    b_submitted(r)
    run_until(r, lambda: ended(r))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    run_until(r, lambda: r.loop.real_status(r.now)["recognition_handoff"] is not None)
    assert not mission_done(r.loop.session.results)  # B's end keeps the session open
    c_at_the_handoff(r)
    kinds = set()  # the adopted mission's kind while it runs (the end restores the baseline's "A")

    def c_done():
        if not ended(r):
            kinds.add((r.core.mission_kind, r.core.ms.phase))
        return ended(r) and len(r.loop.session.results) >= 2

    answered_until(r, c_done)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert stages(r)[-11:] == ["approach", "insert", "lift", "extract", "transport", "lower", "withdraw", "settle",
                               "return_home", "home_settle", "complete"]
    assert {k for k, phase in kinds if phase in ("insert", "transport", "return_home")} == {"C"}
    results = r.loop.session.results
    assert [e["reason"] for e in results] == ["approach_only_done", "complete"]
    assert mission_done(results)
    held = rrec.read_record(paths)
    assert held.status == "closed" and held.closed["how"] == "withdrawn" and held.closed["by"] == "run-1"
    ir = r.loop._insert_record  # noqa: SLF001 -- what tools/real_autonomy passes and writes into the end row
    end = {"reason": "mission_done", "insert_record": {k: ir.get(k) for k in ("recovery_id", "mission_id", "state")}}
    code = rrun.operating_verdict(end, "confirmed", "mission_done", results, mode="full", insert_record=ir,
                                  closes_under_way=r.loop.closes_under_way())
    assert (code, end["verdict"]) == (rrun.EXIT_OK, "done")
    final = rrun.final_verdict(code, True, end)
    assert (final["exit"], final["verdict"], final["insert_record"]["state"]) == (0, "done", "closed")
    own.release()
