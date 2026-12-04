"""P4b-2b-2 (docs/design/2026-12-04-p4b-executor-wiring.md §2 items 8, 9, 11): the durable recovery record wired to the
loop and the mission core -- a record open at the claim (or at a later claim) restores the core's field recovery; the
mission's insert opens a durable record through the writer thread before its first moving insert frame, whose DRIVEs
then carry that record (the autonomy exception); S10's lifted end keeps it open and the core's recovery maps to it.
Without a claim nothing of this runs."""

import contextlib
import threading
from types import SimpleNamespace

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import recovery_record as rr
from forklift_core.live.recovery_writer import RecoveryWriter
from forklift_core.mcu_link.messages import Drive

from real_loop_rig import Rig


def run_until(r, cond, limit=4000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: {r.loop.records[-1]}")


def record(status="closed", recovery_id=None, **opened):
    return SimpleNamespace(status=status, recovery_id=recovery_id,
                           opened=None if status != "open" else {"reason": "insert", "unconfirmed": False, **opened})


class FakeOwnership:
    """A claim: its record as read at the claim, ``open_record`` answered from ``open_answer``, every guard ok. The
    guard's kwargs carry the frame's kind under ``_kind`` (put there by the test's ``_guard_args``)."""

    def __init__(self, rec=None, open_answer="rid-1"):
        self.record = rec or record()
        self.open_answer, self.opened, self.guards = open_answer, [], []
        self.threads = []

    def open_record(self, reason, *, recovery_id=None, context=None, grant_scope=None):
        self.threads.append(threading.current_thread().name)
        self.opened.append((reason, dict(context or {})))
        if isinstance(self.open_answer, Exception):
            raise self.open_answer
        return self.open_answer

    def close_record(self, *a, **k):
        raise AssertionError("no close in P4b-2b-2")

    @contextlib.contextmanager
    def send_guard(self, actor, **kw):
        self.guards.append((actor, kw))
        yield SimpleNamespace(reason="ok", ok=True, beside=None, beside_error=None)


class ManualWriter:
    """A writer whose jobs run only when the test says so."""

    def __init__(self):
        self.jobs, self.done, self._n = [], [], 0

    def submit(self, kind, fn):
        self._n += 1
        self.jobs.append((self._n, kind, fn))
        return self._n

    def run_all(self):
        for jid, kind, fn in self.jobs:
            try:
                self.done.append((jid, kind, fn(), None))
            except Exception as exc:  # noqa: BLE001
                self.done.append((jid, kind, None, exc))
        self.jobs = []

    def poll(self):
        out, self.done = self.done, []
        return out


def claimed(own=None, writer=None, **kw):
    r = Rig(frames=True, operator=[(1, "confirm")], **kw)
    own = own or FakeOwnership()
    r.transport.ownership = own
    r.transport._guard_args = lambda f: ("autonomy", {"_kind": f.kind}) if f.kind in ("ARM", "DRIVE") else None
    r.loop.recovery_writer = writer if writer is not None else RecoveryWriter(sync=True)
    return r, own


def moving_in(r, k=0):
    return [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive) and m.left_wheel_rad_s]


def in_insert(r):
    return r.core.ms.phase == "insert"


# --- the writer ----------------------------------------------------------------------------------------------------

def test_the_writer_runs_jobs_off_the_calling_thread_and_hands_results_back():
    w = RecoveryWriter()
    try:
        seen = []
        jid = w.submit("open", lambda: seen.append(threading.current_thread().name) or "rid")

        def fail():
            raise rr.RecordWriteError("disk")

        bad = w.submit("open", fail)
        got = {}
        for _ in range(300):
            for j, kind, value, err in w.poll():
                got[j] = (kind, value, err)
            if len(got) == 2:
                break
            threading.Event().wait(0.01)
        assert got[jid] == ("open", "rid", None)
        assert got[bad][1] is None and isinstance(got[bad][2], rr.RecordWriteError)
        assert seen and seen[0] != threading.current_thread().name
    finally:
        w.close()


def test_a_sync_writer_runs_at_submit():
    w = RecoveryWriter(sync=True)
    jid = w.submit("open", lambda: "rid")
    assert w.poll() == [(jid, "open", "rid", None)]
    assert w.poll() == []


# --- without a claim -----------------------------------------------------------------------------------------------

def test_without_a_claim_nothing_is_written_or_restored():
    r = Rig(frames=True, operator=[(1, "confirm")])
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert r.core.commands.end_reason == "s10_lifted"
    assert r.loop.recovery_writer is None and r.loop.recovery_ids == {}
    assert all(rec.reason != "wait:recovery_record" for rec in r.loop.records)


# --- item 8: the restore -------------------------------------------------------------------------------------------

def test_a_record_open_at_the_claim_restores_the_field_recovery():
    own = FakeOwnership(record("open", "R0", mission_id="m9", pallet_id="p1"))
    r, own = claimed(own)
    r.start()
    fr = r.core.field_recovery
    assert fr is not None and fr["mission_id"] == "m9" and fr["pallet_id"] == "p1"
    assert r.loop.recovery_ids == {fr["id"]: "R0"}
    assert r.core.cargo.submit_refusal() == "recovery_required"
    assert [e["event"] for e in r.core.state["field_recoveries"]] == ["restored"]


def test_a_closed_record_restores_nothing():
    r, own = claimed()
    r.start()
    assert r.core.field_recovery is None and r.loop.recovery_ids == {}


def test_an_unconfirmed_record_from_a_missing_file_restores_too():
    own = FakeOwnership(SimpleNamespace(status="open", recovery_id="U1",
                                        opened={"reason": "unknown_state", "unconfirmed": True}))
    r, own = claimed(own)
    r.start()
    fr = r.core.field_recovery
    assert fr is not None and fr["mission_id"] is None and r.loop.recovery_ids == {fr["id"]: "U1"}


def test_a_later_claim_with_an_open_record_restores_once():
    r, own = claimed()
    r.start()
    assert r.core.field_recovery is None
    r.transport.ownership = FakeOwnership(record("open", "R5"))
    r.tick(3)
    fr = r.core.field_recovery
    assert fr is not None and r.loop.recovery_ids == {fr["id"]: "R5"}
    assert [e["event"] for e in r.core.state["field_recoveries"]] == ["restored"]


def test_restore_returns_the_open_recovery_s_id_when_one_is_open():
    r, own = claimed()
    t = r.loop._t(r.now)
    first = r.core.restore_field_recovery(t, mission_id="m1", pallet_id=None)
    assert r.core.restore_field_recovery(t, mission_id="m2", pallet_id=None) == first
    assert r.core.field_recovery["mission_id"] == "m1"


def test_a_restored_recovery_refuses_the_submit():
    own = FakeOwnership(record("open", "R0"))
    r, own = claimed(own)
    r.start()
    k = len(r.transport.sent)
    r.submit()
    r.tick(40)
    assert r.core.commands.status != "running"
    assert not moving_in(r, k) and own.opened == []


# --- item 9: the insert's durable record ----------------------------------------------------------------------------

def test_the_insert_waits_for_its_durable_record_then_carries_it():
    w = ManualWriter()
    r, own = claimed(writer=w)
    r.start()
    r.submit()
    run_until(r, lambda rec: in_insert(r))
    k = len(r.transport.sent)
    r.tick(5)
    assert [kind for _, kind, _ in w.jobs] == ["open_insert"] and own.opened == []  # submitted, not run
    assert r.loop.records[-1].reason == "wait:recovery_record"
    assert not moving_in(r, k)
    w.run_all()
    reason, ctx = own.opened[0]
    assert reason == "insert" and {"mission_id", "pallet_id", "phase", "pose", "boot_id"} <= set(ctx)
    assert ctx["mission_id"] == r.core.commands.mission_id and ctx["phase"] == "insert"
    n = len(own.guards)
    run_until(r, lambda rec: len(moving_in(r, k)) > 0, 400)
    drives = [kw for _, kw in own.guards[n:] if kw["_kind"] == "DRIVE"]
    assert drives and all(kw.get("recovery_id") == "rid-1" for kw in drives)
    assert all(kw["mission_id"] == r.core.commands.mission_id for kw in drives)


def test_the_record_is_asked_once_per_mission_on_the_writer_thread():
    w = RecoveryWriter()
    try:
        r, own = claimed(writer=w)
        r.start()
        r.submit()
        run_until(r, lambda rec: in_insert(r))
        run_until(r, lambda rec: r.permit.state == ra.LATCHED)
        assert [o[0] for o in own.opened] == ["insert"]
        assert own.threads and own.threads[0] != threading.current_thread().name
    finally:
        w.close()


@pytest.mark.parametrize("err", [rr.RecordWriteError("disk"), rr.RecordUncertain("dir fsync"), rr.NotOwner("gone"),
                                 rr.LockTimeout("busy"), rr.StaleRecovery("other")])
def test_a_failed_insert_record_stops_before_the_insert(err):
    own = FakeOwnership(open_answer=err)
    r, own = claimed(own)
    r.start()
    r.submit()
    run_until(r, lambda rec: in_insert(r))
    k = len(r.transport.sent)
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, 200)
    assert not moving_in(r, k)
    assert any("recovery_record_failed" in (rec.reason or "") for rec in r.loop.records)


def test_an_arm_never_carries_the_insert_record():
    r, own = claimed()
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    arms = [kw for _, kw in own.guards if kw["_kind"] == "ARM"]
    carried = [kw for _, kw in own.guards if "recovery_id" in kw]
    assert arms and carried
    assert all("recovery_id" not in kw and "mission_id" not in kw for kw in arms)
    assert all(kw["_kind"] == "DRIVE" for kw in carried)


def test_the_transport_s_own_kwargs_are_kept_beside_the_record():
    r, own = claimed()
    r.transport._guard_args = lambda f: ("autonomy", {"_kind": f.kind, "beside": "b_handoff.json"}) \
        if f.kind in ("ARM", "DRIVE") else None
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    carried = [kw for _, kw in own.guards if "recovery_id" in kw]
    assert carried and all(kw["beside"] == "b_handoff.json" for kw in carried)


# --- item 11: S10's lifted end ---------------------------------------------------------------------------------------

def test_s10_lifted_keeps_the_record_open_and_maps_the_core_recovery_to_it():
    r, own = claimed()
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert r.core.commands.end_reason == "s10_lifted"
    fr = r.core.field_recovery
    assert fr is not None and r.loop.recovery_ids == {fr["id"]: "rid-1"}  # close_record never called (it raises)


# --- '복구 끝' until the close path (P4b-2b-3) --------------------------------------------------------------------------

def test_recovery_done_with_a_claim_is_refused_until_the_close_path():
    own = FakeOwnership(record("open", "R0"))
    r = Rig(frames=True, real_requests=True)
    r.transport.ownership = own
    r.transport._guard_args = lambda f: ("autonomy", {"_kind": f.kind}) if f.kind in ("ARM", "DRIVE") else None
    r.loop.recovery_writer = RecoveryWriter(sync=True)
    r.start()
    fr = r.core.field_recovery
    assert fr is not None
    why, _ = r.loop._real_request("recovery", {"recovery_id": fr["id"]}, 0.0)
    assert why == "record_close_unsupported"
    assert r.core.field_recovery is not None


# --- the real claim (recovery_record.Ownership on a temporary state folder) -----------------------------------------

def _real_claim(tmp_path, run_id, *, closed=True):
    import json
    import os

    paths = rr.RecordPaths(record=tmp_path / "recovery_record.json", lock=tmp_path / "state.lock")
    if closed and not paths.record.exists():
        paths.record.write_text(json.dumps({"schema": 1, "status": "closed", "generation": "run-0",
                                            "recovery_id": None, "opened": None, "grant": None,
                                            "closed": {"time_unix": 1.0, "how": "field_recovery", "by": "run-0"}}))
    dev = tmp_path / "ttyACM0"
    dev.write_bytes(b"")
    fd = os.open(dev, os.O_RDWR)
    return paths, rr.claim_ownership(run_id, rr.mcu_lock_of(fd, str(dev)), paths)


def _real_rig(own, writer=None):
    r = Rig(frames=True, operator=[(1, "confirm")])
    r.transport.ownership = own
    r.transport._guard_args = lambda f: ("autonomy", {}) if f.kind in ("ARM", "DRIVE") else None
    r.loop.recovery_writer = writer if writer is not None else RecoveryWriter(sync=True)
    return r


def test_a_real_claim_runs_s10_on_its_own_insert_record_and_leaves_it_open(tmp_path):
    paths, own = _real_claim(tmp_path, "run-1")
    r = _real_rig(own)
    seen = []
    r.loop.events = seen.append
    r.start()
    r.submit()
    k = len(r.transport.sent)
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert r.core.commands.end_reason == "s10_lifted" and moving_in(r, k)
    held = rr.read_record(paths)
    fr = r.core.field_recovery
    assert held.status == "open" and held.opened["reason"] == "insert"
    assert held.opened["mission_id"] == fr["mission_id"] is not None and not held.opened["unconfirmed"]
    assert r.loop.recovery_ids == {fr["id"]: held.recovery_id}
    # every frame after the record, S10's stop after the mission's end included, passed the real guard
    gates = [e["verdict"] for e in seen if e.get("t") == "gate"]
    assert gates and not [v for v in gates if "recovery" in v], [v for v in gates if "recovery" in v]


def test_the_next_run_s_claim_restores_the_record_the_first_left_open(tmp_path):
    paths, own = _real_claim(tmp_path, "run-1")
    r = _real_rig(own)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    first = rr.read_record(paths)
    own.release()
    _, own2 = _real_claim(tmp_path, "run-2")
    r2 = _real_rig(own2)
    r2.start()
    fr = r2.core.field_recovery
    assert fr is not None and fr["mission_id"] == first.opened["mission_id"]
    assert r2.loop.recovery_ids == {fr["id"]: first.recovery_id}
    assert r2.core.cargo.submit_refusal() == "recovery_required"


def test_a_missing_record_at_the_claim_restores_an_unconfirmed_recovery(tmp_path):
    paths, own = _real_claim(tmp_path, "run-1", closed=False)
    r = _real_rig(own)
    r.start()
    fr = r.core.field_recovery
    assert fr is not None and r.loop.recovery_ids == {fr["id"]: rr.read_record(paths).recovery_id}


def test_a_new_claim_mid_insert_drops_the_old_write_and_opens_nothing_under_the_restored_recovery():
    w = ManualWriter()
    r, own = claimed(writer=w)
    r.start()
    r.submit()
    run_until(r, lambda rec: in_insert(r))
    r.tick(2)
    assert [kind for _, kind, _ in w.jobs] == ["open_insert"]
    mission = r.core.commands.mission_id
    own2 = FakeOwnership(record("open", "R9", mission_id=mission))
    r.transport.ownership = own2
    k = len(r.transport.sent)
    r.tick(2)
    w.run_all()  # the former claim's write lands late
    r.tick(5)
    assert own2.opened == [] and [kind for _, kind, _ in w.jobs] == []
    assert r.loop._insert_record is None
    assert set(r.loop.recovery_ids.values()) == {"R9"}
    assert not moving_in(r, k)
    assert all("recovery_id" not in kw for _, kw in own2.guards)


# --- Codex P4b-2b-2 round 1 ------------------------------------------------------------------------------------------

class LateWriter(ManualWriter):
    """A write that lands right after the tick head's poll: the loop still thinks it pending while the disk is open."""

    def poll(self):
        out = super().poll()
        self.run_all()
        return out


def test_a_write_landing_after_the_poll_holds_the_frame_instead_of_latching(tmp_path):
    """P2-1: between the record's rename and the loop reading the result, the guard reads an open record the frame
    does not carry -- the frame waits (busy), it is not a refusal alarm."""
    paths, own = _real_claim(tmp_path, "run-1")
    r = _real_rig(own, LateWriter())
    seen = []
    r.loop.events = seen.append
    r.start()
    r.submit()
    k = len(r.transport.sent)
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert r.core.commands.end_reason == "s10_lifted" and moving_in(r, k)
    refused = [e["verdict"] for e in seen if e.get("t") == "gate" and "recovery" in e["verdict"]
               and not e["verdict"].startswith("recovery_busy")]
    assert refused == []


def test_a_failed_record_latches_even_under_another_wait(monkeypatch):
    """P2-2: the record's failure is not hidden behind an ordinary wait reason."""
    own = FakeOwnership(open_answer=rr.RecordWriteError("disk"))
    w = ManualWriter()
    r, own = claimed(own, writer=w)
    r.start()
    r.submit()
    run_until(r, lambda rec: in_insert(r))
    r.tick()
    assert [kind for _, kind, _ in w.jobs] == ["open_insert"]
    real = ra.auto_ready_refusal
    monkeypatch.setattr(ra, "auto_ready_refusal",
                        lambda *a, **k: real(*a, **k) or ("wait:snapshot_installing" if a[1] == "drive" else None))
    w.run_all()
    r.tick(3)
    assert r.permit.state == ra.LATCHED
    assert any("recovery_record_failed" in (rec.reason or "") for rec in r.loop.records)


def test_the_record_rides_only_on_frames_queued_for_its_mission():
    """P2-3: the mission is the one the frame was queued for, not the one current at its write."""
    r, own = claimed()
    r.loop._insert_record = {"mission_id": "m1", "job": 1, "state": "durable", "recovery_id": "rid-1", "error": None}
    r.loop._frame_mission = {5: "m1", 6: "m2", 7: None}
    r.core.commands.mission_id = None  # S10's end cleared it: its stop was queued under m1
    assert r.loop._record_kwargs(SimpleNamespace(kind="DRIVE", seq=5)) == {"recovery_id": "rid-1", "mission_id": "m1"}
    assert r.loop._record_kwargs(SimpleNamespace(kind="DRIVE", seq=6)) == {}
    assert r.loop._record_kwargs(SimpleNamespace(kind="DRIVE", seq=7)) == {}
    assert r.loop._record_kwargs(SimpleNamespace(kind="DRIVE", seq=8)) == {}  # not booked (the host's zero)
    assert r.loop._record_kwargs(SimpleNamespace(kind="ARM", seq=5)) == {}
    r.loop._insert_record["state"] = "pending"
    assert r.loop._record_kwargs(SimpleNamespace(kind="DRIVE", seq=5)) == {}


def test_the_core_recovery_is_paired_in_the_tick_that_opens_it():
    """P3-1: a close right after S10's end tick still finds the pairing."""
    r, own = claimed()
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.field_recovery is not None)
    fr = r.core.field_recovery
    assert r.loop.recovery_ids == {fr["id"]: "rid-1"}


def test_the_run_s_worker_close_ends_the_loop_s_writer():
    """P3-2."""
    from forklift_core.live.real_run import RealRun

    w = RecoveryWriter()
    fake = SimpleNamespace(sources=SimpleNamespace(closers=[]), layer_worker=SimpleNamespace(close=lambda: None),
                           prep=SimpleNamespace(jobs=None), loop=SimpleNamespace(recovery_writer=w))
    assert RealRun.close_workers(fake) == []
    assert not w._thread.is_alive()
