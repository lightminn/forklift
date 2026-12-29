"""Transport plan PR-a 7 (docs/plans/2026-12-03-real-full-pipeline.md): the full transport closes its own insert record
as ``withdrawn`` right after the operator's withdrawn answer is applied (``cargo.confirm_out``) -- on the writer thread,
bound to the same claim, mission and boot, registered with the closes the end path waits for. Before that answer (a
STOP, a link loss, the end) the record stays open."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import recovery_record as rr
from forklift_core.live.recovery_writer import RecoveryWriter
from forklift_core.live.real_loop import mission_done

from real_loop_rig import Path_, Plan, Rig
from test_real_loop_recovery_core import ManualWriter, _real_claim


def run_until(r, cond, limit=20000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} status {r.core.commands.status} "
                         f"end {r.core.commands.end_reason} permit {r.permit.state}")


def claimed_transport(own, writer=None):
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.transport.ownership = own
    r.transport._guard_args = lambda f: ("autonomy", {}) if f.kind in ("ARM", "DRIVE") else None
    r.loop.recovery_writer = writer if writer is not None else RecoveryWriter(sync=True)
    r.start()
    r.submit()
    return r


def test_the_withdrawn_answer_closes_this_claims_insert_record_and_the_mission_ends_done(tmp_path):
    paths, own = _real_claim(tmp_path, "run-1")
    r = claimed_transport(own)
    seen = []
    r.loop.events = seen.append
    run_until(r, lambda rec: r.core.ms.phase == "return_home")
    held = rr.read_record(paths)
    assert held.status == "closed" and held.closed["how"] == "withdrawn" and held.closed["by"] == "run-1"
    assert held.closed["opened"]["reason"] == "insert"
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert mission_done(r.loop.session.results) and r.core.field_recovery is None
    assert [e["event"] for e in seen if e.get("t") == "recovery_record"][-2:] == ["close_asked", "closed"]
    gates = [e["verdict"] for e in seen if e.get("t") == "gate"]
    assert gates and not [v for v in gates if "recovery" in v]  # the return's DRIVEs passed the closed record
    own.release()
    _, own2 = _real_claim(tmp_path, "run-2")
    assert own2.record.status == "closed"  # the next run restores nothing


def test_a_link_revoked_before_the_rename_leaves_the_record_open_with_a_warning(tmp_path):
    paths, own = _real_claim(tmp_path, "run-1")
    w = ManualWriter()
    r = claimed_transport(own, writer=w)

    def step(rec):
        if r.loop.closes_under_way():
            return True  # the close asked, not run yet
        w.run_all()  # the insert record's open as soon as asked
        return False
    run_until(r, step)
    r.transport.lost = {"reason": "test", "stream_tainted": False, "first": "x"}  # gone before the rename
    w.run_all()
    r.transport.lost = None
    r.tick()
    held = rr.read_record(paths)
    assert held.status == "open" and held.opened["reason"] == "insert"
    rows = [x for x in r.loop.warnings if x["kind"] == "record_close_failed"]
    assert len(rows) == 1 and rows[0]["how"] == "withdrawn"
    assert not r.loop.closes_under_way()


def test_a_stop_before_the_withdrawn_answer_leaves_the_record_open(tmp_path):
    paths, own = _real_claim(tmp_path, "run-1")
    r = claimed_transport(own)
    run_until(r, lambda rec: r.core.ms.phase == "transport")
    r.permit.latch(r.now, "test_stop")
    for _ in range(50):
        r.tick()
    held = rr.read_record(paths)
    assert held.status == "open" and not r.loop.closes_under_way()


def test_the_close_holding_the_record_lock_makes_the_first_return_drive_wait_not_latch(tmp_path):
    """While the close holds the record's lock the return's motion guard reads ``busy``: the piece is kept (nothing is
    lost, no latch), and the return goes on once the close finished."""
    paths, own = _real_claim(tmp_path, "run-1")
    w = ManualWriter()
    r = claimed_transport(own, writer=w)
    seen = []
    r.loop.events = seen.append

    def step(rec):
        if r.loop.closes_under_way():
            return True
        w.run_all()
        return False
    run_until(r, step)
    import threading

    taken, done = threading.Event(), threading.Event()

    def holder():  # the close under way on the writer thread, holding the lock
        with rr.state_lock(paths, 1.0):
            taken.set()
            done.wait(10.0)
    th = threading.Thread(target=holder)
    th.start()
    try:
        assert taken.wait(5.0)
        # a close's rename takes milliseconds; 60 ms of contention waits (a lock held past the MCU's command validity,
        # 150 ms here, ends as the existing authorization stop -- the stop side)
        for _ in range(3):
            r.tick()
        assert r.permit.state != ra.LATCHED
        busy = [e for e in seen if e.get("t") == "gate" and "busy" in str(e.get("verdict"))]
        assert busy
    finally:
        done.set()
        th.join()
    w.run_all()
    run_until(r, lambda rec: r.core.ms.phase in ("home_settle", "complete"))
    assert rr.read_record(paths).status == "closed" and r.core.commands.end_reason in (None, "complete")


def test_a_stand_broken_during_a_layer_wait_drops_the_open_withdrawn_request(monkeypatch):
    """Codex PR-a independent round 5 P2: a layer wait skips the core's lift and timer step, where the operator checks
    are judged. The withdrawn check's stand broke during it (the truck moved), so its open request -- and an answer to
    it -- must go: the answer that arrives after the wait is for a request that no longer holds, a new one is asked."""
    from real_loop_rig import Rig as RigCls

    held_answer = {}

    def operator(self, request):
        if request["kind"] != "withdrawn":
            return request["serial"], "confirm"
        self.asked.append((request["kind"], request["serial"]))
        return held_answer.get(request["serial"])
    monkeypatch.setattr(RigCls, "_operator", operator)
    r = RigCls(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    r.submit()
    run_until(r, lambda rec: any(k == "withdrawn" for k, _ in r.asked))
    first = r.asked[-1][1]
    layer = r.core.obstacle["layer"]
    still = r.loop._still
    monkeypatch.setattr(layer, "watchdog", lambda t: "layer_overdue")
    monkeypatch.setattr(r.loop, "_still", lambda now_ns: False)  # the truck moved while the layer was late
    for _ in range(5):
        r.tick()
    monkeypatch.setattr(r.loop, "_still", still)
    monkeypatch.undo()
    monkeypatch.setattr(RigCls, "_operator", operator)
    held_answer[first] = (first, "confirm")  # the answer to the first request arrives once the wait is over
    for _ in range(40):
        r.tick()
    assert r.core.cargo.pocket_entered and r.core.ms.phase == "settle"  # the stale answer was not applied
    assert r.core.operator_open() is not None and r.core.operator_open()["serial"] != first


@pytest.mark.parametrize("written", [True, False])
def test_an_insert_ended_before_the_face_closes_its_record_too(tmp_path, written):
    """docs/plans/2026-12-29-lines-up-again.md: nothing went in; ended while its record was still being written, as soon as it is."""
    paths, own = _real_claim(tmp_path, "run-1")
    w = ManualWriter()
    r = claimed_transport(own, writer=w)
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.loop._insert_record is not None)  # noqa: SLF001
    if written:
        w.run_all()
        r.tick()
    r.loop._insert_aside = lambda now_ns: True  # noqa: SLF001
    run_until(r, lambda rec: r.core.commands.status == "failed")
    assert r.core.commands.end_reason == "insert_aside" and r.core.field_recovery is None
    for _ in range(5):
        w.run_all()
        r.tick()
    held = rr.read_record(paths)
    assert held.status == "closed" and held.closed["how"] == "withdrawn" and not r.loop.closes_under_way()


def test_the_start_after_an_insert_ended_before_the_face_opens_no_record_of_its_own_and_drives(tmp_path):
    """The scenes of 2026-12-29: the next mission runs a few ticks in the last one's ``insert`` before it is adopted; a record
    opened for it then refused its own first ARM, and every way back ended with a person called."""
    paths, own = _real_claim(tmp_path, "run-1")
    r = claimed_transport(own)
    run_until(r, lambda rec: r.core.ms.phase == "insert" and r.permit.state == ra.DRIVING)
    r.loop._insert_aside = lambda now_ns: True  # noqa: SLF001
    run_until(r, lambda rec: r.core.commands.status == "failed")
    del r.loop._insert_aside
    run_until(r, lambda rec: r.loop.insert_record_settled() is True and r.permit.state == ra.LATCHED)
    last, seen = r.core.commands.mission_id, []
    r.loop.events = seen.append
    r.tick(100)
    here = float(r.loop.odom_pose[0])
    r.plan = Plan(approach_to=here + 0.5, insert_to=here + 0.8)
    r.plan.approach = Path_(here, here + 0.5)  # from where the last way in ended
    r.say("rearm")
    run_until(r, lambda rec: r.permit.state == ra.OFF, 400)
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 1500)
    assert r.core.commands.mission_id != last and r.core.ms.phase == "approach"
    assert not [e for e in seen if e.get("t") == "recovery_record"] and rr.read_record(paths).status == "closed"
