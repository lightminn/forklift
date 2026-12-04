"""P4b-2b-3a (docs/design/2026-12-04-p4b-executor-wiring.md §2 item 10): the console's 'recovery done' with a claim. The
core's acceptance is checked at the request; the record is closed on the writer thread; the request is answered only
after that (the arbiter's deferred reply), and the core's state changes once, after the record closed. A second
request for the same recovery joins the close under way. The close's failures are final answers with the record and
the core's recovery left open. A close taking longer than 1.0 s shows as ``record_close_pending`` on real_status."""

import contextlib
from types import SimpleNamespace

import pytest

from forklift_core.live import recovery_record as rr

from real_loop_rig import Rig
from test_real_loop_recovery_core import ManualWriter, record


class ClosingOwnership:
    """A claim whose record was open at the claim; ``close_record`` answers from ``close_answer``."""

    def __init__(self, rid="R0", close_answer=None):
        self.record = record("open", rid, mission_id="m0", pallet_id=None)
        self.close_answer, self.closed, self.still = close_answer, [], []

    def open_record(self, *a, **k):
        raise AssertionError("no insert here")

    def close_record(self, recovery_id, how, *, still_valid=None):
        self.closed.append((recovery_id, how))
        self.still.append(still_valid)
        if isinstance(self.close_answer, Exception):
            raise self.close_answer

    @contextlib.contextmanager
    def send_guard(self, actor, **kw):
        yield SimpleNamespace(reason="ok", ok=True, beside=None, beside_error=None)


def closing_rig(own=None, writer=None):
    r = Rig(frames=True, real_requests=True)
    own = own or ClosingOwnership()
    r.transport.ownership = own
    r.transport._guard_args = lambda f: ("autonomy", {}) if f.kind in ("ARM", "DRIVE") else None
    w = writer or ManualWriter()
    r.loop.recovery_writer = w
    r.start()
    r.tick(3)
    r.console_out.clear()
    return r, own, w


def answers(r, rid):
    out = [m for m in r.console_out if m.get("request_id") == rid and m.get("t") in ("ack", "reject")]
    return out


def done(r, cid=None):
    return r.say("recovery", recovery_id=r.core.field_recovery["id"] if cid is None else cid, action="done")


def test_the_reply_waits_for_the_record_and_the_core_changes_after_it():
    r, own, w = closing_rig()
    cid = r.core.field_recovery["id"]
    q = done(r)
    r.tick(3)
    assert answers(r, q) == [] and r.core.field_recovery is not None  # nothing before the record closed
    assert [k for _, k, _ in w.jobs] == ["close_record"] and own.closed == []
    w.run_all()
    r.tick(2)
    assert own.closed == [("R0", "field_recovery")]
    got = answers(r, q)
    assert len(got) == 1 and got[0]["t"] == "ack"
    assert r.core.field_recovery is None and cid not in r.loop.recovery_ids
    assert [e["event"] for e in r.core.state["field_recoveries"]].count("done") == 1


def test_a_second_press_joins_the_close_under_way():
    r, own, w = closing_rig()
    q1 = done(r)
    r.tick()
    q2 = done(r)
    r.tick()
    assert len(w.jobs) == 1
    w.run_all()
    r.tick(2)
    assert [m["t"] for m in answers(r, q1)] == ["ack"] and [m["t"] for m in answers(r, q2)] == ["ack"]
    assert own.closed == [("R0", "field_recovery")]


@pytest.mark.parametrize("err,reason", [
    (rr.LockTimeout("busy"), "record_close_busy"),
    (rr.RecordUncertain("dir fsync"), "record_close_uncertain"),
    (rr.RecordWriteError("disk"), "record_close_failed"),
    (rr.NotOwner("re-enumerated"), "record_close_owner_lost"),
    (rr.StaleRecovery("boot_changed"), "record_close_boot_changed"),
    (rr.StaleRecovery("R0: no recovery is open"), "record_close_stale"),
])
def test_a_failed_close_is_a_final_answer_and_leaves_everything_open(err, reason):
    r, own, w = closing_rig(ClosingOwnership(close_answer=err))
    cid = r.core.field_recovery["id"]
    q = done(r)
    r.tick()
    w.run_all()
    r.tick(2)
    got = answers(r, q)
    assert len(got) == 1 and got[0]["t"] == "reject" and got[0]["reason"] == reason
    assert r.core.field_recovery is not None and r.loop.recovery_ids == {cid: "R0"}


def test_a_retry_after_a_failure_is_a_new_close():
    r, own, w = closing_rig(ClosingOwnership(close_answer=rr.RecordWriteError("disk")))
    done(r)
    r.tick()
    w.run_all()
    r.tick(2)
    own.close_answer = None
    q = done(r)
    r.tick()
    w.run_all()
    r.tick(2)
    assert [m["t"] for m in answers(r, q)] == ["ack"] and len(own.closed) == 2
    assert r.core.field_recovery is None


def test_already_closed_for_the_same_recovery_is_done_once():
    r, own, w = closing_rig(ClosingOwnership(close_answer=rr.AlreadyClosed("R0")))
    q = done(r)
    r.tick()
    w.run_all()
    r.tick(2)
    assert [m["t"] for m in answers(r, q)] == ["ack"]
    assert r.core.field_recovery is None
    assert [e["event"] for e in r.core.state["field_recoveries"]].count("done") == 1


def test_the_core_s_refusal_answers_at_once_without_a_close():
    r, own, w = closing_rig()
    q = done(r, cid=r.core.field_recovery["id"] + 7)
    r.tick()
    got = answers(r, q)
    assert len(got) == 1 and got[0]["reason"] == "stale_recovery" and w.jobs == []


def test_an_unpaired_recovery_is_refused():
    r, own, w = closing_rig()
    r.loop.recovery_ids.clear()
    q = done(r)
    r.tick()
    got = answers(r, q)
    assert len(got) == 1 and got[0]["reason"] == "record_unpaired" and w.jobs == []


def test_the_close_is_bound_to_the_boot_it_was_accepted_under():
    r, own, w = closing_rig()
    done(r)
    r.tick()
    w.run_all()
    still = own.still[0]
    assert callable(still) and still() is True
    r.mcu.boot += 1
    r.tick(2)
    assert still() is False


def test_a_close_past_one_second_shows_pending_on_real_status():
    r, own, w = closing_rig()
    cid = r.core.field_recovery["id"]
    done(r)
    r.tick(10)
    statuses = [m for m in r.console_out if m.get("t") == "real_status"]
    assert statuses and all(not s.get("record_close_pending") for s in statuses)
    r.console_out.clear()
    r.tick(60)  # 20 ms ticks: past 1.0 s
    statuses = [m for m in r.console_out if m.get("t") == "real_status"]
    assert statuses and statuses[-1]["record_close_pending"] == [cid]
    w.run_all()
    r.tick(2)
    r.console_out.clear()
    r.tick(10)
    statuses = [m for m in r.console_out if m.get("t") == "real_status"]
    assert statuses and statuses[-1]["record_close_pending"] == []


def test_without_a_claim_recovery_done_is_unchanged():
    r = Rig(frames=True, real_requests=True)
    r.start()
    r.console_out.clear()
    q = r.say("recovery", recovery_id=1, action="done")
    r.tick()
    got = answers(r, q)
    assert len(got) == 1 and got[0]["reason"] == "no_open_recovery"
    assert r.loop.recovery_writer is None


def test_a_resend_waits_and_then_gets_the_stored_answer_without_a_second_close():
    from real_loop_rig import EPOCH

    r, own, w = closing_rig()
    msg = {"t": "recovery", "request_id": "rq-x", "session_epoch": EPOCH, "control_gen": r.arbiter.control_gen,
           "lease_id": r.lease, "request_token": r.token, "request_seq": 9999,
           "recovery_id": r.core.field_recovery["id"], "action": "done"}
    r.channels.message("c1", "op", dict(msg))
    r.tick()
    r.channels.message("c1", "op", dict(msg))  # the same token and seq: the ledger's PENDING, not run again
    r.tick()
    assert answers(r, "rq-x") == [] and len(w.jobs) == 1
    w.run_all()
    r.tick(2)
    assert [m["t"] for m in answers(r, "rq-x")] == ["ack"]
    r.console_out.clear()
    r.channels.message("c1", "op", dict(msg))
    r.tick()
    assert [m["t"] for m in answers(r, "rq-x")] == ["ack"] and len(own.closed) == 1


# --- Codex P4b-2b-3a round 1 -----------------------------------------------------------------------------------------

def test_the_close_s_check_reads_the_link_s_revocation_and_its_last_boot():
    """P1: the transport revokes and moves its last boot before the host's state shows the new boot."""
    r, own, w = closing_rig()
    r.transport.last_boot, r.transport.revoked, r.transport.lost = 7, None, None
    done(r)
    r.tick()
    w.run_all()
    still = own.still[0]
    assert still() is True
    r.transport.last_boot = 8  # the new boot seen by the link; host.state not updated yet
    assert still() is False
    r.transport.last_boot = 7
    r.transport.revoked = "boot_changed"
    assert still() is False
    r.transport.revoked, r.transport.lost = None, {"reason": "unplugged"}
    assert still() is False


def test_a_settled_answer_goes_out_even_when_the_tick_turns_emergency():
    """P2-1."""
    r, own, w = closing_rig()
    q = done(r)
    r.tick()
    w.run_all()
    r.loop.fatal_source = "test_fatal"  # the tick after the close's poll never reaches Link.end
    r.tick()
    assert [m["t"] for m in answers(r, q)] == ["ack"]


def test_a_press_under_a_new_claim_is_a_new_close_not_the_old_one_s():
    """P2-2: the close belongs to the claim it was asked under."""
    r, own, w = closing_rig()
    q1 = done(r)
    r.tick()
    own2 = ClosingOwnership(rid="R0")
    r.transport.ownership = own2
    r.tick()
    q2 = done(r)
    r.tick()
    assert len(w.jobs) == 2
    own.close_answer = rr.NotOwner("taken over")
    w.run_all()
    r.tick(2)
    assert [m.get("reason") for m in answers(r, q1)] == ["record_close_owner_lost"]
    assert [m["t"] for m in answers(r, q2)] == ["ack"]
    assert own2.closed == [("R0", "field_recovery")]


def test_an_owner_lost_close_revokes_the_link_so_the_run_ends():
    """P2-2."""
    r, own, w = closing_rig(ClosingOwnership(close_answer=rr.NotOwner("re-enumerated")))
    revoked = []
    r.transport.revoke = revoked.append
    done(r)
    r.tick()
    w.run_all()
    r.tick(2)
    assert revoked == ["record_owner_lost"]


def test_a_core_change_that_raises_after_the_close_is_still_answered_and_asks_a_restart(monkeypatch):
    """P2-3: the record closed on disk; the core's change raising leaves no request waiting forever."""
    r, own, w = closing_rig()

    def boom(t):
        raise RuntimeError("apply")

    monkeypatch.setattr(r.core, "field_recovery_apply", boom)
    q = done(r)
    r.tick()
    w.run_all()
    r.tick(2)
    got = answers(r, q)
    assert [m.get("reason") for m in got] == ["record_closed_core_failed"]
    assert r.loop.session.collect_failed is not None


def test_a_waiting_close_is_not_a_refusal_and_a_failed_one_is():
    """P3-1."""
    r, own, w = closing_rig(ClosingOwnership(close_answer=rr.RecordWriteError("disk")))
    done(r)
    r.tick()
    assert r.loop.last_refusal is None or r.loop.last_refusal.get("reason") != "__deferred__"
    w.run_all()
    r.tick(2)
    assert r.loop.last_refusal == {"kind": "recovery", "reason": "record_close_failed"}


# --- Codex P4b-2b-3a round 2 -----------------------------------------------------------------------------------------

def test_an_old_claim_s_close_does_not_clear_the_new_claim_s_open_recovery():
    """Round 2 P2-1: the old claim closed R0 while the new claim restored its open R1 onto the same core recovery."""
    r, own, w = closing_rig()
    cid = r.core.field_recovery["id"]
    q1 = done(r)
    r.tick()
    r.transport.ownership = ClosingOwnership(rid="R1")
    r.tick()
    assert r.loop.recovery_ids == {cid: "R1"}
    w.run_all()
    r.tick(2)
    assert [m.get("reason") for m in answers(r, q1)] == ["record_close_claim_changed"]
    assert r.core.field_recovery is not None and r.core.field_recovery["id"] == cid
    assert r.loop.recovery_ids == {cid: "R1"}


def test_a_press_queued_in_the_tick_that_revoked_the_link_is_refused_without_a_close():
    """Round 2 P2-2."""
    r, own, w = closing_rig(ClosingOwnership(close_answer=rr.NotOwner("re-enumerated")))

    def revoke(why):
        r.transport.revoked = why

    r.transport.revoke = revoke
    done(r)
    r.tick()
    w.run_all()
    q2 = done(r)  # in the queue when the next tick's head revokes the link
    r.tick()
    assert len(own.closed) == 1 and w.jobs == []  # one close only, already run
    assert [m.get("reason") for m in answers(r, q2)] == ["record_close_link_revoked"]
