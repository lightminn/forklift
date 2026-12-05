"""P4b-2b-3b (docs/design/2026-12-04-p4b-executor-wiring.md §2 item 10): a record close still under way when the run
ends. The closing ticks only DISARM, so the end path waits for the close's answer for at most 1.0 s: an answer that
comes is settled, kept for the end row and given at most 0.5 s for the console server to send it; past the 1.0 s the
end row says ``record_close_unresolved`` and the release goes on -- the close is not cancelled (it may still land)
and the wait does not hold the run's end."""

from types import SimpleNamespace

from test_real_loop_record_close import ClosingOwnership, closing_rig, done

from forklift_core.live import recovery_record as rr
from forklift_core.live.real_run import RealRun

MS = 1_000_000


class FakeClock:
    def __init__(self, start=0):
        self.now = int(start)

    def __call__(self):
        return self.now


def ending(r, clock, on_sleep=None):
    """A RealRun stand-in over the rig's loop: its clock, and a sleep that moves the clock (and runs ``on_sleep``)."""
    slept = []

    def sleep(s):
        slept.append(s)
        clock.now += int(s * 1e9)
        if on_sleep is not None:
            on_sleep(len(slept))

    run = SimpleNamespace(loop=r.loop, clock=clock)
    return run, sleep, slept


def settle(run, sleep, **kw):
    return RealRun.settle_record_closes(run, sleep=sleep, **kw)


def test_nothing_under_way_is_no_wait_and_no_end_field():
    r, own, w = closing_rig()
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock)
    assert settle(run, sleep) is None and slept == []


def test_an_answer_within_the_second_is_settled_sent_and_kept_for_the_end_row():
    r, own, w = closing_rig()
    q = done(r)
    r.tick()
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock, on_sleep=lambda n: w.run_all() if n == 2 else None)
    got = settle(run, sleep)
    assert got == {"settled": [{"recovery_id": "R0", "reason": None}]}
    assert own.closed == [("R0", "field_recovery")] and r.core.field_recovery is None
    out = [m for _, m in r.channels.take_out()]
    assert [m["t"] for m in out if m.get("request_id") == q] == ["ack"]  # put out without a tick
    assert clock.now - r.now < 1000 * MS


def test_a_failed_answer_within_the_second_is_kept_with_its_reason():
    r, own, w = closing_rig(ClosingOwnership(close_answer=rr.RecordWriteError("disk")))
    done(r)
    r.tick()
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock, on_sleep=lambda n: w.run_all())
    assert settle(run, sleep) == {"settled": [{"recovery_id": "R0", "reason": "record_close_failed"}]}


def test_no_answer_within_the_second_is_unresolved_and_the_close_is_left_running():
    r, own, w = closing_rig()
    done(r)
    r.tick()
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock)
    got = settle(run, sleep)
    assert got == {"record_close_unresolved": ["R0"]}
    assert 1000 * MS <= clock.now - r.now <= 1000 * MS + 20 * MS
    assert [k for _, k, _ in w.jobs] == ["close_record"]  # not cancelled: it may still land
    assert r.core.field_recovery is not None


def test_the_server_gets_at_most_half_a_second_to_send_the_settled_answer():
    r, own, w = closing_rig()
    done(r)
    r.tick()
    clock = FakeClock(r.now)
    taken = []

    def on_sleep(n):
        if n == 1:
            w.run_all()
        elif n == 5:
            taken.extend(r.channels.take_out())  # the server's pump took the answer

    run, sleep, slept = ending(r, clock, on_sleep=on_sleep)
    settle(run, sleep)
    assert any(m.get("t") == "ack" for _, m in taken)
    after = clock.now
    # never taken: the wait ends at 0.5 s after the answer was settled
    r2, own2, w2 = closing_rig()
    done(r2)
    r2.tick()
    clock2 = FakeClock(r2.now)
    run2, sleep2, _ = ending(r2, clock2, on_sleep=lambda n: w2.run_all() if n == 1 else None)
    settle(run2, sleep2)
    assert 500 * MS <= clock2.now - r2.now <= 500 * MS + 40 * MS
    assert after - r.now < 500 * MS


def test_the_runner_s_session_waits_for_the_closes_after_the_closing_and_names_them_in_the_end_row():
    """real_autonomy._run_session: the closing (DISARM) first, then the closes' wait; its result in the end row."""
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import real_autonomy as tool

    order = []

    class Loop:
        closing_started_ns, closing_confirmed_ns, closing_disarms = 1, 2, [(1, 2)]
        session = SimpleNamespace(results=[])
        permit = SimpleNamespace(state="idle", reason=None)

    class Run:
        loop, ticks = Loop(), 0

        def start_session(self, now):
            order.append("session")

        def run(self, duration_s, stop, record):
            return "deadline"

        def close(self, record):
            order.append("close")
            return "confirmed"

        def settle_record_closes(self):
            order.append("settle")
            return {"record_close_unresolved": ["R0"]}

    class Rec:
        def put(self, row):
            pass

    end = {"reason": None}
    tool._run_session(Run(), SimpleNamespace(counts={}), 1.0, None, Rec(), SimpleNamespace(trace=None), end)  # noqa: SLF001
    assert order == ["session", "close", "settle"]
    assert end["record_close"] == {"record_close_unresolved": ["R0"]}


# --- Codex P4b-2b-3b round 1 -----------------------------------------------------------------------------------------

class CheckingOwnership(ClosingOwnership):
    """A claim whose close runs the check right before its rename, as the real one does."""

    def close_record(self, recovery_id, how, *, still_valid=None):
        self.closed.append((recovery_id, how))
        self.still.append(still_valid)
        if still_valid is not None and not still_valid():
            raise rr.StaleRecovery("boot_changed")


def test_a_new_boot_seen_during_the_wait_refuses_the_close():
    """P1: the wait keeps taking the board's STATEs, so a new boot reaches the close's check before its rename."""
    r, own, w = closing_rig(CheckingOwnership())
    r.transport.last_boot, r.transport.revoked, r.transport.lost = 7, None, None
    done(r)
    r.tick()
    plain = r.transport.receive

    def receive(host, now_ns, limit=64):
        r.transport.last_boot = 8  # the board rebooted after the closing's DISARM was confirmed
        return plain(host, now_ns, limit=limit)

    r.transport.receive = receive
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock, on_sleep=lambda n: w.run_all())
    got = settle(run, sleep)
    assert got["settled"] == [{"recovery_id": "R0", "reason": "record_close_boot_changed"}]
    assert r.core.field_recovery is not None


def test_an_answer_first_read_after_the_second_is_unresolved():
    """P2-2: the deadline is checked before the writer is read."""
    r, own, w = closing_rig()
    done(r)
    r.tick()
    clock = FakeClock(r.now)
    start = clock.now

    def late(n):
        if n == 1:  # the first sleep overruns the second; the answer lands then
            clock.now = start + 1200 * MS
            w.run_all()

    run, sleep, slept = ending(r, clock, on_sleep=late)
    assert settle(run, sleep) == {"record_close_unresolved": ["R0"]}


def test_the_send_chance_waits_for_the_given_sent_check():
    """P2-1: the runner passes the server's own check (its connection queues and the send in flight)."""
    r, own, w = closing_rig()
    done(r)
    r.tick()
    clock = FakeClock(r.now)
    state = {"sent": False}

    def on_sleep(n):
        if n == 1:
            w.run_all()
        elif n == 6:
            state["sent"] = True

    run, sleep, slept = ending(r, clock, on_sleep=on_sleep)
    settle(run, sleep, sent=lambda timeout_s: state["sent"])
    assert len(slept) == 6  # waited for the check, not for the Channels queue (never taken here)
    r2, own2, w2 = closing_rig()
    done(r2)
    r2.tick()
    clock2 = FakeClock(r2.now)
    run2, sleep2, _ = ending(r2, clock2, on_sleep=lambda n: w2.run_all() if n == 1 else None)
    settle(run2, sleep2, sent=lambda timeout_s: False)
    assert 500 * MS <= clock2.now - r2.now <= 500 * MS + 40 * MS


def test_a_send_that_raises_keeps_the_settled_answer_and_names_the_error():
    """P3-1."""
    r, own, w = closing_rig()
    done(r)
    r.tick()

    def broken():
        raise RuntimeError("notify")

    r.channels.notify = broken
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock, on_sleep=lambda n: w.run_all())
    got = settle(run, sleep)
    assert got["settled"] == [{"recovery_id": "R0", "reason": None}]
    assert got["error"].startswith("RuntimeError")
    assert r.core.field_recovery is None


def test_an_owner_lost_in_the_wait_ends_the_run_as_revoked():
    """P2-3: the session's reason becomes the revocation the close's NotOwner made (not a clean deadline)."""
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import real_autonomy as tool

    tr = SimpleNamespace(ownership=object(), revoked=None, lost=None)

    class Loop:
        closing_started_ns, closing_confirmed_ns, closing_disarms = 1, 2, [(1, 2)]
        session = SimpleNamespace(results=[])
        permit = SimpleNamespace(state="idle", reason=None)

    class Run:
        loop, ticks, sources = Loop(), 0, SimpleNamespace(transport=tr)

        def start_session(self, now):
            pass

        def run(self, duration_s, stop, record):
            return "deadline"

        def close(self, record):
            return "confirmed"

        def settle_record_closes(self, sent=None):
            tr.revoked = "record_owner_lost"
            return {"settled": [{"recovery_id": "R0", "reason": "record_close_owner_lost"}]}

    class Rec:
        def put(self, row):
            pass

    end = {"reason": None}
    reason, closing = tool._run_session(Run(), SimpleNamespace(counts={}), 1.0, None, Rec(),  # noqa: SLF001
                                        SimpleNamespace(trace=None, server=None), end)
    assert reason == "revoked:record_owner_lost" and end["reason"] == "revoked:record_owner_lost"


# --- Codex P4b-2b-3b round 2 -----------------------------------------------------------------------------------------

def test_an_answer_landing_while_the_states_are_read_past_the_second_is_unresolved():
    """Round 2 P2-2: the deadline is checked again after the STATEs are taken, right before the writer is read."""
    r, own, w = closing_rig()
    done(r)
    r.tick()
    clock = FakeClock(r.now)
    start = clock.now
    plain = r.transport.receive
    calls = []

    def receive(host, now_ns, limit=64):
        calls.append(now_ns)
        if len(calls) == 2:
            clock.now = start + 1200 * MS  # the read took past the second; the answer landed meanwhile
            w.run_all()
        return plain(host, now_ns, limit=limit)

    r.transport.receive = receive
    run, sleep, slept = ending(r, clock)
    assert settle(run, sleep) == {"record_close_unresolved": ["R0"]}


def test_an_owner_lost_close_revokes_before_its_answer_is_sent():
    """Round 2 P2-3: a send that raises does not skip the revocation."""
    r, own, w = closing_rig(ClosingOwnership(close_answer=rr.NotOwner("re-enumerated")))
    revoked = []
    r.transport.revoke = revoked.append
    done(r)
    r.tick()

    def broken():
        raise RuntimeError("notify")

    r.channels.notify = broken
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock, on_sleep=lambda n: w.run_all())
    got = settle(run, sleep)
    assert revoked == ["record_owner_lost"]
    assert got["settled"] == [{"recovery_id": "R0", "reason": "record_close_owner_lost"}] and "error" in got


# --- Codex P4b-2b-3b round 3 -----------------------------------------------------------------------------------------

def test_a_slow_server_check_is_given_only_the_time_left_of_the_half_second():
    """Round 3 P2: the server's check waits on its loop thread; it gets the time left, never past the 0.5 s."""
    r, own, w = closing_rig()
    done(r)
    r.tick()
    clock = FakeClock(r.now)
    run, sleep, slept = ending(r, clock, on_sleep=lambda n: w.run_all() if n == 1 else None)
    asked = []

    def slow(timeout_s):
        asked.append(timeout_s)
        clock.now += int(min(timeout_s, 0.05) * 1e9)  # the server loop answers late: the whole timeout spent
        return False

    settle(run, sleep, sent=slow)
    settled_at = r.now + 5 * MS  # the answer was read at the second poll
    assert clock.now - settled_at <= 500 * MS + 5 * MS
    assert all(t > 0 for t in asked) and max(asked) <= 0.5
