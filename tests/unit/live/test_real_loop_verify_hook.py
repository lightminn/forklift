"""P4b-2b (docs/design/2026-12-04-p4b-executor-wiring.md §2, 22nd edition): the autonomy gate's per-piece ``verify``
hook. ``transport._guard_args(frame)`` may return ``(actor, kwargs, verify)``; ``verify(guard)`` runs inside the same
record lock only after the gate's own judgement and the guard's result passed the piece, its refusal is an alarm, and
a pass is followed by the gate's final check on a fresh clock (``_final_check``) whose instant is the write's
``judged_ns``."""

import contextlib
from types import SimpleNamespace

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import Drive

from real_loop_rig import Rig
from test_real_loop_slow_hold import late_write

MS = 1_000_000


class FakeOwnership:
    # a real claim also holds its record as read at the claim and opens the insert record (P4b-2b-2)
    record = SimpleNamespace(status="closed", recovery_id=None, opened=None)

    def open_record(self, reason, *, recovery_id=None, context=None, grant_scope=None):
        return "rid-insert"

    def __init__(self, *answers):
        self.answers, self.calls = list(answers) or ["ok"], []

    @contextlib.contextmanager
    def send_guard(self, actor, **kw):
        if kw.get("beside") not in (None, "lift_origin.json", "b_handoff.json"):
            raise ValueError(f"beside file {kw['beside']!r}")  # as Ownership.send_guard refuses before its lock
        reason = self.answers.pop(0) if len(self.answers) > 1 else self.answers[0]
        self.calls.append((actor, reason, kw))
        yield SimpleNamespace(reason=reason, ok=reason == "ok", beside=kw.get("beside") and {"row": 1},
                              beside_error=None)


def run_until(r, cond, limit=4000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: {r.loop.records[-1]}")


def moving_frame(f):
    return f.kind == "DRIVE"  # the host's zero passes during the start (the hooks refuse only once driving)


def rig_with(verify, *answers, which=lambda f: f.kind in ("ARM", "DRIVE"), own=True):
    r = Rig(frames=True)
    o = FakeOwnership(*answers) if own else None
    r.transport.ownership = o
    r.transport._guard_args = lambda f: ("autonomy", {}, verify) if which(f) else (
        ("autonomy", {}) if f.kind in ("ARM", "DRIVE") else None)
    seen = []
    r.loop.events = seen.append
    return r, o, seen


def driving(r):
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0)


def moving(r, k=0):
    return [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive) and m.left_wheel_rad_s]


def gates(seen):
    return [e for e in seen if e.get("t") == "gate"]


class Verify:
    """A verify hook that records each call and answers from ``answer`` (None passes)."""

    def __init__(self, answer=None, side=None):
        self.answer, self.side, self.calls = answer, side, []

    def __call__(self, g):
        self.calls.append(g)
        if self.side is not None:
            self.side()
        return self.answer


# --- placement: only after the gate and the guard passed the piece ---------------------------------------------------

def test_a_passing_verify_drives_and_runs_once_per_guarded_piece():
    v = Verify()
    r, own, seen = rig_with(v)
    driving(r)
    assert moving(r)
    assert len(v.calls) == len(own.calls) and all(g.reason == "ok" for g in v.calls)


def test_verify_is_never_asked_on_a_busy_guard():
    v = Verify()
    r, own, seen = rig_with(v)
    driving(r)
    own.answers = ["busy", "ok"]
    r.tick()
    assert any(c[1] == "busy" for c in own.calls)
    assert all(g.reason == "ok" for g in v.calls)  # never handed a busy result
    assert len(v.calls) == sum(1 for c in own.calls if c[1] == "ok")
    assert any(e["verdict"] == "recovery_busy:keep" for e in gates(seen))


def test_verify_is_never_asked_when_the_gate_s_own_judgement_refuses():
    v = Verify()
    r, own, seen = rig_with(v)
    driving(r)
    n, m = len(v.calls), len(seen)
    late_write(r, 140)  # past LATE_HOLD_S at the write: not even the wait's zero goes out
    assert len(v.calls) == n
    tick_gates = gates(seen[m:])
    assert tick_gates and all(e["verdict"] != "pass" for e in tick_gates), tick_gates


# --- a refusal ---------------------------------------------------------------------------------------------------------

def test_a_verify_refusal_is_an_alarm_and_nothing_is_written():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    k = len(r.transport.sent)
    v.answer = "recognition_stale"
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, limit=20)
    assert not moving(r, k)
    assert any(e["verdict"] == "recognition_stale:alarm" for e in gates(seen))
    assert "recognition_stale" in r.loop.disarm_decisions[-1][1], r.loop.disarm_decisions[-1]


def test_a_verify_that_raises_is_an_alarm():
    def boom(g):
        raise RuntimeError("bad hook")

    r, own, seen = rig_with(boom, which=moving_frame)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert not moving(r)
    assert any(e["verdict"].startswith("verify_error") for e in gates(seen))


def test_a_verify_hook_without_a_claim_refuses():
    """Fail closed: a transport that hands a verify hook but holds no claim never writes the piece unchecked."""
    v = Verify()
    r, _own, seen = rig_with(v, which=moving_frame, own=False)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.LATCHED)
    assert not moving(r) and v.calls == []
    assert any(e["verdict"] == "send:verify_without_claim:alarm" for e in gates(seen))


def test_a_verify_refusal_on_a_continuation_comes_before_link_stuck():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    orig = r.loop._book

    def book(now_ns, seq, speed, *a, **k):
        if speed != 0.0 and k.get("steer") is not None and not getattr(r, "_st", False) \
                and r.permit.state == ra.DRIVING:
            r._st = True
            r.transport.stall = True  # a moving DRIVE gets only its first bytes out
        return orig(now_ns, seq, speed, *a, **k)

    r.loop._book = book
    r.start()
    r.submit()
    run_until(r, lambda rec: r.transport.partial_frame is not None and getattr(r, "_st", False), 8000)
    r.transport.stall = False
    v.answer = "parent_invalid"
    rec = r.tick()
    assert (rec.reason or "").find("parent_invalid") >= 0, rec
    assert "continuation_refused:parent_invalid" in rec.notes
    assert r.transport.resyncs == 1


def half_drive(r):
    """A moving DRIVE with only its first bytes out (the transport's partial frame), the stall then lifted."""
    orig = r.loop._book

    def book(now_ns, seq, speed, *a, **k):
        if speed != 0.0 and k.get("steer") is not None and not getattr(r, "_st", False) \
                and r.permit.state == ra.DRIVING:
            r._st = True
            r.transport.stall = True
        return orig(now_ns, seq, speed, *a, **k)

    r.loop._book = book
    r.start()
    r.submit()
    run_until(r, lambda rec: r.transport.partial_frame is not None and getattr(r, "_st", False), 8000)
    r.transport.stall = False


def test_closing_with_a_half_drive_and_no_hook_disarms_at_once():
    """Codex P4b-2b-1 round 1 P1: the device-block branch refuses the continuation, so the half frame is discarded
    and the closing DISARM goes out in the same tick (never after the frame's expiry)."""
    r = Rig(frames=True)
    half_drive(r)
    k = len(r.transport.sent)
    r.loop.begin_closing(r.now)
    r.tick()
    assert r.transport.resyncs == 1
    assert any(kind == "DISARM" for _, kind, _, _ in r.transport.sent[k:])


def test_a_hook_chooser_that_raises_on_a_continuation_discards_the_half_frame():
    """Codex P4b-2b-1 round 1 P2: send_verify(frame) failing is the gate's refusal, ahead of link_stuck."""
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    half_drive(r)
    k = len(r.transport.sent)

    def broken(f):
        raise RuntimeError("chooser")

    r.transport._guard_args = broken
    rec = r.tick()
    assert r.transport.resyncs == 1
    assert "continuation_refused:verify_error:RuntimeError" in rec.notes, rec
    assert any(kind == "DISARM" for _, kind, _, _ in r.transport.sent[k:])


def test_a_guard_that_cannot_be_entered_on_a_continuation_discards_the_half_frame():
    """Codex P4b-2b-1 round 2 P2: a beside name the guard refuses at its entry is the gate's refusal too."""
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    half_drive(r)
    k = len(r.transport.sent)
    r.transport._guard_args = lambda f: ("autonomy", {"beside": "b_hanoff.json"}, v) if f.kind == "DRIVE" else None
    rec = r.tick()
    assert r.transport.resyncs == 1
    assert "continuation_refused:guard_error:ValueError" in rec.notes, rec
    assert any(kind == "DISARM" for _, kind, _, _ in r.transport.sent[k:])


def test_the_real_transport_refuses_a_beside_name_outside_the_set():
    from real_loop_transport import RealTtyTransport

    t = RealTtyTransport.__new__(RealTtyTransport)
    t.motion_purpose = "autonomy"
    t._motion_frame = lambda f: f.kind in ("ARM", "DRIVE")
    t.send_verify = lambda f: (Verify(), "b_hanoff.json")
    import pytest

    with pytest.raises(ValueError):
        t._guard_args(SimpleNamespace(kind="DRIVE"))


def test_a_stop_taken_inside_verify_blocks_the_piece():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    k = len(r.transport.sent)
    v.side = lambda: r.say("stop")  # accepted while the hook runs: send_boundary's serial check is the last word
    r.tick()
    assert not moving(r, k)
    assert any(kind == "DISARM" for _, kind, _, _ in r.transport.sent[k:])


def test_a_run_deadline_passing_during_verify_is_the_deadline_alarm():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    k = len(r.transport.sent)

    def deadline():
        r.loop.operating = True
        r.loop.run_deadline_ns = r.now  # reached by the time the final check reads the clock

    v.side = deadline
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, limit=20)
    assert not moving(r, k)
    assert any(e["verdict"] == "run_deadline:alarm" for e in gates(seen))


def test_a_deadline_first_found_at_the_send_boundary_withholds_the_teleop_handoff():
    """#23 C3 (Codex plan r3-r5): the send boundary's deadline latches; the latch time is kept, and the end snapshot the
    run takes at its next stop_reason marks the mission latched -- the console then offers the field recovery."""
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    assert r.permit.last_latch_ns is None

    def deadline():
        r.loop.operating = True
        r.loop.run_deadline_ns = r.now

    v.side = deadline
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, limit=20)
    assert r.permit.last_latch_ns is not None
    mid = r.core.commands.mission_id
    r.loop.note_end("deadline", r.now + 20 * MS)
    snap = r.loop.end_snapshot
    assert snap["cause"] == "deadline"
    assert mid is not None and snap["latched_in_mission"] is True, (mid, snap)


def test_the_transport_is_handed_the_instant_read_after_verify():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    v.side = lambda: setattr(r, "tick_cost_ns", 1 * MS)
    r.tick()
    passed = [e for e in gates(seen) if e["verdict"] == "pass" and e["kind"] == "DRIVE"]
    assert r.transport.judged[passed[-1]["seq"]] == r.now + 1 * MS


# --- the final check on a fresh clock after a pass ----------------------------------------------------------------------

def test_time_spent_in_verify_past_the_write_bound_refuses_the_piece():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    k = len(r.transport.sent)
    v.side = lambda: setattr(r, "tick_cost_ns", 40 * MS)  # the hook ran 40 ms: past every frame's write bound
    r.tick()
    assert not moving(r, k)
    late = [e for e in gates(seen) if e["verdict"].startswith("write_late")]
    assert late, gates(seen)[-3:]
    assert late[-1]["judged_ns"] == r.now + 40 * MS  # the instant the final check read, after the hook


def test_the_write_carries_the_instant_read_after_verify():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    k = len(r.transport.sent)
    r.tick_cost_ns = 0
    v.side = lambda: setattr(r, "tick_cost_ns", 1 * MS)  # well inside the bound
    r.tick()
    assert moving(r, k)
    passed = [e for e in gates(seen) if e["verdict"] == "pass" and e["kind"] == "DRIVE"]
    assert passed[-1]["judged_ns"] == r.now + 1 * MS


def test_a_lease_lost_during_verify_is_the_lease_alarm():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    k = len(r.transport.sent)
    real = r.loop._lease_valid
    v.side = lambda: setattr(r.loop, "_lease_valid", lambda ns: False)
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, limit=20)
    r.loop._lease_valid = real
    assert not moving(r, k)
    assert any(e["verdict"] == "lease_expired:alarm" for e in gates(seen))


def test_a_run_stop_during_verify_is_the_stop_alarm():
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    driving(r)
    k = len(r.transport.sent)

    def stop():
        r.loop.operating = True
        r.loop.run_stopping = lambda: True

    v.side = stop
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, limit=20)
    assert not moving(r, k)
    assert any(e["verdict"] == "run_stopping:alarm" for e in gates(seen))


def test_a_frame_expiring_during_verify_is_dropped():
    held = {}

    def which(f):
        if held.get("on") and f.kind == "DRIVE":
            # an expiry 10 ms ahead: valid at the judgement's latest instant (now + 5 ms), past once the hook took 12
            object.__setattr__(f, "expires_ns", r.now + 10 * MS)  # (the frame is frozen; test only)
        return f.kind == "DRIVE"

    v = Verify()
    r, own, seen = rig_with(v, which=which)
    driving(r)
    k = len(r.transport.sent)
    held["on"] = True
    v.side = lambda: setattr(r, "tick_cost_ns", 12 * MS)
    r.tick()
    assert not moving(r, k)
    assert any(e["verdict"] in ("expired:drop", "zero_expired:cancel") for e in gates(seen))


# --- the transport's hook point ------------------------------------------------------------------------------------------

def test_the_real_transport_hands_the_hook_and_the_beside_name():
    from real_loop_transport import RealTtyTransport

    t = RealTtyTransport.__new__(RealTtyTransport)
    t.motion_purpose = "autonomy"
    v = Verify()
    t.send_verify = lambda f: (v, "b_handoff.json") if f.kind == "DRIVE" else None
    t._motion_frame = lambda f: f.kind in ("ARM", "DRIVE")
    assert t._guard_args(SimpleNamespace(kind="DRIVE")) == ("autonomy", {"beside": "b_handoff.json"}, v)
    assert t._guard_args(SimpleNamespace(kind="ARM")) == ("autonomy", {})
    assert t._guard_args(SimpleNamespace(kind="DISARM")) is None
    t.send_verify = lambda f: (v, None)
    assert t._guard_args(SimpleNamespace(kind="DRIVE")) == ("autonomy", {}, v)


def test_without_a_hook_the_real_transport_is_as_before():
    from real_loop_transport import RealTtyTransport

    t = RealTtyTransport.__new__(RealTtyTransport)
    t.motion_purpose = "autonomy"
    t._motion_frame = lambda f: f.kind in ("ARM", "DRIVE")
    assert t.send_verify is None
    assert t._guard_args(SimpleNamespace(kind="DRIVE")) == ("autonomy", {})


def test_a_busy_record_lock_on_a_continuation_discards_the_half_frame():
    """Codex transport round 19 P2: a close holding the record's lock is only a wait for a first piece
    (``recovery_busy:keep``, test_real_loop_withdrawn_close); for a half-sent DRIVE the same ``busy`` refuses the
    continuation -- the half frame is discarded (link_stuck, the link reset) and the run stops, as before."""
    v = Verify()
    r, own, seen = rig_with(v, which=moving_frame)
    half_drive(r)
    k = len(r.transport.sent)
    own.answers = ["busy"]
    rec = r.tick()
    assert r.transport.resyncs == 1
    assert "continuation_refused:recovery_busy" in rec.notes, rec
    assert "link_stuck" in (rec.reason or ""), rec
    assert not any(kind == "DRIVE" and isinstance(m, Drive) and m.left_wheel_rad_s
                   for _, kind, _, m in r.transport.sent[k:])
    assert any(kind == "DISARM" for _, kind, _, _ in r.transport.sent[k:])
