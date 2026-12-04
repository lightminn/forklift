"""P4b-1b (docs/design/2026-12-04-p4b-executor-wiring.md §1-3): the durable recovery record's send guard inside the
loop's send gate -- opened around the send boundary when the transport carries a claim, its result ranked against the
gate's own judgement (ⓐ the gate's alarm, ⓑ not_owner, ⓒ the gate's keep, ⓓ the gate's cancel/drop/wait, ⓔ the guard's
other results), and inert without a claim."""

import contextlib
from types import SimpleNamespace

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_loop import recovery_verdict
from forklift_core.mcu_link.messages import Drive

from real_loop_rig import Rig


class FakeOwnership:
    """A claim whose guard answers from a script (the last answer repeats)."""

    def __init__(self, *answers):
        self.answers, self.calls = list(answers) or ["ok"], []

    @contextlib.contextmanager
    def send_guard(self, actor, **kw):
        reason = self.answers.pop(0) if len(self.answers) > 1 else self.answers[0]
        self.calls.append((actor, reason))
        yield SimpleNamespace(reason=reason, ok=reason == "ok")


def run_until(r, cond, limit=4000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: {r.loop.records[-1]}")


def claimed(*answers):
    r = Rig(frames=True)
    own = FakeOwnership(*answers)
    r.transport.ownership = own
    r.transport._guard_args = lambda f: ("autonomy", {}) if f.kind in ("ARM", "DRIVE") else None
    seen = []
    r.loop.events = seen.append
    return r, own, seen


def driving(r):
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0)


def moving(r, k=0):
    return [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive) and m.left_wheel_rad_s]


# --- the ranking of the guard's result (ⓔ), a pure function ----------------------------------------------------------

@pytest.mark.parametrize("reason, kind, booked, speed, continuing, expected", [
    ("ok", "DRIVE", "drive", 0.1, False, None),
    ("not_owner", "DRIVE", "drive", 0.1, False, ("send:recovery_owner_lost", "alarm")),
    ("not_owner", "DRIVE", "drive", 0.1, True, ("send:recovery_owner_lost", "alarm")),
    ("busy", "DRIVE", "drive", 0.1, False, ("recovery_busy", "keep")),
    ("busy", "ARM", None, None, False, ("recovery_busy", "keep")),
    ("busy", "DRIVE", "stop", 0.0, False, ("recovery_busy", "keep")),
    ("busy", "DRIVE", "drive", 0.1, True, ("recovery_busy", "wait")),  # a continuation: link_stuck by the gate's rule
    ("recovery_open", "DRIVE", "drive", 0.1, True, ("recovery_open", "wait")),
    ("recovery_open", "DRIVE", "stop", 0.0, False, ("recovery_refused", "drop")),
    ("recovery_open", "DRIVE", "hold", 0.0, False, ("send:recovery_refused", "alarm")),
    ("recovery_open", "DRIVE", "drive", 0.0, False, ("send:recovery_refused", "alarm")),
    ("recovery_open", "DRIVE", "drive", 0.1, False, ("wait:recovery_record", "wait")),
    ("recovery_open", "ARM", None, None, False, ("arm_wait:wait:recovery_record", "alarm")),
    ("recovery_open", "DRIVE", None, None, False, ("arm_wait:wait:recovery_record", "alarm")),  # the host's zero
])
def test_the_guard_result_ranked_by_frame(reason, kind, booked, speed, continuing, expected):
    assert recovery_verdict(reason, kind=kind, booked_kind=booked, booked_speed=speed,
                            continuing=continuing) == expected


# --- on the loop ---------------------------------------------------------------------------------------------------

def test_without_a_claim_the_gate_is_as_before():
    r = Rig(frames=True)
    driving(r)
    assert moving(r)


def test_a_claim_whose_guard_passes_drives_and_is_asked_per_motion_frame():
    r, own, _seen = claimed("ok")
    driving(r)
    assert moving(r)
    assert own.calls and {a for a, _ in own.calls} == {"autonomy"}


def test_a_lost_claim_is_the_emergency_branch():
    r, own, seen = claimed("ok")
    driving(r)
    k = len(r.transport.sent)
    own.answers = ["not_owner"]
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, limit=20)
    assert not moving(r, k)
    assert any(e.get("t") == "gate" and e["verdict"] == "send:recovery_owner_lost:alarm" for e in seen)


def test_a_busy_record_keeps_the_frame_without_a_latch():
    r, own, seen = claimed("ok")
    driving(r)
    own.answers = ["busy", "ok"]
    r.tick()
    assert any(e.get("t") == "gate" and e["verdict"] == "recovery_busy:keep" for e in seen)
    assert r.permit.state != ra.LATCHED


@pytest.mark.parametrize("judged, reason, expected", [
    (("stopped", "alarm"), "not_owner", ("stopped", "alarm")),  # ⓐ the gate's alarm first
    (("write_late", "keep"), "not_owner", ("send:recovery_owner_lost", "alarm")),  # ⓑ before a keep
    (("tick_slow", "wait"), "not_owner", ("send:recovery_owner_lost", "alarm")),  # ⓑ before a wait
    (("write_late", "keep"), "busy", ("write_late", "keep")),  # ⓒ a keep with the record busy stays a keep
    (("write_late", "keep"), "recovery_open", ("write_late", "keep")),
    (("expired", "drop"), "recovery_open", ("expired", "drop")),  # ⓓ
    (("tick_slow", "wait"), "busy", ("tick_slow", "wait")),
    ((None, None), "recovery_open", ("wait:recovery_record", "wait")),  # ⓔ
    ((None, None), "ok", (None, None)),
])
def test_the_gate_s_own_judgement_ranked_against_the_guard(judged, reason, expected):
    from forklift_core.live.real_loop import _ranked

    assert _ranked(judged, reason, kind="DRIVE", booked_kind="drive", booked_speed=0.1,
                   continuing=False) == expected


def test_a_disarm_is_never_guarded():
    r, own, _seen = claimed("not_owner")
    r.transport._guard_args = lambda f: None if f.kind == "DISARM" else ("autonomy", {})
    r.start()
    assert all(a == "autonomy" for a, _ in own.calls)
