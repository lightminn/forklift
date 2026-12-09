"""The MCU clock-rate guard in the autonomy loop (docs/plans/2026-12-10-rate-guard-autonomy-observe.md D3): a verdict
that turns out of range in a tick's receive latches the permit before ``permit.tick`` -- in STOP_PENDING too, where
the S10 stop's confirmation would otherwise close it as ``s10_stopped`` (Codex plan r1 P2-2, r2 P2-3: the transition
is injected at that very tick)."""

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import Disarm

from real_loop_rig import Rig
from test_real_loop_send import driving, run_until


def test_out_of_range_while_driving_latches_at_once():
    r = driving()
    k = len(r.transport.sent)
    r.loop._rate_out_edge = True  # noqa: SLF001 -- this tick's receive found the rate out of range
    r.tick()
    assert r.permit.state in (ra.LATCHED, ra.DISARMING) and r.permit.reason == "link:clock_rate"
    assert any(isinstance(m, Disarm) for _, _, _, m in r.transport.sent[k:])


def test_out_of_range_in_stop_pending_latches_before_the_stops_confirmation():
    r = Rig(frames=True, operator=[(1, "confirm")])
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.STOP_PENDING)
    r.loop._rate_out_edge = True  # noqa: SLF001 -- the receive that also carries the stop's confirmation
    r.tick()
    assert r.permit.reason == "link:clock_rate" and r.permit.state in (ra.LATCHED, ra.DISARMING)


def test_out_of_range_found_before_a_failed_receive_still_latches_first():
    """Codex impl r1 P2-3: the receive found the rate out of range (and took the stop's confirmation), then raised --
    the failed path also latches ``link:clock_rate`` before ``permit.tick``."""
    r = Rig(frames=True, operator=[(1, "confirm")])
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.STOP_PENDING)
    orig = r.transport.receive

    def receive_then_fail(*a, **kw):
        orig(*a, **kw)
        r.loop._rate_out_edge = True  # noqa: SLF001 -- set by _on_state within the receive
        raise RuntimeError("callback")

    r.transport.receive = receive_then_fail
    r.tick()
    assert r.permit.reason == "link:clock_rate" and r.permit.state in (ra.LATCHED, ra.DISARMING)


def test_out_of_range_with_the_permit_off_latches_nothing():
    """Before a submit there is no authorization to take; the readiness refuses a submit (``not_ready:link:clock_rate``)."""
    r = Rig(frames=True)
    r.start()
    r.loop._rate_out_edge = True  # noqa: SLF001
    r.tick()
    assert r.permit.state == ra.OFF and r.loop._rate_out_edge is False  # noqa: SLF001 -- consumed


class _Waiting:
    """A strict link's rate guard, its verdict pending until the test says so."""

    def __init__(self):
        self.pending = True

    def waiting(self):
        return self.pending

    def reason(self):
        return None

    def view(self):
        return {"verdict": "unverified" if self.pending else "verified"}


def test_a_submit_before_the_verdict_is_taken_and_arms_by_itself_once_verified():
    """D3 (lead 2026-12-10): the submit is accepted, its ARM waits for the verdict and goes without a second submit."""
    from forklift_core.live import real_loop as rl

    r = Rig(frames=True)
    r.start()
    r.loop.rate = _Waiting()
    r.submit()
    for _ in range(50):
        r.tick()
    assert r.permit.state == ra.OFF and r.loop.core.commands.status == "running"
    st = r.loop.real_status(r.now)["rate"]
    assert st["holding_arm_s"] is not None and st["hold_limit_s"] == rl.RATE_HOLD_S
    r.loop.rate.pending = False
    run_until(r, lambda rec: r.permit.state != ra.OFF, limit=200)
    assert r.permit.state in (ra.ARMING, ra.READY, ra.DRIVING)


def test_a_verdict_that_never_comes_ends_the_mission_with_its_reason(monkeypatch):
    from forklift_core.live import real_loop as rl

    monkeypatch.setattr(rl, "RATE_HOLD_S", 0.5)
    r = Rig(frames=True)
    r.start()
    r.loop.rate = _Waiting()
    r.submit()
    run_until(r, lambda rec: r.loop.core.commands.end_reason is not None, limit=500)
    assert r.permit.state == ra.OFF and r.loop.core.commands.status == "cancelled"
    assert r.loop.core.commands.end_reason == "clock_rate_unverified"
