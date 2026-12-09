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


def test_out_of_range_with_the_permit_off_latches_nothing():
    """Before a submit the readiness refuses it (``not_ready:link:clock_rate``); there is no authorization to take."""
    r = Rig(frames=True)
    r.start()
    r.loop._rate_out_edge = True  # noqa: SLF001
    r.tick()
    assert r.permit.state == ra.OFF and r.loop._rate_out_edge is False  # noqa: SLF001 -- consumed
