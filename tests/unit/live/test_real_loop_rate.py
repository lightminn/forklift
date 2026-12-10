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

    strict = True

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


def _held(r, seconds):
    for _ in range(int(seconds * 50)):
        r.tick()


def test_the_hold_is_no_work_time_and_the_mission_drives_after_a_hold_past_its_tracking_limit():
    """Codex impl r2 P2-1: the approach's tracking clock started at the plan's adoption; the hold (and the ARM's
    exchange after it) is one work-clock wait, so a verdict after the tracking limit still drives."""
    r = Rig(frames=True)
    r.start()
    r.loop.rate = _Waiting()
    r.loop.core.tracking_limit = lambda t: 2.0
    r.submit()
    _held(r, 3.0)
    assert r.permit.state == ra.OFF and r.loop.core.commands.status == "running"
    r.loop.rate.pending = False
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0, limit=400)
    assert r.loop.core.commands.status == "running" and r.permit.state == ra.DRIVING


def test_the_host_lift_ramp_does_not_step_while_the_arm_is_held():
    """Codex impl r2 P2-2: a held ARM keeps the mission's lift command where it is (the firmware's own limit and the
    safety watches are not this ramp)."""
    r = Rig(frames=True)
    r.start()
    r.loop.rate = _Waiting()
    r.submit()
    _held(r, 0.2)
    r.loop.core.ms.lift_command = 0.04
    _held(r, 1.2)
    assert r.loop.core.ms.lift_command == 0.04


def test_a_brief_other_wait_does_not_restart_the_hold_deadline(monkeypatch):
    """Codex impl r2 P2-3: the deadline is bound to the mission from the hold's first tick."""
    from forklift_core.live import real_loop as rl

    monkeypatch.setattr(rl, "RATE_HOLD_S", 0.5)
    r = Rig(frames=True)
    r.start()
    r.loop.rate = _Waiting()
    r.submit()
    ready = r.loop._ready  # noqa: SLF001
    n = {"k": 0}

    def flicker(now_ns, stage, *a, **kw):
        if stage == "drive":
            n["k"] += 1
            if n["k"] % 5 == 0:
                return "wait:snapshot_installing"
        return ready(now_ns, stage, *a, **kw)

    r.loop._ready = flicker  # noqa: SLF001
    run_until(r, lambda rec: r.loop.core.commands.end_reason is not None, limit=60)
    assert r.loop.core.commands.end_reason == "clock_rate_unverified"


def test_a_verdict_on_the_first_tick_past_the_deadline_still_ends_the_mission(monkeypatch):
    from forklift_core.live import real_loop as rl

    monkeypatch.setattr(rl, "RATE_HOLD_S", 0.5)
    r = Rig(frames=True)
    r.start()
    r.loop.rate = _Waiting()
    r.submit()
    run_until(r, lambda rec: r.loop._rate_hold is not None, limit=200)  # noqa: SLF001
    mid, since, _ = r.loop._rate_hold  # noqa: SLF001
    r.loop._rate_hold = (mid, since - int(0.6e9), False)  # noqa: SLF001 -- the deadline has just passed
    r.loop.rate.pending = False  # and this tick's receive verified the rate
    r.tick()
    assert r.loop.core.commands.end_reason == "clock_rate_unverified" and r.permit.state == ra.OFF


class _Gate:
    """The console hub's hand-over gate as the loop reads it (plan 2026-12-10-console-hub 3)."""

    evidence = {"kind": "wheels_still"}

    def __init__(self):
        self.why = "handover:standing"

    @property
    def opened(self):
        return self.why is None

    def motion_hold(self, now_ns):
        return self.why

    def disarm_hold(self, now_ns):
        return None

    def on_state(self, rx_ns, st):
        pass

    def view(self, now_ns):
        return {"opened": self.why is None, "reason": self.why}


def test_a_hub_started_submit_holds_its_arm_until_the_handover_stand_then_arms_by_itself():
    r = Rig(frames=True)
    r.start()
    r.loop.handover = _Gate()  # the permit's session already started: only the ARM's hold is under test
    r.submit()
    for _ in range(50):
        r.tick()
    assert r.permit.state == ra.OFF and r.loop.core.commands.status == "running"
    assert r.loop.real_status(r.now)["handover"]["reason"] == "handover:standing"
    r.loop.handover.why = None
    run_until(r, lambda rec: r.permit.state != ra.OFF, limit=200)
    assert r.permit.state in (ra.ARMING, ra.READY, ra.DRIVING)


def test_a_handover_stand_that_never_comes_ends_the_mission_with_its_own_reason(monkeypatch):
    from forklift_core.live import real_loop as rl

    monkeypatch.setattr(rl, "RATE_HOLD_S", 0.5)
    r = Rig(frames=True)
    r.start()
    r.loop.handover = _Gate()
    r.submit()
    run_until(r, lambda rec: r.loop.core.commands.end_reason is not None, limit=500)
    assert r.permit.state == ra.OFF and r.loop.core.commands.end_reason == "handover_unconfirmed"


def test_a_queued_disarm_waits_at_the_send_gate_while_the_board_brakes_before_the_handover_opened():
    """Codex PR-1a r2 P1-2: a DISARM queued before the board's STOPPING arrived is judged again at its write."""
    r = Rig(frames=True)
    r.start()
    g = _Gate()
    held = {"why": "handover:board_stopping"}
    g.disarm_hold = lambda now_ns: held["why"]
    r.loop.handover = g
    r.permit.host.request_disarm(r.now)  # queued as if just before the STOPPING came in
    k = len(r.transport.sent)
    for _ in range(5):
        r.tick()
    assert not any(isinstance(m, Disarm) for _, _, _, m in r.transport.sent[k:])
    held["why"] = None
    for _ in range(5):
        r.tick()
    assert any(isinstance(m, Disarm) for _, _, _, m in r.transport.sent[k:])
