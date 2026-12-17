"""The wait while the obstacle snapshot is made again for a new SLAM correction (mock day 29627, 2026-12-17): its zero
frame still goes out, but a wait of a tick or two never stands the truck, so the next DRIVE goes on from the speed the
truck still has. With the corrections taken all the way in (#978), one every 0.1-0.3 s, starting over from zero each
time halved the speed and the approach ran out of time."""

import pytest
from real_loop_rig import MS
from test_real_loop_6a_gate import driving, installing
from test_teleop_bridge_cycle import VEH

from forklift_core.live import real_loop as rl

WHEEL_TAU_US = 30_000  # the motor model's wheels follow a new command with about this lag (mock day 29627)


def lagging(mcu):
    """The stand-in's wheels follow a command at once; a truck's still roll for a tick or two after a zero one."""
    plain, now = mcu.advance, [0.0, 0.0]

    def advance(dt_us):
        asked = mcu.cmd
        for i in (0, 1):
            now[i] += (asked[i] - now[i]) * min(1.0, dt_us / WHEEL_TAU_US)
        mcu.cmd = tuple(now)
        plain(dt_us)
        if mcu.cmd == tuple(now):
            mcu.cmd = asked

    mcu.advance = advance


def rolling(**kw):
    """Driving, the commanded speed no longer rising."""
    r = driving(**kw)
    lagging(r.mcu)
    r.tick(60)
    v = r.loop.book.confirmed.speed_mps
    assert v > 0.04, v
    return r, v


def wait(r, ticks=1):
    """``ticks`` ticks of the snapshot wait; afterwards the snapshot is there."""
    plain = installing(r)
    for _ in range(ticks):
        rec = r.tick()
        assert rec.branch == "wait" and rec.reason == rl.SNAPSHOT_WAIT, rec
    r.loop.evidence = plain


def next_drive(r):
    """The next tick's DRIVE as written, its ground speed from the wheels', and the tick's measured speed."""
    k = len(r.transport.sent)
    rec = r.tick()
    assert rec.branch == "auto", rec
    drive = [m for _, kind, _, m in r.transport.sent[k:] if kind == "DRIVE"][-1]
    left, right = VEH.wheel_radius_m
    return (drive.left_wheel_rad_s * left + drive.right_wheel_rad_s * right) / 2, r.loop.speed.signed_mps


STEP = 0.0061  # one tick of the slew's own acceleration


@pytest.mark.parametrize("ticks", [1, 2])
def test_a_short_snapshot_wait_goes_on_from_the_speed_the_truck_still_has(ticks):
    r, v = rolling()
    wait(r, ticks)
    got, measured = next_drive(r)
    assert measured > 0.2 * v
    assert measured < got <= min(measured, v) + STEP, (got, measured, v)


def test_the_speed_settles_again_after_the_wait():
    r, v = rolling()
    wait(r)
    r.tick(12)
    assert next_drive(r)[0] == pytest.approx(v, abs=1e-3)


def test_a_longer_wait_starts_from_zero():
    r, _ = rolling()
    wait(r, 5)
    assert next_drive(r)[0] <= STEP


@pytest.mark.parametrize("where", ["before", "after"])
def test_another_cause_in_the_same_wait_starts_from_zero(where):
    r, _ = rolling()
    plain = r.loop._wait_reason_now  # noqa: SLF001

    def unknown():
        r.loop._wait_reason_now = lambda *a: "hold:unknown"  # noqa: SLF001 -- the permission's own zero
        assert r.tick().branch == "wait"
        r.loop._wait_reason_now = plain  # noqa: SLF001

    if where == "before":
        unknown()
    wait(r)
    if where == "after":
        unknown()
    assert next_drive(r)[0] <= STEP


def test_a_hold_beside_the_snapshot_wait_starts_from_zero():
    """The readiness' wait is told first: the permission's own hold under it counts too (Codex r1 P2)."""
    r, _ = rolling()
    plain = r.loop._wait_reason_now  # noqa: SLF001

    def both(*a):
        r.loop.core.state["motion_hold"] = "unknown"
        return plain(*a)

    r.loop._wait_reason_now = both  # noqa: SLF001
    wait(r)
    r.loop._wait_reason_now = plain  # noqa: SLF001
    assert next_drive(r)[0] <= STEP


def test_a_stop_asked_after_the_wait_stays_the_zero():
    """No permission is asked for a standing request: nothing of the rolling speed goes out (Codex r1 P1)."""
    r, _ = rolling()
    wait(r, 2)  # slow enough that a standing request asks no permission
    plain, asked = r.loop.core.command, []
    permission = r.loop.core.permission
    r.loop.core.permission = lambda *a, **k: asked.append(a) or permission(*a, **k)

    def stop(*a, **k):
        out = plain(*a, **k)
        out.requested_speed = 0.0
        return out

    r.loop.core.command = stop
    got, measured = next_drive(r)
    assert got == 0.0 and 0.0 < measured <= 0.05 and not asked, (got, measured, asked)


def test_without_a_state_this_tick_it_starts_from_zero():
    """The last reading is an older, faster one (Codex r1 P2)."""
    r, _ = rolling()
    wait(r, 2)  # the first wait's zero confirmed, the second's STATE missing
    r.transport.silent = True
    got, measured = next_drive(r)
    assert measured > 2 * STEP and got <= STEP, (got, measured)


def test_a_late_first_byte_behind_the_snapshot_wait_starts_from_zero():
    """The snapshot comes up at the first byte, which is late too: only the first is told (Codex r2 P2)."""
    r, _ = rolling()
    transmit, ready = r.loop._transmit, r.loop._ready  # noqa: SLF001

    def late(now_ns):
        r.loop._transmit = transmit  # noqa: SLF001
        cost, r.tick_cost_ns = r.tick_cost_ns, r.tick_cost_ns + 27 * MS
        r.loop._ready = lambda ns, stage, **k: ready(ns, stage, **k) or rl.SNAPSHOT_WAIT  # noqa: SLF001
        try:
            return transmit(now_ns)
        finally:
            r.loop._ready, r.tick_cost_ns = ready, cost  # noqa: SLF001

    r.loop._transmit = late  # noqa: SLF001
    rec = r.tick()
    assert rec.branch == "wait" and rec.reason == rl.SNAPSHOT_WAIT, rec
    wait(r)  # its zero confirmed
    assert next_drive(r)[0] <= STEP


def test_another_cause_at_the_holds_own_first_byte_starts_from_zero():
    """The tick waited for the snapshot alone and its hold was made; at that frame's write the layer is overdue too
    (Codex r3 P2)."""
    r, _ = rolling()
    plain = installing(r)
    transmit, ready = r.loop._transmit, r.loop._ready  # noqa: SLF001

    def overdue(now_ns):
        r.loop._ready = lambda *a, **k: "wait:layer_overdue"  # noqa: SLF001
        try:
            return transmit(now_ns)
        finally:
            r.loop._ready = ready  # noqa: SLF001

    r.loop._transmit = overdue  # noqa: SLF001
    assert r.tick().reason == rl.SNAPSHOT_WAIT
    r.loop._transmit, r.loop.evidence = transmit, plain  # noqa: SLF001
    assert next_drive(r)[0] <= STEP
