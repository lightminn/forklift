"""Codex 4c impl round 1 (P1-11, P1-12): the loop's watches -- the start interval and the tick's own time as design
3 states them, the layer latency watchdog in every phase (the lift included), the safety watch on each STATE."""

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import Drive

from real_loop_rig import MS, ROOT, VEH, Rig


def run_until(r, cond, limit=4000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: {r.loop.records[-1]}")


def driving(**kw):
    r = Rig(frames=True, **kw)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0)
    return r


def test_three_start_intervals_over_30_ms_are_the_emergency():
    r = driving()
    r.step_ns = 40 * MS
    recs = [r.tick() for _ in range(3)]
    assert [x.branch for x in recs[:2]] != ["emergency", "emergency"]
    assert recs[2].reason == "loop_slow" and r.permit.state in (ra.DISARMING, ra.LATCHED)


def test_one_start_interval_over_60_ms_is_the_emergency():
    r = driving()
    r.step_ns = 70 * MS
    assert r.tick().reason == "loop_slow"


def test_a_tick_over_30_ms_before_its_first_write_waits_and_over_60_ms_is_the_emergency():
    r = driving()
    r.tick_cost_ns = 35 * MS
    rec = r.tick()
    assert (rec.branch, rec.reason) == ("wait", "tick_slow")
    r.tick_cost_ns = 65 * MS
    assert r.tick().reason == "tick_late" and r.permit.state in (ra.DISARMING, ra.LATCHED)


def test_the_layer_watchdog_holds_the_lift_and_its_end_is_the_emergency():
    r = Rig(frames=True, operator=[(1, "confirm")])
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "lift")
    target = r.core.ms.lift_command
    r.core.obstacle["layer"].watchdog = lambda t: "layer_overdue"
    recs = [r.tick() for _ in range(5)]
    assert all(x.reason == "layer:layer_overdue" and x.branch == "wait" for x in recs)
    assert r.core.ms.lift_command == target  # the ramp waits
    r.core.obstacle["layer"].watchdog = lambda t: "layer_latency_exceeded"
    assert r.tick().reason == "layer_latency_exceeded" and r.permit.state in (ra.DISARMING, ra.LATCHED)


def test_the_safety_watch_runs_on_each_state_and_its_trip_is_the_emergency():
    from forklift_core.safety.real_watch import SafetyWatch, load_watch_config

    watch = SafetyWatch(load_watch_config(ROOT / "config/real/safety_watch.yaml"), wheel_radius_m=VEH.wheel_radius_m)
    r = driving(watch=watch)
    r.mcu.stuck = 0  # the left wheel does not turn whatever is asked
    for _ in range(200):
        k = len(r.transport.sent)
        rec = r.tick()
        if rec.branch == "emergency":
            break
    assert rec.reason.startswith("watch:") and r.permit.state in (ra.DISARMING, ra.LATCHED)
    assert not [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive) and m.left_wheel_rad_s]


def test_a_slow_tick_that_ages_a_fresh_state_past_its_limit_at_the_write_waits_instead_of_latching():
    """HIL full transport (ws1 job 24833): a tick that took a finished plan ran 45 ms; the STATE fresh at its start was
    over the 50 ms age at the first byte, and the gate's freshness alarm latched a run the tick-slow rule (design 3:
    over 30 ms, a wait) meant to keep. Fresh at the decision and aged only by the tick's own time: nothing is written,
    no latch; the next tick reads a new STATE and drives."""
    r = driving()
    r.tick_cost_ns = 47 * MS  # under LATE_TICK_S (60 ms); 47 + the 5 ms read window is past the 50 ms STATE age
    k = len(r.transport.sent)
    rec = r.tick()
    assert rec.branch == "wait" and r.permit.state == ra.DRIVING, (rec.branch, rec.reason)
    assert not [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive)]
    r.tick_cost_ns = 0
    rec = r.tick()
    assert rec.branch != "emergency" and r.permit.state == ra.DRIVING
    assert [m for _, _, _, m in r.transport.sent[k:] if isinstance(m, Drive) and m.left_wheel_rad_s]


def test_a_hold_frame_aged_the_same_way_is_dropped_without_a_latch():
    r = Rig(frames=True)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and rec.branch == "wait")
    r.tick_cost_ns = 47 * MS
    rec = r.tick()
    assert rec.branch != "emergency" and r.permit.state == ra.DRIVING, (rec.branch, rec.reason)


def test_a_link_that_stops_sending_states_still_latches():
    """The aged-STATE wait above never covers a link gone quiet: no STATE at a tick's start is the link's own stale
    latch within a few ticks, nothing written meanwhile."""
    r = driving()
    r.transport.silent = True  # no STATE from here on
    for _ in range(10):
        r.tick()
        if r.permit.state in (ra.DISARMING, ra.LATCHED):
            break
    assert r.permit.state in (ra.DISARMING, ra.LATCHED) and "stale" in str(r.loop._cause[1])  # noqa: SLF001
