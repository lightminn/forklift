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


def test_three_start_intervals_over_30_ms_stand_the_truck():
    r = driving()
    r.step_ns = 40 * MS
    recs = [r.tick() for _ in range(3)]
    assert [x.branch for x in recs[:2]] != ["emergency", "emergency"]
    assert (recs[2].branch, recs[2].reason) == ("wait", "wait:loop_slow") and r.permit.state == ra.DRIVING


def test_one_start_interval_over_60_ms_stands_the_truck():
    r = driving()
    r.step_ns = 70 * MS
    rec = r.tick()
    assert (rec.branch, rec.reason) == ("wait", "wait:loop_slow") and r.permit.state == ra.DRIVING


def test_a_tick_over_30_ms_before_its_first_write_waits_and_over_60_ms_sends_the_zero():
    r = driving()
    r.tick_cost_ns = 35 * MS
    rec = r.tick()
    assert (rec.branch, rec.reason) == ("wait", "tick_slow")
    r.tick_cost_ns = 65 * MS
    n = len(r.transport.sent)
    rec = r.tick()
    assert (rec.branch, rec.reason) == ("wait", "tick_late") and r.permit.state == ra.DRIVING
    assert [m.left_wheel_rad_s for _, _, _, m in r.transport.sent[n:]] == [0.0]
    r.tick_cost_ns = 0
    rec = r.tick()  # and stands from the next one on
    assert rec.reason == "wait:loop_slow" and r.transport.sent[-1][3].left_wheel_rad_s == 0.0


def test_the_layer_watchdog_holds_the_lift_and_its_end_keeps_the_mission_for_a_person():
    """Until 2026-12-24 its end was the run's."""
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
    assert r.tick().reason == "layer_latency_exceeded" and r.permit.state == ra.REARMING and r.loop.kept_for_person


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


def test_a_slow_tick_while_a_moving_drive_may_still_act_sends_the_zero():
    """The zero takes the moving DRIVE's place on the MCU. Until 2026-12-24 this was the emergency (Codex transport round 33 P1-1)."""
    r = driving()
    assert r.port.older_nonzero_may_act(r.now)
    r.tick_cost_ns = 52 * MS  # under LATE_TICK_S (60 ms); 52 + the 5 ms read window is past the 50 ms STATE age
    n = len(r.transport.sent)
    rec = r.tick()
    assert (rec.branch, rec.reason) == ("wait", "tick_late") and [m.left_wheel_rad_s for _, _, _, m in r.transport.sent[n:]] == [0.0]
    r.tick_cost_ns = 0
    r.tick()
    assert r.transport.sent[-1][3].left_wheel_rad_s == 0.0 and r.permit.state == ra.DRIVING


def test_a_link_that_stops_sending_states_is_let_go():
    """The aged-STATE wait above never covers a link gone quiet: no STATE at a tick's start disarms within a few ticks,
    nothing written meanwhile; the mission stands for the new ARM (the user, 2026-12-24)."""
    r = driving()
    r.transport.silent = True  # no STATE from here on
    for _ in range(10):
        r.tick()
        if r.permit.state == ra.REARMING:
            break
    assert r.permit.state == ra.REARMING
    k = len(r.transport.sent)
    r.tick(5)
    assert r.permit.state == ra.REARMING and not [m for *_, m in r.transport.sent[k:] if getattr(m, "left_wheel_rad_s", 0.0)]
