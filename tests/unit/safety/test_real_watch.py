"""The real truck's safety watch (docs/design/2026-11-16-real-safety-watch.md): motor current, per-wheel target
against measurement, tilt -- judged while armed on fresh new STATEs, a reason past each hold."""

import math
from pathlib import Path

import pytest

from forklift_core.safety import real_watch as rw

REPO = Path(__file__).resolve().parents[3]
CFG = rw.load_watch_config(REPO / "config" / "real" / "safety_watch.yaml")
R = (0.05, 0.05)  # wheel radius (m) for the tests
W = rw.SafetyWatch(CFG, wheel_radius_m=R)


def mps(v, r=0.05):
    return v / r


def run(watch, seconds, *, dt=0.01, t0=0.0, **kw):
    """Steps of ``dt`` from ``t0`` for ``seconds``; the first reason seen and the time of the last step."""
    t, first = t0, None
    n = int(round(seconds / dt))
    for _ in range(n):
        t = round(t + dt, 9)
        res = watch.step(t, **kw)
        if res.trip and first is None:
            first = (res.trip, t)
    return first, t


def base(**over):
    kw = dict(armed=True, fresh=True, new_state=True, currents_a=(0.5, 0.5, 0.2, 0.0),
              wheel_targets_rad_s=(mps(0.1), mps(0.1)), wheel_rates_rad_s=(mps(0.1), mps(0.1)))
    kw.update(over)
    return kw


def test_config_values_carry_provenance_and_are_provisional():
    import yaml
    raw = yaml.safe_load((REPO / "config" / "real" / "safety_watch.yaml").read_text())
    for part in ("current", "wheel", "tilt"):
        assert raw[part]["provenance"]["measured"] is False and raw[part]["provenance"]["until"]
    # L, R 6.0 A (user 2026-12-22); the steering M not watched here (null: its 10 A firmware FAULT only); the lift H 8.0 (user 2026-12-21)
    assert CFG.current_limit_a == (6.0, 6.0, math.inf, 8.0) and CFG.current_hold_s == 0.5


def test_normal_driving_never_trips():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 3.0, **base())
    assert first is None


def test_a_current_held_over_the_limit_trips_after_the_hold_only():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 0.45, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert first is None
    first, _ = run(w, 0.1, t0=0.45, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert first is not None and first[0] == "watch_current"


def test_a_short_start_current_does_not_trip():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, t = run(w, 0.3, **base(currents_a=(7.0, 7.0, 0.2, 0.0)))  # start-up spike shorter than the hold
    first2, _ = run(w, 2.0, t0=t, **base())
    assert first is None and first2 is None


def test_any_channel_counts_including_the_lift_and_the_sign():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, t = run(w, 2.0, **base(currents_a=(0.5, 0.5, 0.2, -4.5)))  # the stall at duty 0.5 (2026-12-21)
    assert first is None
    first, _ = run(w, 0.6, t0=t, **base(currents_a=(0.5, 0.5, 0.2, -8.5)))
    assert first[0] == "watch_current"


def test_the_steering_held_at_its_end_never_trips_the_watch():
    """Lead 2026-12-08: the steering is driven into its mechanical ends on purpose; its stall there is the firmware's
    10 A OVERCURRENT_M to judge, not a teleop STOP. The other channels still count."""
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, t = run(w, 2.0, **base(currents_a=(0.5, 0.5, 9.5, 0.0)))
    assert first is None
    first, _ = run(w, 0.6, t0=t, **base(currents_a=(6.5, 0.5, 9.5, 0.0)))
    assert first[0] == "watch_current"


@pytest.mark.parametrize("limits,ok", [([3.8, 3.8, None, 3.8], True), ([3.8, 3.8, 0, 3.8], False),
                                       ([3.8, 3.8, -1, 3.8], False), ([3.8, None, None], False)])
def test_a_channel_limit_is_positive_or_null(tmp_path, limits, ok):
    import yaml
    raw = yaml.safe_load((REPO / "config" / "real" / "safety_watch.yaml").read_text())
    raw["current"]["limit_a"] = limits
    p = tmp_path / "w.yaml"
    p.write_text(yaml.safe_dump(raw))
    if ok:
        assert rw.load_watch_config(p).current_limit_a[2] == math.inf
    else:
        with pytest.raises(ValueError):
            rw.load_watch_config(p)


def test_one_wheel_stopped_while_steering_trips_the_wheel_watch():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    # turning: outer 0.18, inner 0.08 m/s asked; the inner wheel does not turn
    first, _ = run(w, 0.6, **base(wheel_targets_rad_s=(mps(0.08), mps(0.18)), wheel_rates_rad_s=(0.0, mps(0.18))))
    assert first[0] == "watch_wheel"


def test_turning_with_different_wheel_speeds_followed_is_fine():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 2.0, **base(wheel_targets_rad_s=(mps(0.08), mps(0.18)),
                                  wheel_rates_rad_s=(mps(0.07), mps(0.19))))
    assert first is None


def test_rolling_while_the_target_is_zero_trips():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 0.6, **base(wheel_targets_rad_s=(0.0, 0.0), wheel_rates_rad_s=(mps(0.08), mps(0.08))))
    assert first[0] == "watch_wheel"


def test_both_under_the_floor_are_not_judged():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 2.0, **base(wheel_targets_rad_s=(mps(0.02), 0.0), wheel_rates_rad_s=(0.0, mps(0.025))))
    assert first is None


def test_the_accel_lag_of_a_ramp_does_not_trip():
    """0 -> 0.2 m/s at 0.8 m/s^2 with the measurement one 20 ms cycle behind, then the reverse ramp."""
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    t, first = 0.0, None
    for k in range(200):
        t = round(t + 0.01, 9)
        tgt = min(0.2, 0.8 * t) if t < 1.0 else max(-0.2, 0.2 - 0.8 * (t - 1.0))
        meas = min(0.2, 0.8 * max(0.0, t - 0.02)) if t < 1.02 else max(-0.2, 0.2 - 0.8 * (t - 1.02))
        res = w.step(t, **base(wheel_targets_rad_s=(mps(tgt), mps(tgt)), wheel_rates_rad_s=(mps(meas), mps(meas))))
        first = first or res.trip
    assert first is None


def test_disarm_clears_the_holds():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    run(w, 0.4, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    w.step(0.41, **base(armed=False, currents_a=(6.5, 0.5, 0.2, 0.0)))
    first, _ = run(w, 0.4, t0=0.41, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert first is None  # the hold starts again after the arm


def test_not_armed_never_trips():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 2.0, **base(armed=False, currents_a=(9.0,) * 4))
    assert first is None


def test_a_stale_link_clears_and_a_repeated_state_does_not_accumulate():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    run(w, 0.4, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    w.step(0.41, **base(fresh=False, currents_a=(6.5, 0.5, 0.2, 0.0)))  # the link went stale: cleared
    first, _ = run(w, 0.4, t0=0.41, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert first is None
    w2 = rw.SafetyWatch(CFG, wheel_radius_m=R)
    w2.step(0.01, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    first, _ = run(w2, 1.0, t0=0.01, **base(new_state=False, currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert first is None  # no new STATE: nothing judged, no hold reached


def test_a_trip_is_counted_and_the_hold_restarts():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, t = run(w, 0.6, **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert first[0] == "watch_current" and w.counts == {"watch_current": 1}
    res = w.step(round(t + 0.01, 9), **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert res.trip is None  # not every cycle after the trip
    run(w, 0.6, t0=round(t + 0.01, 9), **base(currents_a=(6.5, 0.5, 0.2, 0.0)))
    assert w.counts["watch_current"] == 2


def test_the_record_values_name_the_worst_channel_and_wheel():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    res = w.step(0.01, **base(currents_a=(1.0, 2.0, 0.2, 0.0), wheel_targets_rad_s=(mps(0.1), mps(0.1)),
                              wheel_rates_rad_s=(mps(0.1), mps(0.07))))
    assert res.values["current_max_a"] == pytest.approx(2.0) and res.values["current_channel"] == 1
    assert res.values["wheel_error_mps"] == pytest.approx(0.03) and res.values["wheel"] == 1


def test_missing_inputs_are_not_judged():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 1.0, **base(currents_a=None, wheel_rates_rad_s=None))
    assert first is None


# --- tilt (an IMU owner hands samples; the teleop bridge does not) -----------------------------------------------

G = 9.81


def acc(deg):
    a = math.radians(deg)
    return (0.0, G * math.cos(a), G * math.sin(a))  # SDK axes: y down; a pitch shows on z


def test_without_samples_tilt_is_not_judged():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, _ = run(w, 2.0, **base())
    assert first is None


def test_a_tilt_over_the_limit_from_the_arm_baseline_trips():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    first, t = run(w, 0.2, **base(accel=acc(2.0), accel_t_s=None, imu_expected=True), )
    assert first is None  # baseline at the arm: a 2 deg mount tilt is zero
    t0 = t
    first = None
    for k in range(40):
        tt = round(t0 + 0.01 * (k + 1), 9)
        res = w.step(tt, **base(accel=acc(11.0), accel_t_s=tt, imu_expected=True))
        first = first or res.trip
    assert first == "watch_tilt"


def test_a_short_tilt_does_not_trip_and_a_stale_imu_does():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    for k in range(10):
        t = round(0.01 * (k + 1), 9)
        assert w.step(t, **base(accel=acc(0.0), accel_t_s=t, imu_expected=True)).trip is None
    for k in range(20):  # 0.2 s over the limit, shorter than the 0.3 s hold
        t = round(0.1 + 0.01 * (k + 1), 9)
        assert w.step(t, **base(accel=acc(12.0), accel_t_s=t, imu_expected=True)).trip is None
    last = 0.3
    first = None
    for k in range(70):  # samples stop arriving
        t = round(last + 0.01 * (k + 1), 9)
        res = w.step(t, **base(accel=None, accel_t_s=last, imu_expected=True))
        first = first or res.trip
    assert first == "watch_imu_stale"


def test_a_gap_between_states_restarts_the_hold():
    """High current, then no STATE for 0.6 s, then one more: the gap is not counted as held (Codex P2)."""
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    hot = base(currents_a=(6.5, 0.5, 0.2, 0.0))
    first, t = run(w, 0.1, **hot)
    first2, t = run(w, 0.6, t0=t, **{**hot, "new_state": False})
    res = w.step(round(t + 0.01, 9), **hot)
    assert first is None and first2 is None and res.trip is None
    first3, _ = run(w, 0.6, t0=round(t + 0.01, 9), **hot)
    assert first3[0] == "watch_current"  # held again on consecutive STATEs


def test_a_skipped_check_is_not_judged_and_does_not_hide_the_other():
    """Real safety wiring design 5 (5c-1 r1 P2-6): with watch_current skipped (bypassed), a wheel fault on the same
    STATEs still trips -- the current check does not take the trip or clear the wheel's hold."""
    from forklift_core.safety.real_watch import SafetyWatch

    cfg = CFG
    w = SafetyWatch(cfg, wheel_radius_m=(0.05, 0.05))
    trips = []
    for k in range(40):
        t = k * 0.02
        res = w.step(t, armed=True, fresh=True, new_state=True, currents_a=(9.0, 9.0, 0.0, 0.0),
                     wheel_targets_rad_s=(10.0, 10.0), wheel_rates_rad_s=(0.0, 0.0), skip={"watch_current"})
        trips.append(res.trip)
    assert "watch_wheel" in trips and "watch_current" not in trips
    w2 = SafetyWatch(cfg, wheel_radius_m=(0.05, 0.05))
    for k in range(40):
        res = w2.step(k * 0.02, armed=True, fresh=True, new_state=True, currents_a=(9.0, 9.0, 0.0, 0.0),
                      wheel_targets_rad_s=(10.0, 10.0), wheel_rates_rad_s=(0.0, 0.0),
                      skip={"watch_current", "watch_wheel"})
        assert res.trip is None


def test_a_warned_check_is_judged_and_counted_but_never_trips():
    """User 2026-12-05 (lead item 5): a check in ``warn`` is judged with its hold and counted like a trip, but comes
    back as ``warn`` -- the trip stays None -- and the current check on the same STATEs still trips."""
    from forklift_core.safety.real_watch import SafetyWatch

    w = SafetyWatch(CFG, wheel_radius_m=(0.05, 0.05))
    warns, trips = [], []
    for k in range(40):
        res = w.step(k * 0.02, armed=True, fresh=True, new_state=True, currents_a=(0.0, 0.0, 0.0, 0.0),
                     wheel_targets_rad_s=(10.0, 10.0), wheel_rates_rad_s=(0.0, 0.0), warn={"watch_wheel"})
        warns.append(res.warn)
        trips.append(res.trip)
    assert set(trips) == {None} and "watch_wheel" in warns and w.counts["watch_wheel"] >= 1
    # both holds reached on the same STATE: the current trips and the wheel warns, each counted once
    import dataclasses

    same = dataclasses.replace(CFG, wheel_hold_s=CFG.current_hold_s)  # equal holds here, whatever the site file says
    w2 = SafetyWatch(same, wheel_radius_m=(0.05, 0.05))
    got = []
    for k in range(40):
        res = w2.step(k * 0.02, armed=True, fresh=True, new_state=True, currents_a=(9.0, 9.0, 0.0, 0.0),
                      wheel_targets_rad_s=(10.0, 10.0), wheel_rates_rad_s=(0.0, 0.0), warn={"watch_wheel"})
        got.append((res.trip, res.warn))
        if res.trip is not None:
            break
    assert got[-1] == ("watch_current", "watch_wheel") and set(got[:-1]) == {(None, None)}
    assert w2.counts == {"watch_current": 1, "watch_wheel": 1}


@pytest.mark.parametrize("asked, wheels, goes_on", [
    ((0.183, 0.217), (0.132, 0.179), True),  # mock seed 71, loaded, 1.3 s after it set off on a curve
    ((0.194, 0.190), (0.150, 0.136), True),  # the truck, 2026-12-28 (run 231039), loaded: 0.67 s like this
    ((-0.186, -0.214), (-0.131, -0.166), True),
    ((0.2, 0.2), (0.2, 0.02), False),  # it stands
    ((0.2, 0.2), (0.2, -0.06), False),  # the other way
    ((-0.2, -0.2), (-0.272, -0.249), True),  # the truck, 2026-12-29 21:20, loaded, going back: 0.55 s over the tolerance
    ((0.1, 0.1), (0.1, 0.215), True),
    ((0.1, 0.1), (0.1, 0.23), False),  # past AHEAD_MPS
    ((0.2, 0.2), (0.13, 0.33), False),  # one told, the other past it
    ((0.0, 0.0), (0.0, 0.06), False),  # nothing asked
])
def test_a_wheel_a_little_off_its_asked_speed_ends_nothing_where_that_is_asked_for(asked, wheels, goes_on):
    """Scenario round of 2026-12-30: eight of 90 loaded runs ended with both wheels turning, 5 to 6 cm/s behind for half a second."""
    kw = base(wheel_targets_rad_s=tuple(map(mps, asked)), wheel_rates_rad_s=tuple(map(mps, wheels)))
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    assert run(w, 1.0, **kw)[0] is not None  # as the teleop judges it
    w, told = rw.SafetyWatch(CFG, wheel_radius_m=R), []
    for k in range(200):
        res = w.step(k * 0.01, off_goes_on=True, **kw)
        told += [res]
    trips, warns = {x.trip for x in told} - {None}, {x.warn for x in told} - {None}
    assert trips == (set() if goes_on else {"watch_wheel"})
    assert "wheel_off" in warns if goes_on else True
    if goes_on:
        off = next(x.values["off_mps"] for x in told if x.warn)
        assert abs(off) > 0.05 and (off < 0) == (abs(wheels[0]) + abs(wheels[1]) < abs(asked[0]) + abs(asked[1]))


def test_a_wheel_that_was_behind_and_then_stands_is_judged_from_there():
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    slow = base(wheel_targets_rad_s=(mps(0.2), mps(0.2)), wheel_rates_rad_s=(mps(0.2), mps(0.12)))
    stood = {**slow, "wheel_rates_rad_s": (mps(0.2), 0.0)}
    assert run(w, 2.0, off_goes_on=True, **slow)[0] is None
    first, t = run(w, 1.0, t0=2.0, off_goes_on=True, **stood)
    assert first is not None and first[0] == "watch_wheel" and first[1] == pytest.approx(2.0 + CFG.wheel_hold_s, abs=0.03)


@pytest.mark.parametrize("past_s, ends", [(0.01, False), (0.3, False), (CFG.wheel_hold_s - 0.02, False), (CFG.wheel_hold_s + 0.02, True)])
def test_a_wheel_past_the_most_it_may_run_ahead_goes_on_when_it_is_back_in_time(past_s, ends):
    """The lead, 2026-12-30: back under ``AHEAD_MPS`` within the hold it goes on, past it for longer the run ends as before."""
    w = rw.SafetyWatch(CFG, wheel_radius_m=R)
    at = lambda v: base(wheel_targets_rad_s=(mps(0.2), mps(0.2)), wheel_rates_rad_s=(mps(0.2), mps(v)))  # noqa: E731
    assert run(w, 1.0, off_goes_on=True, **at(0.2 + rw.AHEAD_MPS - 0.01))[0] is None
    first, _ = run(w, past_s, t0=1.0, off_goes_on=True, **at(0.2 + rw.AHEAD_MPS + 0.02))
    assert (first is not None) == ends
    if not ends:
        assert run(w, 2.0, t0=1.0 + past_s, off_goes_on=True, **at(0.2 + rw.AHEAD_MPS - 0.01))[0] is None
