"""The host-side speed hold (2026-12-02): PI on the MT count's slope, the duty's slope at 0.5/s, ramp-down at the end."""

import pytest

from forklift_core.plant import bench_speed as sp


def simulate(target, seconds=6.0, k=300.0, tau=0.15, count_sign=1, kp=sp.KP_DEFAULT, ki=sp.KI_DEFAULT,
             cap=sp.CAP_DEFAULT, pause=None):
    """A first-order motor (rev/s = k x duty, time constant tau) counted at 4096 per turn; STATEs every 10 ms, the duty
    sent every 10 ms (``pause``: (start_s, length_s) with no host step, the board keeps the last duty)."""
    c = sp.SpeedController(target, 4096, kp=kp, ki=ki, cap=cap, count_sign=count_sign)
    rps, pos, duty, t = 0.0, 0.0, 0.0, 0.0
    dt = 0.001
    duties = []
    while t < seconds:
        rps += (k * duty - rps) * dt / tau
        pos += rps * dt * 4096 * count_sign
        t += dt
        if round(t * 1000) % 10 == 0:
            c.sample(int(t * 1e6), int(pos))
            if pause is None or not (pause[0] <= t < pause[0] + pause[1]):
                duty = c.step(t, seconds - t)
                duties.append((t, duty))
    return c, duties


def test_it_reaches_the_target_and_reports_it():
    c, duties = simulate(30.0)
    s = sp.summary_of(c)
    assert s["settled"] and s["settle_s"] < 3.0 and abs(s["error_rps"]) < 0.5 and s["std_rps"] < 1.0
    # the slope is never exceeded, the duty never past the cap nor on the other side, and it ends at 0
    for (t0, d0), (t1, d1) in zip(duties, duties[1:]):
        assert abs(d1 - d0) <= sp.SLEW * (t1 - t0) + 1e-9
    assert all(0.0 <= d <= sp.CAP_DEFAULT for _, d in duties) and abs(duties[-1][1]) < 0.01


def test_reverse_direction_and_count_sign():
    c, duties = simulate(-20.0, count_sign=-1)
    s = sp.summary_of(c)
    assert s["settled"] and abs(s["error_rps"]) < 0.5 and all(d <= 0.0 for _, d in duties)


def test_an_unreachable_target_saturates_at_the_cap_without_windup():
    c, duties = simulate(100.0, seconds=4.0)  # k 300 x cap 0.2 = 60 rev/s at most
    assert max(d for _, d in duties) <= sp.CAP_DEFAULT + 1e-9
    assert c._integral <= sp.CAP_DEFAULT / sp.KI_DEFAULT + 1e-9
    s = sp.summary_of(c)
    assert not s["settled"] and s["error_rps"] < -30


def test_a_host_pause_keeps_the_count_and_the_loop():
    c, _ = simulate(30.0, pause=(2.5, 0.07))  # the 67 ms stop of 2026-11-30
    s = sp.summary_of(c)
    assert c.ramp_from_s is not None and c.ramp_from_s > 5.0
    assert s["settled"] and abs(s["error_rps"]) < 0.5


def test_bad_settings_are_refused():
    for kw in ({"target_rps": 0.0}, {"cap": 1.5}, {"cap": 0.0}, {"count_sign": 2}, {"kp": -1.0}):
        with pytest.raises(ValueError):
            sp.SpeedController(**{"target_rps": 10.0, "cpr": 4096, **kw})


def test_a_host_pause_never_turns_into_a_step_past_the_slope():
    """Codex r1 P1: 67 ms without a step, then one step moves the duty by at most STEP_DT_MAX of slope."""
    c = sp.SpeedController(30.0, 4096)
    c.sample(0, 0)
    c.sample(100_000, 0)  # a speed of 0: the loop wants more
    c.step(0.0, 10.0)
    d = c.step(0.067, 10.0)
    assert abs(d) <= sp.SLEW * sp.STEP_DT_MAX + 1e-12


def test_integral_only_gain_still_reaches_the_target():
    """Codex r1 P2: kp 0, ki 1 -- the integral is clamped, never thrown away when it would pass the cap."""
    c, _ = simulate(30.0, kp=0.0, ki=0.01, seconds=8.0)
    s = sp.summary_of(c)
    assert s["mean_rps"] is not None and abs(s["error_rps"]) < 2.0


def test_a_run_too_short_for_a_steady_part_still_summarises():
    c, _ = simulate(100.0, seconds=0.2)
    s = sp.summary_of(c)
    assert s is None or s["settled"] is False  # never an exception


def test_lost_feedback_holds_the_duty_and_never_integrates():
    c = sp.SpeedController(30.0, 4096)
    for i in range(20):
        c.sample(i * 10_000, i * 100)
        c.step(i * 0.01, 10.0)
    held = c._u
    integral = c._integral
    for i in range(20, 40):
        d = c.step(i * 0.01, 10.0, feedback_ok=False)
        assert abs(d) <= held + 1e-12
    assert c._integral == integral and c.stale(1.0)


def test_no_motion_and_the_wrong_way_end_the_run():
    c, _ = simulate(30.0, k=0.0, seconds=4.0)  # a stalled wheel: duty, no count
    assert c.fault == "speed_no_motion"
    # the plant counts the other way from what the controller was told (a wrong count sign): it ends, never runs on
    c = sp.SpeedController(30.0, 4096, count_sign=1)
    rps, pos = 0.0, 0.0
    for i in range(1, 400):
        rps += (300.0 * c._u - rps) * 0.01 / 0.15
        pos -= rps * 0.01 * 4096  # counts down for a positive duty
        c.sample(i * 10_000, int(pos))
        c.step(i * 0.01, 10.0)
        if c.fault:
            break
    assert c.fault == "speed_wrong_way"
    c, _ = simulate(-20.0, count_sign=-1)  # told right: no fault
    assert c.fault is None


def test_repeated_host_delays_still_ramp_down_before_the_end():
    """Codex r2 P1: steps every 67 ms near the end -- the decrease follows the time that passed."""
    c, duties = simulate(60.0, seconds=2.0)
    c2 = sp.SpeedController(60.0, 4096)
    c2._u = 0.2
    t = 0.0
    last = None
    while t < 2.0:
        last = c2.step(t, 2.0 - t)
        t += 0.067
    assert abs(last) == 0.0  # at 0 before the end zero
    del c, duties


def test_the_integral_never_holds_more_than_the_step_allows():
    """Codex r2 P2: kp 0, ki 1, a 30 rev/s error at 10 ms -- the integral is back-calculated to the allowed output."""
    c = sp.SpeedController(30.0, 4096, kp=0.0, ki=1.0)
    c.sample(0, 0, 0.0)
    c.sample(100_000, 0, 0.1)
    c.step(0.0, 10.0)
    d = c.step(0.01, 10.0)
    assert abs(d) <= sp.SLEW * 0.01 + 1e-12 and c.ki * c._integral <= abs(d) + 1e-12


def test_a_target_past_the_sensor_is_refused():
    import pytest as _pt
    with _pt.raises(ValueError):
        sp.SpeedController(1e308, 4096, kp=0.0, ki=0.0)


def test_the_count_wraps_at_32_bits():
    c = sp.SpeedController(30.0, 4096)
    start = 2**31 - 6000
    for i in range(11):
        raw = start + i * 1229  # 30 rev/s at 10 ms, crossing +2^31
        c.sample(i * 10_000, ((raw + 2**31) % 2**32) - 2**31)
    assert abs(c.rps - 30.0) < 0.1
