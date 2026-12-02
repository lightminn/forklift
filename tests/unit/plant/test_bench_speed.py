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


def test_no_motion_is_reported_and_the_wrong_way_ends_the_run():
    # a held wheel: duty, no count -- reported, not ended (lead 2026-12-02: the bench keeps STOP, link, overcurrent,
    # driver protection and time; the board faults a lost count itself on this MT measuring run)
    c, _ = simulate(30.0, k=0.0, seconds=4.0)
    assert c.fault is None and sp.summary_of(c)["no_motion_s"] >= sp.NO_MOTION_S
    c = sp.SpeedController(30.0, 4096, watch_no_motion=True)
    for i in range(1, 300):
        c.sample(i * 10_000, 0)
        c.step(i * 0.01, 10.0)
    assert c.fault == "speed_no_motion"  # still there when asked for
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


def test_gains_past_their_bounds_are_refused_and_never_become_a_duty():
    """Codex bench15 r3 P2: a finite kp of 1e308 made the P term infinite and the clamp turned it into a duty."""
    for kw in ({"kp": 1e308}, {"ki": 1e308}, {"kp": sp.KP_MAX * 1.01}):
        try:
            sp.SpeedController(20.0, 4096, **kw)
        except ValueError:
            continue
        raise AssertionError(kw)
    c = sp.SpeedController(20.0, 4096)
    c.sample(0, 0)
    c.sample(100_000, 0)
    c.step(0.0, 5.0)
    c.kp = float("inf")  # past the checks: held and ended, never raised
    held = c._u
    d = c.step(0.01, 5.0)
    assert abs(d) <= held + 1e-12 and c.fault == "speed_not_finite"


def test_the_settle_check_does_not_bridge_steps_without_a_speed():
    """Codex bench15 r3 P3: a stretch broken by steps with no valid speed is not a settled stretch."""
    log = []
    for i in range(100):
        t = i * 0.01
        log.append((t, None if 20 <= i < 26 else 10.0, 0.05))
    s = sp.speed_summary(log, 10.0)
    assert s["settled"] and s["settle_s"] >= 0.26 - 1e-9
    broken = [(t, None if i % 20 == 10 else 10.0, d) for i, (t, _r, d) in enumerate(log)]
    assert not sp.speed_summary(broken, 10.0)["settled"]


def test_the_cap_on_the_wire_never_rounds_up():
    assert sp.cap_e4(0.2) == 2000 and sp.cap_e4(0.19999) == 1999 and sp.cap_e4(sp.CAP_MIN) == 1


def test_a_low_cap_wrong_sign_still_ends():
    """Codex bench15 r4 P2: target 100 rev/s, cap 0.09, the count told the wrong way -- about -18 rev/s held at the cap
    stayed under the old 20 %-of-target mark."""
    c = sp.SpeedController(100.0, 4096, cap=0.09, count_sign=1)
    rps, pos = 0.0, 0.0
    for i in range(1, 600):
        rps += (205.0 * c._u - rps) * 0.01 / 0.15
        pos -= rps * 0.01 * 4096
        c.sample(i * 10_000, int(pos))
        c.step(i * 0.01, 10.0)
        if c.fault:
            break
    assert c.fault == "speed_wrong_way"


def test_the_summary_is_linear_and_a_trailing_gap_is_not_settled():
    import time
    log = [(i * 0.01, 9.0, 0.05) for i in range(90_000)]  # never settled (target 10, band 0.5)
    t0 = time.monotonic()
    assert not sp.speed_summary(log, 10.0)["settled"]
    assert time.monotonic() - t0 < 2.0
    tail = [(i * 0.01, 10.0, 0.05) for i in range(80)] + [(0.8 + i * 0.01, None, 0.05) for i in range(40)]
    assert not sp.speed_summary(tail, 10.0)["settled"]  # the feedback lost before the end (r4 P3)
    for bad in (5e-324, 0.001):
        try:
            sp.SpeedController(bad, 4096)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_a_slow_run_turning_the_other_way_is_not_settled():
    """Target +0.1 rev/s inside a 0.5 rev/s band floor: -0.17 rev/s is within the band but the wrong way (Codex
    bench15 r5 P2)."""
    log = [(k * 0.01, -0.17, 0.001) for k in range(300)]
    s = sp.speed_summary(log, 0.1)
    assert not s["settled"] and s["settle_s"] is None
    s = sp.speed_summary([(k * 0.01, 0.12, 0.001) for k in range(300)], 0.1)
    assert s["settled"]


def test_at_the_board_current_limit_the_integral_stops_and_the_output_follows_the_board():
    """bench16 (lead 2026-12-02): a held wheel at the limit -- no windup, the output never above the applied duty."""
    c = sp.SpeedController(30.0, 4096, kp=0.002, ki=0.02, cap=1.0)
    t = 0.0
    for k in range(200):  # spinning up, too slow
        c.sample(int(t * 1e6), int(t * 10 * 4096), rx_s=t)
        c.step(t, 10.0)
        t += 0.02
    integ = c._integral
    c.limited, c.limit = True, 0.13
    for k in range(100):  # held: the speed falls to 2 rev/s
        c.sample(int(t * 1e6), int(t * 2 * 4096), rx_s=t)
        u = c.step(t, 10.0)
        t += 0.02
    assert c._integral <= integ + 1e-12
    assert abs(u) <= 0.13 + 1e-9
    c.limited, c.limit = False, None
    c.sample(int(t * 1e6), int(t * 2 * 4096), rx_s=t)
    c.step(t, 10.0)
    assert c._integral > 0.0


@pytest.mark.parametrize("target", [30.0, -30.0])
def test_the_board_limit_wins_over_the_loops_own_fall_slope(target):
    """bench16 (Codex bench16 r1 P2): the last command 0.195, the board's limit 0.13, 10 ms later -- the command
    follows the board down at once and the integral does not grow, either direction."""
    c = sp.SpeedController(target, 4096, kp=0.002, ki=0.02, cap=1.0)
    c._u, c._last_s, c._integral = 0.195, 0.0, 0.0
    c.sample(0, 0, rx_s=0.0)
    c.sample(100_000, int(2 * 4096 * 0.1 * c.dir), rx_s=0.1)  # 2 rev/s the target's way: too slow
    c.limited, c.limit = True, 0.13
    u = c.step(0.01, 10.0)
    assert abs(abs(u) - 0.13) < 1e-9 and (u > 0) == (target > 0)
    assert c._integral == 0.0


@pytest.mark.parametrize("target", [30.0, -30.0])
def test_the_board_limit_wins_on_the_end_ramp_without_feedback(target):
    """bench16 (Codex bench16 r2 P2): no feedback, the end ramp at 0.18, the board's limit 0.13: 0.13."""
    c = sp.SpeedController(target, 4096, kp=0.002, ki=0.02, cap=1.0)
    c._u, c._last_s = 0.195, 0.0
    c.limited, c.limit = True, 0.13
    remaining = sp.END_MARGIN_S + 0.18 / sp.SLEW
    u = c.step(0.01, remaining, feedback_ok=False)
    assert abs(abs(u) - 0.13) < 1e-9 and (u > 0) == (target > 0)
