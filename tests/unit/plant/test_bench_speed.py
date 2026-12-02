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
    for kw in ({"target_rps": 0.0}, {"cap": 0.3}, {"cap": 0.0}, {"count_sign": 2}, {"kp": -1.0}):
        with pytest.raises(ValueError):
            sp.SpeedController(**{"target_rps": 10.0, "cpr": 4096, **kw})
