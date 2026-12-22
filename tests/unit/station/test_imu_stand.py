"""station/imu_stand.py: what the tilt watch takes from a 10 s stand -- on the first 13 s of today's two D435i records
(2026-12-22: the truck before its steering runs, and the camera on the desk) and on made-up rows."""

from __future__ import annotations

import math
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from forklift_core.safety.real_watch import ImuWatch, load_imu_config
from forklift_core.sensors.imu_source import load_imu_source_config
from forklift_core.station import imu_stand as st
from forklift_core.station.calibration import CalibrationRefused

REPO = Path(__file__).resolve().parents[3]
WATCH = load_imu_config(REPO / "config/real/safety_watch.yaml")
SOURCE = load_imu_source_config()
FIX = REPO / "tests/fixtures/imu_stand"
TRUCK, DESK = FIX / "truck_steer_loop3_first13s.npz", FIX / "desk_7a3_first13s.npz"
NOMINAL = st.nominal_rotation(0.10)


def rows(path):
    d = np.load(path)
    start = int(d["start_host_ns"])
    out = {}
    for name in ("accel", "gyro"):
        out[name] = [(start + int(h) * 1000, None, float(t), "hardware_clock", tuple(float(x) for x in v))
                     for h, t, v in zip(d[f"{name}_host_us"], d[f"{name}_ts_ms"], d[f"{name}_xyz"], strict=True)]
    return out["accel"], out["gyro"], start


def of(path, **kw):
    accel, gyro, start = rows(path)
    part = st.window(accel)
    gyro = [r for r in gyro if part[0][0] <= r[0] <= part[-1][0]]
    args = dict(head=accel[:64], open_ns=start, accel_hz=200.0, source_cfg=SOURCE, watch_cfg=WATCH,
                base_from_optical=NOMINAL, mount="nominal", speed_mps=0.15, base_m=0.53)
    args.update(kw)
    return st.stand(part, gyro, **args)


def test_the_trucks_stand_gives_its_level_reference_and_noise():
    r = of(TRUCK)
    assert r.level.norm_mean == pytest.approx(9.857, abs=0.01) and r.span_s >= 10.0
    assert r.pitch_down_deg == pytest.approx(1.72, abs=0.1) and r.roll_deg == pytest.approx(-0.23, abs=0.1)
    assert 0.1 < r.level.spread_deg < 0.6 and r.drift_deg < 0.1 and max(r.noise_mps2) < 0.03
    # by the 0.10 rad nominal mount the truck would lean by the difference; the direction itself is a unit vector
    assert r.off_vertical_deg == pytest.approx(math.degrees(0.10) - r.pitch_down_deg, abs=0.05)
    assert np.linalg.norm(r.gravity_truck) == pytest.approx(1.0) and r.gravity_truck[2] < -0.99


@pytest.mark.parametrize("path", [TRUCK, DESK])
def test_the_watch_holds_over_a_real_stand_with_the_shipped_settings(path):
    r = of(path)
    assert r.watch is None and r.delay_spread_s < r.delay_bound_s / 2 and r.receipt_gap_s < 0.03
    assert r.receipt_gap_s + r.delay_bound_s < WATCH.gap_max_s


def test_the_old_gap_limit_stops_the_watch_on_a_sound_stand():
    """50 ms between samples with the bound counted in: 40 ms + a 15 ms receipt gap is a stop with nothing wrong."""
    r = of(TRUCK, watch_cfg=replace(WATCH, gap_max_s=0.05))
    assert r.watch == "watch_imu_gap" and ("watch_stopped", "watch_imu_gap") in r.warnings


def test_the_delay_is_bounded_from_the_open_past_the_samples_of_the_stream_before():
    """The first rows of both records carry device times seconds old (the module's buffer from the stream before)."""
    for path, jump_s in ((TRUCK, 14.2), (DESK, 3.4)):
        accel, _g, start = rows(path)
        times = [st.device_s(a) for a in accel[:64]]
        assert max(b - a for a, b in zip(times, times[1:], strict=False)) == pytest.approx(jump_s, abs=0.2)
        upper = st.delay_upper_s(st.window(accel), accel[:64], start)
        assert 0.06 < upper < 0.09  # counted from the record's header: before the options and the open
        assert st.delay_upper_s(st.window(accel), accel[:64], start + 20_000_000) == pytest.approx(upper - 0.02)
    assert st.delay_upper_s(st.window(accel), [], start) is None


def test_a_delay_added_to_every_receipt_shows_in_the_upper_limit_only():
    accel, gyro, start = rows(TRUCK)
    late = [(r[0] + 50_000_000, *r[1:]) for r in accel]
    part = st.window(late)
    r = st.stand(part, [], head=late[:64], open_ns=start, accel_hz=200.0, source_cfg=SOURCE, watch_cfg=WATCH,
                 base_from_optical=NOMINAL, mount="nominal", speed_mps=0.15, base_m=0.53)
    base = of(TRUCK)
    assert r.delay_spread_s == pytest.approx(base.delay_spread_s, abs=1e-6)  # a constant delay is not seen by it
    assert r.delay_upper_s == pytest.approx(base.delay_upper_s + 0.05, abs=1e-6)
    assert "delay_upper_over_harmless" in dict(r.warnings)


def test_the_harmless_delay_is_the_time_one_wheel_needs_to_lean_the_truck():
    d = st.harmless_delay_s(0.15, base_m=0.53, extra_deg=2.0)
    assert d == pytest.approx(0.0712, abs=1e-3)
    # by hand: the hub rises 0.15 tan(60 deg) = 0.26 m/s; over 71 ms that is 18.5 mm on 0.53 m of track
    assert math.degrees(math.atan(0.15 * math.tan(math.radians(60)) * d / 0.53)) == pytest.approx(2.0, abs=0.01)
    assert st.harmless_delay_s(0.06, base_m=0.53, extra_deg=2.0) == pytest.approx(0.178, abs=1e-3)
    with pytest.raises(ValueError):
        st.harmless_delay_s(0.0, base_m=0.53, extra_deg=2.0)


@pytest.mark.parametrize("speed", [0.06, 0.15])
def test_the_harmless_delay_holds_for_every_edge_that_trips_the_watch(speed):
    """One wheel over an edge, walked: from the smallest that leans the truck to the limit to one a whole wheel radius
    high (no wheel climbs that). The first contact's slope is over the constant, but there the truck is level."""
    r, base, limit = 0.127, 0.53, WATCH.limit_deg
    d, dt = st.harmless_delay_s(speed, base_m=base, extra_deg=2.0), 1e-3
    least = base * math.sin(math.radians(limit))
    assert least > r / 2  # an edge half the radius high never trips it
    for h in np.linspace(least * 1.001, r * 0.999, 40):
        x = np.arange(-math.sqrt(r * r - (r - h) ** 2), 0.3, speed * dt)
        z = np.where(x < 0, np.sqrt(np.maximum(r * r - x * x, 0.0)) - (r - h), h)
        lean = np.degrees(np.arcsin(z / base))
        k, late = int(np.argmax(lean > limit)), round(d / dt)
        assert (lean[k + late:] - lean[k:-late]).max() < 2.0  # wherever past the limit the watch would have stopped it


@pytest.mark.parametrize("speed", [0.06, 0.15])
def test_a_wheel_dropping_off_an_edge_is_down_before_the_hold_ends(speed):
    r, least = 0.127, 0.53 * math.sin(math.radians(WATCH.limit_deg))
    at = [math.sqrt(r * r - (r - drop) ** 2) for drop in (least, r)]  # the axle past the edge it rolls over
    assert (at[1] - at[0]) / speed < WATCH.hold_s  # so a delay changes nothing there


@pytest.mark.parametrize("last_ms, end_ms, why", [(315, 375, None), (320, 380, "watch_tilt")])
def test_what_the_wider_gap_limit_costs(last_ms, end_ms, why):
    """The longest lean the watch can miss at the 40 ms bound and a constant delay: 60 ms of samples missing at each
    end of it. 5 ms more and it stops the truck (Codex 2026-12-22 P1-1; a delay uneven by the whole bound adds 40 ms:
    the validation document)."""
    ms, bound = 1_000_000, round(st.DELAY_BOUND_S * 1e3)
    w = ImuWatch(replace(WATCH, level_ref=(0.0, 0.0, 1.0)))
    lean = (0.0, 9.81 * math.sin(math.radians(10)), 9.81 * math.cos(math.radians(10)))

    def add(t, v):
        w.add_interval(1, (t - bound) * ms, t * ms, v, t * ms)
        return w.judge(t * ms)

    for t in range(-400, 5, 5):
        add(1000 + t, (0.0, 0.0, 9.81))
    w.arm(w.baseline(0)[0])
    w.settled(900 * ms)
    said = [add(1000 + t, lean) for t in range(60, last_ms + 5, 5)] + [add(1000 + end_ms, (0.0, 0.0, 9.81))]
    assert said[-1] == why


def test_the_watch_is_asked_apart_from_the_result():
    accel, _g, _s = rows(TRUCK)
    part = st.window(accel)
    level, _ = st.still_level(part, [], accel_hz=200.0, level_tol_deg=5.0)
    assert st.why_stopped(part, level, source_cfg=SOURCE, watch_cfg=WATCH) is None
    late = list(part)
    late[1500] = (late[1500][0] + 60_000_000, *late[1500][1:])
    late[1501:] = [(max(x[0], late[1500][0]), *x[1:]) for x in late[1501:]]
    assert st.why_stopped(late, level, source_cfg=SOURCE, watch_cfg=WATCH) == "clock_mismatch"


def test_a_faster_truck_is_told_that_the_bound_is_too_slow():
    assert "bound_over_harmless" in dict(of(TRUCK, speed_mps=0.5).warnings)
    assert "bound_over_harmless" not in dict(of(TRUCK).warnings)


def made(n=2100, *, v=(0.0, -9.7, -0.6), noise=0.02, seed=0):
    rng = np.random.default_rng(seed)
    a = np.asarray(v) + rng.normal(0, noise, (n, 3))
    return [(1_000_000_000 + k * 5_000_000, None, 5000.0 + 5.0 * k, "hardware_clock", tuple(a[k])) for k in range(n)]


def test_a_turning_truck_is_no_stand():
    accel = st.window(made())
    gyro = [(r[0], None, r[2], r[3], (0.0, 0.0 if k < 900 else -0.05, 0.0)) for k, r in enumerate(accel)]
    with pytest.raises(CalibrationRefused, match="turning"):
        st.still_level(accel, gyro, accel_hz=200.0, level_tol_deg=5.0)
    still = [(r[0], None, r[2], r[3], (0.004, -0.003, 0.002)) for r in accel]  # a bias is no turn
    st.still_level(accel, still, accel_hz=200.0, level_tol_deg=5.0)


def test_shaking_or_too_few_samples_are_no_stand():
    with pytest.raises(CalibrationRefused, match="accel_spread"):
        st.still_level(st.window(made(noise=0.5)), [], accel_hz=200.0, level_tol_deg=5.0)
    with pytest.raises(CalibrationRefused, match="too_few_samples"):
        st.still_level(st.window(made())[::2], [], accel_hz=200.0, level_tol_deg=5.0)


def test_the_window_is_the_newest_ten_seconds_or_nothing():
    r = made()
    w = st.window(r)
    assert w[-1] is r[-1] and st.device_s(w[-1]) - st.device_s(w[0]) == pytest.approx(10.0)
    assert st.window(r[:1900]) == []
    back = list(r)
    back[2050] = (*r[2050][:2], r[2050][2] + 500.0, *r[2050][3:])  # the device time stepped back 0.25 s ago
    assert st.window(back) == []
    jump = [(*x[:2], x[2] - (20_000.0 if k < 2050 else 0.0), *x[3:]) for k, x in enumerate(r)]
    with pytest.raises(CalibrationRefused, match="too_few_samples"):  # forward by 20 s: not ten seconds of standing
        st.still_level(st.window(jump), [], accel_hz=200.0, level_tol_deg=5.0)
    assert st.window([(1, None, None, "system_time", (0, 0, 0))]) == []


def test_the_nominal_rotation_looks_forward_and_down():
    m = st.nominal_rotation(0.10)
    assert m @ [0, 0, 1] == pytest.approx([math.cos(0.1), 0.0, -math.sin(0.1)])
    assert m @ [1, 0, 0] == pytest.approx([0, -1, 0])  # image right is the truck's right
    assert np.linalg.det(m) == pytest.approx(1.0)
