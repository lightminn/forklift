"""The real gyro yaw source (real odometry plan 2026-12-09 v5.1 3.1, 5.1; PR-2a)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from forklift_core.localization.real_gyro_yaw import GyroYawConfig, RealGyroYaw

G = 9.80665
NS = 1_000_000_000
BIAS = np.array([0.003, -0.002, 0.004])


def state(src: RealGyroYaw, t_ns: int, *, still: bool, lift_moving: bool = False) -> None:
    """One STATE as CorrectedTurn reports it."""
    if lift_moving:
        src.note_lift()
    elif still:
        src.note_still(t_ns)
    else:
        src.reset_still()


def feed(src: RealGyroYaw, t0_s: float, t1_s: float, *, rate_z=0.0, accel=(0.0, 0.0, G), bias=BIAS, hz=200,
         still_states=None, lift=False, gyro=True, off_axis=0.0) -> None:
    """Gyro and accelerometer at ``hz`` over [t0, t1), and a STATE every 10 ms with the given stillness."""
    for t in np.arange(t0_s, t1_s, 1 / hz):
        ns = int(round(t * NS))
        if gyro:
            src.push_gyro(ns, np.array([off_axis, 0.0, rate_z]) + bias)
        src.push_accel(ns, accel)
    if still_states is not None:
        for t in np.arange(t0_s, t1_s, 0.01):
            state(src, int(round(t * NS)), still=still_states, lift_moving=lift)


def stood(src: RealGyroYaw, until_s: float = 2.0) -> None:
    feed(src, 0.0, until_s, still_states=True)


def test_no_bias_before_the_first_block():
    src = RealGyroYaw()
    feed(src, 0.0, 1.0, still_states=False)
    assert src.unavailable() == "no_bias" and src.yaw(int(0.2 * NS), int(0.3 * NS)) is None


def test_a_still_block_takes_the_bias_vector_and_the_up_axis():
    src = RealGyroYaw()
    stood(src)
    assert src.unavailable() is None
    np.testing.assert_allclose(src.bias, BIAS, atol=1e-12)
    np.testing.assert_allclose(src.up, [0, 0, 1], atol=1e-12)


def test_the_yaw_over_an_interval_is_the_bias_free_rate_times_its_length():
    src = RealGyroYaw()
    stood(src)
    feed(src, 2.0, 4.0, rate_z=0.2, still_states=False)
    assert src.yaw(int(2.5 * NS), int(3.0 * NS)) == pytest.approx(0.1, abs=1e-9)
    assert src.yaw(int(3.9 * NS), int(4.5 * NS)) is None  # not covered yet


def test_a_block_is_refused_while_moving_or_with_a_gap():
    src = RealGyroYaw()
    for i, t in enumerate(np.arange(0, 2.0, 1 / 200)):  # the body shaking: +-1 m/s^2 along x
        ns = int(round(t * NS))
        src.push_gyro(ns, BIAS)
        src.push_accel(ns, ((-1) ** i * 1.0, 0.0, G))
    for t in np.arange(0, 2.0, 0.01):
        state(src, int(round(t * NS)), still=True)
    assert src.unavailable() == "no_bias" and src.rejected_blocks.get("accel_moving")
    src2 = RealGyroYaw()
    feed(src2, 0.0, 1.1, still_states=None)
    feed(src2, 1.3, 1.7, still_states=None)  # a 0.2 s hole in both streams that every block after the settle crosses
    for t in np.arange(0.0, 1.7, 0.01):
        state(src2, int(round(t * NS)), still=True)
    assert src2.rejected_blocks.get("coverage") and src2.bias is None


def test_the_gyro_must_be_quiet_in_a_block():
    src = RealGyroYaw()
    rng = np.random.default_rng(0)
    for t in np.arange(0, 2.0, 1 / 200):
        ns = int(round(t * NS))
        src.push_gyro(ns, BIAS + rng.normal(0, 0.05, 3))
        src.push_accel(ns, (0, 0, G))
    for t in np.arange(0, 2.0, 0.01):
        state(src, int(round(t * NS)), still=True)
    assert src.bias is None and src.rejected_blocks.get("gyro_moving")


def test_a_lift_motion_makes_the_axis_stale_until_a_new_block():
    src = RealGyroYaw()
    stood(src)
    feed(src, 2.0, 2.5, still_states=False, lift=True)
    assert src.unavailable() == "axis_stale"
    feed(src, 2.5, 5.0, still_states=True)
    assert src.unavailable() is None


def test_off_axis_rate_with_gravity_away_from_up_adds_up_to_suspect():
    src = RealGyroYaw(GyroYawConfig(axis_mix_limit_rad=0.01))
    stood(src)
    tilt = math.radians(5)
    feed(src, 2.0, 4.0, accel=(G * math.sin(tilt), 0.0, G * math.cos(tilt)), off_axis=0.5, still_states=False)
    # sin 5 deg x 0.5 rad/s x 2 s ~ 0.087 rad once the low-pass has turned
    assert src.unavailable() == "axis_suspect"


def test_the_straight_correction_moves_the_up_bias_by_dt_over_tau():
    src = RealGyroYaw(GyroYawConfig(tau_b_s=100.0))
    stood(src)
    before = src.bias.copy()
    src.correct_straight(1.0, 0.005, 0.0)  # the gyro read 0.005 rad more than the steering over 1 s
    np.testing.assert_allclose(src.bias - before, [0, 0, 0.005 / 100], atol=1e-15)
    off = RealGyroYaw(GyroYawConfig(tau_b_s=math.inf))
    stood(off)
    b = off.bias.copy()
    off.correct_straight(1.0, 0.005, 0.0)
    np.testing.assert_array_equal(off.bias, b)


def test_a_refused_block_is_retried_soon_and_a_late_imu_still_gets_its_block():
    src = RealGyroYaw()
    feed(src, 0.0, 1.1, still_states=None)
    feed(src, 1.3, 3.0, still_states=None)
    for t in np.arange(0.0, 3.0, 0.01):
        state(src, int(round(t * NS)), still=True)
    assert src.rejected_blocks.get("coverage") and src.bias is not None  # not held off 2 s by the refusal
    late = RealGyroYaw()
    for t in np.arange(0.0, 3.0, 0.01):  # the IMU handed over 55 ms behind the STATE
        feed(late, max(0.0, t - 0.055), max(0.0, t - 0.045), still_states=None)
        state(late, int(round(t * NS)), still=True)
    assert late.bias is not None


def test_a_stream_missing_every_other_sample_is_refused():
    src = RealGyroYaw()
    feed(src, 0.0, 2.0, hz=100, still_states=True)  # half the configured 200 Hz
    assert src.bias is None and src.rejected_blocks.get("samples")


def test_non_finite_samples_are_dropped():
    src = RealGyroYaw()
    feed(src, 0.0, 1.2, still_states=None)
    src.push_accel(int(1.2 * NS), (float("nan"), 0.0, G))
    src.push_gyro(int(1.2 * NS), (float("nan"), 0.0, 0.0))
    feed(src, 1.205, 2.0, still_states=None)
    for t in np.arange(0.0, 2.0, 0.01):
        state(src, int(round(t * NS)), still=True)
    assert src.bias is not None and np.all(np.isfinite(src.bias))


def test_later_blocks_take_the_e2_mean_not_the_last_block():
    src = RealGyroYaw()
    stood(src)
    first = src.bias.copy()
    feed(src, 2.0, 4.5, bias=BIAS + np.array([0, 0, 0.01]), still_states=True)  # 2 s later the gyro reads 0.01 more
    assert len(src.blocks) >= 2
    assert first[2] < src.bias[2] < BIAS[2] + 0.01  # moved towards the new reading, not replaced by it


def test_a_block_does_not_count_the_previous_blocks_end_sample():
    src = RealGyroYaw()
    stood(src)
    n, last = len(src.blocks), src._last_block_hi
    # 79 new samples per stream spread over exactly the next 0.5 s: with the previous block's end sample the window
    # [last, last + 0.5 s] would hold the 80 the 80 % rule asks for
    stamps = [last + round(k * 500_000_000 / 79) for k in range(1, 80)]
    for ns in stamps:
        src.push_gyro(ns, BIAS)
        src.push_accel(ns, (0, 0, G))
    src._next_try = 0  # due now
    src.note_still(stamps[-1])
    assert len(src.blocks) == n and src.rejected_blocks.get("samples_late")


def test_the_straight_correction_is_off_by_default():
    # plan v5.2 (10.8) 5: tau_b = inf until steering plan 3 measures the zero and its precision
    assert math.isinf(GyroYawConfig().tau_b_s)
