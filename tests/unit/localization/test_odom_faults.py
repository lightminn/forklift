"""Measurement faults for the real odometry replay (real odometry plan 2026-12-09, 5.1 / 5.2; PR-1)."""

from __future__ import annotations

import math

import numpy as np
import pytest

from forklift_core.localization.odom_faults import (GyroFaults, SlipEvent, apply_slip, bicycle_angle, gyro_readings,
                                                    motor_side_steering, slip_events)

DT = 1 / 120


def test_the_motor_side_leads_by_half_the_play_and_crosses_it_at_the_steering_rate():
    # the wheel turns left for 1 s, stands 0.5 s, then turns right: the reading leads by +b/2, then crosses to -b/2
    t = np.arange(0, 3, DT)
    q = np.where(t < 1, 0.1 * t, np.where(t < 1.5, 0.1, 0.1 - 0.1 * (t - 1.5)))
    kth, in_play = motor_side_steering(t, q, play_rad=0.117, rate_rad_s=1.0)
    assert kth[50] == pytest.approx(q[50] + 0.0585)
    assert kth[150] == pytest.approx(q[150] + 0.0585)  # the wheel stands: the side holds
    crossing = in_play.nonzero()[0]
    # the crossing starts once the wheel is back by the reversal threshold: 0.005 rad at 0.1 rad/s after 1.5 s
    assert t[crossing[0]] == pytest.approx(1.55, abs=2 * DT)
    # 0.117 rad at 1 rad/s: the play takes 0.117 s
    assert t[crossing[-1]] - t[crossing[0]] == pytest.approx(0.117, abs=2 * DT)
    assert kth[-1] == pytest.approx(q[-1] - 0.0585)


def test_the_replay_reversal_crosses_only_after_the_wheel_comes_back():
    # the replay derives the reading from the wheel, so the crossing follows the wheel's reversal (the real truck's
    # "KTH moves while the wheel stands" is the PR-2 play detector's sample-level test, plan 5.1)
    t = np.arange(0, 1, DT)
    q = np.zeros_like(t)
    q[:30] = np.linspace(0, 0.05, 30)  # left
    q[30:] = q[29]
    kth_still, play_still = motor_side_steering(t, q, play_rad=0.117, rate_rad_s=1.0)
    assert not play_still.any()  # a standing wheel does not cross by itself
    q2 = q.copy()
    q2[60:] = q[29] - np.linspace(0, 0.03, len(t) - 60)  # back to the right
    kth, play = motor_side_steering(t, q2, play_rad=0.117, rate_rad_s=1.0)
    on = play.nonzero()[0]
    # the crossing starts once the wheel is back by the reversal threshold (0.005 rad at 0.03 / 59 rad a sample)
    back = (np.arange(len(t)) >= 60) & (np.abs(q2 - q2[59]) > 0.005)
    assert on[0] == back.nonzero()[0][0] and not play[:on[0]].any()
    assert kth[on[-1] + 1] == pytest.approx(q2[on[-1] + 1] - 0.0585)


def test_steering_jitter_below_the_reversal_threshold_never_crosses():
    t = np.arange(0, 10, DT)
    q = 0.1 + 0.002 * np.sin(2 * math.pi * 7 * t)  # the simulated joint's tyre jitter
    _, play = motor_side_steering(t, q, play_rad=0.117, rate_rad_s=1.0)
    assert not play.any()


def test_zero_error_and_no_play_are_a_plain_offset():
    t = np.arange(0, 1, DT)
    q = 0.2 * np.sin(t)
    kth, play = motor_side_steering(t, q, play_rad=0.0, rate_rad_s=1.0, zero_error_rad=0.005)
    np.testing.assert_allclose(kth, q + 0.005)
    assert not play.any()


def test_slip_counts_more_inside_the_window_and_keeps_the_offset_after():
    t = np.arange(0, 10, DT)
    angles = np.column_stack((2.0 * t, 2.0 * t))  # 2 rad/s each
    e = SlipEvent("one_wheel", 2.0, 3.0, (0,), 1.3, 0.0)
    counted = apply_slip(t, angles, [e])
    np.testing.assert_allclose(counted[:, 1], angles[:, 1])
    gain = counted[-1, 0] - angles[-1, 0]
    assert gain == pytest.approx(0.3 * 2.0 * 1.0, rel=0.02)
    assert counted[int(5 / DT), 0] - angles[int(5 / DT), 0] == pytest.approx(gain)


def test_a_lock_counts_less_and_a_start_spin_counts_while_standing():
    t = np.arange(0, 4, DT)
    angles = np.column_stack((t, t))
    lock = apply_slip(t, angles, [SlipEvent("lock", 1.0, 2.0, (0, 1), 0.5)])
    assert lock[-1, 0] - angles[-1, 0] == pytest.approx(-0.5, rel=0.02)
    still = np.zeros((len(t), 2))
    spin = apply_slip(t, still, [SlipEvent("start_spin", 1.0, 1.4, (0, 1), 1.0, 3.0)])
    assert spin[-1, 0] == pytest.approx(1.2, rel=0.03)


def test_the_event_table_is_seeded_and_spaced():
    t = np.arange(0, 200, DT)
    v = np.where((t % 50) < 5, 0.0, 0.3)  # stops every 50 s
    angles = np.cumsum(np.column_stack((v, v)) * DT / 0.1, axis=0)
    a = slip_events(t, angles, 0.1, seed=3)
    assert a == slip_events(t, angles, 0.1, seed=3)
    assert {e.kind for e in a} == {"start_spin", "sustained", "one_wheel", "lock"}
    for x, y in zip(a, a[1:]):
        assert y.t0_s - x.t1_s >= 20.0


def test_a_run_without_starts_leaves_that_kind_out():
    t = np.arange(0, 60, DT)
    angles = np.column_stack((3.0 * t, 3.0 * t))  # moving from the first sample, never stops
    kinds = {e.kind for e in slip_events(t, angles, 0.1, seed=0)}
    assert "start_spin" not in kinds and "lock" not in kinds and "sustained" in kinds


def test_gyro_readings_carry_scale_bias_step_and_a_late_ordered_stamp():
    t = np.arange(0, 10, DT)
    w = np.full_like(t, 0.2)
    f = GyroFaults(scale_error=0.02, delay_s=0.03, jitter_s=0.05, bias_step_rad_s=0.005, bias_step_at_s=5.0)
    acquired, arrival, rates = gyro_readings(t, w, f, bias_rad_s=0.001, seed=1)
    np.testing.assert_array_equal(acquired, t)  # integration stamps stay distinct (Codex PR-1 P2-3)
    assert np.all(np.diff(arrival) >= 0)
    assert np.all(arrival - t >= 0.03 - 1e-12)
    assert rates[100] == pytest.approx(0.204 + 0.001)
    assert rates[-1] == pytest.approx(0.204 + 0.001 + 0.005)


def test_bicycle_angle_inverts_the_ideal_map():
    k = np.array([-0.5, 0.0, 0.3])
    assert bicycle_angle(k, 0.6) == pytest.approx(np.arctan(k * 0.6))
    assert math.tan(bicycle_angle(np.array([0.3]), 0.6)[0]) / 0.6 == pytest.approx(0.3)


def test_a_reverse_start_spins_backwards():
    # Codex PR-1 P2-2: the start pulse turns the wheels the way the truck then goes
    t = np.arange(0, 60, DT)
    v = np.where(t < 5, 0.0, -0.3)
    angles = np.cumsum(np.column_stack((v, v)) * DT / 0.1, axis=0)
    spins = [e for e in slip_events(t, angles, 0.1, seed=0) if e.kind == "start_spin"]
    assert spins and spins[0].extra_rad_s < 0
    assert 4.0 <= spins[0].t0_s < 5.0
