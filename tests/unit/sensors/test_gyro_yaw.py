"""The shared gyro yaw calculation (forklift_core.sensors.gyro_yaw): steering fit and real odometry use the same."""

import math

import numpy as np
import pytest

from forklift_core.sensors import gyro_yaw


def _imu(rate_up, *, tilt=0.0, bias=(0.01, -0.02, 0.005), gap=None):
    t = np.arange(0, 60_000_000_000, 5_000_000)  # 200 Hz for 60 s
    if gap is not None:
        t = t[(t < gap[0]) | (t > gap[1])]
    up = np.array([0.0, -math.sin(tilt), math.cos(tilt)])
    still = (t < 20e9) | (t > 40e9)
    gyro = np.outer(np.where(still, 0.0, rate_up), up) + np.asarray(bias)
    accel = np.outer(np.ones(len(t)), 9.81 * up)
    return t, gyro, accel, up


def test_bias_up_and_yaw_over_a_turn():
    t, gyro, accel, up = _imu(0.2, tilt=0.3)
    biases, u = gyro_yaw.bias_and_up(t, gyro, t, accel, [(0, 19_000_000_000), (41_000_000_000, 59_000_000_000)],
                                     min_s=10.0, gap_s=0.5)
    assert np.allclose(u, up, atol=1e-9) and len(biases) == 2
    assert gyro_yaw.yaw_change(t, gyro, biases, u, 22_000_000_000, 32_000_000_000, gap_s=0.1) == pytest.approx(2.0)


def test_a_gap_over_the_limit_at_an_end_is_no_yaw():
    t, gyro, accel, _ = _imu(0.2, gap=(21_950_000_000, 22_100_000_000))
    biases, u = gyro_yaw.bias_and_up(t, gyro, t, accel, [(0, 19_000_000_000), (41_000_000_000, 59_000_000_000)],
                                     min_s=10.0, gap_s=0.5)
    assert gyro_yaw.yaw_change(t, gyro, biases, u, 22_000_000_000, 32_000_000_000, gap_s=0.1) is None


def test_no_covered_still_window_refuses():
    t, gyro, accel, _ = _imu(0.2)
    with pytest.raises(ValueError):
        gyro_yaw.bias_and_up(t, gyro, t, accel, [(0, 5_000_000_000)], min_s=10.0, gap_s=0.5)
