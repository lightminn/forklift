"""Yaw from a body-mounted gyro: the body-up axis from gravity in still windows, the gyro bias at each still window
(linear between them), and the yaw change over a span from the bias-free rate projected on the up axis.

Shared by the offline steering fit (``forklift_core.plant.steer_yaw``, steering plan 2026-12-09 section 3) and the
real odometry's gyro turn source. Arrays only: times in host nanoseconds (sorted), vectors as (n, 3) rows in the
IMU's own frame. No device-clock fit: the callers average over seconds.
"""

from __future__ import annotations

import numpy as np

from forklift_core.sensors.imu_mount import up_from_gravity


def within(t: np.ndarray, span) -> np.ndarray:
    return (t >= span[0]) & (t <= span[1])


def covers(t: np.ndarray, span, gap_s: float) -> bool:
    """Samples ``t`` (sorted) cover ``span`` with no step over ``gap_s``, ends included."""
    s = t[within(t, span)]
    if len(s) < 2:
        return False
    edges = np.concatenate(([span[0]], s, [span[1]]))
    return bool(np.max(np.diff(edges)) <= gap_s * 1e9)


def bias_and_up(gyro_t_ns: np.ndarray, gyro: np.ndarray, accel_t_ns: np.ndarray, accel: np.ndarray, windows, *,
                min_s: float, gap_s: float) -> tuple[list[dict], np.ndarray]:
    """Each still window's gyro bias (``t_ns`` centre, ``span_ns``, ``bias`` vector) and the body-up axis (the mean of
    the windows' gravity axes, unit). A window is first cut to the span both streams cover; one shorter than
    ``min_s`` after that, or with a step over ``gap_s`` in either stream, is left out. Raises when none is left."""
    if not windows:
        raise ValueError(f"no still window (wheels and steering standing {min_s:.0f} s): no bias")
    biases, ups = [], []
    lo = max(int(gyro_t_ns[0]), int(accel_t_ns[0]))
    hi = min(int(gyro_t_ns[-1]), int(accel_t_ns[-1]))
    for w in windows:
        w = (max(int(w[0]), lo), min(int(w[1]), hi))
        if (w[1] - w[0]) / 1e9 < min_s:
            continue
        if not (covers(gyro_t_ns, w, gap_s) and covers(accel_t_ns, w, gap_s)):
            continue
        ups.append(up_from_gravity(accel[within(accel_t_ns, w)]))
        biases.append({"t_ns": (w[0] + w[1]) // 2, "span_ns": w, "bias": gyro[within(gyro_t_ns, w)].mean(axis=0)})
    if not biases:
        raise ValueError("no still window has IMU samples throughout: were the two records taken together?")
    up = np.mean(ups, axis=0)
    return biases, up / np.linalg.norm(up)


def bias_at(biases: list[dict], t_ns: np.ndarray) -> np.ndarray:
    """The bias at each time, linear between still windows (held flat past the first and last)."""
    tc = np.asarray([b["t_ns"] for b in biases], float)
    bv = np.asarray([b["bias"] for b in biases])
    return np.column_stack([np.interp(np.asarray(t_ns, float), tc, bv[:, k]) for k in range(3)])


def yaw_change(gyro_t_ns: np.ndarray, gyro: np.ndarray, biases: list[dict], up: np.ndarray, t0: int, t1: int, *,
               gap_s: float) -> float | None:
    """The yaw change (rad, about ``up``) over exactly [t0, t1], or None when the gyro does not cover it: a sample at
    or before t0 and at or after t1 and no step over ``gap_s`` between them. The rate at each end is interpolated
    from the samples around it, never across a step over ``gap_s``."""
    pad = int(gap_s * 1e9)
    m = within(gyro_t_ns, (t0 - pad, t1 + pad))
    ta = gyro_t_ns[m]
    a, b = np.searchsorted(ta, t0, "right") - 1, np.searchsorted(ta, t1, "left")
    if a < 0 or b >= len(ta) or np.max(np.diff(ta[a:b + 1])) > pad:
        return None
    ta = ta.astype(float)
    ra = (gyro[m] - bias_at(biases, ta)) @ up
    inner = (ta > t0) & (ta < t1)
    tg = np.concatenate(([t0], ta[inner], [t1]))
    rate = np.concatenate(([np.interp(t0, ta, ra)], ra[inner], [np.interp(t1, ta, ra)]))
    integrate = getattr(np, "trapezoid", None) or np.trapz
    return float(integrate(rate, tg / 1e9))


__all__ = ["bias_and_up", "bias_at", "covers", "within", "yaw_change"]
