"""Measurement faults for replaying recorded runs through the real odometry (real odometry plan 2026-12-09, 5.2; PR-1).

A simulated run's steering and wheels are perfect: the steering angle is the wheels' angle and every wheel turn moves
the truck. The real truck has neither. Its steering KTH sits before the play (motor side), and its wheels spin and
lock. These models turn a recorded run's true angles into what the real sensors would read, so the real odometry can
be compared on the same input with and without the faults. They change only the readings, never the truth, and they
are off unless a replay asks for them. They are not the truck's measured values: the play (0.117 rad), the zero error
and the slip ratios are the plan's provisional stress values.

- ``motor_side_steering``: the KTH angle from the wheels' (bicycle) angle. The motor side leads the wheel by half the
  play in the direction it last pushed. When the wheel's direction reverses, that lead crosses the play at the
  steering rate, so the reading moves by the full play over ``play / rate`` seconds. A recorded wheel does not stand
  still while that happens, as the real one does; the replay approximates it, and the unit tests drive the
  sample-level event.
- ``slip_events`` / ``apply_slip``: an event table of counted-rotation faults (start spin, sustained spin, one-wheel
  spin, lock), each with its time window, wheels and ratio, applied to the counted wheel angles only.
- ``gyro_readings``: the up-axis gyro rate with scale error, a bias step, a delay and timestamp jitter, on top of the
  static gyro model's bias and noise.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

import numpy as np

SLIP_KINDS = ("start_spin", "sustained", "one_wheel", "lock")
# the plan's provisional stress values (5.2), not measured on the truck
PLAY_RAD = 0.117
STEER_RATE_RAD_S = 1.0  # vehicle.yaml steering_control: the simulation's slew, provisional for q
REVERSAL_RAD = 0.005  # the wheel must come back this far from its last extreme before the motor side crosses:
# a simulated steering joint jitters by far less, and that jitter is the tyre's, not the motor's (the play hides it)
ZERO_ERROR_RAD = 0.005  # the bias variant's q0 error (5.2): the straight correction must not see a perfect zero
EVENT_SPACING_S = 20.0
MOVING_MPS = 0.05
STILL_MPS = 0.02


@dataclass(frozen=True)
class SlipEvent:
    kind: str
    t0_s: float
    t1_s: float
    wheels: tuple[int, ...]  # 0 = left, 1 = right
    ratio: float  # counted rotation = ratio x the wheel's true rotation inside the window
    extra_rad_s: float = 0.0  # plus this signed rotation rate (a spin while the truck has not moved yet; - backwards)

    def as_dict(self) -> dict:
        return asdict(self)


def bicycle_angle(curvature_inv_m: np.ndarray, wheelbase_m: float) -> np.ndarray:
    """The ideal-bicycle steering angle of a rear-axle curvature (what an ``ideal_bicycle`` steering map reads)."""
    return np.arctan(np.asarray(curvature_inv_m, float) * float(wheelbase_m))


def motor_side_steering(stamps_s: np.ndarray, wheel_angle_rad: np.ndarray, *, play_rad: float = PLAY_RAD,
                        rate_rad_s: float = STEER_RATE_RAD_S, zero_error_rad: float = 0.0,
                        reversal_rad: float = REVERSAL_RAD) -> tuple[np.ndarray, np.ndarray]:
    """(KTH reading, in-play mask) per sample. ``s`` in [-1, 1] is the side the motor last pushed. The wheel's
    direction is the side of its last extreme it has left by more than ``reversal_rad`` (hysteresis); once it reverses,
    ``s`` moves to the new side at 2 rate / play per second (the play crossed at the steering rate) and then holds. The
    reading is wheel + s play / 2 + the zero error; a sample is in play while |s| < 1."""
    t = np.asarray(stamps_s, float)
    q = np.asarray(wheel_angle_rad, float)
    if t.shape != q.shape or t.ndim != 1 or len(t) < 1:
        raise ValueError("stamps and wheel angles must be equal-length 1-D arrays")
    if play_rad < 0 or rate_rad_s <= 0:
        raise ValueError("play must be >= 0 and the rate > 0")
    s = np.empty_like(q)
    in_play = np.zeros(len(q), bool)
    side, direction, extreme = 1.0, 1.0, q[0]
    s[0] = side
    slew = 2.0 * rate_rad_s / play_rad if play_rad > 0 else math.inf
    for i in range(1, len(q)):
        if direction * (q[i] - extreme) > 0:
            extreme = q[i]  # still going the same way
        elif abs(q[i] - extreme) > reversal_rad:
            direction, extreme = -direction, q[i]
        if side != direction:
            step = slew * (t[i] - t[i - 1])
            side = direction if abs(direction - side) <= step else side + math.copysign(step, direction - side)
        s[i] = side
        in_play[i] = abs(side) < 1.0
    return q + s * play_rad / 2.0 + zero_error_rad, in_play


def _speed(stamps_s: np.ndarray, wheel_angles: np.ndarray, radius_m: float) -> np.ndarray:
    rot = np.diff(np.asarray(wheel_angles, float).mean(axis=1))
    v = rot * radius_m / np.diff(stamps_s)
    return np.concatenate((v[:1], v))  # the first sample takes the first interval's speed, not a standstill


def slip_events(stamps_s: np.ndarray, wheel_angles: np.ndarray, radius_m: float, seed: int) -> list[SlipEvent]:
    """At most one event of each kind, at seeded candidate times at least ``EVENT_SPACING_S`` apart (the plan's event
    table, 5.2). A kind with no eligible time in the run is left out; the table says which were placed."""
    t = np.asarray(stamps_s, float)
    v = _speed(t, wheel_angles, radius_m)
    rng = np.random.default_rng([int(seed), 23])
    events: list[SlipEvent] = []

    def free(t0: float, t1: float) -> bool:
        return all(t1 + EVENT_SPACING_S <= e.t0_s or e.t1_s + EVENT_SPACING_S <= t0 for e in events)

    def window_ok(i: int, length_s: float, test) -> bool:
        j = np.searchsorted(t, t[i] + length_s)
        return j < len(t) and bool(test(v[i:j]))

    # a start: standing, then moving within 1 s; the spin pulse is placed just before the motion and turns the wheels
    # the way the truck then goes (a reverse start spins backwards)
    starts = [i for i in range(1, len(t)) if abs(v[i - 1]) < STILL_MPS and abs(v[i]) < STILL_MPS
              and window_ok(i, 1.0, lambda w: np.abs(w).max() > MOVING_MPS)]
    start_sign = {}
    for i in starts:
        j = np.searchsorted(t, t[i] + 1.0)
        k = i + int(np.argmax(np.abs(v[i:j]) > MOVING_MPS))
        start_sign[i] = 1.0 if v[k] > 0 else -1.0
    moving = [i for i in range(len(t)) if window_ok(i, 2.0, lambda w: np.abs(w).min() > MOVING_MPS)]
    braking = [i for i in range(len(t)) if window_ok(i, 0.8, lambda w: np.abs(w[0]) > 2 * MOVING_MPS and np.abs(w[-1]) < np.abs(w[0]) / 2)]
    plan = (("start_spin", starts, 0.4, (0, 1), 1.0, 3.0), ("sustained", moving, 2.0, (0, 1), 1.3, 0.0),
            ("one_wheel", moving, 1.5, (0,), 1.3, 0.0), ("lock", braking, 0.8, (0, 1), 0.5, 0.0))
    for kind, candidates, length, wheels, ratio, extra in plan:
        order = rng.permutation(len(candidates)) if candidates else []
        for k in order:
            t0 = float(t[candidates[k]])
            t1 = t0 + length
            if free(t0, t1):
                signed = extra * start_sign[candidates[k]] if kind == "start_spin" else extra
                events.append(SlipEvent(kind, t0, t1, wheels, ratio, signed))
                break
    return sorted(events, key=lambda e: e.t0_s)


def apply_slip(stamps_s: np.ndarray, wheel_angles: np.ndarray, events: list[SlipEvent]) -> np.ndarray:
    """The counted wheel angles (N, 2): inside an event's window a listed wheel counts ``ratio`` x its true increment
    plus ``extra_rad_s`` x the interval (signed: the event carries the direction). Outside, the increments are the true
    ones, so the counted angle keeps the offset the event left (the counts do not come back)."""
    t = np.asarray(stamps_s, float)
    angles = np.asarray(wheel_angles, float)
    inc = np.diff(angles, axis=0)
    counted = inc.copy()
    mid = (t[:-1] + t[1:]) / 2
    dt = np.diff(t)
    for e in events:
        if e.kind not in SLIP_KINDS:
            raise ValueError(f"unknown slip kind {e.kind!r}")
        inside = (mid >= e.t0_s) & (mid < e.t1_s)
        for w in e.wheels:
            counted[inside, w] = e.ratio * inc[inside, w] + e.extra_rad_s * dt[inside]
    return np.vstack((angles[:1], angles[:1] + np.cumsum(counted, axis=0)))


@dataclass(frozen=True)
class GyroFaults:
    scale_error: float = 0.0  # measured = (1 + scale_error) x true
    delay_s: float = 0.0  # the reading's stamp is this late
    jitter_s: float = 0.0  # plus uniform(0, jitter) per sample (arrival order kept)
    bias_step_rad_s: float = 0.0
    bias_step_at_s: float | None = None


def gyro_readings(stamps_s: np.ndarray, true_rate_rad_s: np.ndarray, faults: GyroFaults, *, bias_rad_s: float = 0.0,
                  noise_rad_s_rthz: float = 0.0, seed: int = 0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(acquisition stamps, arrival stamps, up-axis rates), one per true-rate sample: the true rate x (1 + scale
    error) + the constant bias + the bias step from its acquisition on + white noise. The acquisition stamp is the true
    sample time; the arrival is ``delay`` + jitter later, never before an earlier sample's arrival (a batch can share
    one arrival, as a host read does). A consumer integrates on the acquisition stamps and may use a sample only once
    it has arrived."""
    t = np.asarray(stamps_s, float)
    w = np.asarray(true_rate_rad_s, float)
    if t.shape != w.shape or t.ndim != 1:
        raise ValueError("stamps and rates must be equal-length 1-D arrays")
    rng = np.random.default_rng([int(seed), 29])
    dt = np.diff(t, prepend=t[0] - (t[1] - t[0] if len(t) > 1 else 1.0))
    noise = rng.normal(0.0, 1.0, len(t)) * noise_rad_s_rthz / np.sqrt(np.maximum(dt, 1e-9))
    step = np.zeros(len(t)) if faults.bias_step_at_s is None else np.where(t >= faults.bias_step_at_s,
                                                                            faults.bias_step_rad_s, 0.0)
    rates = (1.0 + faults.scale_error) * w + bias_rad_s + step + noise
    arrival = t + faults.delay_s + rng.uniform(0.0, faults.jitter_s, len(t))
    return t.copy(), np.maximum.accumulate(arrival), rates


__all__ = ["GyroFaults", "PLAY_RAD", "REVERSAL_RAD", "SLIP_KINDS", "STEER_RATE_RAD_S", "SlipEvent", "ZERO_ERROR_RAD", "apply_slip",
           "bicycle_angle", "gyro_readings", "motor_side_steering", "slip_events"]
