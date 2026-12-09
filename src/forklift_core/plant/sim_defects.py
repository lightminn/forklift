"""Real-truck defects for the Isaac runner (docs/plans/2026-12-10-sim-real-defects.md), off unless asked for.

- ``SteeringPlay``: the plant-side steering play. The command is the motor side (the MCU closes its loop on the KTH);
  each steering joint's target, the wheel side, follows it only once the play is taken up. The sensors read the motor
  side: the joint angle plus ``offset()``.
- ``WheelSpin``: the wheels turn while the truck does not go (plan 3.3): during an event the runner zeroes the plant's
  wheel targets and the encoders count the commanded rotation.
- ``CountedWheels``: what the rear wheel encoders count from the true rotation -- PR-1's slip event kinds, lengths and
  ratios (``odom_faults``) started causally as the drive allows them, and a wheel radius error. The plant and the
  truth are untouched.

The values are PR-1's provisional stress values and the lead's provisional play, not truck measurements.
"""

from __future__ import annotations

import math
from dataclasses import asdict

import numpy as np

from forklift_core.localization.odom_faults import EVENT_SPACING_S, MOVING_MPS, STILL_MPS, SlipEvent

# PR-1's event table (odom_faults.slip_events): kind -> (length s, wheels, ratio, extra rad/s)
SLIP_PLAN = {
    "start_spin": (0.4, (0, 1), 1.0, 3.0),
    "sustained": (2.0, (0, 1), 1.3, 0.0),
    "one_wheel": (1.5, (0,), 1.3, 0.0),
    "lock": (0.8, (0, 1), 0.5, 0.0),
}
BRAKING_MPS = 2 * MOVING_MPS  # odom_faults: braking is a speed over 0.10 m/s falling under half of it


class SteeringPlay:
    def __init__(self, backlash_rad: float) -> None:
        b = float(backlash_rad)
        if not (math.isfinite(b) and b >= 0.0):
            raise ValueError("the steering play must be a finite angle >= 0")
        self.backlash_rad = b
        self._motor = None
        self._wheel = None

    def wheel_target(self, motor_rad) -> np.ndarray:
        """The joints' targets for a motor-side command: the wheel moves only past half the play either way."""
        m = np.asarray(motor_rad, dtype=float).copy()
        if self._wheel is None:
            self._wheel = m.copy()
        half = self.backlash_rad / 2.0
        self._wheel = np.clip(self._wheel, m - half, m + half)
        self._motor = m
        return self._wheel.copy()

    def offset(self) -> np.ndarray:
        """Motor side minus wheel side (what to add to a joint angle for the KTH's reading); 0 before a command."""
        if self._wheel is None:
            return np.zeros(2)
        return self._motor - self._wheel

    def record(self) -> dict:
        return {"backlash_rad": self.backlash_rad}


class CountedWheels:
    def __init__(self, slip_seed: int | None, radius_error: float = 0.0) -> None:
        e = float(radius_error)
        if not (math.isfinite(e) and -0.5 < e < 0.5):
            raise ValueError("the wheel radius error must be a finite fraction")
        self.slip_seed = None if slip_seed is None else int(slip_seed)
        self.radius_error = e
        self._rng = None if slip_seed is None else np.random.default_rng([int(slip_seed), 23])
        self.events: list[SlipEvent] = []
        self._active: SlipEvent | None = None
        self._last_end = -math.inf
        self._t = None
        self._true = None
        self._counted = None

    def _eligible(self, speed: float, command: float) -> list[str]:
        v, c = abs(float(speed)), float(command)
        kinds = []
        if v < STILL_MPS and c != 0.0:
            kinds.append("start_spin")
        if v > MOVING_MPS:
            kinds += ["sustained", "one_wheel"]
        if v > BRAKING_MPS and abs(c) < v / 2.0:
            kinds.append("lock")
        return kinds

    def counted(self, t_s: float, true_angles_rad, *, speed_mps: float, command_mps: float,
                spin_rates=None) -> np.ndarray:
        """The counted rear wheel angles (left, right) after the true ones ``true_angles_rad`` at ``t_s``: each
        interval's true increment times the active event's ratio (plus its extra rotation) times (1 + radius
        error). ``speed_mps`` is the true rear speed and ``command_mps`` the applied command, for the conditions."""
        t, a = float(t_s), np.asarray(true_angles_rad, dtype=float)
        if self._true is None:
            self._t, self._true, self._counted = t, a.copy(), a.copy()
            return self._counted.copy()
        inc, dt = a - self._true, t - self._t
        if spin_rates is not None:
            inc = np.asarray(spin_rates, dtype=float) * dt  # a wheel spin: the commanded rotation, not the true one
        e = self._active
        if e is not None and t <= e.t1_s + 1e-12 and spin_rates is None:  # a plant spin's count is the whole count
            for w in e.wheels:
                inc[w] = e.ratio * inc[w] + e.extra_rad_s * dt
        self._counted = self._counted + inc * (1.0 + self.radius_error)
        self._t, self._true = t, a.copy()
        if e is not None and t >= e.t1_s - 1e-12:
            self._active, self._last_end = None, e.t1_s
        if self._rng is not None and self._active is None and t >= self._last_end + EVENT_SPACING_S:
            kinds = self._eligible(speed_mps, command_mps)
            if kinds:
                # the least-used eligible kind (ties drawn), so the moving kinds do not take every start and stop
                used = {k: sum(1 for e_ in self.events if e_.kind == k) for k in kinds}
                fewest = [k for k in kinds if used[k] == min(used.values())]
                kind = fewest[int(self._rng.integers(len(fewest)))]
                length, wheels, ratio, extra = SLIP_PLAN[kind]
                signed = math.copysign(extra, command_mps) if kind == "start_spin" else extra
                self._active = SlipEvent(kind, t, t + length, wheels, ratio, signed)
                self.events.append(self._active)
        return self._counted.copy()

    def record(self) -> dict:
        return {"slip_seed": self.slip_seed, "radius_error": self.radius_error,
                "events": [asdict(e) for e in self.events]}


SPIN_S = 1.5  # a wheel spin's length (an estimate: a wet patch or a lifted drive wheel, not a measured value)
SPIN_SPACING_S = 40.0
SPIN_JITTER_S = 20.0  # each wait past the spacing is drawn U(0, this) from the seed (the times move with it)


class WheelSpin:
    """When the wheels spin with the truck standing still (plan 3.3): an event of ``SPIN_S`` starts at a start from
    standing (``start``) or while moving (``moving``), at most one per ``SPIN_SPACING_S`` and each wait drawn longer
    by U(0, ``SPIN_JITTER_S``) from ``seed`` (the first wait too). ``step`` says whether one is on now."""

    def __init__(self, seed: int) -> None:
        self.seed = int(seed)
        self._rng = np.random.default_rng([self.seed, 31])
        self.events: list[dict] = []
        self._until = -math.inf
        self._next = float(self._rng.uniform(0.0, SPIN_JITTER_S))

    def step(self, t_s: float, *, speed_mps: float, command_mps: float) -> bool:
        t, v, c = float(t_s), abs(float(speed_mps)), float(command_mps)
        if t < self._until:
            return True
        if t < self._next:
            return False
        kinds = (["start"] if v < STILL_MPS and c != 0.0 else []) + (["moving"] if v > MOVING_MPS else [])
        if not kinds:
            return False
        kind = kinds[0]  # one candidate at a time (still below STILL_MPS, moving above MOVING_MPS)
        self._until = t + SPIN_S
        self._next = self._until + SPIN_SPACING_S + float(self._rng.uniform(0.0, SPIN_JITTER_S))
        self.events.append({"kind": kind, "t0_s": t, "t1_s": t + SPIN_S})
        return True

    def record(self) -> dict:
        return {"seed": self.seed, "length_s": SPIN_S, "spacing_s": SPIN_SPACING_S, "jitter_s": SPIN_JITTER_S,
                "events": list(self.events)}


__all__ = ["BRAKING_MPS", "CountedWheels", "SLIP_PLAN", "SPIN_JITTER_S", "SPIN_S", "SPIN_SPACING_S", "SteeringPlay", "WheelSpin"]
