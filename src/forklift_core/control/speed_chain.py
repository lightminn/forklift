"""The wheel-speed chain the mission core and the arbiter share (M-b plan B8; design 4.4 order).

From the core's ``assemble_command``, unchanged in arithmetic: the steering creep (a quarter of the target while the
steering catches up), the slew (braking at the stopping model's deceleration, pulling away at the command
acceleration, a sign change goes through zero first), the final permission cap cut as a step, and the stop to zero.
Kept in one place so a teleoperated command brakes exactly as an autonomous one does.
"""

from __future__ import annotations

import math

import numpy as np

CREEP_STEERING_ERROR_RAD = 0.05
CREEP_FACTOR = 0.25


def creep(target_mps: float, steering_error_rad: float, threshold_rad: float = CREEP_STEERING_ERROR_RAD,
          floor_mps: float = 0.0) -> float:
    """A quarter of the target while the steering is more than ``threshold_rad`` (0.05 rad: the simulation's front
    wheel angle; the real truck's on its mechanism angle comes from its kinematics) from where it is going.
    ``floor_mps`` (the real truck's open-loop DEGRADE, lead 2026-12-07): the crept speed never drops below the speed
    whose duty still starts the wheels, and never above the target itself."""
    if not steering_error_rad > threshold_rad:  # as before: a NaN error does not creep (Codex kff r2 P2-3)
        return target_mps
    crept = target_mps * CREEP_FACTOR
    if floor_mps > 0.0 and target_mps != 0.0:
        crept = math.copysign(min(abs(target_mps), max(abs(crept), floor_mps)), target_mps)
    return crept


def slew_cap_stop(previous_mps: float, target_mps: float, *, decel_mps2, accel_mps2: float, dt: float,
                  cap_mps: float | None = None, stop: bool = False) -> float:
    """One tick of the slew from ``previous_mps`` toward ``target_mps``, then the cap (a step), then the stop.
    ``decel_mps2`` may be a callable read only when braking -- the core's is a recorded port read, made only on a
    braking tick, and a replay compares every read."""
    target = target_mps
    if previous_mps * target < 0:
        target = 0.0
    if abs(target) < abs(previous_mps):
        rate = (decel_mps2() if callable(decel_mps2) else decel_mps2) * dt
    else:
        rate = accel_mps2 * dt
    speed = previous_mps + float(np.clip(target - previous_mps, -rate, rate))
    if cap_mps is not None and abs(speed) > cap_mps:
        speed = math.copysign(cap_mps, speed)
    if stop:
        speed = 0.0
    return speed
