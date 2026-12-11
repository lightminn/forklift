"""A steering play inverse whose play is learned from the measured turn (docs/plans/2026-12-10-sim-real-defects.md 3.1).

The motor side (where the steering sensor sits) moves the wheel side only once the play is taken up. The inverse
sets the motor target to the steering target plus the learned play on the side the motor pushes from (``up``: the
target above the modelled wheel; ``down``: below), so the wheel side lands on the target. Each side is learned on its
own (a zero offset of the steering table shows as unequal sides). The wheel side is read from the truck's turn,
``atan(wheelbase * dyaw / ds)`` over the last ``window_m`` of travel pushed from one side, the heading from a source
that sees the wheels (a gyro), never the measured steering; the distance from the motor side is that side's play.

Learned near straight only (``|wheel| <= near_straight_rad``): a distance scale error (a slip, the radius) scales the
measured curvature, which near straight is a small angle (1.3 x near 0.05 rad: about 0.015 rad); and capped at
``max_half_rad`` (the configured provisional half-play, a bound only: a larger true play is under-compensated, the
safe side). Each side starts at 0, or at ``start_half_rad`` when that is a value verified before (one learned on
an earlier run or session -- never the provisional configured play: a truck with less play would be overdriven, and
at a saturated target never learned down, Codex fix round 8 P1), and moves slowly (``gain_per_m``: the play drifts
with wear, over weeks): a wheel spin (the encoders counting, the truck not turning) reads the wheel at 0 and the
motor's whole lead as play and feeds back through the lead (Codex fix rounds 4-5 P1); at 0.5 /m a 0.75 m spin moves
it by about ``0.5 * target * 0.75`` (0.007 rad at 0.02 rad), wherever it falls.
"""

from __future__ import annotations

import math
from collections import deque

import numpy as np

STILL_M = 1e-4  # a step under this: the truck stands
# The side changes only when the target passes the wheel model by more than this: above the measured motor side's noise
# (the real KTH's count is 0.117 rad / 76 = 1.5 mrad; Isaac's steering joint moves under load). At 1e-4 every reading's
# jitter reversed the side, swung the motor across the play and cleared the window (Isaac run b117all, 2026-12-10).
SIDE_EPS_RAD = 0.005
# A side learns for this many metres of accepted windows, then holds (at 1.0 /m, 1 - e^-4 = 98 % of the way): a spin
# or an encoder over-count reads the wheel straighter than it turned, and mid-tour at 1.0 /m one drove a play-free
# truck's value to 28.7 mrad (Codex round 10 P1). The warm-up (12 m, about 5 m a side) or the real teleop gives them.
LEARN_M = 4.0
# Learning ends after this much counted travel since the run's start (the 12 m warm-up and its return; on the truck the
# M1-M3 teleop's first metres): a side still short of its metres then keeps what it has, so a spin in the tour cannot
# fill them (Codex round 11 P1: a play-free side held 18.3 mrad, 0.376 1/m for 0.35 asked).
LEARN_TRAVEL_M = 13.0


class SteeringPlayLearner:
    def __init__(self, wheelbase_m: float, max_half_rad: float, gain_per_m: float = 1.0, window_m: float = 0.1,
                 settle_m: float = 0.2, near_straight_rad: float = 0.05, side_eps_rad: float = SIDE_EPS_RAD,
                 start_half_rad: float | None = None, learn_m: float = LEARN_M,
                 learn_travel_m: float = LEARN_TRAVEL_M) -> None:
        start = 0.0 if start_half_rad is None else start_half_rad
        if not (math.isfinite(start) and 0.0 <= start <= max_half_rad):
            raise ValueError("start_half_rad must be within [0, max_half_rad]")
        for name, v in (("wheelbase_m", wheelbase_m), ("max_half_rad", max_half_rad), ("gain_per_m", gain_per_m),
                        ("window_m", window_m), ("near_straight_rad", near_straight_rad)):
            if not (math.isfinite(v) and v > 0.0):
                raise ValueError(f"{name} must be a finite value > 0")
        for name, v in (("settle_m", settle_m), ("side_eps_rad", side_eps_rad), ("learn_m", learn_m),
                        ("learn_travel_m", learn_travel_m)):
            if not (math.isfinite(v) and v >= 0.0):
                raise ValueError(f"{name} must be a finite value >= 0")
        self.wheelbase_m, self.max_half_rad, self.gain_per_m = float(wheelbase_m), float(max_half_rad), float(gain_per_m)
        self.window_m, self.settle_m = float(window_m), float(settle_m)
        self.start_half_rad = float(start)
        self.near_straight_rad, self.side_eps_rad = float(near_straight_rad), float(side_eps_rad)
        self.learn_m, self.learn_travel_m = float(learn_m), float(learn_travel_m)
        self.reset()

    def half(self, side: int) -> float:
        return self.half_up if side > 0 else self.half_down if side < 0 else 0.0

    # --- command ---------------------------------------------------------------------------------------------------
    def target(self, steering_target_rad, motor_measured_rad, limit_rad: float | None = None) -> np.ndarray:
        """The motor targets for the steering targets (one per joint, Ackermann) given the measured motor side; with
        ``limit_rad`` cut at the steering limit (a cut tick is not learned from)."""
        m = float(np.mean(np.asarray(motor_measured_rad, dtype=float)))
        self._wheel, self.side, out, self._saturated = self._command(steering_target_rad, m, limit_rad)
        self._motor = m
        self._target = float(np.mean(np.asarray(steering_target_rad, dtype=float)))
        return out

    def preview(self, steering_target_rad, motor_measured_rad, limit_rad: float | None = None) -> np.ndarray:
        """What ``target`` would command, nothing changed (a creep check ahead of the tick's command)."""
        return self._command(steering_target_rad, float(np.mean(np.asarray(motor_measured_rad, dtype=float))),
                             limit_rad)[2]

    def _command(self, steering_target_rad, m: float, limit_rad):
        d = np.asarray(steering_target_rad, dtype=float)
        w = m if self._wheel is None else self._wheel
        wheel = min(max(w, m - self.half_up), m + self.half_down)  # pushed up, the wheel trails half_up below
        dm, side = float(np.mean(d)), self.side
        band = self.side_eps_rad if side != 0 else 0.0  # the band guards a reversal, not the first side (round 10 P2)
        if dm > wheel + band:
            side = 1
        elif dm < wheel - band:
            side = -1
        out = d + side * self.half(side)
        saturated = False
        if limit_rad is not None:
            cut = np.clip(out, -float(limit_rad), float(limit_rad))
            saturated = bool(np.any(cut != out))
            out = cut
        return wheel, side, out, saturated

    def follow(self, motor_measured_rad) -> None:
        """A tick the inverse does not command (another controller, a hold): the wheel model follows the motor side,
        and the step that ends on it breaks the reading (``observe``). The tick's last call counts: a ``target`` after
        it (a TELEOP target after the assembly) makes the tick commanded again."""
        m = float(np.mean(np.asarray(motor_measured_rad, dtype=float)))
        w = m if self._wheel is None else self._wheel
        self._wheel = min(max(w, m - self.half_up), m + self.half_down)
        self._motor = None

    # --- learning --------------------------------------------------------------------------------------------------
    def observe(self, ds_m: float, dyaw_rad: float) -> None:
        """One step of signed travel (the encoders') and the heading change over the same interval (a source that
        sees the wheels), after this tick's ``target``."""
        ds, dyaw = float(ds_m), float(dyaw_rad)
        self.last_reading = None
        self._driven_m += abs(ds)
        if abs(ds) < STILL_M:
            self._restart()  # standing: the next start settles again (a start spin counts what is not driven)
            return
        if self._direction is not None and (ds > 0.0) != self._direction:
            self._restart()  # a direction change (inside the settle too, Codex fix round 4 P2): none across the cusp
        self._direction = ds > 0.0
        if self._motor is None:
            self._clear_window()  # a step it did not command: no settle, no reading
            return
        before = self._travel
        self._travel += abs(ds)
        if before < self.settle_m <= self._travel:
            self._clear_window()  # the settle's samples never in a reading
        if self._travel < self.settle_m:
            return
        if self._saturated or self.side == 0 or (self._steps and self._steps[-1][3] != self.side):
            self._clear_window()  # only samples pushed from one side, inside the limit
            if self._saturated or self.side == 0:
                return
        self._steps.append((ds, dyaw, self._motor, self.side, self._target))
        self._arc += abs(ds)
        self._ds += ds
        self._dyaw += dyaw
        self._m_arc += self._motor * abs(ds)
        self._t_arc += self._target * abs(ds)
        while self._steps and self._arc - abs(self._steps[0][0]) >= self.window_m:
            s, y, m, _, d = self._steps.popleft()
            self._t_arc -= d * abs(s)
            self._arc -= abs(s)
            self._ds -= s
            self._dyaw -= y
            self._m_arc -= m * abs(s)
        if self._arc < self.window_m - 1e-9:
            return
        wheel = math.atan(self.wheelbase_m * self._dyaw / self._ds)
        motor = self._m_arc / self._arc
        if abs(self._t_arc / self._arc) > self.near_straight_rad or abs(wheel) > self.near_straight_rad + self.max_half_rad:
            # off straight: a distance scale error grows with the angle (read on the window's asked angle, the wheel
            # allowed the bound's lead on top -- a verified start may lead a wheel past the asked angle until it is
            # learned down, Codex fix round 6 P1)
            return
        # the whole window pushed from one side: the wheel trails the motor by that side's play (none: the motor at or
        # behind the wheel, read as no play -- what brings a value learned too high back down)
        # (side, the motor's lead before the cap) of this step's reading, recorded only: the real truck's record-only
        # replay counts the metres read at the cap (docs/plans/2026-12-11-play-learner-record-only.md 2)
        self.last_reading = (self.side, (motor - wheel) * self.side)
        if self._learned_m[self.side] >= self.learn_m or self._driven_m > self.learn_travel_m:
            return  # this side has its metres (the warm-up's): a later spin or slip moves nothing (round 10 P1)
        gap = min(max(0.0, (motor - wheel) * self.side), self.max_half_rad)
        gain = self.gain_per_m
        self._learned_m[self.side] += abs(ds)
        if self.side > 0:
            self.half_up = min(self.max_half_rad, max(0.0, self.half_up + gain * (gap - self.half_up) * abs(ds)))
        else:
            self.half_down = min(self.max_half_rad, max(0.0, self.half_down + gain * (gap - self.half_down) * abs(ds)))

    def _clear_window(self) -> None:
        self._steps = deque()
        self._arc = self._ds = self._dyaw = self._m_arc = self._t_arc = 0.0

    def _restart(self) -> None:
        self._clear_window()
        self._travel = 0.0

    def reset(self) -> None:
        """A new run: nothing learned."""
        self.half_up = self.half_down = self.start_half_rad
        self.side = 0
        self._learned_m = {1: 0.0, -1: 0.0}
        self._driven_m = 0.0
        self._direction = None
        self._motor = self._wheel = None
        self._saturated = False
        self.last_reading = None
        self._restart()

    def record(self) -> dict:
        return {"half_up_rad": self.half_up, "half_down_rad": self.half_down, "wheelbase_m": self.wheelbase_m,
                "max_half_rad": self.max_half_rad, "gain_per_m": self.gain_per_m,
                "start_half_rad": self.start_half_rad, "learned_m_up": self._learned_m[1], "learned_m_down": self._learned_m[-1], "window_m": self.window_m,
                "settle_m": self.settle_m, "near_straight_rad": self.near_straight_rad, "learn_m": self.learn_m,
                "learn_travel_m": self.learn_travel_m, "driven_m": self._driven_m}


__all__ = ["PLAY_REACH_RATIO", "SteeringPlayLearner", "play_curvature_scale", "play_planner_scale"]


def play_curvature_scale(wheelbase_m: float, track_m: float, max_steering_rad: float, half_play_rad: float) -> float:
    """The share of the steering limit's curvature the wheels still reach when half the play is lost at the limit
    (plan 2026-12-10-sim-real-defects 3.4): ``kappa(limit - h) / kappa(limit)`` with ``kappa(d) = tan d / (L + tan d *
    T / 2)``, the inner wheel on the limit (``chassis_contract.kinematic_curvature_limit_inv_m``'s form). Exactly 1.0
    at ``h`` 0; ``h`` must be in [0, limit)."""
    h = float(half_play_rad)
    if not (math.isfinite(h) and 0.0 <= h < float(max_steering_rad)):
        raise ValueError(f"half play {half_play_rad} rad is outside [0, {max_steering_rad})")
    if h == 0.0:
        return 1.0

    def kappa(d: float) -> float:
        t = math.tan(d)
        return t / (float(wheelbase_m) + t * float(track_m) / 2)

    return kappa(float(max_steering_rad) - h) / kappa(float(max_steering_rad))


# The share of the play rule's curvature the truck realized at full command (2026-12-11, lead decision on pre-registered
# same-seed pairs, seeds 98 and 20): the inner wheel came within 0.007 rad of limit - half play, but the body realized
# only ~0.86 of that angle's kinematic curvature (tyre slip; ~0.89 even without defects), 0.238 of the 0.283 cap. A
# planner at the rule's limit left the tracker nothing to correct with; at this share the tracker failures fell 8 -> 2
# and 8 -> 1 for +7-11 % distance. The planner only: the tracker and teleop caps keep ``play_curvature_scale``.
PLAY_REACH_RATIO = 0.84


def play_planner_scale(wheelbase_m: float, track_m: float, max_steering_rad: float, half_play_rad: float) -> float:
    """The planner's share of the steering limit's curvature with a known half play: ``play_curvature_scale`` times
    ``PLAY_REACH_RATIO``; exactly 1.0 at ``h`` 0 (no play, no ratio)."""
    scale = play_curvature_scale(wheelbase_m, track_m, max_steering_rad, half_play_rad)
    return 1.0 if float(half_play_rad) == 0.0 else scale * PLAY_REACH_RATIO
