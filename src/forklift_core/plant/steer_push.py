"""The steering motor stops short of its command (truck day 2026-12-21: 28 of 29 standing moves, 1.1-5.4 deg off;
``docs/validation/2026-12-22-steer-short``): what a client adds to its command until the *measured motor angle* is where
it wants it, and when it takes the angle as it stands.

The hardware-day tools' rule (``tools/hwday/drive_run.py`` BIAS_*, ``insert_run.py`` standing_zero): the command goes past
the wanted angle by what is missing, at most 6 deg. This is the motor's side only: which motor angle a wheel angle needs
is ``steer_link``'s, applied before."""
from __future__ import annotations

import math

MOST_RAD = math.radians(6.0)  # drive_run.py BIAS_MAX_DEG
STEP_RAD = math.radians(2.0)  # drive_run.py BIAS_STEP_DEG: the most one addition may be
SHORT_RAD = math.radians(0.7)  # closer than this to the angle: nothing is added
STILL_RAD, STILL_S = math.radians(0.3), 0.4  # not moved this much for this long: the motor stands
AS_IS_S = 3.0  # pushed and still not moved for this long: it moves no further (three additions of 0.4 s, then 1.8 s)
HUNT_S = 10.0  # moving about without reaching it for this long: taken where it next stands
AS_IS_RAD = math.radians(6.0)  # driven as it stands up to this far off: all 29 of the truck's moves (5.4 deg the most)
AIM_RAD = math.radians(1.0)  # the wanted angle moved this far while standing: a new move
BACK_RAD_S, OVER_RAD_S = math.radians(2.0), math.radians(20.0)  # rolling: how fast the addition goes back (see step)


class SteerPush:
    """One leg's steering. ``step`` gives the motor angle to command for the wanted one; ``as_is``: it stood short with
    the addition given, within AS_IS_RAD, and is to be driven as it stands; over once it is there, further off or a new
    move begins."""

    def __init__(self, most_rad: float = MOST_RAD) -> None:
        self.most = float(most_rad)
        self.push, self.as_is, self.top = 0.0, False, 0.0
        self.aim = None  # the wanted angle this move is judged on
        self.since = self.t = None
        self.q_ref, self.moved_at, self.pushed_at = None, None, None

    def _restart(self, t: float, want: float, q: float) -> None:
        self.aim, self.since, self.as_is = want, t, False
        self.q_ref, self.moved_at, self.pushed_at = q, t, t
        if (want - q) * self.push < 0.0:
            self.push = 0.0  # the other way now

    def step(self, t: float, want: float, q: float | None, rolling: bool) -> float:
        if q is None:
            return want + self.push  # nothing measured: nothing learnt
        if self.aim is None or (not rolling and abs(want - self.aim) > AIM_RAD):
            self._restart(t, want, q)
        dt, self.t = 0.0 if self.t is None else min(max(t - self.t, 0.0), 0.2), t
        if abs(q - self.q_ref) > STILL_RAD:
            self.q_ref, self.moved_at = q, t
        off = want - q
        if rolling:
            # rolling wheels turn easier: what freed a standing motor carries a rolling one past (four of the 29), so
            # it goes back -- at once when past the angle, slowly while there -- and is added to again only as below
            self.aim, self.since = want, t
            if self.push and off * self.push < 0.0 and abs(off) > SHORT_RAD:
                self.push -= math.copysign(min(abs(self.push), OVER_RAD_S * dt), self.push)
            elif abs(off) <= SHORT_RAD:
                self.push -= math.copysign(min(abs(self.push), BACK_RAD_S * dt), self.push)
        if abs(off) > SHORT_RAD and t - max(self.moved_at, self.pushed_at) >= STILL_S:
            self.push = max(-self.most, min(self.most, self.push + max(-STEP_RAD, min(STEP_RAD, off))))
            self.pushed_at = t
        self.top = max(self.top, abs(self.push))
        if not SHORT_RAD < abs(off) <= AS_IS_RAD:
            self.as_is = False
        elif not rolling and not self.as_is:
            stood = t - self.moved_at
            self.as_is = stood >= AS_IS_S or (t - self.since >= HUNT_S and stood >= STILL_S)
        return want + self.push
