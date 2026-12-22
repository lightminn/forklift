"""The steering motor stops short of its command (truck day 2026-12-21: 28 of 29 standing moves, 1.1-5.4 deg off;
``docs/validation/2026-12-22-steer-short``): what a client adds to its command until the *measured motor angle* is where
it wants it, and when it takes the angle as it stands.

The hardware-day tools' rule (``tools/hwday/drive_run.py`` BIAS_*, ``insert_run.py`` standing_zero): the command goes past
the wanted angle by what is missing, at most 6 deg. This is the motor's side only: which motor angle a wheel angle needs
is ``steer_link``'s, applied before."""
from __future__ import annotations

import math

MOST_RAD = math.radians(6.0)  # drive_run.py BIAS_MAX_DEG
STEP_RAD = math.radians(2.0)  # drive_run.py BIAS_STEP_DEG: the most one standing addition may be
SHORT_RAD = math.radians(0.7)  # closer than this to the angle: nothing is added
NEARER_RAD, STILL_S = math.radians(0.3), 0.4  # not this much nearer for this long: the standing motor stopped
AS_IS_S = 3.0  # and for this long, pushed: it comes no nearer (three additions of 0.4 s, then 1.8 s)
AS_IS_RAD = math.radians(6.0)  # driven as it stands up to this far off: all 29 of the truck's moves (5.4 deg the most)
AIM_RAD = math.radians(1.0)  # the wanted angle moved this far while standing: a new move
GAP_S = 0.5  # not asked for this long (no state, no arm): the standing time starts again
# rolling wheels turn easier (the truck's steady runs ended within 1.2 deg of 0 and mostly 0.7 deg of +-9, 2.8 deg the
# worst): the standing addition goes at once, and what stays missing is added slowly, drive_run.py's HELD_RATE
BACK_RAD_S, HELD_RAD_S = math.radians(20.0), math.radians(1.0)


def slew_start(last: float, goal: float, q: float) -> float:
    """Where the slew to ``goal`` goes on from: the angle last sent, or the motor's own ``q`` when that angle lies on its
    other side than ``goal``, or ``q`` is what is to be kept -- going on from there first turned a motor that had
    stopped short back the way it came (Codex on 3b, round 2)."""
    return q if goal == q or (goal - q) * (last - q) < 0.0 else last


class SteerPush:
    """One leg's steering. ``step`` gives the motor angle to command for the wanted one; ``as_is``: standing, it came no
    nearer with the addition given and is within AS_IS_RAD -- to be driven as it stands. Over once the wheels are driven,
    it is there, or a new move begins."""

    def __init__(self, most_rad: float = MOST_RAD) -> None:
        self.most = float(most_rad)
        self.push, self.as_is, self.top = 0.0, False, 0.0
        self.back = False  # the standing addition has not all gone back yet
        self.aim = None  # the wanted angle this standing move is judged on; None: the next step begins one
        self.t = self.best = self.nearer_at = self.pushed_at = None

    def restart(self) -> None:
        """What was waited so far does not count (no arm, no state, driven)."""
        self.aim, self.as_is = None, False

    def step(self, t: float, want: float, q: float | None, driven: bool) -> float:
        """``driven``: speed is asked or the wheels roll."""
        if q is None:
            return want + self.push  # nothing measured: nothing learnt
        off, gap = want - q, 0.0 if self.t is None else max(t - self.t, 0.0)
        self.t = t
        if driven or gap > GAP_S:
            self.restart()
        if driven:
            dt = min(gap, 0.2)
            self.back = self.back and self.push != 0.0
            if self.back or abs(off) <= SHORT_RAD or off * self.push < 0.0:
                self.push -= math.copysign(min(abs(self.push), BACK_RAD_S * dt), self.push)
            else:
                self.push = max(-self.most, min(self.most, self.push + math.copysign(HELD_RAD_S * dt, off)))
        else:
            self.back = True
            if self.aim is None or abs(want - self.aim) > AIM_RAD:
                self.aim, self.as_is = want, False
                self.best, self.nearer_at, self.pushed_at = off, t, t
                if off * self.push < 0.0:
                    self.push = 0.0  # the other way now
            elif off * self.best < 0.0 or abs(off) < abs(self.best) - NEARER_RAD:
                self.best, self.nearer_at = off, t
            if abs(off) > SHORT_RAD and t - max(self.nearer_at, self.pushed_at) >= STILL_S:
                self.push = max(-self.most, min(self.most, self.push + max(-STEP_RAD, min(STEP_RAD, off))))
                self.pushed_at = t
            self.as_is = SHORT_RAD < abs(off) <= AS_IS_RAD and (self.as_is or t - self.nearer_at >= AS_IS_S)
        self.top = max(self.top, abs(self.push))
        return want + self.push
