"""How the real truck's wheels start, for the operating run (the truck records of 2026-12-21/22).

Standing, a wheel turns only once its duty is over the friction: 0.04-0.076 in the recorded starts, one wheel up to
about 20 mm of rolling before the other, 0.10 taken for a few millimetres of motion. The board's wheel PI gets there
by itself, but slowly at the operating speeds (0.06 m/s: 0.057 at once and 0.047 more a second; 0.015 m/s: 0.055 only
after 3.5 s), so a normal start looked like a dead wheel to the wheel watch (0.05 m/s apart for 0.5 s) and, crept, like
a stall to the leg watch (2 s).

``WheelStart`` tells the two apart from every STATE's counts and duty. From a stand (or a change of direction) the
truck is **starting** until both wheels turned ``turned_m`` in the commanded direction, then **running**. While it
starts:

- ``command`` asks at least ``start_mps`` (less near the leg's end and never over the permission's limit), so the duty
  climbs fast and evenly on both wheels, then the mission's own speed goes out again;
- the wheel watch is not judged, nor for ``settle_s`` after it (the speed the wound-up duty leaves), and the leg's
  stall windows wait (``holds_stall``);
- a wheel is **dead** (it or its encoder) when it has not turned although the board reports it stuck, the other wheel
  rolled ``other_m``, its own duty was ``dead_duty`` or more for ``dead_s``, or ``start_max_s`` of asking went by.

A wheel standing again while a slow speed is asked (up to ``slow_mps``, where the wheel watch sees nothing) starts
over; at a higher speed the wheel watch judges it as before. No clock is read (the STATE's own MCU time) and nothing
here is a tolerance of the task: a missed millimetre is the watches' and the tracker's, not this module's."""

from __future__ import annotations

import math
from dataclasses import dataclass

from forklift_core.mcu_link.messages import FaultFlag, wheel_count_delta

IDLE, STARTING, RUNNING = "idle", "starting", "running"
_STUCK = (int(FaultFlag.ENCODER_STUCK_L), int(FaultFlag.ENCODER_STUCK_R))


@dataclass(frozen=True)
class StartConfig:
    """Every value from the records of 2026-12-21/22 (docs/validation/2026-12-22-low-speed-start/README.md)."""

    start_mps: float = 0.09  # the goto's own least speed since goto_run5 stood at 0.042: about 0.085 duty at once
    turned_m: float = 0.002  # a stopped wheel rocks 0.4 mm; this is a turn
    advance_m: float = 0.0005  # the least step that counts as going on
    slow_mps: float = 0.05  # the wheel watch's own tolerance: a target up to it hides a dead wheel from that watch
    stand_s: float = 0.3  # no advance this long at a slow target: the wheel stands, a new start
    roll_s: float = 0.15  # no advance this long with nothing asked: the truck stands
    forget_s: float = 1.0  # a start interrupted (a wait's zero frames) for less than this goes on where it was
    settle_s: float = 0.5  # after both turned: the wheel watch is not judged yet
    other_m: float = 0.06  # the other wheel's roll with this one standing: 18 mm at most in the records, 54 mm modelled
    dead_duty: float = 0.15  # twice the greatest duty a recorded wheel needed to start (0.076)
    dead_s: float = 0.3
    start_max_s: float = 5.0  # a start asked at more than slow_mps this long without both turning
    end_left_m: float = 0.005  # nothing extra inside the leg's last 5 mm ...
    end_decel_mps2: float = 0.3  # ... and before it no more than stops there at this


def _sign(x: float) -> int:
    return (x > 0.0) - (x < 0.0)


class WheelStart:
    """``step`` every STATE (the target it is judged against: the confirmed DRIVE's speed), ``command`` at the output."""

    def __init__(self, *, wheel_radius_m, counts_per_rev, cfg: StartConfig | None = None) -> None:
        self.cfg = cfg or StartConfig()
        self.per_count = tuple(2.0 * math.pi * float(r) / float(c)
                               for r, c in zip(wheel_radius_m, counts_per_rev, strict=True))
        self.done: list = []  # the finished starts, taken by ``take_done`` for the record
        self._boot = None
        self.reset()

    def reset(self) -> None:
        """Not armed, or another boot: nothing is asked and nothing of an earlier start counts."""
        self.phase, self.sign = IDLE, 0
        self.trip: dict | None = None
        self._t: float | None = None
        self._count: list = [0, 0]
        self._pos = [0.0, 0.0]  # rolled since the reset, forward positive (m)
        self._adv = [None, None]  # per wheel: (time, position, the other's position) of its last advance
        self._target = 0.0
        self._zero_s = 0.0
        self._ran = None  # when both had turned

    # --- the feed -------------------------------------------------------------------------------------------------
    def step(self, state, target_mps: float) -> dict | None:
        """One STATE; the dead wheel's detail when one was found (once), else None."""
        c = self.cfg
        t = state.mcu_time_us / 1e6
        counts = (int(state.wheel_count_left), int(state.wheel_count_right))
        if state.boot_id != self._boot:
            self.reset()
            self._boot = state.boot_id
        if self._t is None:
            self._count, self._t = list(counts), t
        elif t <= self._t:
            return None
        dt = min(t - self._t, 0.1)  # a gap is not evidence that a duty or a request held through it
        self._t = t
        for i in (0, 1):
            self._pos[i] += wheel_count_delta(counts[i], self._count[i]) * self.per_count[i]
            self._count[i] = counts[i]
        self._target = float(target_mps)
        s = _sign(self._target)
        if self.sign:
            for i in (0, 1):
                if self._adv[i] is None or (self._pos[i] - self._adv[i][1]) * self.sign >= c.advance_m:
                    self._adv[i] = (t, self._pos[i], self._pos[1 - i])
        if s == 0:
            self._zero_s += dt
            if self.phase == RUNNING and any(t - a[0] >= c.roll_s for a in self._adv):
                self.phase = IDLE
            elif self.phase == STARTING and self._zero_s >= c.forget_s:
                self.phase = IDLE
            return None
        self._zero_s = 0.0
        if self.phase == IDLE or s != self.sign:
            self._begin(t, s)
        if self.phase == RUNNING and abs(self._target) <= c.slow_mps + 1e-9 and any(
                t - a[0] >= c.stand_s for a in self._adv):
            self._begin(t, s, again=True)
        if self.phase == STARTING:
            return self._starting(state, t, dt)
        return None

    def _begin(self, t: float, sign: int, again: bool = False) -> None:
        # a wheel that stood while the other rolled on: the other's roll counts from where this one last advanced
        others = [self._adv[i][2] if again else self._pos[1 - i] for i in (0, 1)]
        self.phase, self.sign, self.trip, self._ran = STARTING, sign, None, None
        self._began, self._asked_s = t, 0.0
        self._low = [self._pos[i] * sign for i in (0, 1)]
        self._other_from = others
        self._turned: list = [None, None]
        self._duty_s = [0.0, 0.0]
        self._adv = [(t, self._pos[i], self._pos[1 - i]) for i in (0, 1)]

    def _starting(self, state, t: float, dt: float) -> dict | None:
        c = self.cfg
        if abs(self._target) > c.slow_mps:
            self._asked_s += dt
        found = None
        for i in (0, 1):
            q, duty = self._pos[i] * self.sign, abs(int(state.duty_e4[i])) / 1e4
            self._low[i] = min(self._low[i], q)  # a wheel still rocking back starts from where it ends
            if self._turned[i] is not None:
                continue
            other = (self._pos[1 - i] - self._other_from[i]) * self.sign
            if q - self._low[i] >= c.turned_m:
                self._turned[i] = {"s": round(t - self._began, 3), "duty": round(duty, 4), "other_m": round(other, 4)}
                continue
            if duty >= c.dead_duty:
                self._duty_s[i] += dt
            why = ("board_stuck" if int(state.fault_flags) & _STUCK[i] else
                   "other_rolled" if other >= c.other_m else
                   "duty" if self._duty_s[i] >= c.dead_s - 1e-9 else
                   "time" if self._asked_s >= c.start_max_s - 1e-9 else None)
            if why is not None and found is None:
                found = {"wheel": i, "why": why, "s": round(t - self._began, 3), "duty": round(duty, 4),
                         "other_m": round(other, 4), "target_mps": round(self._target, 4)}
        if all(x is not None for x in self._turned):
            self.phase, self._ran = RUNNING, t
            self._adv = [(t, self._pos[i], self._pos[1 - i]) for i in (0, 1)]
            self.done.append({"sign": self.sign, "s": round(t - self._began, 3), "wheels": list(self._turned)})
            return None
        if found is not None and self.trip is None:
            self.trip = found
            return found
        return None

    # --- the readings ---------------------------------------------------------------------------------------------
    @property
    def starting(self) -> bool:
        return self.phase == STARTING

    def watch_waits(self) -> bool:
        """The wheel watch is not judged on this STATE: the wheels start, or just did."""
        return self.phase == STARTING or (self.phase == RUNNING and self._target != 0.0
                                          and self._t - self._ran < self.cfg.settle_s - 1e-9)

    def holds_stall(self) -> bool:
        """The leg's stall windows wait. Only for a start asked over ``slow_mps``, which a dead wheel's own limits end:
        a slower one (the last millimetres of a leg) is the stall windows' as before."""
        return self.phase == STARTING and abs(self._target) > self.cfg.slow_mps

    def command(self, speed_mps: float, *, left_m: float | None, cap_mps: float) -> float:
        """The speed to send for ``speed_mps``: at least the start's while the wheels are not both turning that way.
        ``left_m``: the way left on this leg (None: no leg, nothing raised); ``cap_mps``: the most allowed now."""
        s = _sign(float(speed_mps))
        if s == 0 or left_m is None or (self.phase == RUNNING and s == self.sign):
            return speed_mps
        c = self.cfg
        least = min(c.start_mps, float(cap_mps),
                    math.sqrt(2.0 * c.end_decel_mps2 * max(0.0, float(left_m) - c.end_left_m)))
        return speed_mps if abs(speed_mps) >= least else math.copysign(least, speed_mps)

    def take_done(self) -> list:
        out, self.done = self.done, []
        return out


__all__ = ["IDLE", "RUNNING", "STARTING", "StartConfig", "WheelStart"]
