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
- the wheel watch is not judged while something is asked, nor for ``settle_s`` after it (the speed the wound-up duty
  leaves), and the leg's stall windows wait (``holds_stall``);
- a wheel is **dead** (it or its encoder) when it has not turned although the board reports it stuck, the other wheel
  rolled ``other_m`` (of this one's own share on a curve), its own duty was ``dead_duty`` or more for ``dead_s`` while
  it did not creep, or ``start_max_s`` of asking went by; or when it rolled ``against_m`` back, turned before or not.
  What it let the other wheel roll and its duty's time are kept over the waits between starts the same way, until it
  turns. A wheel creeps while it gains ``creep_m`` and ``creep_share`` of what is asked: after a curve the two wheels'
  duties push against each other, up to the board's limit, with both turning.

A wheel standing again while a slow speed is asked of it (up to ``slow_mps``, where the wheel watch sees nothing) starts
over. So does one found standing within ``restart_s`` of asking more again, after a stop or a slow stretch: the wheels
take 0.1-0.2 s to coast to a stand, so a wait of about 0.3 s ends with them only just standing. Later, at a higher
speed, the wheel watch judges a standing wheel as before. No clock is read (the STATE's own MCU time) and nothing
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
    roll_s: float = 0.15  # no advance this long with nothing asked, or just asked more again: the truck stands
    restart_s: float = 0.5  # "just": the coast to a stand and roll_s, and no later than the wheel watch's own hold
    forget_s: float = 1.0  # a start interrupted (a wait's zero frames) for less than this goes on where it was
    settle_s: float = 0.5  # after both turned: the wheel watch is not judged yet
    other_m: float = 0.06  # the other wheel's roll with this one standing: 18 mm at most in the records, 54 mm modelled
    share_min: float = 0.8  # the least part of the other's roll that is this wheel's (0.82 on the sharpest curve)
    against_m: float = 0.03  # rolled against the command: more than the 1-2 cm a turning wheel coasts to a stand
    dead_duty: float = 0.15  # twice the greatest duty a recorded wheel needed to start (0.076)
    dead_s: float = 0.3
    creep_m: float = 0.0001  # the least way that counts as a creep ...
    creep_share: float = 0.05  # ... and its part of the way asked meanwhile (a mock day's leg end: 0.25-0.3)
    start_max_s: float = 5.0  # a start asked at more than slow_mps this long without both turning
    end_left_m: float = 0.005  # nothing extra inside the leg's last 5 mm ...
    end_decel_mps2: float = 0.3  # ... and before it no more than stops there at this


# Less is no request: a tracker's slew to a leg's end can leave 1e-17 m/s of the old leg's way on the tick it goes over to
# the next leg, whose whole length is then the way left (Codex 2026-12-22 on the standing steer's plan, P2-5).
LEAST_ASKED_MPS = 1e-6


def _sign(x: float) -> int:
    return (x > 0.0) - (x < 0.0)


class WheelStart:
    """``step`` every STATE (the target it is judged against: the confirmed DRIVE's speed), ``command`` at the output."""

    def __init__(self, *, wheel_radius_m, counts_per_rev, cfg: StartConfig | None = None) -> None:
        self.cfg = cfg or StartConfig()
        self.radius_m = tuple(float(r) for r in wheel_radius_m)
        self.per_count = tuple(2.0 * math.pi * r / float(c)
                               for r, c in zip(self.radius_m, counts_per_rev, strict=True))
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
        self._other = [(0.0, 0.0), (0.0, 0.0)]  # per wheel: the other's roll since the reset, and its share of it
        self._share = [1.0, 1.0]  # per wheel: its part of what the other rolls, as last asked
        self._adv = [None, None]  # per wheel: (time, position, the other's roll and its share) of its last advance
        self._target = 0.0
        self._zero_s = 0.0
        self._each = (0.0, 0.0)  # the wheels' own targets (m/s)
        self._from = [0.0, 0.0]  # per wheel, the creep's mark: where it was, ...
        self._wanted = [0.0, 0.0]  # ... the way asked of it since, ...
        self._gained = [False, False]  # ... and whether this start gained something yet
        self._slow_t = [None, None]  # per wheel: the last STATE asked nothing or a slow speed of it
        self._turned: list = [None, None]  # the start's: per wheel its detail once it turned
        self._ran = None  # when both had turned

    # --- the feed -------------------------------------------------------------------------------------------------
    def step(self, state, target_mps: float, wheels_rad_s=None) -> dict | None:
        """One STATE; the dead wheel's detail when one was found (once), else None. ``target_mps``: the axle's;
        ``wheels_rad_s``: each wheel's own on a curve (None: both the axle's)."""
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
        rolled = [wheel_count_delta(counts[i], self._count[i]) * self.per_count[i] for i in (0, 1)]
        self._count = list(counts)
        self._target = float(target_mps)
        s = _sign(self._target)
        self._each = (self._target, self._target) if wheels_rad_s is None else tuple(
            float(w) * r for w, r in zip(wheels_rad_s, self.radius_m, strict=True))
        slow = [abs(v) <= c.slow_mps + 1e-9 for v in self._each]
        for i in (0, 1):
            if slow[i]:
                self._slow_t[i] = t
            if self._each[1 - i]:
                self._share[i] = max(c.share_min, min(1.0, self._each[i] / self._each[1 - i]))
            self._pos[i] += rolled[i]
            self._other[i] = (self._other[i][0] + rolled[1 - i], self._other[i][1] + rolled[1 - i] * self._share[i])
        if self.sign:
            for i in (0, 1):
                if self._adv[i] is None or (self._pos[i] - self._adv[i][1]) * self.sign >= c.advance_m:
                    self._adv[i] = (t, self._pos[i], self._other[i])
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
        if self.phase == RUNNING and any(
                t - self._adv[i][0] >= (c.stand_s if slow[i] else c.roll_s)
                and self._slow_t[i] is not None and t - self._slow_t[i] <= c.restart_s + 1e-9 for i in (0, 1)):
            self._begin(t, s)
        if self.phase == STARTING:
            return self._starting(state, t, dt)
        return None

    def _begin(self, t: float, sign: int) -> None:
        if sign != self.sign:
            self._low = [self._pos[i] * sign for i in (0, 1)]
            self._other_from = list(self._other)
            self._duty_s = [0.0, 0.0]
            self._mark(0, self._low[0])
            self._mark(1, self._low[1])
        else:
            for i in (0, 1):
                if self._turned[i] is None:
                    continue  # it never turned since an earlier start this way: that start's evidence goes on
                self._low[i], self._duty_s[i] = self._pos[i] * sign, 0.0
                self._mark(i, self._low[i])
                self._other_from[i] = self._adv[i][2]  # the other's roll since this one last advanced
        self.phase, self.sign, self.trip, self._ran = STARTING, sign, None, None
        self._began, self._asked_s = t, 0.0
        self._high = [self._pos[i] * sign for i in (0, 1)]
        self._turned = [None, None]
        self._adv = [(t, self._pos[i], self._other[i]) for i in (0, 1)]

    def _mark(self, i: int, q: float, gained: bool = False) -> None:
        self._from[i], self._wanted[i], self._gained[i] = q, 0.0, gained

    def _creep(self, i: int, q: float, dt: float) -> None:
        """The duty's time starts again whenever the wheel gained its part of the way asked since the last mark. The mark
        goes back with the wheel until something was gained; after that only for more than a rock (``advance_m``), so a
        standing wheel's rocking to and fro gains nothing twice."""
        c = self.cfg
        self._wanted[i] += abs(self._each[i]) * dt
        if q < self._from[i] and (not self._gained[i] or self._from[i] - q > c.advance_m):
            self._mark(i, q)
        elif q - self._from[i] >= max(c.creep_m, c.creep_share * self._wanted[i]):
            self._duty_s[i] = 0.0
            self._mark(i, q, gained=True)

    def _starting(self, state, t: float, dt: float) -> dict | None:
        c = self.cfg
        if abs(self._target) > c.slow_mps:
            self._asked_s += dt
        found = None
        for i in (0, 1):
            q, duty = self._pos[i] * self.sign, abs(int(state.duty_e4[i])) / 1e4
            self._low[i] = min(self._low[i], q)  # a wheel still rocking back starts from where it ends
            self._creep(i, q, dt)
            self._high[i] = max(self._high[i], q)
            against = self._high[i] - q >= c.against_m  # one that turned already too: it waits for the other
            if self._turned[i] is not None and not against:
                continue
            other, share = ((now - was) * self.sign for now, was in zip(self._other[i], self._other_from[i], strict=True))
            if q - self._low[i] >= c.turned_m and not against:
                self._turned[i] = {"s": round(t - self._began, 3), "duty": round(duty, 4), "other_m": round(other, 4)}
                continue
            if duty >= c.dead_duty:
                self._duty_s[i] += dt
            why = ("against" if against else
                   "board_stuck" if int(state.fault_flags) & _STUCK[i] else
                   "other_rolled" if share >= c.other_m else
                   "duty" if self._duty_s[i] >= c.dead_s - 1e-9 else
                   "time" if self._asked_s >= c.start_max_s - 1e-9 else None)
            if why is not None and found is None:
                found = {"wheel": i, "why": why, "s": round(t - self._began, 3), "duty": round(duty, 4),
                         "other_m": round(other, 4), "target_mps": round(self._target, 4)}
        if found is None and all(x is not None for x in self._turned):
            self.phase, self._ran = RUNNING, t
            self._adv = [(t, self._pos[i], self._other[i]) for i in (0, 1)]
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
        """The wheel watch is not judged on this STATE: something is asked and the wheels start, or just did."""
        return self._target != 0.0 and (self.phase == STARTING or (
            self.phase == RUNNING and self._t - self._ran < self.cfg.settle_s - 1e-9))

    def holds_stall(self) -> bool:
        """The leg's stall windows wait. Only for a start asked over ``slow_mps``, which a dead wheel's own limits end:
        a slower one (the last millimetres of a leg) is the stall windows' as before."""
        return self.phase == STARTING and abs(self._target) > self.cfg.slow_mps

    def command(self, speed_mps: float, *, left_m: float | None, cap_mps: float) -> float:
        """The speed to send for ``speed_mps``: at least the start's while the wheels are not both turning that way.
        ``left_m``: the way left on this leg (None: no leg, nothing raised); ``cap_mps``: the most allowed now."""
        s = _sign(float(speed_mps))
        if abs(speed_mps) < LEAST_ASKED_MPS or left_m is None or (self.phase == RUNNING and s == self.sign):
            return speed_mps
        c = self.cfg
        least = min(c.start_mps, float(cap_mps),
                    math.sqrt(2.0 * c.end_decel_mps2 * max(0.0, float(left_m) - c.end_left_m)))
        return speed_mps if abs(speed_mps) >= least else math.copysign(least, speed_mps)

    def take_done(self) -> list:
        out, self.done = self.done, []
        return out


__all__ = ["IDLE", "RUNNING", "STARTING", "StartConfig", "WheelStart"]
