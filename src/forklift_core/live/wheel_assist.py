"""More duty for a wheel that falls behind while the goto client drives a DEGRADE session
(docs/plans/2026-12-23-wheel-stall-assist.md).

A DEGRADE arming's wheels are open loop: the duty is kff x the target whatever the wheel does. On the truck
(2026-12-22) the resistance rose while the duty stayed, both wheels fell to half their speed, and the next, smaller
command left them standing until the still-wheel stop. Here the host watches each wheel's counts, duty and current from
the STATEs and adds a little duty to one that turns below ``slow`` of its target:

- only while its current says the motor is held up (``held_a_per_duty``; ``stood_a_per_duty`` for a wheel whose counts
  stand): a wheel that turns with an encoder that does not read draws a turning motor's current, and never gets more
  duty for it. Without a current reading nothing is added;
- up at ``up_per_s`` to ``max_duty`` at most, down at ``down_per_s`` once the wheel is near its target again
  (``near``) or the command is on its way down (``easing``), and gone at once when it reaches it, when the direction
  changes, at a zero command or past ``gap_s``;
- each wheel's own ceiling (its rate at the permitted speed on this turn, as ``free_ceiling`` has it, and the duty cap)
  holds: a wheel let go of at once turns no faster than the permit lets it;
- but for a wheel that **starts**: one that stands (a slow permit before something near, a load, a sill) gets more until it
  turns as fast as asked or its motor draws ``start_max_a``: no duty is its bound, as the operating run's board has none
  (2026-12-27: 0.085 m/s and less started none of 95 before a wall, and the drive ended with a person called). For
  ``start_s`` at most (``PartsConfig.goto_held_s``). The permit's speed stays what is asked for; ``test_a_wheel_that_starts_under_a_slow_permit``
  has what it runs past it when it comes loose.

Nothing here lifts a stop: the current watch, the duty cap and the still-wheel time are as they were, and
``stood_s`` is what the last one is told by (a wheel that made no way, whatever its counts tremble).
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from forklift_core.mcu_link.messages import FaultFlag, wheel_count_delta


@dataclass(frozen=True)
class AssistConfig:
    """From the truck's records of 2026-12-22 (256 s driven at duties of 0.06 and more): a turning wheel never read
    below half its target over 0.1 s but in the one stall, and drew 5-20 A per duty on average; standing, 35-36."""

    slow: float = 0.5
    near: float = 0.8
    slow_s: float = 0.15
    window_s: float = 0.1  # the rate that says slow
    release_window_s: float = 0.03  # the rate that says it turns again: the sooner, the shorter the jump
    held_a_per_duty: float = 21.0
    stood_a_per_duty: float = 28.0  # counts that stand: a stood motor's own (a turning one with much friction drew 22)
    stood_rad_s: float = 0.05
    # nothing is given under it, on the mean of the two wheels: 0.05 m/s, under which a permit is a hold (goto_drive.BLOCKED_LIMIT_MPS)
    duty_min: float = 0.0394
    up_per_s: float = 0.1
    down_per_s: float = 0.4
    jump: float = 1.2  # a wheel that starts: a little over its target the duty comes down, from here on it goes at once
    max_duty: float = 0.06
    start: bool = True  # more for a wheel that stands, by its current alone
    current_max_a: float = 4.5  # no more duty from here (the current watch stops at 6 A held 0.5 s)
    # ... for a wheel that starts: with what is on its way to the board 5.4 A, a stood motor's at the operating run's 0.15
    start_max_a: float = 5.2
    way_m: float = 0.001  # this far along the command is way made: the standing time starts again
    gap_s: float = 0.1
    # a stand this short (a scan a moment late, its permit back at once) forgets nothing (2026-12-24: the permit came and
    # went for 80 s, and the start began anew each time): with the next command the same way a wheel still held gets again
    # what it had, once it is seen to stand ``still_s`` under a duty that turns a free one; one come loose meanwhile gets none
    keep_s: float = 1.0
    still_s: float = 0.08
    # what a wheel let go of runs at under a duty: (duty - free_duty) / free_duty_per_rad_s, the fastest the record has
    free_duty: float = 0.02
    free_duty_per_rad_s: float = 0.065


class _Wheel:
    def __init__(self) -> None:
        self.hist: deque = deque()  # (MCU s, count, |duty|, |current| A) under one duty direction
        self.duty = 0.0  # what is added now
        self.slow_since: float | None = None
        self.mark: tuple[float, int] | None = None  # (since when, count) no way was made
        self.again = False  # starting again after a moment's stand: ``duty`` is kept, not given
        self.went = False  # made way since then
        self.starts = False  # it stood, held up, and does not turn as asked yet
        self.given = 0.0  # the most given since then (rad/s): a command that grows meanwhile comes out of what was added


class WheelAssist:
    """Feed every STATE (``on_state``); ``step`` once a cycle for a nonzero command, ``reset`` for any other."""

    def __init__(self, *, kff: float, radius_m, counts_per_rev, duty_sign, cfg: AssistConfig | None = None) -> None:
        self.cfg = AssistConfig() if cfg is None else cfg
        self.kff = float(kff)
        self.duty_sign = tuple(int(s) for s in duty_sign)
        self.rad = tuple(2.0 * math.pi / float(c) for c in counts_per_rev)
        self.way = tuple(self.cfg.way_m / float(r) / k for r, k in zip(radius_m, self.rad, strict=True))  # counts
        self._boot: int | None = None
        self._dir = 0  # the direction the board drives in, by its applied duty
        self._last_t: float | None = None
        self._stood: tuple | None = None  # (since when, the way before): the board's duty at zero
        self._still_ns: int | None = None  # no command since
        self._way = 0  # the last command's
        self._again_ns: int | None = None  # commanded again since, after a moment's stand
        self._fresh = True  # the board was seen letting go since then: its counts are of the new start
        self._step_ns: int | None = None
        self._sensed = True
        self.w = (_Wheel(), _Wheel())

    def pause(self, now_ns: int) -> None:
        """No command for now: nothing is given, and past ``keep_s`` it is forgotten."""
        self._step_ns = None
        if self._still_ns is None:
            self._still_ns, self._fresh = now_ns, False
            for w in self.w:
                w.again, w.went = True, False
        if not 0 <= now_ns - self._still_ns <= self.cfg.keep_s * 1e9:
            self.reset()

    def reset(self) -> None:
        """Nothing added, and a slow stretch starts anew."""
        self._step_ns = self._stood = self._again_ns = self._still_ns = None
        self._way, self._fresh = 0, True
        for w in self.w:
            w.duty, w.slow_since, w.again, w.went, w.starts = 0.0, None, False, False, False

    def _forget(self) -> None:
        self.reset()
        for w in self.w:
            w.hist.clear()
            w.mark = None

    def on_state(self, s) -> None:
        t = s.mcu_time_us / 1e6
        duty = [s.duty_e4[w] / 1e4 * self.duty_sign[w] for w in (0, 1)]
        d = 1 if duty[0] > 0.0 and duty[1] > 0.0 else -1 if duty[0] < 0.0 and duty[1] < 0.0 else 0
        gap = self._last_t is not None and not 0.0 < t - self._last_t <= self.cfg.gap_s
        if s.boot_id == self._boot and not gap and d == 0 and self._dir != 0:
            self._stood = t, self._dir
        back = self._stood is not None and not gap and s.boot_id == self._boot and t - self._stood[0] <= self.cfg.keep_s \
            and d in (0, self._stood[1])
        if back:
            if d != self._dir:  # the counts under a duty are a new stretch's, what was found before stands
                for w in self.w:
                    w.hist.clear()
                    w.mark = None
            if d != 0:
                self._stood = None
        elif s.boot_id != self._boot or d != self._dir or gap or self._stood is not None:
            self._forget()
        self._boot, self._dir, self._last_t = s.boot_id, d, t
        low = (abs(duty[0]) + abs(duty[1])) / 2.0 < self.cfg.duty_min
        self._fresh = self._fresh or low
        if d == 0:
            return
        self._sensed = not s.fault_flags & FaultFlag.CURRENT_SENSE_INVALID
        if not self._sensed:
            for w in self.w:
                w.hist.clear()  # held up or not is not known: a new stretch once the current reads again
        counts = (int(s.wheel_count_left), int(s.wheel_count_right))
        for i, w in enumerate(self.w):
            amps = abs(s.current_ma[i]) / 1e3
            if self._sensed:
                w.hist.append((t, counts[i], abs(duty[i]), amps))
                while t - w.hist[0][0] > self.cfg.slow_s:
                    w.hist.popleft()
            way = w.mark is not None and wheel_count_delta(counts[i], w.mark[1]) * d >= self.way[i]
            w.went = w.went or (way and self._fresh)
            if w.mark is None or way or low:
                w.mark = (t, counts[i])

    def _rate(self, i: int, over_s: float) -> float | None:
        """rad/s along the duty over the last ``over_s``; None: not seen that long."""
        h = self.w[i].hist
        if not h:
            return None
        t, c = h[-1][:2]
        first = next((x for x in reversed(h) if t - x[0] >= over_s - 1e-9), None)
        if first is None:
            return None
        return wheel_count_delta(c, first[1]) * self._dir * self.rad[i] / (t - first[0])

    def held(self, i: int, over_s: float = math.inf) -> bool:
        """The wheel's current over its duty, on average over ``slow_s`` (``over_s`` where that is less): a held-up motor's."""
        h = self.w[i].hist
        h = [x for x in h if h[-1][0] - x[0] <= over_s]
        rate = self._rate(i, self.cfg.window_s)
        if rate is None or not self._sensed:
            return False
        duty, amps = sum(x[2] for x in h), sum(x[3] for x in h)
        need = self.cfg.stood_a_per_duty if abs(rate) < self.cfg.stood_rad_s else self.cfg.held_a_per_duty
        return duty > 0.0 and amps / duty >= need

    def stood_s(self, i: int) -> float:
        """How long the wheel has made no way under its duty (MCU time)."""
        w = self.w[i]
        return 0.0 if w.mark is None or not w.hist else w.hist[-1][0] - w.mark[0]

    def stalled(self, for_s: float | None = None) -> list[int]:
        """The wheels standing now, held up (their current says so): what a still-wheel stop is told as."""
        for_s, over_s = (self.cfg.slow_s, math.inf) if for_s is None else (for_s, for_s / 2)
        return [i for i in (0, 1) if self.stood_s(i) >= for_s - 1e-9 and self.held(i, over_s)]

    def wants(self) -> bool:
        """A wheel is behind, or has duty added: the permit is asked how fast the truck may go, not only this command."""
        return any(w.duty > 0.0 or w.slow_since is not None for w in self.w)

    def step(self, now_ns: int, rates, ceilings, easing: bool = False, cap_rad_s: float = math.inf) -> tuple[float, float]:
        """``rates``: the command's wheel targets (rad/s, one sign). Returns them with what is added; no wheel's
        magnitude over its own of ``ceilings`` by the addition (one that starts: over ``cap_rad_s``).
        ``easing``: the command comes down to a slower one."""
        c = self.cfg
        way = 1 if rates[0] > 0 else -1 if rates[0] < 0 else 0
        if self._still_ns is not None:
            if way != self._way or now_ns - self._still_ns > c.keep_s * 1e9:
                self.reset()
            else:
                self._again_ns, self._still_ns = now_ns, None
        elif self._again_ns is not None and now_ns - self._again_ns > c.keep_s * 1e9:
            if any(w.again for w in self.w):
                self.reset()
            self._again_ns = None
        self._way = way
        dt = 0.0 if self._step_ns is None else (now_ns - self._step_ns) / 1e9
        if not 0.0 <= dt <= c.gap_s:
            self.reset()
            dt = 0.0
        self._step_ns = now_ns
        out = []
        low = (abs(float(rates[0])) + abs(float(rates[1]))) / 2.0 * self.kff < c.duty_min - 0.5e-4  # as a STATE tells it (e4); of a turn's two wheels
        for i, (w, target) in enumerate(zip(self.w, rates, strict=True)):  # the inner one starts with the outer one
            d, top = (1 if target > 0 else -1 if target < 0 else 0), abs(float(target))
            if w.again and w.went:  # it turns by itself
                w.again, w.duty, w.slow_since, w.starts = False, 0.0, None, False
            if w.again and (self._dir != d or not self._fresh or low or self.stood_s(i) < c.still_s - 1e-9):
                out.append(float(target))
                continue
            if d == 0 or d != self._dir or low or not self._sensed:
                w.duty, w.slow_since, w.starts = 0.0, None, False
                out.append(float(target))
                continue
            rate, soon = self._rate(i, c.window_s), self._rate(i, c.release_window_s)
            t = w.hist[-1][0] if w.hist else 0.0
            if soon is not None and soon >= (c.jump * top if w.starts and w.duty > 0.0 else top):
                w.starts = False
            elif rate is not None and abs(rate) < c.stood_rad_s and self.held(i):
                w.starts = True
            near = top if w.starts else c.near * top  # what made it start keeps it going: it is held until it turns as fast as asked
            if rate is None or soon is None:
                w.slow_since = w.slow_since if w.again else None
            elif soon >= near or (rate >= c.slow * top and w.duty == 0.0):
                w.slow_since = None
            elif w.slow_since is None:
                w.slow_since = t
            w.again = w.again and rate is None
            starts, grown = w.starts and c.start, 0.0
            if soon is None or (soon >= top and not w.starts):
                w.duty = 0.0
            elif soon >= near or easing or (rate is not None and abs(rate) < c.stood_rad_s and not self.held(i)):
                w.duty = max(0.0, w.duty - c.down_per_s * dt)
            elif rate is not None and rate < c.slow * top and soon < c.slow * top and w.slow_since is not None \
                    and t - w.slow_since >= c.slow_s - 1e-9 and self.held(i) and w.hist[-1][3] < (c.start_max_a if starts else c.current_max_a):
                w.duty = min(math.inf if starts else c.max_duty, w.duty + c.up_per_s * dt)
                grown = c.up_per_s * dt / self.kff
            ceiling = max(float(ceilings[i]), cap_rad_s if starts else 0.0)
            if starts and w.given:
                ceiling = min(ceiling, w.given + grown)
            most = max(top, min(top + w.duty / self.kff, ceiling))
            w.given = max(w.given, most) if starts else 0.0
            w.duty = (most - top) * self.kff  # no more kept than was let through: it goes as soon as it may
            out.append(d * most)
        return out[0], out[1]

    def ceilings(self, rates, permitted, cap_rad_s: float) -> list:
        """The most to give each wheel (rad/s as a target): what turns it, held by nothing, at its own ``permitted``
        rate; less by as much as the other's own command would already turn that one past its (the axle's speed is
        the two's mean); and never over ``cap_rad_s``."""
        over = [max(0.0, self.free_rate(w) - abs(p)) for w, p in zip(rates, permitted, strict=True)]
        left = [abs(p) - over[1 - i] for i, p in enumerate(permitted)]
        return [min(float(cap_rad_s), p, self.free_ceiling(p)) for p in left]

    def free_ceiling(self, rate_rad_s: float) -> float:
        """The wheel target whose duty would turn a wheel nothing holds at ``rate_rad_s`` (open loop turns a light wheel
        faster than asked): the most to give so a wheel let go of at once stays under the permit's speed."""
        return (self.cfg.free_duty + self.cfg.free_duty_per_rad_s * float(rate_rad_s)) / self.kff

    def free_rate(self, target_rad_s: float) -> float:
        """``free_ceiling``'s inverse: what a wheel nothing holds turns at under that target's duty."""
        return max(0.0, (self.kff * abs(float(target_rad_s)) - self.cfg.free_duty) / self.cfg.free_duty_per_rad_s)

    def view(self) -> dict | None:
        """For the record while anything is added or a wheel stands."""
        if not any(w.duty for w in self.w) and not any(self.stood_s(i) >= self.cfg.slow_s for i in (0, 1)):
            return None
        return {"duty": [round(w.duty, 4) for w in self.w], "stood_s": [round(self.stood_s(i), 2) for i in (0, 1)],
                "held": [self.held(i) for i in (0, 1)]}
