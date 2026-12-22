"""More duty for a wheel that falls behind while the goto client drives a DEGRADE session
(docs/plans/2026-12-23-wheel-stall-assist.md).

A DEGRADE arming's wheels are open loop: the duty is kff x the target whatever the wheel does. On the truck
(2026-12-22) the resistance rose while the duty stayed, both wheels fell to half their speed, and the next, smaller
command left them standing until the still-wheel stop. Here the host watches each wheel's counts, duty and current from
the STATEs and adds a little duty to one that turns below ``slow`` of its target:

- only while its current says the motor is held up (``held_a_per_duty``): a wheel that turns with an encoder that does
  not read draws a turning motor's current, and never gets more duty for it;
- up at ``up_per_s`` to ``max_duty`` at most, down at ``down_per_s`` once the wheel is near its target again
  (``near``), and gone at once when it reaches it, when the direction changes, at a zero command or past ``gap_s``;
- the caller's ceiling (the permit's limit and the duty cap as a wheel rate) always holds: the board never gets more
  than a command that limit allows would give it.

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
    duty_min: float = 0.05  # below it a free wheel may stand (PartsConfig.duty_min)
    up_per_s: float = 0.1
    down_per_s: float = 0.4
    max_duty: float = 0.06
    current_max_a: float = 4.5  # no more duty from here (the current watch stops at 6 A held 0.5 s)
    way_m: float = 0.001  # this far along the command is way made: the standing time starts again
    gap_s: float = 0.1
    # what a wheel let go of runs at under a duty: (duty - free_duty) / free_duty_per_rad_s, the fastest the record has
    free_duty: float = 0.02
    free_duty_per_rad_s: float = 0.065


class _Wheel:
    def __init__(self) -> None:
        self.hist: deque = deque()  # (MCU s, count, |duty|, |current| A) under one duty direction
        self.duty = 0.0  # what is added now
        self.slow_since: float | None = None
        self.mark: tuple[float, int] | None = None  # (since when, count) no way was made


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
        self._step_ns: int | None = None
        self.w = (_Wheel(), _Wheel())

    def reset(self) -> None:
        """No command: nothing added, and a slow stretch starts anew."""
        self._step_ns = None
        for w in self.w:
            w.duty, w.slow_since = 0.0, None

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
        if s.boot_id != self._boot or d != self._dir or gap:
            self._forget()
        self._boot, self._dir, self._last_t = s.boot_id, d, t
        if d == 0:
            return
        sensed = not s.fault_flags & FaultFlag.CURRENT_SENSE_INVALID
        counts = (int(s.wheel_count_left), int(s.wheel_count_right))
        for i, w in enumerate(self.w):
            amps = abs(s.current_ma[i]) / 1e3 if sensed else 0.0
            w.hist.append((t, counts[i], abs(duty[i]), amps))
            while t - w.hist[0][0] > self.cfg.slow_s:
                w.hist.popleft()
            if w.mark is None or wheel_count_delta(counts[i], w.mark[1]) * d >= self.way[i] or abs(duty[i]) < self.cfg.duty_min:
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

    def held(self, i: int) -> bool:
        """The wheel's current over its duty, on average over ``slow_s``: a held-up motor's."""
        h = self.w[i].hist
        if not h:
            return False
        duty, amps = sum(x[2] for x in h), sum(x[3] for x in h)
        return duty > 0.0 and amps / duty >= self.cfg.held_a_per_duty

    def stood_s(self, i: int) -> float:
        """How long the wheel has made no way under its duty (MCU time)."""
        w = self.w[i]
        return 0.0 if w.mark is None or not w.hist else w.hist[-1][0] - w.mark[0]

    def stalled(self) -> list[int]:
        """The wheels standing now, held up (their current says so): what a still-wheel stop is told as."""
        return [i for i in (0, 1) if self.stood_s(i) >= self.cfg.slow_s - 1e-9 and self.held(i)]

    def step(self, now_ns: int, rates, ceiling_rad_s: float) -> tuple[float, float]:
        """``rates``: the command's wheel targets (rad/s, one sign). Returns them with what is added; no wheel's
        magnitude over ``ceiling_rad_s`` by the addition."""
        c = self.cfg
        dt = 0.0 if self._step_ns is None else (now_ns - self._step_ns) / 1e9
        if not 0.0 <= dt <= c.gap_s:
            self.reset()
            dt = 0.0
        self._step_ns = now_ns
        out = []
        for i, (w, target) in enumerate(zip(self.w, rates, strict=True)):
            d, top = (1 if target > 0 else -1 if target < 0 else 0), abs(float(target))
            if d == 0 or d != self._dir or top * self.kff < c.duty_min:
                w.duty, w.slow_since = 0.0, None
                out.append(float(target))
                continue
            rate, soon = self._rate(i, c.window_s), self._rate(i, c.release_window_s)
            t = w.hist[-1][0] if w.hist else 0.0
            if rate is None or soon is None or soon >= c.near * top or (rate >= c.slow * top and w.duty == 0.0):
                w.slow_since = None
            elif w.slow_since is None:
                w.slow_since = t
            if soon is None or soon >= top:
                w.duty = 0.0
            elif soon >= c.near * top:
                w.duty = max(0.0, w.duty - c.down_per_s * dt)
            elif rate is not None and rate < c.slow * top and soon < c.slow * top and w.slow_since is not None \
                    and t - w.slow_since >= c.slow_s - 1e-9 and self.held(i) and w.hist[-1][3] < c.current_max_a:
                w.duty = min(c.max_duty, w.duty + c.up_per_s * dt)
            most = max(top, min(top + w.duty / self.kff, float(ceiling_rad_s)))
            w.duty = (most - top) * self.kff  # no more kept than was let through: it goes as soon as it may
            out.append(d * most)
        return out[0], out[1]

    def free_ceiling(self, rate_rad_s: float) -> float:
        """The wheel target whose duty would turn a wheel nothing holds at ``rate_rad_s`` (open loop turns a light wheel
        faster than asked): the most to give so a wheel let go of at once stays under the permit's speed."""
        return (self.cfg.free_duty + self.cfg.free_duty_per_rad_s * float(rate_rad_s)) / self.kff

    def view(self) -> dict | None:
        """For the record while anything is added or a wheel stands."""
        if not any(w.duty for w in self.w) and not any(self.stood_s(i) >= self.cfg.slow_s for i in (0, 1)):
            return None
        return {"duty": [round(w.duty, 4) for w in self.w], "stood_s": [round(self.stood_s(i), 2) for i in (0, 1)],
                "held": [self.held(i) for i in (0, 1)]}
