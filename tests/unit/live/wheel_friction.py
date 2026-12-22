"""The board's wheel PI on a wheel that sticks: the unit tests' stand-in for the real truck's start (not a test module).

The PI is ``firmware/core/src/pi.c`` with the board's gains and duty slew (``board_config.c``); the wheel stands until
its duty reaches ``break_duty``, then follows ``SLOPE x (duty - DRAG)`` with a lag -- the fit of the records of
2026-12-21/22 (docs/validation/2026-12-22-low-speed-start/README.md). Friction and motor only: no truck around them."""

from __future__ import annotations

KP, KI, KFF, OUT_MAX, SLEW_PER_S = 0.02, 0.1, 0.1, 0.3, 2.0
SLOPE, DRAG, TAU_S = 22.0, 0.03, 0.08  # rad/s per duty, duty, s
STUCK_DUTY, STUCK_S, STUCK_RAD = 0.1, 0.2, 50 / 409600 * 6.283185307179586  # board_config.c enc_stuck_*
DT = 0.001


class StickyWheel:
    def __init__(self, break_duty: float, *, encoder: bool = True, motor: bool = True) -> None:
        self.break_duty, self.encoder, self.motor = float(break_duty), encoder, motor
        self.i = self.duty = self.rate = self.angle = self.read = 0.0
        self.open_loop = False  # the board judged its encoder stuck: the feed-forward alone for the arming
        self._window = [0.0] * 5
        self._stuck = None

    def reset(self) -> None:
        self.i = self.duty = 0.0
        self.open_loop, self._stuck = False, None

    def step(self, target: float, dt: float = DT) -> None:
        lo, hi = max(-OUT_MAX, self.duty - SLEW_PER_S * dt), min(OUT_MAX, self.duty + SLEW_PER_S * dt)
        e = target - self.measured
        if self.open_loop:
            u = KFF * target
        else:
            u = KFF * target + KP * e + self.i
            if not ((u > hi and e > 0.0) or (u < lo and e < 0.0)):
                self.i += KI * e * dt
            u = KFF * target + KP * e + self.i
        self.duty = min(hi, max(lo, u))
        if not self.motor or (self.rate == 0.0 and abs(self.duty) < self.break_duty):
            self.rate = 0.0
        else:
            free = SLOPE * max(0.0, abs(self.duty) - DRAG) * (1.0 if self.duty > 0.0 else -1.0)
            self.rate += (free - self.rate) / TAU_S * dt
            if abs(self.rate) < 0.01 and abs(self.duty) < self.break_duty:
                self.rate = 0.0
        self.angle += self.rate * dt
        seen = self.rate if self.encoder else 0.0
        self.read += seen * dt
        self._window = self._window[1:] + [seen]
        self._judge(dt)

    def _judge(self, dt: float) -> None:
        if abs(self.duty) < STUCK_DUTY:
            self._stuck = None
        elif self._stuck is None or abs(self.read - self._stuck[1]) >= STUCK_RAD:
            self._stuck = [0.0, self.read]
        else:
            self._stuck[0] += dt
            if self._stuck[0] >= STUCK_S:
                self.open_loop = True

    @property
    def measured(self) -> float:
        return sum(self._window) / len(self._window)
