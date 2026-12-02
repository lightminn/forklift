"""A wheel motor held at a target speed from the host (user 2026-12-02: "MT 일 때 rev/s 넣으면 그거 맞춰서 돌게").

The board counts the MT encoder at 1 kHz and every 10 ms STATE carries the accumulated count
(``wheel_count_left``/``_right``), so the speed is the count's slope over a short window and nothing is lost when the
host pauses (the 67 ms stop of 2026-11-30): the next STATE carries the whole travel. The loop runs on the host,
because the duty may change by at most SLEW duty a second (a current step reset the Jetson's 19 V on 2026-11-30):
its bandwidth is far below the 100 Hz STATE rate, and a pause shorter than the command validity (140 ms on the bench
host) leaves the last duty on.

The control: a PI on the speed error, the output kept on the target's side (0 .. cap, never a reverse brake), the
integral clamped to the cap and frozen while the output is held at the cap or the slew (anti-windup), the change per
step limited to SLEW x dt, and a ramp down at SLEW before the run's end.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

SLEW = 0.5  # duty a second: the trapezoid's slope (2026-11-30)
CAP_MAX = 1.0  # the bench image's wheel limit (lim=lr1: L and R up to duty 1.0, run on 2026-12-02)
CAP_DEFAULT = 0.2
KP_DEFAULT = 0.002  # duty per rev/s
KI_DEFAULT = 0.02  # duty per rev (rev/s x s)
WINDOW_S = 0.1  # the speed's slope window (10 STATEs)
SETTLE_BAND = 0.05  # within 5 % of the target (at least SETTLE_MIN_RPS) ...
SETTLE_MIN_RPS = 0.5
SETTLE_HOLD_S = 0.5  # ... for this long, and to the end of the steady part: settled


@dataclass
class SpeedController:
    target_rps: float  # signed: the sign is the direction
    cpr: int  # counts per motor shaft turn
    kp: float = KP_DEFAULT
    ki: float = KI_DEFAULT
    cap: float = CAP_DEFAULT
    count_sign: int = 1  # the count's sign for a positive duty
    window_s: float = WINDOW_S
    _samples: list = field(default_factory=list)  # (t_s on the board's clock, count)
    _integral: float = 0.0  # rev
    _u: float = 0.0
    _last_s: float | None = None
    rps: float | None = None
    log: list = field(default_factory=list)  # (t_s, rps, duty) at each duty step
    ramp_from_s: float | None = None  # when the end's ramp down began (the steady part ends there)

    def __post_init__(self) -> None:
        if not (math.isfinite(self.target_rps) and self.target_rps != 0):
            raise ValueError("target_rps: a non-zero finite number")
        if not (0 < self.cap <= CAP_MAX):
            raise ValueError(f"cap: 0 < cap <= {CAP_MAX}")
        if self.cpr < 1 or self.count_sign not in (1, -1) or self.kp < 0 or self.ki < 0:
            raise ValueError("cpr >= 1, count_sign +/-1, kp and ki >= 0")

    @property
    def dir(self) -> int:
        return 1 if self.target_rps > 0 else -1

    def sample(self, t_us: int, count: int) -> None:
        """One STATE's board time and accumulated count (the same arming; a repeat time is ignored)."""
        t = t_us / 1e6
        if self._samples and t <= self._samples[-1][0]:
            return
        self._samples.append((t, int(count)))
        while len(self._samples) > 2 and t - self._samples[1][0] >= self.window_s:
            self._samples.pop(0)
        t0, c0 = self._samples[0]
        if t - t0 >= self.window_s * 0.5:
            self.rps = self.count_sign * (count - c0) / self.cpr / (t - t0)

    def step(self, now_s: float, remaining_s: float) -> float:
        """The duty to send now (signed), ``remaining_s`` before the run's end: PI, anti-windup, slew, ramp-down."""
        dt = 0.0 if self._last_s is None else max(0.0, now_s - self._last_s)
        self._last_s = now_s
        e = self.target_rps - (self.rps if self.rps is not None else 0.0)
        p = self.kp * e * self.dir  # on the target's side
        trial_i = self._integral + e * dt * self.dir
        want = p + self.ki * trial_i
        held = want > self.cap or want < 0.0
        if not held or (want > self.cap and e * self.dir < 0) or (want < 0 and e * self.dir > 0):
            self._integral = trial_i  # integrate unless that drives further into a held output
        if self.ki > 0:
            self._integral = min(max(self._integral, 0.0), self.cap / self.ki)
        want = min(max(p + self.ki * self._integral, 0.0), self.cap)
        end_cap = max(0.0, remaining_s) * SLEW  # down to 0 at the end, at the slope
        if end_cap < max(want, self._u) and self.ramp_from_s is None:
            self.ramp_from_s = now_s
        want = min(want, end_cap)
        step = SLEW * dt
        mag = min(max(want, self._u - step), self._u + step)
        self._u = mag
        duty = self.dir * mag
        self.log.append((now_s, self.rps, duty))
        return duty


def summary_of(c: SpeedController) -> dict | None:
    """A controller's run summary, its steady part ending where its final ramp down began."""
    return speed_summary(c.log, c.target_rps, steady_end_s=c.ramp_from_s)


def speed_summary(log: list, target_rps: float, steady_end_s: float | None = None) -> dict | None:
    """The run's speed figures from its log of (t_s, rps, duty): the settle time (the first time from which the speed
    stays within SETTLE_BAND of the target, at least SETTLE_MIN_RPS, for SETTLE_HOLD_S and on to the end of the steady
    part), and over the steady part after it the mean, the standard deviation and the error against the target. The
    steady part ends at ``steady_end_s`` (where the duty started its final ramp down), else at the last step."""
    rows = [(t, r, d) for t, r, d in log if r is not None]
    if len(rows) < 2:
        return None
    t0 = log[0][0]
    t_end = rows[-1][0] if steady_end_s is None else steady_end_s
    steady = [(t, r) for t, r, _ in rows if t <= t_end]
    band = max(abs(target_rps) * SETTLE_BAND, SETTLE_MIN_RPS)
    settle = None
    for i, (t, _r) in enumerate(steady):
        tail = steady[i:]
        if tail[-1][0] - t >= SETTLE_HOLD_S and all(abs(r - target_rps) <= band for _, r in tail):
            settle = t
            break
    after = [r for t, r in steady if settle is not None and t >= settle]
    if not after:
        after = [r for t, r in steady[len(steady) // 2:]]  # not settled: the second half, for what it is
    mean = sum(after) / len(after)
    std = math.sqrt(sum((r - mean) ** 2 for r in after) / len(after)) if after else None
    return {"target_rps": target_rps, "settled": settle is not None,
            "settle_s": None if settle is None else round(settle - t0, 3), "band_rps": round(band, 3),
            "mean_rps": round(mean, 3), "std_rps": round(std, 3), "error_rps": round(mean - target_rps, 3),
            "error_pct": round(100.0 * (mean - target_rps) / abs(target_rps), 2),
            "samples": len(after), "peak_duty": round(max(abs(d) for _, _, d in log), 4)}
