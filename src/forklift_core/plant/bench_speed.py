"""A wheel motor held at a target speed from the host (user 2026-12-02: "MT 일 때 rev/s 넣으면 그거 맞춰서 돌게").

The board counts the MT encoder at 1 kHz and every 10 ms STATE carries the accumulated count
(``wheel_count_left``/``_right``), so the speed is the count's slope over a short window and nothing is lost when the
host pauses (the 67 ms stop of 2026-11-30): the next STATE carries the whole travel. The loop runs on the host,
because the duty may change by at most SLEW duty a second (a current step reset the Jetson's 19 V on 2026-11-30):
its bandwidth is far below the 100 Hz STATE rate, and a pause shorter than the command validity (140 ms on the bench
host) leaves the last duty on.

The control: a PI on the speed error, the output kept on the target's side (0 .. cap, never a reverse brake), the
integral back-calculated so it never holds more than the output each step allows (cap, slope, end ramp), the change
per step limited to SLEW x dt, and a ramp down at SLEW before the run's end.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

SLEW = 0.5  # duty a second: the trapezoid's slope (2026-11-30)
CAP_MAX = 1.0  # the bench image's wheel limit (lim=lr1: L and R up to duty 1.0, run on 2026-12-02)
CAP_DEFAULT = 0.2
CAP_MIN = 0.0001  # the wire's step: a smaller cap would go out as 0 (the screen uses the same bound)
KP_DEFAULT = 0.002  # duty per rev/s
KI_DEFAULT = 0.02  # duty per rev (rev/s x s)
WINDOW_S = 0.1  # the speed's slope window (10 STATEs)
SETTLE_BAND = 0.05  # within 5 % of the target (at least SETTLE_MIN_RPS) ...
SETTLE_MIN_RPS = 0.5
SETTLE_HOLD_S = 0.5  # ... for this long, and to the end of the steady part: settled
STEP_DT_MAX = 0.02  # a step after a host pause moves the duty by at most two send periods' slope (Codex r1 P1)
END_MARGIN_S = 0.15  # the ramp down reaches 0 this long before the end (a pause there must not cut from a duty)
STALE_S = 0.1  # no new STATE received for this long (host time): the speed is not known
TARGET_MIN_RPS = 0.01  # below it a typing error (and the error % stays finite)
TARGET_MAX_RPS = 1000.0  # past the MT6701's rated 500 rev/s: a typing error
# the feedback checks (Codex r1 P1). The board checks the run wheel's count (an MT measuring run: refused at ARM when
# lost, its loss faulted), so a lost count ends the run there. The no-motion watch is off by default (lead
# 2026-12-02: the bench keeps STOP, link, overcurrent, driver protection and time -- a held wheel is a test, not a
# fault); its time is still reported. A wrong-way speed (a wrong count sign) still ends the run.
KP_MAX = 1.0  # duty per rev/s: past it a typing error (and the P term stays finite)
KI_MAX = 10.0  # duty per rev
NO_MOTION_DUTY = 0.08  # at or above this duty ...
NO_MOTION_RPS = 0.5  # ... a speed below this ...
NO_MOTION_S = 1.0  # ... for this long: the wheel is not turning (stalled, or no count)
WRONG_WAY_S = 0.3  # the speed against the target's sign, past WRONG_WAY_RPS, this long
WRONG_WAY_RPS = 1.0  # against the target by this much: never noise at 4096 counts a turn (Codex bench15 r4 P2: a low
                     # cap kept a wrong-signed wheel under the old 20 % mark)


def cap_e4(cap: float) -> int:
    """The cap on the wire (e4), rounded down: never past the asked cap."""
    return int(math.floor(cap * 10000 + 1e-9))


def counts_diff(a: int, b: int) -> int:
    """a - b of two 32-bit wheel counts as a signed difference (the count wraps)."""
    d = (int(a) - int(b)) & 0xFFFFFFFF
    return d - (1 << 32) if d >= 1 << 31 else d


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
    _sample_t: float | None = None  # board time of the newest sample
    _rx_s: float | None = None  # host time the newest sample was received
    _no_motion_s: float = 0.0
    _wrong_way_s: float = 0.0
    fault: str | None = None  # why the run must end: wrong_way, no_motion when watched, gain (the caller ends it)
    # bench16 (lead 2026-12-02): the board's current limit holds the output -- set by the caller each step: no
    # integral growth while ``limited``, and the output never above ``limit`` (the duty the board applied)
    limited: bool = False
    limit: float | None = None
    watch_no_motion: bool = False
    no_motion_max_s: float = 0.0  # the longest stretch at or above NO_MOTION_DUTY with no motion (reported)

    def __post_init__(self) -> None:
        if not (math.isfinite(self.target_rps) and TARGET_MIN_RPS <= abs(self.target_rps) <= TARGET_MAX_RPS):
            raise ValueError(f"target_rps: {TARGET_MIN_RPS:g} to {TARGET_MAX_RPS:g} rev/s either way")
        if not (0 < self.cap <= CAP_MAX):
            raise ValueError(f"cap: 0 < cap <= {CAP_MAX}")
        if (self.cpr < 1 or self.count_sign not in (1, -1) or not (math.isfinite(self.kp) and 0 <= self.kp <= KP_MAX)
                or not (math.isfinite(self.ki) and 0 <= self.ki <= KI_MAX)):
            raise ValueError(f"cpr >= 1, count_sign +/-1, 0 <= kp <= {KP_MAX:g}, 0 <= ki <= {KI_MAX:g}")

    @property
    def dir(self) -> int:
        return 1 if self.target_rps > 0 else -1

    def sample(self, t_us: int, count: int, rx_s: float | None = None) -> None:
        """One STATE's board time and accumulated count (the same arming; a repeat time is ignored), received at
        host time ``rx_s``."""
        t = t_us / 1e6
        if self._samples and t <= self._samples[-1][0]:
            return
        self._samples.append((t, int(count)))
        self._sample_t = t
        self._rx_s = rx_s
        while len(self._samples) > 2 and t - self._samples[1][0] >= self.window_s:
            self._samples.pop(0)
        t0, c0 = self._samples[0]
        if t - t0 >= self.window_s * 0.5:
            self.rps = self.count_sign * counts_diff(count, c0) / self.cpr / (t - t0)

    def stale(self, host_now_s: float | None) -> bool:
        """No speed yet, or no new STATE received for STALE_S of host time (Codex speed r2 P1: the board time of the
        newest STATE stands still with it)."""
        if self.rps is None or self._rx_s is None:
            return True
        return host_now_s is not None and host_now_s - self._rx_s > STALE_S

    def step(self, now_s: float, remaining_s: float, feedback_ok: bool = True) -> float:
        """The duty to send now (signed), ``remaining_s`` before the run's end: PI with anti-windup against the
        output actually allowed (cap, slope, end ramp), at most STEP_DT_MAX of slope after a pause, down to 0
        END_MARGIN_S before the end. Without valid feedback the output is held (never raised) and nothing integrates."""
        dt = 0.0 if self._last_s is None else max(0.0, now_s - self._last_s)
        self._last_s = now_s
        dt_c = min(dt, STEP_DT_MAX)
        # up by at most STEP_DT_MAX of slope after a pause; down by the time that really passed, so repeated host
        # delays can never keep the end ramp from reaching 0 (Codex speed r2 P1)
        lo = max(0.0, self._u - SLEW * dt)
        end_cap = max(0.0, remaining_s - END_MARGIN_S) * SLEW
        top = self.cap if self.limit is None else min(self.cap, max(0.0, self.limit))
        hi = max(lo, min(top, self._u + SLEW * dt_c, end_cap))
        if self.limited and self.limit is not None:
            # the board's limit wins over this loop's own fall slope: the board already cut its output, so the
            # command follows it down (Codex bench16 r1 P2: lo lifted the ceiling back to the old command)
            hi = min(self.cap, max(0.0, self.limit), self._u + SLEW * dt_c, end_cap)
            lo = min(lo, hi)
        if end_cap < self._u and self.ramp_from_s is None:
            self.ramp_from_s = now_s
        if not feedback_ok or self.rps is None:
            mag = min(self._u, hi)  # held, or brought down by the end ramp
            if end_cap < self._u:
                mag = min(max(lo, min(self._u, end_cap)), hi)  # the board's limit still wins (Codex bench16 r2 P2)
        else:
            e = self.target_rps - self.rps
            ed = e * self.dir  # positive: too slow
            p = self.kp * ed
            if not (math.isfinite(p) and math.isfinite(self._integral + ed * dt_c)):
                # judged before any clamp turns an infinity into a finite duty (Codex bench15 r3 P2): held, the run ends
                self.fault = self.fault or "speed_not_finite"
                self._u = min(self._u, hi)
                self.log.append((now_s, None, self.dir * self._u))
                return self.dir * self._u
            if self.ki > 0:
                before = self._integral
                if not self.limited:
                    self._integral += ed * dt_c
                # back-calculation: the integral never holds more than the output this step allows (Codex r2 P2)
                if p + self.ki * self._integral > hi:
                    self._integral = max(0.0, (hi - p) / self.ki)
                elif p + self.ki * self._integral < lo:
                    self._integral = max(0.0, (lo - p) / self.ki)
                self._integral = min(max(self._integral, 0.0), self.cap / self.ki)
                if self.limited:
                    self._integral = min(self._integral, before)  # never grows at the limit (r1 P2)
            mag = min(max(p + self.ki * self._integral, lo), hi)
            if not math.isfinite(mag):
                mag = 0.0
            self._watch(dt, ed)
        self._u = mag
        duty = self.dir * mag
        # the summary reads only the steps with a valid speed (Codex r2 P2)
        self.log.append((now_s, self.rps if feedback_ok else None, duty))
        return duty

    def _watch(self, dt: float, ed: float) -> None:
        """The feedback checks: a duty with no motion, or motion against the target (a wrong count sign)."""
        moving = abs(self.rps) >= NO_MOTION_RPS
        self._no_motion_s = self._no_motion_s + dt if self._u >= NO_MOTION_DUTY and not moving else 0.0
        self.no_motion_max_s = max(self.no_motion_max_s, self._no_motion_s)
        against = self.rps * self.dir < -WRONG_WAY_RPS
        self._wrong_way_s = self._wrong_way_s + dt if against else 0.0
        if self.watch_no_motion and self._no_motion_s >= NO_MOTION_S:
            self.fault = self.fault or "speed_no_motion"
        if self._wrong_way_s >= WRONG_WAY_S:
            self.fault = self.fault or "speed_wrong_way"


def summary_of(c: SpeedController) -> dict | None:
    """A controller's run summary, its steady part ending where its final ramp down began."""
    out = speed_summary(c.log, c.target_rps, steady_end_s=c.ramp_from_s)
    if out is not None:
        out["no_motion_s"] = round(c.no_motion_max_s, 3)
    return out


def speed_summary(log: list, target_rps: float, steady_end_s: float | None = None) -> dict | None:
    """The run's speed figures from its log of (t_s, rps, duty): the settle time (the first time from which the speed
    stays within SETTLE_BAND of the target, at least SETTLE_MIN_RPS, turning the target's way, for SETTLE_HOLD_S and on to the end of the steady
    part), and over the steady part after it the mean, the standard deviation and the error against the target. The
    steady part ends at ``steady_end_s`` (where the duty started its final ramp down), else at the last step."""
    rows = [(t, r, d) for t, r, d in log if r is not None]
    if len(rows) < 2:
        return None
    t0 = log[0][0]
    t_end = log[-1][0] if steady_end_s is None else steady_end_s  # the last step, valid or not (r4 P3)
    band = max(abs(target_rps) * SETTLE_BAND, SETTLE_MIN_RPS)
    # settled: the steady part's last stretch of steps all with a valid speed inside the band, SETTLE_HOLD_S or longer
    # and reaching its end -- a step without a speed breaks it, also at the end (Codex bench15 r3 P3, r4 P3); one
    # pass from the end (r4 P2: the per-step tail copy took 17 s on 90,000 steps)
    every = [(t, r) for t, r, _ in log if t <= t_end]
    steady = [(t, r) for t, r in every if r is not None]
    start = None
    for t, r in reversed(every):
        if r is None or abs(r - target_rps) > band or r * target_rps <= 0.0:
            break  # also a step not turning the target's way: the band's floor reaches past 0 (Codex bench15 r5 P2)
        start = t
    settle = start if start is not None and every and every[-1][0] - start >= SETTLE_HOLD_S else None
    after = [r for t, r in steady if settle is not None and t >= settle]
    if not after:
        after = [r for t, r in steady[len(steady) // 2:]]  # not settled: the second half, for what it is
    if not after:
        return {"target_rps": target_rps, "settled": False, "settle_s": None, "band_rps": round(band, 3),
                "mean_rps": None, "std_rps": None, "error_rps": None, "error_pct": None, "samples": 0,
                "peak_duty": round(max(abs(d) for _, _, d in log), 4)}
    mean = sum(after) / len(after)
    std = math.sqrt(sum((r - mean) ** 2 for r in after) / len(after)) if after else None
    return {"target_rps": target_rps, "settled": settle is not None,
            "settle_s": None if settle is None else round(settle - t0, 3), "band_rps": round(band, 3),
            "mean_rps": round(mean, 3), "std_rps": round(std, 3), "error_rps": round(mean - target_rps, 3),
            "error_pct": round(100.0 * (mean - target_rps) / abs(target_rps), 2),
            "samples": len(after), "peak_duty": round(max(abs(d) for _, _, d in log), 4)}
