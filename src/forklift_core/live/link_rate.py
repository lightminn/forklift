"""The MCU clock-rate guard of a link's delay bound, for the autonomy and observe runs
(docs/plans/2026-12-10-rate-guard-autonomy-observe.md; the teleop core feeds its own RateGuard the same way, D5 3.11).

Each new anchor of the DelayBound goes to a RateGuard. On a strict bound (RAW twins, hostclock v3) the drift allowance
is the guard's measured deviation once the rate is verified and the bound's own base (``RATE_RHO_MAX``) otherwise, and
the readiness reason is ``clock_rate`` (out of range) or ``clock_rate_unverified``. A MONOTONIC-only bound -- a unit
assembly's; every production transport is strict since #890 -- keeps its premise and gives no reason."""

from __future__ import annotations

import math

from forklift_core.live.real_teleop import DRIFT_PREMISE, RATE_OUT, RATE_VERIFIED, RateGuard


class LinkRate:
    def __init__(self, delay_bound, rho_max: float) -> None:
        self.bound = delay_bound
        self.strict = getattr(delay_bound, "raw_of", None) is not None
        self.guard = RateGuard(rho_max)
        self._last_anchor = None
        self._was_out = False

    def on_sample(self) -> bool:
        """After every ``delay_bound.add``: a new anchor fed to the guard and the allowance set from its verdict.
        True only on the sample that made a strict link's rate out of range (the run latches once, on that edge)."""
        anchor = self.bound.last_anchor
        if anchor is None or anchor is self._last_anchor:
            return False
        self._last_anchor = anchor
        self.guard.add(anchor)
        if self.strict:
            # verified: the measured deviation (at least premise A3), never above the bound's own base -- a quick HIL
            # rho would otherwise widen the bound past the RAW link's 1000 ppm (Codex plan r2 P2-2)
            self.bound.drift_max = (min(self.bound.base_drift, self.guard.drift_allowance(DRIFT_PREMISE))
                                    if self.guard.verdict == RATE_VERIFIED else self.bound.base_drift)
        out = self.guard.verdict == RATE_OUT
        edge = self.strict and out and not self._was_out
        self._was_out = out
        return edge

    def reset(self) -> None:
        """With the delay bound's ``restart_check`` (a new boot's session): nothing of the old boot's rate survives."""
        self.guard.reset()
        # the bound keeps its last anchor across restart_check: that anchor belongs to the old connection and must not
        # start the new baseline (Codex impl r1 P2-2 -- one fresh anchor would otherwise verify at once)
        self._last_anchor = self.bound.last_anchor
        self._was_out = False
        if self.strict:
            self.bound.drift_max = self.bound.base_drift

    def reason(self) -> str | None:
        """The link readiness reason (``Evidence.link_reason``), strict bounds only: out of range latches. An unverified
        rate is no reason -- a submit is taken and its ARM waits (``waiting``, lead 2026-12-10)."""
        if self.strict and self.guard.verdict == RATE_OUT:
            return "clock_rate"
        return None

    def waiting(self) -> bool:
        """A strict link's rate not yet verified (and not out of range): the ARM waits for it."""
        return self.strict and self.guard.verdict not in (RATE_VERIFIED, RATE_OUT)

    def view(self) -> dict:
        """For real_status and the record: JSON-safe (an unbounded end is null; the wire drops inf)."""
        rng = self.guard.range
        prog = self.guard.progress_s()

        def fin(v):
            return float(v) if v is not None and math.isfinite(v) else None

        return {"verdict": self.guard.verdict, "strict": self.strict, "rho_max": self.guard.rho_max,
                "range": None if rng is None else [fin(rng[0]), fin(rng[1])],
                "progress_s": None if prog is None else [round(prog[0], 1), fin(round(prog[1], 1))]}
