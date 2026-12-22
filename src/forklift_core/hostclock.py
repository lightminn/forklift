"""The host clock the MCU link's rate and delay arithmetic runs on (docs/plans/2026-12-08-host-clock-monotonic-raw.md,
A: implementation design v3).

Every host stamp of the stack stays on CLOCK_MONOTONIC. Only the link's clock model -- ``DelayBound``'s anchor offsets
and ``RateGuard``'s anchor pairs, where host time is differenced against MCU time over seconds -- needs a clock the
kernel does not slew: timesyncd's phase correction moved CLOCK_MONOTONIC by about 1 % for tens of seconds after a cold
boot (2026-12-08) and the rate guard latched ``out_of_range``. ``PairClock`` is the link's clock: it returns the
MONOTONIC stamp the rest of the stack expects and remembers the CLOCK_MONOTONIC_RAW reading taken right after it, so
the delay bound can look the RAW twin of a receipt or write stamp up without any caller passing a second value.

``SLEW_MAX``: the most CLOCK_MONOTONIC can advance per unit of CLOCK_MONOTONIC_RAW beyond 1 -- the kernel's phase
correction is at most ``MAXPHASE >> (SHIFT_PLL + constant)`` per second (0.5 s >> 2 at constant 0, ``kernel/time/ntp.c``)
plus the 500 ppm frequency limit. timesyncd at its default 32 s poll stays under 0.0505; this is the bound for any
NTP client using the kernel PLL without ``ADJ_TICK`` or ``adjtime``.
"""

from __future__ import annotations

import math
import threading
import time
from collections import OrderedDict

SLEW_MAX = 0.1255
RATE_RHO_MAX = 0.001  # D5 3.11: the MCU clock rate verified within 1 +- this against the host's RAW clock
NAME = "monotonic_raw"


def mono_ns() -> int:
    return time.monotonic_ns()


def raw_ns() -> int:
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC_RAW)


def mono_span_ns(raw_span_ns: float) -> int:
    """An upper bound on how far CLOCK_MONOTONIC advances over a CLOCK_MONOTONIC_RAW interval (rounded up)."""
    return int(math.ceil(float(raw_span_ns) * (1.0 + SLEW_MAX)))


ELAPSED_SCALE = 1.0 / (1.0 - SLEW_MAX)  # real time per CLOCK_MONOTONIC time at most (a clock slewed slow)


def mono_per_mcu() -> float:
    """The most CLOCK_MONOTONIC time per MCU time: an MCU-measured age (``lift_count_age_us``) as a MONOTONIC
    duration -- the MCU clock at least ``1 - RATE_RHO_MAX``, MONOTONIC at most ``1 + SLEW_MAX`` per real time."""
    return (1.0 + SLEW_MAX) / (1.0 - RATE_RHO_MAX)


def mono_budget_s(budget_s: float) -> float:
    """A STATE-delay budget, stated for the RAW bound, as the MONOTONIC duration the converted bound is compared
    with and the timing width is built from: ``delay_s <= mono_budget_s(b)`` holds exactly when the RAW bound is
    within ``b`` (``delay_s = raw bound x (1 + SLEW_MAX)``), and a width of ``mono_budget_s(b)`` covers every
    ``delay_s`` the gate lets through."""
    return mono_span_ns(round(float(budget_s) * 1e9)) / 1e9  # the same integer rounding as ``delay_s``


def mcu_span_ms(mono_span_ns_: int) -> int:
    """A lower bound, in whole MCU milliseconds, on the MCU clock's advance over a CLOCK_MONOTONIC interval: the
    interval is at least ``span / (1 + SLEW_MAX)`` of real time and the MCU clock runs at least ``1 - RATE_RHO_MAX``
    (rounded down)."""
    return int(math.floor(int(mono_span_ns_) * (1.0 - RATE_RHO_MAX) / (1.0 + SLEW_MAX) / 1e6))


def mono_floor_ns(mcu_ms: int) -> int:
    """A lower bound on the CLOCK_MONOTONIC length of an MCU-time interval (rounded down): the MCU clock at most
    ``1 + RATE_RHO_MAX`` per real time, MONOTONIC at least ``1 - SLEW_MAX`` -- the latest MONOTONIC instant a window
    the board counts on its own clock surely still holds."""
    return int(math.floor(int(mcu_ms) * 1e6 * (1.0 - SLEW_MAX) / (1.0 + RATE_RHO_MAX)))


def mono_ceil_ns(mcu_ms: int) -> int:
    """An upper bound on the CLOCK_MONOTONIC length of an MCU-time interval (rounded up): the MCU clock at least
    ``1 - RATE_RHO_MAX`` per real time, MONOTONIC at most ``1 + SLEW_MAX`` -- by when a window the board counts on
    its own clock is surely over."""
    return int(math.ceil(int(mcu_ms) * 1e6 * mono_per_mcu()))


class PairClock:
    """A CLOCK_MONOTONIC clock for the link that remembers each stamp's CLOCK_MONOTONIC_RAW twin.

    ``clock()`` reads MONOTONIC, then RAW, and returns the MONOTONIC value; ``raw_of(stamp)`` gives the RAW reading
    taken with that stamp (None for a value this clock did not hand out, or one older than the last ``keep``). RAW is
    read after MONOTONIC, so a receipt stamp's RAW twin is no earlier than its MONOTONIC one, and a write stamp taken
    before the first byte has both readings before it. Thread-safe (the link's reader and the cycle both stamp), not
    re-entrant: never called from a gc callback or a signal handler, which may run inside a call on the same thread."""

    def __init__(self, *, keep: int = 16384, mono=mono_ns, raw=raw_ns) -> None:
        self.keep = int(keep)
        self._mono, self._raw = mono, raw
        self._pairs: OrderedDict[int, int] = OrderedDict()
        self._lock = threading.Lock()

    def __call__(self) -> int:
        m = int(self._mono())
        r = int(self._raw())
        with self._lock:
            self._pairs[m] = r
            self._pairs.move_to_end(m)
            while len(self._pairs) > self.keep:
                self._pairs.popitem(last=False)
        return m

    def raw_of(self, stamp_ns: int | None) -> int | None:
        if stamp_ns is None:
            return None
        with self._lock:
            return self._pairs.get(int(stamp_ns))
