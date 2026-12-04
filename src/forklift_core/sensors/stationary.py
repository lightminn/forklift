"""The stationary calibration intake (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4).

A calibration taken with the truck and the lift standing still needs no delay bound -- its result does not depend on
when a sample was taken -- but it does need an unbroken stream: a receive gap longer than ``gap_s``, a device time
that is not finite, goes back, repeats, jumps forward by more than ``gap_s`` or changes its time domain, a host clock
going back, a span the host did not see pass (its time from the first sample to the last short of ``span_s`` by more
than 2 % plus ``gap_s``), or the device lost throws the whole take away (``StationaryRefused``). Two ends: the first ``n`` samples (``n``), or every sample until the device time has run
``span_s`` from the first one, at least ``min_n`` of them (``span_s``; ``imu-level``'s unbroken 5 s stand). Later
samples are not judged. Thread-safe: the SDK callback adds, the tool waits on ``done``; ``fail`` ends a take from
outside (the owner closing).
"""

from __future__ import annotations

import math
import threading

HOST_SPAN_SLACK = 0.02  # a span's host time may fall short of its device time by this fraction (plus one gap)


class StationaryRefused(RuntimeError):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


class StationaryCollector:
    def __init__(self, *, gap_s: float, n: int | None = None, span_s: float | None = None, min_n: int = 1):
        if (n is None) == (span_s is None):
            raise ValueError("give n or span_s")
        if n is not None and (not isinstance(n, int) or isinstance(n, bool) or n <= 0):
            raise ValueError(f"n must be a positive int, not {n!r}")
        if span_s is not None and not span_s > 0:
            raise ValueError(f"span_s must be > 0, not {span_s!r}")
        if not gap_s > 0:
            raise ValueError(f"gap_s must be > 0, not {gap_s!r}")
        self.n, self.span_s, self.min_n = n, span_s, int(min_n)
        self.gap_ns = int(round(gap_s * 1e9))
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._items: list = []
        self._first = None  # (device time, host ns) of the first sample
        self._last = None  # (device time, host ns)
        self._domain = None
        self._span = 0.0
        self._fault: StationaryRefused | None = None

    @property
    def done(self) -> bool:
        return self._done.is_set()

    @property
    def span(self) -> float:
        """The device time from the first sample kept to the last (seconds)."""
        with self._lock:
            return self._span

    def wait(self, timeout_s: float) -> bool:
        return self._done.wait(timeout_s)

    def add(self, device_time: float, host_ns: int, payload, domain=None) -> None:
        """``device_time`` in seconds; ``domain`` the frame's timestamp domain (a change within a take refuses)."""
        with self._lock:
            if self._fault is not None or self._done.is_set():
                return
            if isinstance(device_time, bool) or not isinstance(device_time, (int, float)) or not math.isfinite(
                    device_time):
                self._fail(StationaryRefused("clock_anomaly", f"device time {device_time!r}"))
                return
            if self._last is not None:
                dev0, host0 = self._last
                if domain != self._domain:
                    self._fail(StationaryRefused("clock_anomaly", f"time domain {self._domain} -> {domain}"))
                    return
                if not device_time > dev0:
                    self._fail(StationaryRefused("clock_anomaly", f"device time {device_time} after {dev0}"))
                    return
                if device_time - dev0 > self.gap_ns / 1e9:
                    self._fail(StationaryRefused("clock_anomaly", f"device time jumped {device_time - dev0:.3f} s"))
                    return
                if host_ns < host0:
                    self._fail(StationaryRefused("clock_anomaly", f"host time {host_ns} after {host0}"))
                    return
                if host_ns - host0 > self.gap_ns:
                    self._fail(StationaryRefused("receive_gap", f"{(host_ns - host0) / 1e6:.1f} ms"))
                    return
            else:
                self._first, self._domain = (device_time, host_ns), domain
            self._last = (device_time, host_ns)
            self._items.append(payload)
            self._span = device_time - self._first[0]
            if self.span_s is not None and self._span >= self.span_s:
                host_span = (host_ns - self._first[1]) / 1e9
                # 2 % for the delivery latency drifting across the span (Jetson log: 0.3 % worst of 23,057
                # 5 s windows), plus one gap
                if host_span < self.span_s * (1.0 - HOST_SPAN_SLACK) - self.gap_ns / 1e9:
                    self._fail(StationaryRefused("clock_anomaly", f"device span {self._span:.3f} s in host "
                                                                  f"{host_span:.3f} s"))
                    return
                self._done.set()
            elif self.n is not None and len(self._items) >= self.n:
                self._done.set()

    def lost(self, reason: str) -> None:
        self.fail("device_lost", reason)

    def fail(self, code: str, detail: str = "") -> None:
        """End the take as refused, even one already filled (a loss or a close decided before it was read)."""
        with self._lock:
            self._fail(StationaryRefused(code, detail))

    def _fail(self, fault: StationaryRefused) -> None:
        if self._fault is None:
            self._fault = fault
        self._done.set()

    def result(self) -> list:
        with self._lock:
            if self._fault is not None:
                raise self._fault
            if self.n is not None and len(self._items) < self.n:
                raise StationaryRefused("too_few_samples", f"{len(self._items)} of {self.n}")
            if self.span_s is not None and (self._span < self.span_s or len(self._items) < self.min_n):
                raise StationaryRefused("too_few_samples", f"{len(self._items)} in {self._span:.3f} s (need "
                                        f"{self.min_n} in {self.span_s} s)")
            return list(self._items)


__all__ = ["StationaryCollector", "StationaryRefused"]
