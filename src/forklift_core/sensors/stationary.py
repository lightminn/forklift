"""The stationary calibration intake (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.4).

A calibration taken with the truck and the lift standing still needs no delay bound -- its result does not depend on
when a sample was taken -- but it does need an unbroken stream: a receive gap longer than ``gap_s``, a device time
going back or repeating, or the device lost throws the whole take away (``StationaryRefused``). The first ``n``
samples are kept; later ones are not judged. Thread-safe: the SDK callback adds, the tool waits on ``done``.
"""

from __future__ import annotations

import threading


class StationaryRefused(RuntimeError):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


class StationaryCollector:
    def __init__(self, *, n: int, gap_s: float):
        if not isinstance(n, int) or isinstance(n, bool) or n <= 0:
            raise ValueError(f"n must be a positive int, not {n!r}")
        if not gap_s > 0:
            raise ValueError(f"gap_s must be > 0, not {gap_s!r}")
        self.n, self.gap_ns = n, int(round(gap_s * 1e9))
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._items: list = []
        self._last = None  # (device time, host ns)
        self._fault: StationaryRefused | None = None

    @property
    def done(self) -> bool:
        return self._done.is_set()

    def wait(self, timeout_s: float) -> bool:
        return self._done.wait(timeout_s)

    def add(self, device_time: float, host_ns: int, payload) -> None:
        with self._lock:
            if self._fault is not None or len(self._items) >= self.n:
                return
            if self._last is not None:
                dev0, host0 = self._last
                if not device_time > dev0:
                    self._fail(StationaryRefused("clock_anomaly", f"device time {device_time} after {dev0}"))
                    return
                if host_ns - host0 > self.gap_ns:
                    self._fail(StationaryRefused("receive_gap", f"{(host_ns - host0) / 1e6:.1f} ms"))
                    return
            self._last = (device_time, host_ns)
            self._items.append(payload)
            if len(self._items) >= self.n:
                self._done.set()

    def lost(self, reason: str) -> None:
        with self._lock:
            self._fail(StationaryRefused("device_lost", reason))

    def _fail(self, fault: StationaryRefused) -> None:
        if self._fault is None:
            self._fault = fault
        self._done.set()

    def result(self) -> list:
        with self._lock:
            if self._fault is not None:
                raise self._fault
            if len(self._items) < self.n:
                raise StationaryRefused("too_few_samples", f"{len(self._items)} of {self.n}")
            return list(self._items)


__all__ = ["StationaryCollector", "StationaryRefused"]
