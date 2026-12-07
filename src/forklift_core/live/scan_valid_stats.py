"""The field distribution of the LiDAR scans' valid share, per sensor (docs/plans/2026-12-07-scan-valid-summary.md
D2a): the layer gathers two numbers per scan it accepts (its SLAM share ``slam_fraction`` and its finite returns after
the self mask), counts the scans it refused, and keeps the longest stretch of consecutive sparse scans. Nothing is
computed while the run drives: ``summary()`` is called once after the run's closing (Codex plan r3 P2: the first
DISARM never waits on it).

A sparse stretch runs from its first sparse scan's first beam to its last one's; an empty or refused scan, an
evidence boundary (a producer change, a disconnection) or more than two periods without an accepted scan ends it, and
a stretch still open at the end runs to its last sparse scan, not to the run's end. The population is the scans the
layer accepted: a hardware-day capture's distribution (finite slots of the feed's scans, ``tools/scan_check.py``) is
defined differently and is not compared row for row with this one."""
from __future__ import annotations

from collections import Counter

import numpy as np

GAP_PERIODS = 2.0  # more than this many periods between accepted scans ends a sparse stretch


def _quantiles(values) -> dict | None:
    if not values:
        return None
    v = np.asarray(values, dtype=float)
    return {"min": float(v.min()), "p1": float(np.percentile(v, 1)), "p5": float(np.percentile(v, 5)),
            "p50": float(np.percentile(v, 50))}


class _Sensor:
    def __init__(self) -> None:
        self.fractions: list = []
        self.counts: list = []
        self.sparse = 0
        self.refused: Counter = Counter()
        self.last_s = None  # the newest accepted scan's receipt
        self.open = None  # (from_s, to_s, scans) of the stretch now running
        self.longest = None

    def close(self) -> None:
        if self.open is not None:
            f, t, n = self.open
            if self.longest is None or (t - f, n) > (self.longest[1] - self.longest[0], self.longest[2]):
                self.longest = self.open
            self.open = None


class ScanValidStats:
    def __init__(self, *, scan_period_s: float, valid_fraction_min: float) -> None:
        self.scan_period_s = float(scan_period_s)
        self.valid_fraction_min = float(valid_fraction_min)
        self._s: dict = {}

    def _get(self, sensor: str) -> _Sensor:
        return self._s.setdefault(str(sensor), _Sensor())

    def accepted(self, sensor: str, first_s: float, recv_s: float, fraction: float, finite: int, sparse: bool) -> None:
        """One accepted scan: ``first_s`` (its first beam) measures the stretch, ``recv_s`` (its receipt) ends it after
        more than two periods without a scan -- scans bunched after a stall keep even first-beam times (Codex impl r1
        P2-1); exactly two periods does not end it (the float tolerance, r1 P3)."""
        s = self._get(sensor)
        first_s, recv_s = float(first_s), float(recv_s)
        if s.last_s is not None and recv_s - s.last_s > GAP_PERIODS * self.scan_period_s + 1e-9:
            s.close()
        s.last_s = recv_s
        s.fractions.append(float(fraction))
        s.counts.append(int(finite))
        if sparse:
            s.sparse += 1
            s.open = (first_s, first_s, 1) if s.open is None else (s.open[0], first_s, s.open[2] + 1)
        else:
            s.close()

    def refused(self, sensor: str, why: str) -> None:
        s = self._get(sensor)
        s.refused[str(why)] += 1
        s.close()

    def boundary(self, sensor: str | None = None) -> None:
        """An evidence boundary (every sensor) or one sensor's disconnection: the running stretch ends."""
        for name, s in self._s.items():
            if sensor is None or name == str(sensor):
                s.close()

    def summary(self) -> dict:
        out = {}
        for name, s in self._s.items():
            s.close()
            n = len(s.fractions)
            lon = s.longest
            out[name] = {
                "population": "layer_accepted", "accepted": n, "sparse": s.sparse, "refused": dict(s.refused),
                "valid_fraction_min": self.valid_fraction_min,
                "below_min_share": (s.sparse / n) if n else None,
                "fraction": _quantiles(s.fractions), "finite_count": _quantiles(s.counts),
                "longest_sparse": None if lon is None else {"duration_s": lon[1] - lon[0], "scans": lon[2],
                                                            "from_s": lon[0], "to_s": lon[1]}}
        return out


__all__ = ["GAP_PERIODS", "ScanValidStats"]
