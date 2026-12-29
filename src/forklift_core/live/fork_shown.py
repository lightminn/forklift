"""The forks' height for the console's page (docs/plans/2026-12-30-fork-height-used.md): the depth picture's own frames now and then, or what the
round's camera program leaves in ``~/hwday_looks/fork_height.json`` while it has the camera, and the lift's drive time between them. Shown
only: nothing is driven or judged by it, and what fails here is a value missing."""
from __future__ import annotations

import bisect
import json
import time
from collections import deque
from pathlib import Path

import numpy as np

from forklift_core.perception.fork_height import NOTE_FILE, OFF_FILE, ForkHeight, floor_under, load_settings
from forklift_core.plant.lift_timed import LiftTimedEstimator

LOOKS = Path.home() / "hwday_looks"


class ForkShown:
    NOTE_EVERY_NS = 500_000_000

    def __init__(self, table, duty_sign: int = 1, *, looks: Path = LOOKS, settings=None) -> None:
        self.settings = load_settings() if settings is None else settings
        self.looks, self.est = Path(looks), LiftTimedEstimator(table, duty_sign=duty_sign)
        self.fused = ForkHeight(self.settings.lens_down_m, table.top_m)
        self._driven: deque = deque(maxlen=1000)  # (host ns, the way driven), 10 s of STATEs
        self._new = None  # (ns, lens m) of the newest frame read: replaced whole by the picture's thread
        self._begun = self._noted_ns = 0
        self._note, self.on, self.driving = None, not (self.looks / OFF_FILE).exists(), False

    def state(self, st, now_ns: int) -> None:
        """Every STATE, on the control thread."""
        self.est.feed(st, loaded=False)
        self._driven.append((int(now_ns), self.est.driven_m))

    def frame(self, z16, scale: float, k, at_ns: int, now_ns: int) -> None:
        """A depth frame, on the picture's own thread: read when one is due."""
        rate = self.settings.driving_reads_per_s if self.driving else self.settings.reads_per_s
        if rate <= 0.0 or now_ns - self._begun < 1e9 / rate:
            return
        self._begun = now_ns
        self.on = not (self.looks / OFF_FILE).exists()
        if self.on:
            self._new = int(at_ns), floor_under(np.asarray(z16) * float(scale), tuple(k), self.settings.up).lens_m

    def _noted(self, now_ns: int):
        """The camera program's newest reading, if it is a new one."""
        if now_ns - self._noted_ns < self.NOTE_EVERY_NS:
            return None
        self._noted_ns, self.on = now_ns, not (self.looks / OFF_FILE).exists()
        try:
            got = json.loads((self.looks / NOTE_FILE).read_text())
            age, lens = time.time() - float(got["at"]), got["lens_m"]
        except (OSError, ValueError, KeyError, TypeError):
            return None
        if got["at"] == self._note or not 0.0 <= age < 5.0:
            return None
        self._note = got["at"]
        return now_ns - int(1e9 * age), None if lens is None else float(lens)

    def view(self, now_ns: int, *, driving: bool = False) -> dict | None:
        """{"height_m", "source": "camera" or "time", "camera_age_s"}; None: the camera has not told yet, or is put off."""
        self.driving = driving
        new, self._new = self._new, None
        for at, lens in filter(None, (new, self._noted(now_ns))):
            i = bisect.bisect_right(self._driven, (at, float("inf"))) - 1
            if i >= 0:
                if self.fused.at is None and lens is not None:  # where they stood when the console began is not known: the first word is it
                    self.fused.stands_at(lens - self.settings.lens_down_m, self._driven[i][1])
                self.fused.seen(at / 1e9, self._driven[i][1], lens)
        if not self.on or self.fused.at is None:
            return None
        got = self.fused.now(now_ns / 1e9, self.est.driven_m)
        return {"height_m": round(got.m, 3), "source": got.source, "camera_age_s": round(got.camera_age_s, 1)}


__all__ = ["ForkShown"]
