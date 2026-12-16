"""The judgement of what is placed on the operating console's map (docs/plans/2026-12-17-map-placement.md 4, PR-4):
``planning.placement_check`` on the survey map, run in a planning process of its own so neither the control loop nor a
mission's plan waits for it. Advice for the screen only -- nothing here refuses a mission."""

from __future__ import annotations

import math

MOVED_M, MOVED_RAD = 0.10, math.radians(5.0)  # the truck stood elsewhere since: the path is drawn again


class PlacementJudge:
    """``start``: () -> a ``real_run._Handover`` (the process starts on its own thread, at the first placement).
    ``check``: what ``real_status.placement.check`` shows."""

    def __init__(self, *, scene: dict, home, start) -> None:
        self.scene, self.home, self._start = dict(scene), tuple(float(v) for v in home), start
        self.check: dict | None = None
        self.failure: str | None = None  # the newest job's, for one warning
        self._hand = self._job = self._asked = self._judged = None  # asked / judged: (placement rev, the truck then)

    def tick(self, *, rev: int, first: str, spots: dict, truck, idle: bool, standing: bool) -> None:
        """Once a tick. ``first``: the item placed last; ``truck``: the rear-axle pose in the map, None while it is not
        known; ``idle``: no mission runs (none is begun in one, an answer is still taken)."""
        self._take(rev)
        if not any(spots.values()):
            self.check = None
            return
        if self.check is None or self.check["rev"] != rev:
            self.check = {"rev": rev, "item": None, "state": "checking", "reason": None, "pose": None, "move": None,
                          "path": []}
        if not idle or self._job is not None or not self._due(rev, truck, standing):
            return
        worker = self._worker()
        if worker is None:
            return  # it is starting, or never will
        self._asked = (rev, None if truck is None else tuple(float(v) for v in truck))
        self._job = worker.submit("placement_check", {
            "spots": {k: None if v is None else tuple(float(x) for x in v) for k, v in spots.items()}, "first": first,
            "truck": self._asked[1], "home": self.home, "scene": self.scene})

    def _take(self, rev: int) -> None:
        got = None if self._job is None else self._hand.worker.poll(self._job)
        if got is None:
            return
        (ok, value), self._job, self._judged = got, None, self._asked
        if not ok:
            self._fail(self._asked[0], str(value))
        elif self._asked[0] == rev:  # else placed again meanwhile: that one is judged next
            self.check = {"pose": None, "path": [], **value["result"], "rev": rev}

    def _fail(self, rev: int, why: str) -> None:
        self.failure = why[:200]
        self.check = {"rev": rev, "item": None, "state": "failed", "reason": None, "pose": None, "move": None, "path": []}

    def _due(self, rev: int, truck, standing: bool) -> bool:
        if self._judged is None or self._judged[0] != rev:
            return True
        was = self._judged[1]
        if truck is None or was is None:
            return truck is not None  # its place is known now: the path can be drawn
        return standing and (math.hypot(truck[0] - was[0], truck[1] - was[1]) > MOVED_M
                             or abs(math.remainder(truck[2] - was[2], math.tau)) > MOVED_RAD)

    def _worker(self):
        if self._hand is None:
            self._hand = self._start()
        if not self._hand.done.is_set():
            return None
        if self._hand.error is not None and self.check["state"] != "failed":
            self._fail(self.check["rev"], f"{type(self._hand.error).__name__}: {self._hand.error}")
        return self._hand.worker

    def close(self) -> None:
        if self._hand is not None:
            self._hand.cancel()


__all__ = ["PlacementJudge"]
