"""The judgement of what is placed on the operating console's map (docs/plans/2026-12-17-map-placement.md 4, PR-4):
``planning.placement_check`` on the survey map, run in a planning process of its own so neither the control loop nor a
mission's plan waits for it. Advice for the screen only -- nothing here refuses a mission."""

from __future__ import annotations

import math
import os
import pickle
import tempfile
import threading

MOVED_M, MOVED_RAD = 0.10, math.radians(5.0)  # the truck stood elsewhere since: the path is drawn again


def _empty(rev: int, state: str) -> dict:
    return {"rev": rev, "item": None, "state": state, "reason": None, "pose": None, "move": None, "path": []}


class PlacementJudge:
    """``start``: (prepare) -> a ``real_run._Handover`` that runs ``prepare`` on its own thread with the process's start
    (the survey map is written there once: pickling it with each job would hold the tick). ``check``: what
    ``real_status.placement.check`` shows."""

    def __init__(self, *, scene: dict, home, start) -> None:
        self.scene, self.home, self._start = dict(scene), tuple(float(v) for v in home), start
        self.check: dict | None = None
        self.failure: tuple | None = None  # (placement rev, why): the newest job's, for one warning
        self._path: str | None = None
        self._hand = self._job = None
        self._key = None  # (placement rev, how often the truck's place was lost or found)
        self._asked = self._judged = None  # (key, the truck then)
        self._failed: int | None = None  # the placement not tried again

    def tick(self, *, rev: int, first: str, spots: dict, truck, idle: bool, standing: bool) -> None:
        """Once a tick. ``first``: the item placed last; ``truck``: the rear-axle pose in the map, None while it is not
        known; ``idle``: no mission runs (none is begun in one, an answer is still taken)."""
        was = self._key
        turn = 0 if was is None else was[2] + (was[1] != (truck is not None))
        self._key = (rev, truck is not None, turn)
        self._take()
        if not any(spots.values()):
            self.check = None
            return
        lost = was is not None and was[1] and truck is None  # a path from where the truck is no longer known to be
        if self.check is None or self.check["rev"] != rev or (lost and self.check["state"] != "failed"):
            self.check = _empty(rev, "checking")
        if not idle or self._job is not None or self._failed == rev or not self._due(truck, standing):
            return
        try:
            self._ask(first, spots, truck)
        except Exception as err:  # noqa: BLE001 -- no thread, no process, no room for the map: said once
            self._fail(rev, f"{type(err).__name__}: {err}")

    def _ask(self, first: str, spots: dict, truck) -> None:
        if self._hand is None:
            self._hand = self._start(self._write_scene)
        if not self._hand.done.is_set():
            return
        if self._hand.error is not None:
            raise self._hand.error
        truck = None if truck is None else tuple(float(v) for v in truck)
        self._job = self._hand.worker.submit("placement_check", {
            "spots": {k: None if v is None else tuple(float(x) for x in v) for k, v in spots.items()}, "first": first,
            "truck": truck, "home": self.home, "scene": self._path})
        self._asked = (self._key, truck)

    def _write_scene(self) -> None:
        if self._path is not None:
            return
        fd, path = tempfile.mkstemp(prefix="placement-scene-", suffix=".pkl")
        with os.fdopen(fd, "wb") as handle:
            pickle.dump(self.scene, handle, protocol=pickle.HIGHEST_PROTOCOL)
        self._path = path

    def _take(self) -> None:
        got = None if self._job is None else self._hand.worker.poll(self._job)
        if got is None:
            return
        (ok, value), self._job = got, None
        if self._asked[0] != self._key:
            return  # placed again, or the truck's place lost or found meanwhile: that is judged next
        self._judged = self._asked
        if ok:
            self.check = {"pose": None, "path": [], **value["result"], "rev": self._key[0]}
        else:
            self._fail(self._key[0], str(value))

    def _fail(self, rev: int, why: str) -> None:
        """Said once for this placing; the next one starts with a process of its own."""
        self.failure, self._failed = (rev, why[:200]), rev
        self.check = _empty(rev, "failed")
        hand, self._hand = self._hand, None
        if hand is not None:
            threading.Thread(target=hand.cancel, name="placement-judge-end", daemon=True).start()

    def _due(self, truck, standing: bool) -> bool:
        if self._judged is None or self._judged[0] != self._key:
            return True
        was = self._judged[1]
        return truck is not None and standing and (
            math.hypot(truck[0] - was[0], truck[1] - was[1]) > MOVED_M
            or abs(math.remainder(truck[2] - was[2], math.tau)) > MOVED_RAD)

    def close(self) -> None:
        if self._hand is not None:
            self._hand.cancel()
        if self._path is not None:
            try:
                os.unlink(self._path)
            except OSError:
                pass


__all__ = ["PlacementJudge"]
