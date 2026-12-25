"""The judgement of what is placed on the operating console's map (docs/plans/2026-12-17-map-placement.md 4, PR-4):
``planning.placement_check`` on the survey map, run in a planning process of its own so neither the control loop nor a
mission's plan waits for it. Advice for the screen only -- nothing here refuses a mission."""

from __future__ import annotations

import math
import os
import pickle
import tempfile
import threading
import time
from dataclasses import dataclass

from forklift_core.planning.placement_check import JUDGE_DETOUR_S

# the truck stood elsewhere since: judged again. Small: 8 mm and 0.5 deg decide whether a near pallet is driven straight
# into (``too_close``); the answer shown stays until the new one is there
MOVED_M, MOVED_RAD = 0.005, math.radians(0.25)
POLL_S = 0.02
CLOSE_WAIT_S = 5.0
DROP_AFTER_S = 5.0  # a new question waits this long for the search it replaces; a process started anew takes seconds itself
LONGER = 2.0  # a route search whose time ran out is made again with this many times its time


class _Dropped(Exception):
    """A longer search nobody waits for any more: another question, a mission, or the end."""


def _empty(rev: int, state: str) -> dict:
    return {"rev": rev, "item": None, "state": state, "reason": None, "pose": None, "move": None, "path": []}


@dataclass(frozen=True)
class _Ask:
    key: tuple  # (placement rev, the truck's place known, how often it was lost or found, where the pallet is, what is put down)
    first: str
    spots: dict
    truck: tuple | None
    put: tuple = ()  # (name, pose) of each pallet put down earlier that is neither the pick nor in the drop
    supports: object = None  # other_pallets.SupportsOnRoute


class PlacementJudge:
    """The tick leaves the newest question and reads the newest answer; everything that can wait or fail -- the map's
    file, the process, its jobs and its end -- is one thread's, started here (before the run's first tick). ``make``: the
    planning process's handle (``plan_worker.PlanWorker``). ``check``: what ``real_status.placement.check`` shows."""

    def __init__(self, *, scene: dict, make) -> None:
        self.scene, self._make = dict(scene), make
        self.check: dict | None = None
        self.failure: tuple | None = None  # (placement rev, why), for one warning
        self._key = None
        self._asked: _Ask | None = None
        self._judged: _Ask | None = None
        self._ways: dict | None = None  # the ways of that answer (``placement_check.judge``)
        self._failed: int | None = None  # the placement not tried again
        self._want: _Ask | None = None  # the tick's side writes it, the thread reads it
        self._began: tuple | None = None  # (the question, when the process took it): the thread writes it
        self._answer: tuple | None = None  # (the question, ok, the result or why): the other way round
        self._read: tuple | None = None  # the newest answer the tick has seen
        self._wake, self._closing = threading.Event(), threading.Event()
        self._thread, self._broken = threading.Thread(target=self._serve, name="placement-judge", daemon=True), None
        try:
            self._thread.start()
        except RuntimeError as err:  # no thread to be had: no judgement, and the run goes on
            self._thread, self._broken = None, f"RuntimeError: {err}"

    # --- the tick's side: nothing here waits ----------------------------------------------------------------------
    def tick(self, *, rev: int, first: str, spots: dict, truck, idle: bool, standing: bool,
             put=(), supports=None) -> None:
        """Once a tick. ``first``: the item placed last; ``truck``: the rear-axle pose in the map, None while it is not
        known; ``idle``: no mission runs (none is asked in one, an answer is still taken); ``supports``: what the
        pallets stand on (``other_pallets.SupportsOnRoute``)."""
        was = self._key
        turn = 0 if was is None else was[2] + (was[1] != (truck is not None))
        pallet = spots.get("pallet")  # the camera's registration moves it under the same rev
        self._key = (rev, truck is not None, turn, None if pallet is None else tuple(float(v) for v in pallet),
                     tuple((str(n), tuple(float(v) for v in p)) for n, p in put), supports)
        if not any(spots.values()):
            self.check = self._want = self._asked = None  # nobody waits for the search of what was placed
            return
        if self.check is None or (was != self._key and self._failed != rev):
            self.check = _empty(rev, "checking")  # placed again, or the truck's place lost or found: judged anew
        self._take()
        if self.check["state"] == "checking":
            self.check = {**_empty(rev, "checking"), **self._searching()}
        if not idle:
            if self._judged is not self._asked:
                self._want = self._asked = None  # one not begun yet is withdrawn; asked again after the mission
            return
        if self._failed != rev and self._broken is not None:
            self._failed, self.failure, self.check = rev, (rev, self._broken), _empty(rev, "failed")
        if self._failed != rev and self._due(truck, standing):
            self._asked = self._want = _Ask(
                self._key, first, {k: None if v is None else tuple(float(x) for x in v) for k, v in spots.items()},
                None if truck is None else tuple(float(v) for v in truck), self._key[4], supports)
            self._wake.set()

    def _searching(self) -> dict:
        """``for_s``: how long this very question's route has been looked for, for the screen -- nothing while another
        question is finished first, or where no route is looked for (one spot, or the truck's place not known)."""
        ask, since = self._began or (None, 0.0)
        if ask is None or ask is not self._asked or ask.key != self._key or ask.truck is None or (
                None in ask.spots.values()):
            return {}
        return {"for_s": int(time.monotonic() - since)}

    def _take(self) -> None:
        got = self._answer
        if got is None or got is self._read:
            return
        self._read = got
        ask, ok, value = got
        if ask.key != self._key:
            return  # of another placing, or of the truck's place before: that is judged next
        self._judged = ask
        if ok:
            value = dict(value)
            self._ways = value.pop("ways", None)  # not for the screen
            self.check = {"pose": None, "path": [], **value, "rev": ask.key[0]}
        else:
            self._ways = None
            self._failed, self.failure = ask.key[0], (ask.key[0], value)
            self.check = _empty(ask.key[0], "failed")

    def ways(self, pallet, drop) -> dict | None:
        """The ways the newest answer was made of, where it is the one of these two spots."""
        ask = self._judged
        if ask is None or self._ways is None or any(
                ask.spots.get(k) is None or max(abs(a - b) for a, b in zip(ask.spots[k], v, strict=True)) > 1e-6
                for k, v in (("pallet", pallet), ("drop", drop))):
            return None
        return self._ways

    def _due(self, truck, standing: bool) -> bool:
        if self._asked is None or self._asked.key != self._key:
            return True
        if self._judged is not self._asked:
            return False  # on its way
        was = self._judged.truck
        return truck is not None and standing and (
            math.hypot(truck[0] - was[0], truck[1] - was[1]) > MOVED_M
            or abs(math.remainder(truck[2] - was[2], math.tau)) > MOVED_RAD)

    def close(self) -> None:
        self._closing.set()
        self._wake.set()
        if self._thread is not None:
            self._thread.join(timeout=CLOSE_WAIT_S)  # a process still starting is left to its daemon thread

    # --- the thread's side ----------------------------------------------------------------------------------------
    def _serve(self) -> None:
        worker = path = done = None
        try:
            while True:
                self._wake.wait()
                self._wake.clear()
                while not self._closing.is_set() and (ask := self._want) is not None and ask is not done:
                    try:
                        if path is None:
                            path = self._write_scene()
                        if worker is None:
                            worker = self._make()
                            ask = self._want  # placed again while it started: only the newest is judged
                            if ask is None:
                                break  # a mission began meanwhile
                        done, value = ask, self._judge(worker, ask, path)
                        if value is not None:
                            self._answer = (ask, True, value)
                    except _Dropped:
                        done = ask
                        worker = self._end(worker)  # it would search on for minutes: the next question gets a new one
                    except Exception as err:  # noqa: BLE001 -- this question's failure; the next gets a new process
                        done = ask
                        self._answer = (ask, False, f"{type(err).__name__}: {err}"[:200])
                        worker = self._end(worker)
                if self._closing.is_set():
                    return
        finally:
            self._end(worker)
            if path is not None:
                try:
                    os.unlink(path)
                except OSError:
                    pass

    def _judge(self, worker, ask: _Ask, path: str) -> dict | None:
        """The answer. A search whose time ran out is none: it is made again, longer each time, until a way is found or
        there is none (lead 2026-12-25: a pallet was said to block a way there was no time to find)."""
        self._began, detour_s = (ask, time.monotonic()), None
        while True:
            job = worker.submit("placement_check", {
                "spots": ask.spots, "first": ask.first, "truck": ask.truck, "home": ask.truck, "scene": path,
                "put": ask.put, "supports": ask.supports, **({} if detour_s is None else {"detour_s": detour_s})})
            while (got := worker.poll(job)) is None:
                if self._closing.wait(POLL_S):
                    return None
                if (want := self._want) is not ask and (detour_s is not None or (
                        want is not None and time.monotonic() - self._began[1] > DROP_AFTER_S)):
                    raise _Dropped
            ok, value = got
            if not ok:
                raise RuntimeError(str(value))
            if not value["result"].get("late"):
                return value["result"]
            if self._want is not ask:
                return None
            detour_s = LONGER * (JUDGE_DETOUR_S if detour_s is None else detour_s)

    def _write_scene(self) -> str:
        """The survey map, once: a job carries its file's name, the process reads it once."""
        fd, path = tempfile.mkstemp(prefix="placement-scene-", suffix=".pkl")
        try:
            with os.fdopen(fd, "wb") as handle:
                pickle.dump(self.scene, handle, protocol=pickle.HIGHEST_PROTOCOL)
        except BaseException:
            os.unlink(path)
            raise
        return path

    @staticmethod
    def _end(worker) -> None:
        try:
            if worker is not None:
                worker.close()
        except Exception:  # noqa: BLE001 -- it is given up either way
            pass


__all__ = ["PlacementJudge"]
