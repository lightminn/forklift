# src/forklift_core/live/stop_window.py
"""The stop windows recognition observes in (design docs/design/2026-12-04-real-recognition-bc.md 2).

``real_loop._still`` already decides that the truck stands (commands settled, fresh link, wheel counts still, lift
steady, odometry continuous, SLAM fresh) and numbers each still span with ``_still_serial``. This tracker only adds the
times and closes a window when the relocalization key changes, so a frame can be asked whether its whole acquisition
lies inside one window that is still open. Pure: no clock, no I/O.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class StopId:
    session: str
    serial: int
    reloc_key: tuple


class StopWindowTracker:
    def __init__(self, session: str):
        self._session = str(session)
        self._open: StopId | None = None
        self._start: dict[StopId, int] = {}
        self._spent: set[tuple] = set()  # (serial, reloc_key) once closed: never the same stop again
        self._now: int | None = None

    def update(self, now_ns: int, still_serial: int | None, reloc_key: tuple) -> StopId | None:
        now = int(now_ns)
        if self._now is not None and now < self._now:
            raise ValueError(f"time went backwards: {now} < {self._now}")
        self._now = now
        key = tuple(reloc_key)
        cur = self._open
        if cur is not None and (still_serial is None or cur.serial != still_serial or cur.reloc_key != key):
            self._spent.add((cur.serial, cur.reloc_key))
            # a relocalization ends the span for good, whatever the loop's serial does
            if still_serial is not None and cur.serial == still_serial:
                self._spent.add((cur.serial, key))
            self._open = cur = None
        if cur is None and still_serial is not None and (int(still_serial), key) not in self._spent:
            cur = StopId(self._session, int(still_serial), key)
            self._start[cur] = now
            self._open = cur
        return cur

    def current(self) -> StopId | None:
        return self._open

    def t_start(self, stop_id: StopId) -> int:
        return self._start[stop_id]

    def covers(self, stop_id: StopId, t0_ns: int, t1_ns: int) -> bool:
        """Open now and ``t_start <= t0 <= t1 <= now`` (the last tick seen)."""
        if stop_id is None or stop_id != self._open or self._now is None:
            return False
        return self._start[stop_id] <= int(t0_ns) <= int(t1_ns) <= self._now


__all__ = ["StopId", "StopWindowTracker"]
