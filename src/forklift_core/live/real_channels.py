"""The real truck's console channels and send boundary (docs/design/2026-11-19-real-loop.md 2.5).

``RealChannels`` counts every emergency event -- a STOP, a DISARM request, a connection added or replaced (the same
lease holder reconnecting takes the lease back), a disconnection -- under the channels' own lock
(``emergency_serial``), and hands out the emergency batch with the serial it was taken at. ``RealLink`` processes
that batch (the DISARM through the arbiter's checks) and returns the serial. ``send_boundary`` tries one first
non-blocking write under the same short lock only when no emergency came in since the batch: a STOP accepted after
the gate and before the first byte is never overtaken by that byte. A connection that is not the lease holder's is no
emergency for the write (``moved_since``; lead 2026-12-17): a watching page opened, closed or refreshed there ended
the mission.
"""

from __future__ import annotations

import threading
from collections import deque

from forklift_core.live.link import Channels, Link
from forklift_core.safety.validate import problem


class RealChannels(Channels):
    def __init__(self, capacity: int = 256, notify=None) -> None:
        super().__init__(capacity, notify)
        # re-entrant: the send boundary's check runs under it and may read the channels (Codex 4c impl round 5 P1-2)
        self._lock = threading.RLock()
        self.emergency_serial = 0
        self._disarms: deque = deque()
        self._other_at = 0  # the serial of the newest emergency event that is not a connection change
        self._client_at: dict = {}  # client id -> the serial of its current connection's newest change
        self._current: dict = {}  # client id -> its current connection (as the arbiter's: an older one closing is none)
        self._taken: list = []  # (client id, request) of the batch being handled
        self.lease_client = None  # () -> the lease holder's client id or None; None: every connection counts

    @property
    def lock(self):
        return self._lock

    def serial(self) -> int:
        with self._lock:
            return self.emergency_serial

    def moved_since(self, serial: int) -> bool:
        """An emergency event since ``serial`` (the last batch's): any STOP or DISARM, a change of the lease holder's
        current connection, or any change while nobody holds it or the holder is not known."""
        with self._lock:
            if self.emergency_serial == serial:
                return False
            if self._other_at > serial:
                return True
            holder = None if self.lease_client is None else self.lease_client()
            return holder is None or self._client_at.get(holder, 0) > serial

    def ended_since(self, serial: int) -> bool:
        """A STOP or a DISARM since ``serial``: not only a connection changed."""
        with self._lock:
            return self._other_at > serial

    def end_asked(self, client_id: str, lease_id: str) -> bool:
        """``client_id`` asked under this lease for the end (a DISARM, the lease given up) and the arbiter has not judged it yet: the
        connection it closed right after goes first, and must not turn that into a wait for it to come back."""
        with self._lock:
            waiting = [(cl, m) for _, cl, m in self._disarms] + [(x[2], x[3]) for x in self._ordered]
            return any(cl == client_id and m.get("t") in ("disarm", "lease_release") and m.get("lease_id") == lease_id
                       for cl, m in self._taken + waiting)

    def take_cycle(self, split=None) -> tuple:
        got = super().take_cycle(split)
        with self._lock:
            self._taken = [(x[2], x[3]) for x in got[2]]
        return got

    def _other_event(self) -> None:
        """An emergency event that is not a connection change (under the lock)."""
        self.emergency_serial += 1
        self._other_at = self.emergency_serial

    def connect(self, conn_id: str, client_id: str, control: bool = True, token: int | None = None) -> None:
        with self._lock:
            self._conns.append(("connect", conn_id, client_id, {"control": control, "token": token}))
            self.emergency_serial += 1
            self._client_at[client_id], self._current[client_id] = self.emergency_serial, conn_id

    def disconnect(self, conn_id: str, client_id: str) -> None:
        with self._lock:
            self._conns.append(("disconnect", conn_id, client_id, None))
            for key in [k for k in self._latest if k[0] == conn_id]:
                del self._latest[key]
            self.emergency_serial += 1
            if self._current.get(client_id) == conn_id:
                self._client_at[client_id] = self.emergency_serial
                del self._current[client_id]

    def message(self, conn_id: str, client_id: str, msg: dict) -> dict | None:
        if problem(msg) is None and msg.get("t") in ("stop", "disarm"):
            with self._lock:
                if msg["t"] == "stop":
                    self._stops.setdefault((conn_id, msg.get("request_id")), (client_id, msg))
                else:
                    self._disarms.append((conn_id, client_id, msg))
                self._other_event()
            return None
        return super().message(conn_id, client_id, msg)

    def take_emergency(self) -> tuple[list, list, list, int]:
        """The connection events, the STOPs and the DISARMs, with the serial they were taken at."""
        with self._lock:
            conns, self._conns = list(self._conns), deque()
            stops, self._stops = list(self._stops.items()), type(self._stops)()
            disarms, self._disarms = list(self._disarms), deque()
            serial = self.emergency_serial
            self._taken = [(cl, m) for _, cl, m in disarms]
        return (conns, [(c, cl, m) for (c, _), (cl, m) in stops], disarms, serial)


class RealLink(Link):
    def emergency(self, now: float) -> int:
        """The emergency batch processed (connections, STOPs, then DISARMs through the arbiter's own checks);
        returns the serial it was taken at -- the send boundary's reference."""
        conns, stops, disarms, serial = self.ch.take_emergency()
        for kind, conn_id, client_id, extra in conns:
            self._conn_event(kind, conn_id, client_id, extra, now, "emergency")
        for conn_id, client_id, msg in stops + disarms:
            self._handle(conn_id, client_id, msg, now, "emergency")
        return serial

    def begin(self, now: float, feedback) -> str:
        self.emergency(now)  # nothing of the batch waits behind the ordered requests
        return super().begin(now, feedback)


def send_boundary(channels: RealChannels, serial: int, write, check=None) -> bool:
    """One first write under the channels' lock, only when no emergency event came in since ``serial`` and ``check()``
    (read under the same lock, just before the write) passes; False: not tried (judge again before the next
    attempt)."""
    with channels.lock:
        if channels.moved_since(serial):
            return False
        if check is not None and (not check() or channels.moved_since(serial)):
            return False  # the check may itself take an event in (a re-entrant callback): compared again after it
        write()
        return True


__all__ = ["RealChannels", "RealLink", "send_boundary"]
