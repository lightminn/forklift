"""The recovery record's writer thread (docs/design/2026-12-04-p4b-executor-wiring.md §2 item 9): the record's writes
take the state lock with a timeout and fsync twice, so the control loop never runs them itself. The loop submits a job
and reads the results at a later tick head."""

from __future__ import annotations

import queue
import threading
from collections.abc import Callable


class RecoveryWriter:
    """One daemon thread running submitted jobs in order. ``submit(kind, fn) -> job id``; ``poll()`` hands back every
    finished job as ``(job id, kind, value, error)`` (error: the exception ``fn`` raised, else None). ``sync=True`` runs
    the job at ``submit`` (tests and replay; the result still comes back through ``poll``)."""

    def __init__(self, *, sync: bool = False, name: str = "recovery-writer") -> None:
        self._sync = bool(sync)
        self._lock = threading.Lock()
        self._done: list = []
        self._next = 0
        self._jobs: queue.Queue = queue.Queue()
        self._thread = None
        if not self._sync:
            self._thread = threading.Thread(target=self._run, name=name, daemon=True)
            self._thread.start()

    def submit(self, kind: str, fn: Callable[[], object]) -> int:
        with self._lock:
            self._next += 1
            job = self._next
        if self._sync:
            self._finish(job, kind, fn)
        else:
            self._jobs.put((job, kind, fn))
        return job

    def poll(self) -> list:
        with self._lock:
            out, self._done = self._done, []
        return out

    def close(self, timeout_s: float = 1.0) -> None:
        if self._thread is not None:
            self._jobs.put(None)
            self._thread.join(timeout_s)

    def _finish(self, job: int, kind: str, fn) -> None:
        try:
            value, error = fn(), None
        except Exception as exc:  # noqa: BLE001 -- handed back to the loop, which decides
            value, error = None, exc
        with self._lock:
            self._done.append((job, kind, value, error))

    def _run(self) -> None:
        while True:
            item = self._jobs.get()
            if item is None:
                return
            self._finish(*item)


__all__ = ["RecoveryWriter"]
