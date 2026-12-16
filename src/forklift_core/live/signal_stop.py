"""The stop flag a signal handler sets. Not ``threading.Event``: the handler runs on the main thread, and one that
arrives while that thread is inside ``Event.wait`` with the event's own lock held waits for that lock for ever -- the run
then neither ticks nor ends (seen once, 2026-12-17: an operating run 60 s after its SIGINT)."""

from __future__ import annotations

import time

STEP_S = 0.05  # a sleep goes on after a handler (PEP 475): a longer wait looks at the flag this often


class SignalStop:
    """``set``, ``is_set`` and ``wait`` as ``threading.Event`` has them, without a lock."""

    def __init__(self) -> None:
        self._set = False

    def set(self) -> None:
        self._set = True

    def is_set(self) -> bool:
        return self._set

    def wait(self, timeout: float | None = None) -> bool:
        end = None if timeout is None else time.monotonic() + timeout
        while not self._set:
            left = STEP_S if end is None else end - time.monotonic()
            if left <= 0:
                break
            time.sleep(min(left, STEP_S))
        return self._set
