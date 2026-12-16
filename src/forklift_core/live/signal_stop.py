"""The stop flag a signal handler sets. Not ``threading.Event``: the handler runs on the main thread, and one that
arrives while that thread is inside ``Event.wait`` with the event's own lock held waits for that lock for ever -- the run
then neither ticks nor ends (seen once, 2026-12-17: an operating run 60 s after its SIGINT)."""

from __future__ import annotations

import contextlib
import os
import select


class SignalStop:
    """``set``, ``is_set`` and ``wait`` as ``threading.Event`` has them, without a lock: a byte in a pipe ends the wait
    at once (a plain sleep goes on after the handler, PEP 475, and the closing's DISARM with it)."""

    def __init__(self) -> None:
        self._set = False
        self._r, self._w = os.pipe()
        os.set_blocking(self._w, False)

    def set(self) -> None:
        self._set = True
        with contextlib.suppress(OSError):  # full: a wait ends on what is there already
            os.write(self._w, b"x")

    def is_set(self) -> bool:
        return self._set

    def wait(self, timeout: float | None = None) -> bool:
        if not self._set:
            select.select([self._r], [], [], None if timeout is None else max(0.0, timeout))
        return self._set

    def __del__(self) -> None:
        for fd in (getattr(self, "_r", None), getattr(self, "_w", None)):
            if fd is not None:
                os.close(fd)
