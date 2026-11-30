"""A run record forced to disk on its own thread (2026-11-30: the Jetson lost power mid-run three times and the
run's record, still in the page cache, was lost). The writer only flushes its rows to the OS; this thread fsyncs the
file every ``period`` s, so the send loop never waits on the disk. Errors are counted for the writer to report."""

from __future__ import annotations

import io
import os
import threading

FSYNC_EVERY_S = 0.2


def fsync_dir(path) -> None:
    """Put a directory's entries on disk (a new run directory and its record file survive a power cut in the first
    seconds -- 2026-11-30: a run whose directory was a few seconds old vanished with the reset). Errors are ignored:
    the rows' own sync still reports."""
    try:
        fd = os.open(os.fspath(path), os.O_RDONLY)
    except OSError:
        return
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


class PeriodicSync:
    """fsync ``fileobj`` every ``period`` s until it is closed or ``stop()``; a file with no descriptor (an in-memory
    record) is left alone."""

    def __init__(self, fileobj, period: float = FSYNC_EVERY_S) -> None:
        self.errors = 0
        self.last_error: str | None = None
        self._f = fileobj
        self._period = period
        self._stop = threading.Event()
        try:
            self._fd = fileobj.fileno()
        except (OSError, ValueError, AttributeError, io.UnsupportedOperation):
            self._fd = None
        self._thread = None
        if self._fd is not None:
            self._thread = threading.Thread(target=self._run, name="record-fsync", daemon=True)
            self._thread.start()

    def _run(self) -> None:
        while not self._stop.wait(self._period):
            if getattr(self._f, "closed", False):
                return
            try:
                os.fsync(self._fd)
            except OSError as exc:
                if getattr(self._f, "closed", False):
                    return  # closed between the look and the call: nothing more to keep
                self.errors += 1
                self.last_error = str(exc)

    def stop(self) -> None:
        """No sync after this (called before the file is closed)."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
