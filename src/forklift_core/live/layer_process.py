"""The obstacle layer's maps drawn in a process of their own (docs/plans/2026-12-28-operating-load.md).

2026-12-28, on the truck: a map took 131 ms of the Python lock the control thread needs too; the two shared one core, every
second tick missed its 20 ms start and the truck stood half the time. ``ProcessWorker`` is ``real_layer.ThreadWorker``
whose thread asks a child process for the map instead of drawing it: the same interface, the newest request only.

Nothing waits for the child: a map asked before it is ready, or once it is gone, is drawn by the thread as before. A map
that fails there ends the worker as one that fails here does (``layer_worker_dead``)."""

from __future__ import annotations

import json
import os
import pickle
import signal
import socket
import subprocess
import sys
import threading
import time
from functools import partial
from multiprocessing.connection import Connection

from forklift_core import own_cores
from forklift_core.live.real_layer import ThreadWorker

BLAS_VARS = ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS")
# argv: socket fd, sys.path (JSON), the kernels, the grid's choices. sys.path first: nothing of the repository before it
_CHILD_CODE = ("import json, sys; sys.path[:] = json.loads(sys.argv[2]); "
               "from forklift_core.live.layer_process import _child_entry; _child_entry()")


class MapFailed(RuntimeError):
    """The map's own code raised in the child."""


def _child_entry() -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # the run's own end closes the socket
    from forklift_core import kernels
    from forklift_core.perception import obstacle_grid as og

    conn = Connection(int(sys.argv[1]))
    kernels.set_mode(sys.argv[3])
    kernels.warm_up()
    og.CLEAR_KERNEL, og.WINDOWS = json.loads(sys.argv[4])
    conn.send({"pid": os.getpid(), "kernels": kernels.mode(), "map_cells": og.WINDOWS})
    while True:
        try:
            fn, job = pickle.loads(conn.recv_bytes())
        except (EOFError, OSError):
            return
        try:
            out = ("ok", fn(job))
        except Exception as exc:  # noqa: BLE001 -- told; the worker ends on it as on its own
            out = ("err", f"{type(exc).__name__}: {exc}")
        try:
            conn.send_bytes(pickle.dumps(out, pickle.HIGHEST_PROTOCOL))
        except OSError:
            return


class ProcessWorker(ThreadWorker):
    """``state``: starting | ready | gone:<why> | closed. ``told``: called with a row when it changes."""

    def __init__(self, *, told=None) -> None:
        self._told, self._conn, self._proc = told, None, None
        self._state_lock, self.state = threading.Lock(), "starting"
        super().__init__()
        threading.Thread(target=self._start, name="real-layer-start", daemon=True).start()

    def submit(self, job, fn) -> None:
        super().submit(job, partial(self._ask, fn))

    def _ask(self, fn, job):
        if self.state != "ready":
            return fn(job)
        try:
            self._conn.send_bytes(pickle.dumps((fn, job), pickle.HIGHEST_PROTOCOL))
            kind, out = pickle.loads(self._conn.recv_bytes())
        except (EOFError, OSError) as exc:
            if self._stop:
                return None
            self._now(f"gone:{type(exc).__name__}")
            return fn(job)
        if kind == "err":
            raise MapFailed(out)
        return out

    def _now(self, state: str, **row) -> None:
        with self._state_lock:
            if self.state == "closed":
                return
            self.state = state
        if self._told is not None:
            self._told({"t": "layer_process", "ns": time.monotonic_ns(), "state": state, **row})

    def _start(self) -> None:
        from forklift_core import kernels
        from forklift_core.perception import obstacle_grid as og

        ours, theirs = socket.socketpair()
        try:
            with own_cores.elsewhere():  # off the control loop's cores
                proc = subprocess.Popen(
                    [sys.executable, "-c", _CHILD_CODE, str(theirs.fileno()),
                     json.dumps([p for p in sys.path if isinstance(p, str)]), kernels.mode(),
                     json.dumps([og.CLEAR_KERNEL, og.WINDOWS])],
                    pass_fds=(theirs.fileno(),), env={**os.environ, **{k: "1" for k in BLAS_VARS}},
                    stdin=subprocess.DEVNULL, close_fds=True)
        except Exception as exc:  # noqa: BLE001 -- the thread draws them
            ours.close()
            self._now(f"gone:{type(exc).__name__}")
            return
        finally:
            theirs.close()
        with self._state_lock:
            self._proc, self._conn = proc, Connection(ours.detach())
            closed = self.state == "closed"
        if closed:  # closed while it started
            self._end()
            return
        try:
            info = self._conn.recv()
        except (EOFError, OSError) as exc:
            self._now(f"gone:{type(exc).__name__}")
            return
        self._now("ready", **info)

    def _end(self) -> None:
        proc = self._proc
        if proc is not None:
            if proc.poll() is None:
                proc.kill()  # it holds nothing: maps only
            proc.wait(5)

    def close(self) -> None:
        super().close()
        with self._state_lock:
            self.state = "closed"
        self._end()


__all__ = ["MapFailed", "ProcessWorker"]
