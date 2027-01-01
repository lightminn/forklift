"""The explorer's decisions (``Explorer.decide``: seconds of planning) in a process of their own.

The client that asks also keeps the console's lease alive and holds the truck at zero, every 50 ms on one event loop.
With the planning in a thread of that process the loop waited for the interpreter's lock up to 0.5 s at a time on a
slow node (0.05 s on a laptop, 2026-12-22), and two hand-over runs lost the 1 s lease in the middle of a decision: the
survey ended ``left_teleop``.
"""

from __future__ import annotations

import multiprocessing
import signal
import sys
import threading
import traceback


LIMIT_S = 180.0  # far past a decision: a few plans of 2 s each, the way home 10 s, a slow computer four times that


class Lost(RuntimeError):
    """No answer will come from the process."""


def _serve(conn) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl-C is the client's to answer
    import forklift_core.survey.explore  # noqa: F401 -- the planner's imports before the first question
    from forklift_core import kernels

    kernels.prefer_fast()  # its own process: the client's choice does not reach it (the distance table 4 times faster)
    kernels.warm_route_search()  # and only then are the ways searched compiled: on the truck a search in Python ran out of its seconds
    print(f"survey: the ways are searched {kernels.route_search()}", file=sys.stderr, flush=True)  # "python": several times slower, and it goes on
    conn.send("ready")
    while True:
        try:
            ex, asked = conn.recv()
        except EOFError:  # the client is gone
            return
        try:
            answer = (ex.decide(*asked), vars(ex), None)
        except Exception:  # noqa: BLE001 -- told to the client, whose call it is
            answer = (None, None, traceback.format_exc())
        try:
            conn.send(answer)
        except OSError:
            return


class DecideApart:
    """``decide`` waits for the answer: call it from a thread (waiting holds no lock of the interpreter)."""

    def __init__(self):
        spawn = multiprocessing.get_context("spawn")  # a fork of a process with threads may hold their locks for good
        self._conn, theirs = spawn.Pipe()
        self.process = spawn.Process(target=_serve, args=(theirs,), daemon=True)
        self.process.start()
        theirs.close()
        self._ready = False

    def decide(self, ex, *args, limit_s: float = LIMIT_S):
        """``ex.decide(*args)``, with ``ex`` brought to what the decision left (its ``events`` stay the same list).
        ``Lost``: the process ended, or was ended for no answer within ``limit_s``; ``ex`` is as it was."""
        late = threading.Timer(limit_s, self.process.kill)  # whatever this waits in then ends with the process
        late.daemon = True
        late.start()
        try:
            if not self._ready:
                self._ready = self._conn.recv() == "ready"
            self._conn.send((ex, args))
            decision, left, error = self._conn.recv()
        except (EOFError, OSError) as exc:
            raise Lost(f"the deciding process ended ({type(exc).__name__}; {limit_s:g} s at most)") from exc
        finally:
            late.cancel()
        if error is not None:
            raise RuntimeError(f"Explorer.decide failed in its process:\n{error}")
        events = ex.events
        events[:] = left["events"]
        vars(ex).update({**left, "events": events})
        return decision

    def close(self) -> None:
        self.process.kill()  # a decide waiting in a thread ends with it (``Lost``)
        self.process.join(timeout=2.0)
