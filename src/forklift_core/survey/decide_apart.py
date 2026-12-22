"""The explorer's decisions (``Explorer.decide``: seconds of planning) in a process of their own.

The client that asks also keeps the console's lease alive and holds the truck at zero, every 50 ms on one event loop.
With the planning in a thread of that process the loop waited for the interpreter's lock up to 0.5 s at a time on a
slow node (0.05 s on a laptop, 2026-12-22), and two hand-over runs lost the 1 s lease in the middle of a decision: the
survey ended ``left_teleop``.
"""

from __future__ import annotations

import multiprocessing
import signal
import traceback


class Lost(RuntimeError):
    """The process ended without an answer."""


def _serve(conn) -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # Ctrl-C is the client's to answer
    import forklift_core.survey.explore  # noqa: F401 -- the planner's imports before the first question

    conn.send("ready")
    while True:
        try:
            ex, asked = conn.recv()
        except EOFError:  # the client is gone
            return
        try:
            conn.send((ex.decide(*asked), vars(ex), None))
        except Exception:  # noqa: BLE001 -- told to the client, whose call it is
            conn.send((None, None, traceback.format_exc()))


class DecideApart:
    """One question at a time: ``ask``, then ``poll`` until it is not None."""

    def __init__(self):
        spawn = multiprocessing.get_context("spawn")  # a fork of a process with threads may hold their locks for good
        self._conn, theirs = spawn.Pipe()
        self.process = spawn.Process(target=_serve, args=(theirs,), daemon=True)
        self.process.start()
        theirs.close()
        self._ready, self._ask, self._ex = False, None, None

    def ask(self, ex, *args) -> None:
        self._ex, self._ask = ex, (ex, args)

    def poll(self):
        """The decision, with the explorer brought to what the decision left (its ``events`` stay the same list); None
        while it is not there. ``Lost``: no answer will come, the explorer is as it was asked."""
        try:
            if not self._ready:
                if not self._conn.poll():
                    if not self.process.is_alive():
                        raise Lost("the deciding process ended")
                    return None
                self._ready = self._conn.recv() == "ready"
            if self._ask is not None:
                self._conn.send(self._ask)
                self._ask = None
            if not self._conn.poll():
                if not self.process.is_alive():
                    raise Lost("the deciding process ended")
                return None
            decision, left, error = self._conn.recv()
        except (EOFError, OSError) as exc:
            raise Lost(f"the deciding process ended ({type(exc).__name__})") from exc
        if error is not None:
            raise RuntimeError(f"Explorer.decide failed in its process:\n{error}")
        events = self._ex.events
        events[:] = left["events"]
        vars(self._ex).update({**left, "events": events})
        return decision

    def close(self) -> None:
        self.process.kill()
        self.process.join(timeout=2.0)
        self._conn.close()
