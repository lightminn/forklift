"""The real recognition feed's frame reads on three child processes (read-speed plan
``docs/plans/2026-12-07-read-frame-speed.md`` 3).

Each child runs ``bundled_decision.read_frame`` on the frames it is handed -- the same function on the same input as
the parent's frame-by-frame read, so the reads are the same. The pool is hand-run rather than
``multiprocessing.Pool`` / ``concurrent.futures``: a stopped child ignores their SIGTERM and blocks their join, a child
dying while holding their queue lock can stop ``terminate()`` itself, their start waits on the children, and a child
whose start-up keeps failing is started again for ever (Codex plan rounds 2-3).

- Children: fresh interpreters (``subprocess`` running this module's ``_child_entry``; direct children, so SIGKILL
  and wait reap them; fork-then-exec is safe beside the loop's threads), each on its own socket pair wrapped as a
  ``multiprocessing`` ``Connection``, ``os.nice(nice)``, BLAS threads 1 in their own environment, SIGINT ignored (the
  parent ends them). Not ``multiprocessing`` spawn: that imports the launching tool's ``__main__`` again in every
  child, with all it imports -- memory the Jetson does not have. The parent's ``sys.path`` is set before anything is
  imported, and a child that loaded this module from another file than the parent gives the pool up (another tree's
  reads). Started once, at session start, by a daemon starter thread: assembly never waits; a starter that cannot
  start leaves the pool given up, never the feed. Every child reports its PID, nice and threads on its own pipe
  within ``ready_s`` of the start; one that does not, or fails to start, gives up the pool.
- Per child a sender thread (a stopped child blocks it, not the read) and a receiver thread (a child that sent part
  of a message blocks it, not the read). Every task carries the window's number and the frame's; a reply from another
  window is dropped.
- ``read`` raises ``PoolUnavailable`` when the pool is not ready, gave up or a child is silent past ``stall_s`` or
  gone (then every child is SIGKILLed and reaped), ``ChildFailed`` when a child's read raised (the pool stays),
  ``ReadPoolClosed`` once closing -- checked after every reply too, so a child ending because of ``close`` never
  reads as a death. The caller reads the window frame by frame itself on the first two -- the original path, so the
  same reads and the same exception.
"""
from __future__ import annotations

import importlib
import itertools
import json
import os
import queue
import signal
import socket
import subprocess
import sys
import threading
import time
from multiprocessing.connection import Connection

from forklift_core import own_cores

BLAS_VARS = ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "BLIS_NUM_THREADS")
DEFAULT_READ = "forklift_core.perception.bundled_decision:read_frame"
WORKERS = 3          # lead 2026-12-07: three of the Jetson's six cores; teleop, the loop, the scan layer and SLAM keep 3
NICE = 10            # behind the control loop; the 2026-12-07 Jetson run had no teleop overrun at 10 (19 untested)
READY_S = 60.0       # every child's ready report, from the start
STALL_S = 90.0       # one window's wait; the Jetson's slowest window (C 15 frames on one child) is about 90 s today
POLL_S = 0.5         # the read's wait step: the closing flag is seen within it
# argv: socket fd, sys.path (JSON), nice, read target. sys.path first: nothing of the repository is imported before.
_CHILD_CODE = ("import json, sys; sys.path[:] = json.loads(sys.argv[2]); "
               "from forklift_core.live.read_pool import _child_entry; _child_entry()")


class PoolUnavailable(RuntimeError):
    """Not ready, given up, or broken during this read: read the window in the parent. ``args[0]``: "starting" or
    why it gave up."""


class ChildFailed(RuntimeError):
    """A child's read raised: read the window in the parent (the same exception comes out there)."""


class ReadDropped(RuntimeError):
    """``read``'s ``dropped`` said so: its reads were not waited for."""


class ReadPoolClosed(RuntimeError):
    """The session is closing: the read ends here, never in the parent."""


def _resolve(target: str):
    mod, _, name = target.partition(":")
    return getattr(importlib.import_module(mod), name)


def _child_entry() -> None:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    fd, _path, nice, target, warm_first = sys.argv[1:6]
    _child_main(Connection(int(fd)), int(nice), target, warm_first == "1")


def _child_main(conn, nice: int, read_target: str, warm_first: bool = False) -> None:
    """The child: nice, its threads, the read imported, the ready report; then frame reads until ``None``."""
    try:
        os.nice(int(nice))
        read = _resolve(read_target)
        from forklift_core.perception import fast

        if warm_first:
            fast.warm_up()
        info = {"pid": os.getpid(), "nice": os.nice(0), "env": {k: os.environ.get(k) for k in BLAS_VARS},
                "main": getattr(sys.modules.get("__main__"), "__file__", None),  # None: no tool imported again
                "module": os.path.realpath(__file__)}
        try:
            from threadpoolctl import threadpool_info
        except ImportError:
            info["blas_threads"] = None
        else:
            info["blas_threads"] = max((int(p.get("num_threads", 1)) for p in threadpool_info()), default=1)
    except BaseException as exc:  # noqa: BLE001 -- reported, the parent gives the pool up
        conn.send(("init_failed", f"{type(exc).__name__}: {exc}"))
        return
    conn.send(("ready", info))
    if not warm_first:
        fast.warm_up()  # after the report: the first look waits for what is left of it, the pool's start does not
    parts: list = []  # the scenes of a task of several, before the task itself
    while True:
        try:
            msg = conn.recv()
        except (EOFError, OSError):
            return
        if msg is None:
            return
        if msg[0] == "part":
            parts.append(msg[1:])
            continue
        window, frame, scene, spec, stage, through, kw = msg
        if isinstance(scene, tuple):
            scene = (*(p for w, f, p in parts if (w, f) == (window, frame)), *scene)
        parts = []
        try:
            if stage == "deck":  # the way in's (``real_recognition_feed.DeckLook``): ``spec`` its deck, ``through`` where it is,
                # whether the floor is looked for, and the whole pallet's spec or None
                from forklift_core.perception.deck_tracking import read_scene

                out = read_scene(scene, through[0], spec, refit=through[1], whole=through[2])
            elif stage == "forks":  # how high they stand (``fork_look.ForkLook``)
                from forklift_core.perception.fork_height import read_forks

                out = read_forks(scene, *through)
            else:
                out = read(scene, spec, stage=stage, b_openings_through=through, **kw)
        except BaseException as exc:  # noqa: BLE001 -- the parent reads the window again and raises it there
            conn.send(("err", window, frame, type(exc).__name__))
            continue
        conn.send(("ok", window, frame, out))


_STOP_SENDER = object()


class _Child:
    def __init__(self, index: int, proc, conn, results: queue.Queue):
        self.index, self.proc, self.conn = index, proc, conn
        self.out: queue.Queue = queue.Queue()
        self.sender = threading.Thread(target=self._send, name=f"read-pool-send-{index}", daemon=True)
        self.receiver = threading.Thread(target=self._recv, args=(results,), name=f"read-pool-recv-{index}",
                                         daemon=True)

    def start(self) -> None:
        """Both threads, or neither left running and the socket closed (the caller then gives the pool up)."""
        try:
            self.sender.start()
            self.receiver.start()
        except BaseException:
            self.stop()
            raise

    def stop(self) -> None:
        self.out.put(_STOP_SENDER)
        try:
            self.conn.close()  # the receiver's recv ends with OSError
        except OSError:
            pass

    def _send(self) -> None:
        while True:
            msg = self.out.get()
            if msg is _STOP_SENDER:
                return
            try:
                self.conn.send(msg)
            except (OSError, ValueError, EOFError):
                return
            if msg is None:
                return

    def _recv(self, results: queue.Queue) -> None:
        while True:
            try:
                msg = self.conn.recv()
            except (EOFError, OSError, ValueError):
                results.put((self.index, ("gone",)))
                return
            except Exception as exc:  # noqa: BLE001 -- an unreadable reply: the child is not trusted further
                results.put((self.index, ("gone", type(exc).__name__)))
                return
            results.put((self.index, msg))


class ReadPool:
    """See the module docstring. ``state``: starting | ready | broken | closed; ``reason`` why it broke."""

    def __init__(self, *, workers: int = WORKERS, nice: int = NICE, ready_s: float = READY_S,
                 stall_s: float = STALL_S, read_target: str = DEFAULT_READ, warm_first: bool = False, clock=time.monotonic):
        """``warm_first``: ready only once its steps are compiled -- for a ``stall_s`` shorter than that may take."""
        if workers < 1:
            raise ValueError("workers >= 1")
        self.warm_first = bool(warm_first)
        self.workers, self.nice, self.ready_s, self.stall_s = int(workers), int(nice), float(ready_s), float(stall_s)
        self.read_target, self._clock = read_target, clock
        self.state, self.reason = "starting", None
        self.reports: list = []
        self._children: list[_Child] = []
        self._procs: list = []
        self._results: queue.Queue = queue.Queue()
        self._lock = threading.Lock()        # state and the two lists; never held across a blocking call
        self._read_lock = threading.Lock()   # one window at a time
        self._closing = threading.Event()
        self._windows = itertools.count(1)
        self._starter: threading.Thread | None = None

    # --- start -------------------------------------------------------------------------------------------------
    def start(self) -> "ReadPool":
        """Never raises: a starter thread that cannot start gives the pool up (``start_failed``)."""
        try:
            self._starter = threading.Thread(target=self._start, name="read-pool-start", daemon=True)
            self._starter.start()
        except Exception as exc:  # noqa: BLE001 -- the reads stay in the parent
            self._starter = None
            self._give_up(f"start_failed:{type(exc).__name__}")
        return self

    def _start(self) -> None:
        try:
            self._start_children()
        finally:
            if self._closing.is_set():
                self._kill_all(join_s=5.0)  # a child started after ``close`` took its list is reaped here

    def _start_children(self) -> None:
        deadline = self._clock() + self.ready_s
        env = dict(os.environ, **{k: "1" for k in BLAS_VARS})
        path = json.dumps([p for p in sys.path if isinstance(p, str)])
        try:
            for i in range(self.workers):
                if self._closing.is_set():
                    return
                if self._clock() >= deadline:  # checked before every start, not only after the last (impl r2 P2-2)
                    self._give_up("ready_timeout")
                    return
                ours, theirs = socket.socketpair()
                try:
                    with own_cores.elsewhere():  # off the control loop's cores
                        proc = subprocess.Popen(
                            [sys.executable, "-c", _CHILD_CODE, str(theirs.fileno()), path, str(self.nice),
                             self.read_target, "1" if self.warm_first else "0"],
                            pass_fds=(theirs.fileno(),), env=env, stdin=subprocess.DEVNULL, close_fds=True)
                except BaseException:
                    ours.close()
                    raise
                finally:
                    theirs.close()
                with self._lock:
                    self._procs.append(proc)  # registered before anything else can fail: reaped by _kill_all
                child = _Child(i, proc, Connection(ours.detach()), self._results)
                with self._lock:
                    self._children.append(child)
                child.start()
        except Exception as exc:  # noqa: BLE001 -- the reads stay in the parent
            self._give_up(f"start_failed:{type(exc).__name__}")
            return
        ready: dict = {}
        while len(ready) < self.workers:
            if self._closing.is_set():
                return
            left = deadline - self._clock()
            if left <= 0:
                self._give_up("ready_timeout")
                return
            try:
                index, msg = self._results.get(timeout=min(POLL_S, left))
            except queue.Empty:
                continue
            if msg[0] == "ready":
                ready[index] = msg[1]
            elif msg[0] == "init_failed":
                self._give_up("init_failed")
                return
            else:  # gone before ready
                self._give_up("died")
                return
        reports = [ready[i] for i in sorted(ready)]
        self.reports = reports
        if any((r.get("blas_threads") or 1) > 1 for r in reports):
            self._give_up("threads")
            return
        if any(r.get("module") != os.path.realpath(__file__) for r in reports):
            self._give_up("other_tree")
            return
        with self._lock:
            if self.state == "starting":
                self.state = "ready"

    # --- read --------------------------------------------------------------------------------------------------
    def read(self, scenes, spec, stage, params, through, *, dropped=None) -> list:
        """The frame reads of ``scenes`` in frame order. See the module docstring for the three exceptions. ``scenes`` may still be
        coming (``real_recognition_feed.ReadAhead``): each is given to its child as it comes, and no other window is read meanwhile.
        ``dropped()`` true: nobody wants them any more, and the next window waits for no answer of theirs (``ReadDropped``)."""
        kw = {} if params is None else {"params": params}
        with self._read_lock:
            if self._closing.is_set():
                raise ReadPoolClosed()
            with self._lock:
                state, reason, children = self.state, self.reason, list(self._children)
            if state != "ready":
                raise PoolUnavailable(reason if state == "broken" else state)
            window, count = next(self._windows), 0
            for k, scene in enumerate(scenes):
                if self._closing.is_set():
                    raise ReadPoolClosed()
                count = k + 1
                out = children[k % len(children)].out
                if isinstance(scene, tuple):
                    # one by one: three scenes in one message are pickled for 10 ms on a laptop with every other thread
                    # of this process waiting, one for 0.6 (2026-12-29)
                    for part in scene[:-1]:
                        out.put(("part", window, k, part))
                    scene = scene[-1:]
                out.put((window, k, scene, spec, stage, through, kw))
            got: dict = {}
            deadline = self._clock() + self.stall_s
            while len(got) < count:
                if self._closing.is_set():
                    raise ReadPoolClosed()
                if dropped is not None and dropped():
                    raise ReadDropped()
                left = deadline - self._clock()
                if left <= 0:
                    self._give_up("stalled")
                    if self._closing.is_set():
                        raise ReadPoolClosed()  # a close during the give-up is still a close (impl r2 P2-1)
                    raise PoolUnavailable("stalled")
                try:
                    _, msg = self._results.get(timeout=min(POLL_S, left))
                except queue.Empty:
                    continue
                if self._closing.is_set():
                    raise ReadPoolClosed()  # a child ending because of close is not a death
                kind = msg[0]
                if kind == "gone":
                    self._give_up("died")
                    if self._closing.is_set():
                        raise ReadPoolClosed()
                    raise PoolUnavailable("died")
                if kind not in ("ok", "err") or msg[1] != window:
                    continue  # another window's reply, or a late ready report
                if kind == "err":
                    raise ChildFailed(msg[3])
                got[msg[2]] = msg[3]
            if self._closing.is_set():
                raise ReadPoolClosed()
            return [got[k] for k in range(count)]

    # --- stop --------------------------------------------------------------------------------------------------
    def _kill_all(self, join_s: float) -> None:
        with self._lock:
            procs, children = list(self._procs), list(self._children)
        for p in procs:
            if p.poll() is None:
                try:
                    p.kill()
                except OSError:
                    pass
        end = self._clock() + join_s
        for p in procs:
            try:
                p.wait(timeout=max(0.0, end - self._clock()))
            except subprocess.TimeoutExpired:
                pass
        for c in children:
            c.stop()

    def _give_up(self, reason: str) -> None:
        with self._lock:
            if self.state in ("broken", "closed"):
                return
            self.state, self.reason = "broken", reason
        self._kill_all(join_s=5.0)

    def close(self, *, grace_s: float = 1.0, join_s: float = 5.0) -> None:
        """Closing flag, the end message to every child, ``grace_s``, SIGKILL, reap within ``join_s``. Idempotent."""
        self._closing.set()
        with self._lock:
            already = self.state == "closed"
            self.state = "closed"
            children = list(self._children)
        if already:
            return
        for c in children:
            c.out.put(None)
        end = self._clock() + grace_s
        for c in children:
            try:
                c.proc.wait(timeout=max(0.0, end - self._clock()))
            except subprocess.TimeoutExpired:
                pass
        self._kill_all(join_s=join_s)

    def pids(self) -> list:
        with self._lock:
            return [p.pid for p in self._procs]


__all__ = ["ChildFailed", "PoolUnavailable", "ReadPool", "ReadPoolClosed"]
