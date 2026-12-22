"""A run record forced to disk on its own thread (2026-11-30: the Jetson lost power mid-run three times and the
run's record, still in the page cache, was lost). The writer only flushes its rows to the OS; this thread fsyncs the
file every ``period`` s, so the send loop never waits on the disk. Errors are counted for the writer to report."""

from __future__ import annotations

import collections
import ctypes
import gc
import io
import os
import threading
import time

FSYNC_EVERY_S = 0.2
# what counts as a pause worth a row (2026-12-01: a 67 ms stop of the Jetson's console process ended a hold, and the
# record could not tell a slow fsync, a garbage collection or the scheduler apart)
SLOW_FSYNC_MS = 20.0
SLOW_WRITE_MS = 20.0
SLOW_GC_MS = 5.0
LOOP_GAP_MS = 30.0
SCHED_READ_MS = 2.0  # a clock sample taken longer than this after its cycle's start says nothing of a gap
SCHED_ENV = "FORKLIFT_LOOP_GAP_CLOCKS"  # "off": no clock is read each cycle, a gap's row has its length alone


class SchedClock:
    """The calling thread's CPU time, its wait on the run queue (Linux schedstat) and the whole process's CPU time, in
    ns, then the host clock once they are read. Read every cycle of a control loop, so it never gives the interpreter
    lock away: os.pread does, and the loop then waits its turn behind the process's busy threads (5 ms and more), hence
    libc's own through ``ctypes.PyDLL``, which keeps it. The wait is None where it cannot be read or the kernel does not
    tell it (then the line is all 0)."""

    def __init__(self) -> None:
        self._tid: int | None = None
        self._fd = -1
        self._buf = ctypes.create_string_buffer(96)
        try:
            self._pread = ctypes.PyDLL(None).pread
            self._pread.argtypes = (ctypes.c_int, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_long)
            self._pread.restype = ctypes.c_ssize_t
        except (OSError, AttributeError):
            self._pread = None

    def _wait_ns(self) -> int | None:
        tid = threading.get_native_id()
        try:
            if tid != self._tid:
                old, self._tid, self._fd = self._fd, tid, -1
                if old >= 0:
                    os.close(old)
                self._fd = os.open(f"/proc/self/task/{tid}/schedstat", os.O_RDONLY)
            if self._fd < 0 or self._pread is None:
                return None
            n = self._pread(self._fd, self._buf, 95, 0)
            ran, waited, _n = (int(v) for v in self._buf.raw[:max(n, 0)].split())
        except (OSError, ValueError):
            return None
        return waited if ran else None

    def read(self) -> tuple[int, int | None, int, int]:
        return time.thread_time_ns(), self._wait_ns(), time.process_time_ns(), time.monotonic_ns()


class PauseProbe:
    """Pauses of this process, kept as (kind, host_ns at the start, ms, detail) until a record drains them: fsyncs
    and record writes past their thresholds (reported by PeriodicSync and the writers), garbage collections past
    SLOW_GC_MS (gc.callbacks, installed once) and gaps of a main loop past LOOP_GAP_MS (``loop_tick``). A gap carries
    what the loop's thread did in it: ``cpu_ms`` it ran, ``wait_ms`` it was ready without a CPU (behind any thread, this
    process's too); the rest it slept -- the cycle's own sleep, I/O, a lock or the interpreter's, which the row cannot
    tell apart. ``process_cpu_ms`` past ``cpu_ms`` is what the process's other threads ran meanwhile, no proof that it
    waited for them. All three are None when either end's sample came late (``read_ms`` past SCHED_READ_MS: a stop inside
    the reading falls to one side or the other); SCHED_ENV turns them off. No lock: a deque's
    append and popleft are atomic, and a collection may run its callback in the middle of a drain on the same
    thread (Codex pause-probe r1 P1: a lock there deadlocks the control loop). A bounded queue: an undrained probe
    never grows."""

    def __init__(self, maxlen: int = 512) -> None:
        self._q: collections.deque = collections.deque(maxlen=maxlen)
        self._gc_start: int | None = None
        self._gc_installed = False
        self._loop_last: int | None = None
        self._sched = None if os.environ.get(SCHED_ENV) == "off" else SchedClock()
        self._sched_last: tuple | None = None  # (the sample, ms from its cycle's start to its end)

    def install_gc(self) -> None:
        if not self._gc_installed:
            gc.callbacks.append(self._on_gc)
            self._gc_installed = True

    def _on_gc(self, phase: str, info: dict) -> None:
        now = time.monotonic_ns()
        if phase == "start":
            self._gc_start = now
        elif self._gc_start is not None:
            ms = (now - self._gc_start) / 1e6
            if ms >= SLOW_GC_MS:
                self.note("gc", self._gc_start, ms, {"generation": info.get("generation"),
                                                     "collected": info.get("collected")})
            self._gc_start = None

    def note(self, kind: str, start_ns: int, ms: float, detail: dict | None = None) -> None:
        self._q.append((kind, int(start_ns), round(float(ms), 2), detail or {}))

    def loop_start(self, now_ns: int | None = None) -> None:
        """A loop begins: the time before it is no gap (bringup's waits are separate loops)."""
        self._loop_last = time.monotonic_ns() if now_ns is None else int(now_ns)
        self._sched_last = self._sample(self._loop_last)

    def loop_tick(self, now_ns: int | None = None) -> None:
        """Called once per main-loop cycle: a gap past LOOP_GAP_MS since the last call is a pause."""
        now = time.monotonic_ns() if now_ns is None else int(now_ns)
        last, self._loop_last = self._loop_last, now
        was, self._sched_last = self._sched_last, self._sample(now)  # every cycle: a gap's share needs its start too
        if last is not None and (now - last) / 1e6 >= LOOP_GAP_MS:
            self.note("loop_gap", last, (now - last) / 1e6, self._shares(was, self._sched_last))

    def _sample(self, start_ns: int) -> tuple | None:
        if self._sched is None:
            return None
        got = self._sched.read()
        return got, (got[3] - start_ns) / 1e6

    @staticmethod
    def _shares(was, is_) -> dict:
        if was is None or is_ is None:
            return {}
        late = max(was[1], is_[1], key=abs)
        known = abs(late) <= SCHED_READ_MS
        return {"read_ms": round(late, 2), **{
            k: round((b - a) / 1e6, 2) if known and a is not None and b is not None else None
            for k, a, b in zip(("cpu_ms", "wait_ms", "process_cpu_ms"), was[0], is_[0], strict=False)}}

    def pending(self) -> bool:
        return bool(self._q)

    def drain(self) -> list[dict]:
        """The pauses noted since the last drain, as record rows (the row's own keys win over a detail's)."""
        out = []
        while True:
            try:
                k, t, ms, d = self._q.popleft()
            except IndexError:
                return out
            out.append({**d, "t": "pause", "kind": k, "host_ns": t, "ms": ms})


PROBE = PauseProbe()  # one per process: the console and bringup install its gc callback and drain it into the record


class KeptFrozen:
    """What a control loop has kept for a few seconds leaves the later collections' traversal too (``gc.freeze``), as its
    start-up did. Without it each whole collection walks all the loop has kept since its start and takes longer every time:
    on the mock days of 2026-12-17 5 ms at 5 minutes and 38 ms at 40, behind every one of the 41 tick intervals over 30 ms
    (docs/validation/2026-12-18-gc-pauses.md). The young objects are collected first; a dead cycle already old then, or one
    that dies later, is not freed until the process ends, so the process's memory is told too."""
    PERIOD_S = 5.0
    MEMORY_S = 60.0

    def __init__(self, now_ns: int) -> None:
        self._next = int(now_ns) + int(self.PERIOD_S * 1e9)
        self._tell = int(now_ns) + int(self.MEMORY_S * 1e9)

    def tick(self, now_ns: int) -> float | None:
        """Once per cycle, after its frames are out. The process's resident memory (MB) once a minute, for the next cycle's
        own row: a row more could be the one a full record drops (Codex 2026-12-18)."""
        if now_ns >= self._next:
            self._next = int(now_ns) + int(self.PERIOD_S * 1e9)
            gc.collect(1)
            gc.freeze()
        if now_ns < self._tell:
            return None
        self._tell = int(now_ns) + int(self.MEMORY_S * 1e9)
        try:
            with open("/proc/self/statm", encoding="ascii") as f:
                pages = int(f.read().split()[1])
        except (OSError, ValueError, IndexError):
            return None
        return round(pages * os.sysconf("SC_PAGE_SIZE") / 2**20, 1)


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

    def __init__(self, fileobj, period: float = FSYNC_EVERY_S, probe: PauseProbe | None = PROBE) -> None:
        self.errors = 0
        self._probe = probe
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
            t0 = time.monotonic_ns()
            try:
                os.fsync(self._fd)
                ms = (time.monotonic_ns() - t0) / 1e6
                if self._probe is not None and ms >= SLOW_FSYNC_MS:
                    self._probe.note("fsync", t0, ms)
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
