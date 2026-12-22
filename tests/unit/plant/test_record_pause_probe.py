"""The pause probe (2026-12-01): a 67 ms stop of the Jetson's console process ended a hold and its record could not
tell a slow fsync, a garbage collection or the scheduler apart; the probe puts each into the record as a row."""

import gc
import io
import time

from forklift_core.plant import record_sync as rs


def test_loop_gaps_and_notes_drain_as_rows_and_the_queue_is_bounded():
    p = rs.PauseProbe(maxlen=3)
    reads = iter([(0, 0, 0, 0), (1_000_000, 0, 1_000_000, 10_100_000), (4_000_000, 50_000_000, 6_000_000, 80_050_000)])
    p._sched.read = lambda: next(reads)
    p.loop_start(0)
    p.loop_tick(10_000_000)  # 10 ms: no pause
    p.loop_tick(80_000_000)  # 70 ms: a pause from 10 ms
    p.note("fsync", 5, 25.0)
    rows = p.drain()
    assert rows == [{"t": "pause", "kind": "loop_gap", "host_ns": 10_000_000, "ms": 70.0,
                     "read_ms": 0.1, "cpu_ms": 3.0, "wait_ms": 50.0, "process_cpu_ms": 5.0},
                    {"t": "pause", "kind": "fsync", "host_ns": 5, "ms": 25.0}]
    assert p.drain() == []
    for i in range(10):
        p.note("write", i, 30.0)
    assert [r["host_ns"] for r in p.drain()] == [7, 8, 9]  # bounded: the newest kept


def test_a_collection_past_the_threshold_is_noted(monkeypatch):
    p = rs.PauseProbe()
    monkeypatch.setattr(rs, "SLOW_GC_MS", 0.0)
    p.install_gc()
    try:
        gc.collect()
    finally:
        gc.callbacks.remove(p._on_gc)
    rows = p.drain()
    assert rows and rows[0]["kind"] == "gc" and rows[0]["generation"] == 2


def test_a_slow_fsync_is_noted_by_the_sync_thread(tmp_path, monkeypatch):
    p = rs.PauseProbe()
    monkeypatch.setattr(rs, "SLOW_FSYNC_MS", 0.0)
    real = rs.os.fsync

    def slow(fd):
        time.sleep(0.002)
        real(fd)

    monkeypatch.setattr(rs.os, "fsync", slow)
    with open(tmp_path / "r.jsonl", "w") as f:
        s = rs.PeriodicSync(f, period=0.01, probe=p)
        time.sleep(0.08)
        s.stop()
    rows = p.drain()
    assert rows and all(r["kind"] == "fsync" and r["ms"] >= 0 for r in rows)
    assert rs.PeriodicSync(io.StringIO(), probe=p)._thread is None  # no descriptor: no thread


def test_the_console_record_writes_the_pauses_before_the_next_row(tmp_path):
    import json
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import bench_console as bc

    rec = bc.RunRecord(tmp_path, "hold", "M")
    try:
        rs.PROBE.note("loop_gap", 123, 67.0)
        rec.emit({"t": "state", "host_ns": 200})
        rec.emit({"t": "state", "host_ns": 210})
    finally:
        rec.close()
    rows = [json.loads(line) for line in (rec.dir / "run.jsonl").read_text().splitlines()]
    assert rows[0] == {"t": "pause", "kind": "loop_gap", "host_ns": 123, "ms": 67.0}
    assert rows[1] == {"t": "state", "host_ns": 200}
    assert rows[2] == {"t": "state", "host_ns": 210}


def test_a_collection_during_a_drain_never_deadlocks():
    """Codex pause-probe r1 P1: the gc callback notes into the queue while the same thread drains it."""
    import collections

    p = rs.PauseProbe()
    calls = {"n": 0}

    class GcInDrain(collections.deque):
        def popleft(self):
            calls["n"] += 1
            if calls["n"] == 2:  # a 10 ms collection, inside the drain, on this thread
                p._on_gc("start", {})
                p._gc_start -= 10_000_000
                p._on_gc("stop", {"generation": 0, "collected": 1})
            return super().popleft()

    p._q = GcInDrain(maxlen=512)
    for i in range(5):
        p.note("write", i, 30.0)
    rows = p.drain()  # returns: there is no lock to wait on
    assert len(rows) == 6 and rows[-1]["kind"] == "gc" and not hasattr(p, "_lock")


def test_final_rows_stay_last_with_pauses_pending(tmp_path):
    """Codex pause-probe r1 P2: the pauses go before the row, so a final row is still the last one."""
    import json
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import bench_console as bc

    rec = bc.RunRecord(tmp_path, "duty", "L")
    try:
        rec.emit({"t": "state"})
        rs.PROBE.note("fsync", 5, 25.0)
        assert rec.final_row({"t": "result"})
    finally:
        rec.close()
    kinds = [json.loads(line)["t"] for line in (rec.dir / "run.jsonl").read_text().splitlines()]
    assert kinds == ["state", "pause", "result"]


def _gap(work):
    p = rs.PauseProbe()
    p.loop_start()
    p.loop_tick()
    work()
    p.loop_tick()
    rows = [r for r in p.drain() if r["kind"] == "loop_gap"]
    assert rows
    return rows[-1]


def test_a_gap_tells_its_own_work_from_its_sleep():
    def busy():
        end = time.thread_time() + 0.06
        while time.thread_time() < end:
            pass

    ran, slept = _gap(busy), _gap(lambda: time.sleep(0.06))
    assert ran["cpu_ms"] >= 55 and ran["process_cpu_ms"] >= 55
    assert slept["cpu_ms"] < 20 and slept["ms"] >= 60


def test_a_gap_another_process_took_the_cpu_for_is_a_wait():
    """The loop's thread shares one CPU with three busy processes (as pinned, so on any host)."""
    import os
    import subprocess
    import sys

    import pytest

    if rs.SchedClock().read()[1] is None:
        pytest.skip("this kernel does not tell the run-queue wait")
    before = os.sched_getaffinity(0)
    cpu = min(before)
    kids = []
    try:
        os.sched_setaffinity(0, {cpu})
        for _ in range(3):
            kids.append(subprocess.Popen([sys.executable, "-c", "while True: pass"]))
        time.sleep(0.3)

        def busy():
            end = time.thread_time() + 0.05
            while time.thread_time() < end:
                pass

        row = _gap(busy)
    finally:
        os.sched_setaffinity(0, before)
        for k in kids:
            k.kill()
            k.wait()
    assert row["wait_ms"] > 25 and row["cpu_ms"] < 0.8 * row["ms"], row


def test_a_kernel_without_the_wait_says_none():
    c = rs.SchedClock()
    c.read()

    def zeros(fd, buf, n, off):
        buf.value = b"0 0 0\n"
        return 6
    c._pread = zeros
    cpu, wait, proc, now = c.read()
    assert wait is None and now > 0 and cpu > 0 and proc > 0


def test_the_read_never_hands_the_interpreter_to_a_busy_thread():
    """Codex loop-gap r1 P2-1: os.pread gave the lock away, and the loop waited behind the busy thread at each cycle."""
    import threading

    c, on = rs.SchedClock(), True

    def spin():
        while on:
            pass

    t = threading.Thread(target=spin)
    t.start()
    took = []
    try:
        for _ in range(150):
            time.sleep(0.001)
            t0 = time.perf_counter()
            c.read()
            took.append((time.perf_counter() - t0) * 1e3)
    finally:
        on = False
        t.join()
    assert sorted(took)[len(took) * 9 // 10] < 1.0, sorted(took)[-20:]  # os.pread: about 5 ms, the switch interval


def test_a_stop_inside_either_sample_leaves_the_shares_unknown():
    """Codex loop-gap r2 P2-2: the wait before the gap's own first sample ended belongs to no one side."""
    import pytest

    late_first = [(0, 0, 0, 0), (0, 62_000_000, 0, 72_000_000), (0, 62_000_000, 0, 72_300_000)]
    late_last = [(0, 0, 0, 0), (0, 0, 0, 10_100_000), (0, 0, 0, 90_000_000)]
    for reads, late in ((late_first, 62.0), (late_last, 17.7)):
        p = rs.PauseProbe()
        it = iter(reads)
        p._sched.read = lambda it=it: next(it)
        p.loop_start(0)
        p.loop_tick(10_000_000)
        p.loop_tick(72_300_000)
        row = p.drain()[-1]
        assert row["read_ms"] == pytest.approx(late)
        assert row["cpu_ms"] is row["wait_ms"] is row["process_cpu_ms"] is None


def test_the_clocks_can_be_turned_off(monkeypatch):
    monkeypatch.setenv(rs.SCHED_ENV, "off")
    p = rs.PauseProbe()
    p.loop_start(0)
    p.loop_tick(10_000_000)
    p.loop_tick(80_000_000)
    assert p.drain() == [{"t": "pause", "kind": "loop_gap", "host_ns": 10_000_000, "ms": 70.0}]
