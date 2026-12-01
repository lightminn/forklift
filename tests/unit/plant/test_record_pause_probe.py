"""The pause probe (2026-12-01): a 67 ms stop of the Jetson's console process ended a hold and its record could not
tell a slow fsync, a garbage collection or the scheduler apart; the probe puts each into the record as a row."""

import gc
import io
import time

from forklift_core.plant import record_sync as rs


def test_loop_gaps_and_notes_drain_as_rows_and_the_queue_is_bounded():
    p = rs.PauseProbe(maxlen=3)
    p.loop_start(0)
    p.loop_tick(10_000_000)  # 10 ms: no pause
    p.loop_tick(80_000_000)  # 70 ms: a pause from 10 ms
    p.note("fsync", 5, 25.0)
    rows = p.drain()
    assert rows == [{"t": "pause", "kind": "loop_gap", "host_ns": 10_000_000, "ms": 70.0},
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
