"""The run record's background fsync (2026-11-30: a power cut lost a whole run record)."""

import io
import time

from forklift_core.plant.record_sync import PeriodicSync


def test_a_file_is_synced_on_its_own_thread_and_stops_when_closed(tmp_path, monkeypatch):
    calls = []
    import forklift_core.plant.record_sync as rs

    monkeypatch.setattr(rs.os, "fsync", lambda fd: calls.append(fd))
    f = open(tmp_path / "run.jsonl", "w", encoding="utf-8")
    s = PeriodicSync(f, period=0.02)
    f.write("x\n")
    f.flush()
    time.sleep(0.15)
    assert calls and s.errors == 0
    s.stop()
    n = len(calls)
    time.sleep(0.06)
    assert len(calls) == n  # nothing after stop()
    f.close()


def test_an_in_memory_record_has_no_thread_and_a_failure_is_counted(tmp_path, monkeypatch):
    assert PeriodicSync(io.StringIO())._thread is None
    import forklift_core.plant.record_sync as rs

    def eio(fd):
        raise OSError(5, "Input/output error")

    monkeypatch.setattr(rs.os, "fsync", eio)
    f = open(tmp_path / "run.jsonl", "w", encoding="utf-8")
    s = PeriodicSync(f, period=0.02)
    time.sleep(0.1)
    s.stop()
    f.close()
    assert s.errors >= 1 and "Input/output" in s.last_error
