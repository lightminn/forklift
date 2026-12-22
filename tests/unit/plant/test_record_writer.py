"""The teleop record's writer (record design 3): rows in order through a bounded queue and one thread, a full queue
drops and counts instead of blocking, write and close failures are counted, the footer carries the counts."""

from __future__ import annotations

import io
import json
import threading

from forklift_core.mcu_link.messages import FaultFlag, McuState, Mode, RejectReason, StateFlag
from forklift_core.plant.bringup import Sample
from forklift_core.plant.record_writer import InlineRecord, RecordWriter


def state(t):
    return McuState(mcu_time_us=t, boot_id=1, arm_gen=0, last_rx_seq=0, mode=Mode.DISARMED,
                    reject_reason=RejectReason.NONE, fault_flags=FaultFlag(0), wheel_count_left=t,
                    wheel_count_right=0, wheel_rate_left_rad_s=0.0, wheel_rate_right_rad_s=0.0, steering_rad=0.0,
                    lift_m=0.0, current_ma=(0, 0, 0, 0), duty_e4=(0, 0, 0, 0), driver_status=(0, 0, 0, 0),
                    rx_errors=0, cycle_overruns=0, flags=StateFlag(0))


class Sink(io.StringIO):
    def __init__(self, gate=None, fail_at=None, fail_close=False):
        super().__init__()
        self.gate, self.fail_at, self.fail_close, self.n = gate, fail_at, fail_close, 0

    def write(self, text):
        if self.gate is not None:
            self.gate.wait()
        self.n += 1
        if self.fail_at is not None and self.n == self.fail_at:
            raise OSError("disk")
        return super().write(text)

    def close(self):
        self.final = self.getvalue()
        if self.fail_close:
            raise OSError("close")
        super().close()


def test_rows_and_states_come_out_in_order_with_a_footer():
    sink = Sink()
    w = RecordWriter(sink)
    w.put_row({"t": "header"})
    w.put_state(Sample(10, state(1)), 12)
    w.put_row({"phase": "idle"})
    w.put_state(Sample(20, state(2)), None)
    w.close({"overruns": 0})
    rows = [json.loads(x) for x in sink.final.splitlines()]
    assert [r.get("t") for r in rows] == ["header", "state", None, "state", "footer"]
    assert rows[1]["read_ns"] == 12 and rows[1]["host_ns"] == 10 and "read_ns" not in rows[3]
    assert rows[-1] == {"t": "footer", "overruns": 0, "dropped": 0, "write_errors": 0}


def test_a_full_queue_drops_and_counts_instead_of_blocking():
    gate = threading.Event()
    sink = Sink(gate=gate)
    w = RecordWriter(sink, max_rows=5)
    for k in range(50):  # the writer is held at its first write: the queue fills
        w.put_row({"k": k})
    assert w.dropped >= 50 - 5 - 1
    gate.set()
    w.close({})
    assert json.loads(sink.final.splitlines()[-1])["dropped"] == w.dropped


def test_write_and_close_failures_are_counted_and_the_rest_goes_on():
    sink = Sink(fail_at=2, fail_close=True)
    w = RecordWriter(sink)
    for k in range(4):
        w.put_row({"k": k})
    w.close({})
    assert w.write_errors == 2  # the second row, and the close
    assert [json.loads(x).get("k") for x in sink.final.splitlines()][:3] == [0, 2, 3]


def test_a_writer_that_does_not_finish_is_reported_and_keeps_the_sink():
    # Codex code review P2-1: close must not close the sink under a writer that is still writing; it reports instead
    gate = threading.Event()
    sink = Sink(gate=gate)
    w = RecordWriter(sink, max_rows=100)
    for k in range(10):
        w.put_row({"k": k})
    res = w.close({"why": "timeout"}, timeout_s=0.1)
    assert res["finished"] is False and res["unwritten"] >= 8 and not sink.closed
    w.put_row({"late": True})  # offered after close began: dropped and counted
    assert w.dropped == 1
    gate.set()
    w._thread.join(2.0)
    assert not w._thread.is_alive() and sink.closed  # the writer drained, wrote the footer and closed
    rows = [json.loads(x) for x in sink.final.splitlines()]
    assert [r.get("k") for r in rows[:-1]] == list(range(10)) and rows[-1]["t"] == "footer"


def test_a_saturated_queue_still_closes_and_the_counts_stay_put():
    gate = threading.Event()
    sink = Sink(gate=gate)
    w = RecordWriter(sink, max_rows=3)
    for k in range(20):
        w.put_row({"k": k})
    gate.set()
    res = w.close({})
    assert res["finished"] is True and res["unwritten"] == 0
    assert (w.dropped, w.write_errors) == (res["dropped"], res["write_errors"])
    footer = json.loads(sink.final.splitlines()[-1])
    assert footer["dropped"] == res["dropped"] >= 16


def test_the_inline_record_writes_at_once():
    sink = io.StringIO()
    r = InlineRecord(sink)
    r.put_state(Sample(5, state(3)), 6)
    r.close({"x": 1})
    rows = [json.loads(x) for x in sink.getvalue().splitlines()]
    assert rows[0]["t"] == "state" and rows[0]["read_ns"] == 6 and rows[1]["t"] == "footer"


def test_a_row_accepted_just_before_close_is_written_and_a_row_being_written_counts_as_unwritten():
    # Codex code re-review: (1) a row put between the writer's empty get and the stop must still be written;
    # (2) on a timeout the row the writer holds is unwritten too
    sink = Sink()
    w = RecordWriter(sink)
    import time as _t

    _t.sleep(0.12)  # the writer is in its empty-get wait
    w.put_row({"k": "last"})
    w.close({})
    rows = [json.loads(x) for x in sink.final.splitlines()]
    assert rows[0] == {"k": "last"} and rows[-1]["t"] == "footer"
    gate = threading.Event()
    sink2 = Sink(gate=gate)
    w2 = RecordWriter(sink2)
    w2.put_row({"k": 1})
    _t.sleep(0.1)  # taken and held in write
    res = w2.close({}, timeout_s=0.1)
    assert res["finished"] is False and res["unwritten"] == 1
    gate.set()


def test_a_synced_record_reaches_the_disk_while_it_runs_and_never_after_its_close(tmp_path, monkeypatch):
    """2026-12-22: the main power is cut under a running teleop record, whose last seconds are what is read of it."""
    from forklift_core.plant import record_sync as rs

    f, synced = open(tmp_path / "r.jsonl", "x", encoding="utf-8"), []  # noqa: SIM115 -- the writer closes it
    fd, twice = f.fileno(), threading.Event()
    monkeypatch.setattr(rs.os, "fsync", lambda d: (synced.append((d, f.closed)), len(synced) > 1 and twice.set()))
    w = RecordWriter(f, sync_every_s=0.01)
    assert twice.wait(5.0)
    assert w.close({"end": 1})["finished"] and not w._sync._thread.is_alive()
    assert set(synced) == {(fd, False)}


def test_a_lazy_row_is_made_on_the_writer_thread_and_an_fsync_writer_syncs_before_closing(tmp_path, monkeypatch):
    """Real survey plan 2.1: a survey's rows (state with conn/delay, a base64 scan) are built off the caller's loop;
    its record reaches the disk before the close returns. Without ``fsync`` nothing changes."""
    from forklift_core.plant import record_writer as rw

    made, synced = [], []
    monkeypatch.setattr(rw.os, "fsync", lambda fd: synced.append(fd))
    path = tmp_path / "r.jsonl"
    w = RecordWriter(open(path, "x", encoding="utf-8"), fsync=True)  # noqa: SIM115 -- the writer closes it
    w.put_lazy(lambda: made.append(threading.current_thread().name) or {"k": "lazy"})
    res = w.close({"end": 1})
    assert res["finished"] and made == ["record-writer"] and len(synced) == 1
    rows = [json.loads(x) for x in path.read_text().splitlines()]
    assert rows[0] == {"k": "lazy"} and rows[-1]["t"] == "footer"
    plain = RecordWriter(open(tmp_path / "p.jsonl", "x", encoding="utf-8"))  # noqa: SIM115
    plain.close({})
    assert len(synced) == 1
    inline = io.StringIO()
    InlineRecord(inline).put_lazy(lambda: {"k": 2})
    assert json.loads(inline.getvalue()) == {"k": 2}
