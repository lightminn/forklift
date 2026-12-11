"""P4b-1 1-5 / Codex round 2 P2-2, P3 (docs/design/2026-12-04-p4b-executor-wiring.md): the teleop bridge, the bench
console and bring-up end through the link's one release path, stop their loops when the link ended, and keep a frame the
recovery guard refused in their records."""

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))


class Dev:
    def __init__(self, released=True, ever_connected=False):
        self.released, self.ever_connected, self.closed, self.ended = released, ever_connected, [], None

    def close(self, why="exit"):
        self.closed.append(why)
        return self.released


def test_the_bridge_close_goes_through_the_release_path_and_says_whether_it_released():
    import teleop_bridge

    for released in (True, False):
        bridge = teleop_bridge.Bridge.__new__(teleop_bridge.Bridge)
        bridge.dev, bridge._gc_cb = Dev(released), None
        assert bridge.close(1) is released and bridge.dev.closed == ["exit"]


def test_the_bridge_loop_stops_when_the_link_ended():
    import teleop_bridge

    cycles = []
    dev = Dev()
    bridge = SimpleNamespace(overruns=0, dev=dev)

    def cycle(now):
        cycles.append(now)
        if len(cycles) == 2:
            dev.ended = "recovery_owner_lost"

    bridge.cycle = cycle
    t = iter(range(0, 10**12, 20_000_000))
    teleop_bridge.run(bridge, duration_s=None, clock=lambda: next(t), sleep=lambda s: None)
    assert len(cycles) == 2


def test_the_bridge_records_a_frame_the_recovery_guard_refused():
    import teleop_bridge

    rows = []
    bridge = teleop_bridge.Bridge.__new__(teleop_bridge.Bridge)
    bridge.record = SimpleNamespace(put_row=rows.append)
    bridge.core = SimpleNamespace(frame_written=lambda seq, ns: None)
    bridge._log("refused", 5, b"", {"kind": "DRIVE", "seq": 7, "why": "recovery:recovery_open"})
    assert rows == [{"t": "tx_refused", "host_ns": 5, "kind": "DRIVE", "seq": 7, "why": "recovery:recovery_open"}]


def test_the_bench_console_counts_a_refused_frame_as_settled():
    import bench_console

    c = bench_console.BenchConsole.__new__(bench_console.BenchConsole)
    c.fate, c.written, c.write_info, c.cleanup_seqs, c.run = {}, {}, {}, set(), None
    c.clock = lambda: 1
    c._host_log("queued", 0, b"", {"kind": "COMMISSION", "seq": 3})
    assert c._pending(3)
    c._host_log("refused", 0, b"", {"kind": "COMMISSION", "seq": 3, "why": "recovery:recovery_open"})
    assert not c._pending(3) and c.fate[3] == "refused"


def test_the_bench_console_records_a_refused_frame_in_the_run():
    import bench_console

    c = bench_console.BenchConsole.__new__(bench_console.BenchConsole)
    c.fate, c.written, c.write_info, c.cleanup_seqs = {}, {}, {}, set()
    c.clock = lambda: 1
    emitted = []
    c.run = SimpleNamespace(ask=SimpleNamespace(axis=0))
    c._emit = lambda r, row: emitted.append(row)
    c._host_log("refused", 0, b"", {"kind": "COMMISSION", "seq": 3, "why": "recovery:recovery_open"})
    assert emitted and emitted[0]["t"] == "refused" and emitted[0]["why"] == "recovery:recovery_open"


def test_bring_up_stops_when_the_link_ended():
    import bringup

    b = bringup.Bench.__new__(bringup.Bench)
    b.link = SimpleNamespace(service=lambda host, now: [], ended="release_timeout")
    b.host, b.poll, b.emit = None, None, lambda row: None
    with pytest.raises(bringup.LinkEnded):
        b.cycle()


# --- Codex P4b-1 round 3 ---------------------------------------------------------------------------------------------

def test_the_bridge_releases_even_when_its_disarm_cycles_fail():
    """P2-2: an error in the closing DISARM's cycles still releases the device (and the error goes on)."""
    import teleop_bridge

    dev = Dev(ever_connected=True)

    def broken(host, now):
        raise OSError("gone")

    dev.receive = broken
    bridge = teleop_bridge.Bridge.__new__(teleop_bridge.Bridge)
    bridge.dev, bridge._gc_cb = dev, None
    bridge.host = SimpleNamespace(request_disarm=lambda now: None, queued_disarm_seq=lambda: 1)  # the hub close (#898)
    with pytest.raises(OSError):
        bridge.close(1)
    assert dev.closed == ["exit"]


def test_the_bridge_close_on_a_device_without_a_release_path_is_as_before():
    """P2-3: a test device (no close) -- nothing to release."""
    import teleop_bridge

    bridge = teleop_bridge.Bridge.__new__(teleop_bridge.Bridge)
    bridge.dev, bridge._gc_cb = SimpleNamespace(ever_connected=False), None
    assert bridge.close(1) is True


def test_the_bridge_loop_runs_a_bridge_without_a_device():
    """P2-3: the scheduling tests' bridge has no ``dev``."""
    import teleop_bridge

    cycles = []
    bridge = SimpleNamespace(overruns=0, cycle=cycles.append)
    t = iter(range(0, 100_000_000, 20_000_000))
    teleop_bridge.run(bridge, duration_s=0.05, clock=lambda: next(t), sleep=lambda s: None)
    assert cycles


def test_the_bench_console_exits_1_when_its_device_was_not_released(monkeypatch):
    """P2-1: whatever the console returned (a refusal 2 at the first opening included)."""
    import bench_console

    def body(argv, box):
        box["release_failed"] = True
        return 2

    monkeypatch.setattr(bench_console, "_main", body)
    assert bench_console.main([]) == 1
    monkeypatch.setattr(bench_console, "_main", lambda argv, box: 0)
    assert bench_console.main([]) == 0


def test_bring_up_exits_1_when_its_link_ended():
    """P2-1: execute() turns an ended link into an aborted result -- the exit still says the link ended."""
    import bringup

    assert bringup._exit_code(SimpleNamespace(ended="recovery_owner_lost"), 0) == 1
    assert bringup._exit_code(SimpleNamespace(ended=None), 0) == 0
    assert bringup._exit_code(SimpleNamespace(ended=None), 1) == 1
