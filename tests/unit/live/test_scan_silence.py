"""One row for each time the scans stayed away, with what the scan service's adapters counted (live/scan_silence.py)."""

import json
import os
import socket
import time

import pytest

from forklift_core.live.scan_silence import ScanSilences

MS = 1_000_000


def statuses(folder, raw_gap, sdk_gap):
    for name, source, gap in (("scan.sock", "raw", raw_gap), ("scan_sdk.sock", "sdk", sdk_gap)):
        (folder / f"status_{name}.json").write_text(json.dumps({"kind": "scan_status/1", "seq": 9, "source": source, "driver_msgs": 90, "passed": 88,
                                                                "gap_max_ms_5s": gap, "last_msg_mono_ns": 1, "senders": [{"dropped": 2}]}))


def watched(tmp_path, gaps_ms):
    """Scans with these gaps, a tick each 20 ms, and 3 s after the last."""
    sock, rows = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM), []
    sock.bind(str(tmp_path / "s"))
    s, now, rx = ScanSilences(sock, rows.append), 0, 0
    s.tick(0, None)
    for gap in (*gaps_ms, None):
        for _ in range(150 if gap is None else gap // 20):
            now += 20 * MS
            s.tick(now, rx)
            if s._reader is not None:  # noqa: SLF001
                s._reader.join(1.0)  # noqa: SLF001 -- the ticks here take no time
        rx = now
    sock.close()
    return rows


def test_a_silence_is_one_row_and_says_which_adapter_had_it(tmp_path):
    statuses(tmp_path, 110.0, 3480.0)
    rows = watched(tmp_path, [100, 100, 3480, 100, 100])
    assert [r["gap_s"] for r in rows] == [3.48] and rows[0]["read_ns"] - rows[0]["ns"] >= 1500 * MS
    a = rows[0]["adapters"]
    assert (a["scan.sock"]["gap_max_ms_5s"], a["scan_sdk.sock"]["gap_max_ms_5s"]) == (110.0, 3480.0)  # the driver dropped them
    assert a["scan_sdk.sock"]["source"] == "sdk" and a["scan_sdk.sock"]["dropped"] == [2]


def test_scans_that_come_write_nothing_and_two_silences_two_rows(tmp_path):
    assert watched(tmp_path, [100] * 30) == []
    (tmp_path / "s").unlink()
    assert [r["gap_s"] for r in watched(tmp_path, [100, 420, 100, 1900, 100])] == [0.42, 1.9]


def test_no_adapter_beside_it_or_a_broken_file_is_a_row_all_the_same(tmp_path):
    (tmp_path / "status_scan.sock.json").write_text("{")
    assert watched(tmp_path, [100, 600])[0]["adapters"] == {}
    rows = []
    s = ScanSilences(None, rows.append)
    for now, rx in ((0, 0), (900 * MS, 900 * MS), (2500 * MS, 2400 * MS)):
        s.tick(now, rx)
    s._reader.join(1.0)  # noqa: SLF001
    s.tick(2520 * MS, 2400 * MS)
    assert rows[0]["adapters"] == {} and rows[0]["gap_s"] == 0.9


@pytest.mark.parametrize("held", ['{"senders": 1}', "[" * 100000, "[1]", "null"])
def test_whatever_a_status_file_holds_is_no_end_of_the_run(tmp_path, held):
    (tmp_path / "status_scan.sock.json").write_text(held)
    assert len(watched(tmp_path, [100, 600])) == 1


def test_a_read_that_never_ends_holds_no_tick():
    rows, s = [], ScanSilences(None, None)
    s.emit = rows.append
    s._reads = lambda row: time.sleep(0.5)  # noqa: SLF001
    began = time.monotonic()
    for k in range(200):
        s.tick(k * 20 * MS, (k // 30) * 600 * MS)  # a silence every 0.6 s
    assert time.monotonic() - began < 0.3 and s._reader is not None and rows == []  # noqa: SLF001


def test_a_pipe_in_the_file_s_place_is_passed_over(tmp_path):
    os.mkfifo(tmp_path / "status_scan.sock.json")
    assert watched(tmp_path, [100, 600])[0]["adapters"] == {}
