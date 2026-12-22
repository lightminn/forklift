"""rt_evidence.run_end: how a HIL run ended, on one line even when its test passes, and the record of one that stopped
short kept (lead 2026-12-17)."""

from __future__ import annotations

import gzip
import json
import os
import sys
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration"))
import rt_evidence  # noqa: E402

ROWS = [{"t": "tick", "phase": "approach"}, {"t": "tick", "phase": "return_home"},
        {"t": "permit", "event": "latched", "reason": "deadline"}, {"t": "warning", "kind": "obstacle_stop"},
        {"t": "warning", "kind": "obstacle_stop"}, {"t": "tick", "phase": None}]


S = 1_000_000_000


def tick(t_s, phase, odom, reason=None):
    return {"t": "tick", "ns": int(t_s * S), "phase": phase, "odom": odom, "reason": reason}


@pytest.fixture
def run(tmp_path, monkeypatch):
    log, keep, folder = tmp_path / "evidence.jsonl", tmp_path / "keep", tmp_path / "run"
    folder.mkdir()
    (folder / "run.jsonl").write_text('{"t": "end"}\n')
    (folder / "hil_truth.log").write_text("1 2 3\n")
    (folder / "axis.log").write_text("large\n")
    monkeypatch.setenv(rt_evidence.ENV, str(log))
    monkeypatch.setenv(rt_evidence.KEEP_ENV, str(keep))
    monkeypatch.setenv("SLURM_JOB_ID", "77")
    return log, keep, folder


def test_a_finished_run_leaves_its_line_and_no_record(run):
    log, keep, folder = run
    assert rt_evidence.run_end("play_fixed", {"reason": "mission_done"}, ROWS, folder) is None
    line = json.loads(log.read_text())
    assert line["run_end"] == "play_fixed" and line["reason"] == "mission_done" and "record" not in line
    assert "test_a_finished_run" in line["test"] and not keep.exists()


def test_a_run_that_stopped_short_says_where_and_is_kept(run):
    log, keep, folder = run
    kept = rt_evidence.run_end("play_none", {"reason": "deadline_before_done", "results": []}, ROWS, folder)
    line = json.loads(log.read_text())
    assert line["reason"] == "deadline_before_done" and line["last_phase"] == "return_home"
    assert line["latched"] == "deadline" and line["warnings"] == {"obstacle_stop": 2} and line["record"] == kept
    assert Path(kept).parent == keep and Path(kept).name.startswith("77_play_none_")
    assert sorted(os.listdir(kept)) == ["hil_truth.log", rt_evidence.KEPT, "run.jsonl.gz"]  # without the axis rows
    assert gzip.open(Path(kept) / "run.jsonl.gz", "rt").read() == '{"t": "end"}\n'


def test_the_newest_records_stay_and_nothing_else_is_touched(run):
    _, keep, folder = run
    (keep / "someone_elses").mkdir(parents=True)
    os.utime(keep / "someone_elses", (1, 1))
    for i in range(rt_evidence.KEEP_N + 2):
        (keep / f"{i}_old").mkdir()
        (keep / f"{i}_old" / rt_evidence.KEPT).write_text("{}")
        os.utime(keep / f"{i}_old" / rt_evidence.KEPT, (1000 + i, 1000 + i))
    kept = [rt_evidence.run_end("play_none", {"reason": "deadline"}, ROWS, folder) for _ in range(2)]
    assert kept[0] != kept[1]  # a second run of the same name in the same job has its own folder
    left = set(os.listdir(keep))
    assert left == {"someone_elses", "4_old", "5_old", "6_old", *(Path(k).name for k in kept)}


def test_without_a_keeping_place_the_line_names_the_run_s_own_folder(run, monkeypatch):
    log, _, folder = run
    monkeypatch.delenv(rt_evidence.KEEP_ENV)
    assert rt_evidence.run_end("play_none", {"reason": "deadline"}, ROWS, folder) == str(folder)
    assert json.loads(log.read_text())["record"] == str(folder)


def test_a_record_that_cannot_be_kept_is_no_failure(run, monkeypatch):
    log, _, folder = run
    monkeypatch.setenv(rt_evidence.KEEP_ENV, str(folder / "run.jsonl"))  # a file: no folder can be made in it
    rt_evidence.run_end("play_none", {"reason": "deadline"}, ROWS, folder)
    assert json.loads(log.read_text())["record"].startswith("not kept")


def test_a_line_that_cannot_be_written_is_no_failure(run, monkeypatch, capsys):
    _, _, folder = run
    monkeypatch.setenv(rt_evidence.ENV, str(folder))  # a directory: it cannot be opened for writing
    assert rt_evidence.run_end("play_fixed", {"reason": "mission_done"}, ROWS, folder) is None
    assert "no evidence line" in capsys.readouterr().out


def test_a_failed_test_s_run_is_kept_once_with_the_model_s_own_files(run, tmp_path):
    """Whatever the test failed on: the run record under its folder, and what the harness wrote beside it."""
    _, keep, folder = run
    (tmp_path / "accept.log").write_text("1 DRIVE\n")
    kept = rt_evidence.keep_failed("test_next_pallet[a/b]", tmp_path)
    assert [Path(k).parent for k in kept] == [keep] and "/" not in Path(kept[0]).name
    assert {"accept.log", "hil_truth.log", "run.jsonl.gz", rt_evidence.KEPT} <= set(os.listdir(kept[0]))
    assert rt_evidence.keep_failed("test_next_pallet[a/b]", tmp_path) == []  # already kept


def test_a_failed_run_its_test_already_kept_is_not_kept_again(run, tmp_path):
    _, _, folder = run
    assert rt_evidence.run_end("play_none", {"reason": "deadline"}, ROWS, folder)
    assert rt_evidence.keep_failed("test_play", tmp_path) == []


def test_a_failed_test_without_a_run_or_a_keeping_place_keeps_nothing(run, tmp_path, monkeypatch):
    _, keep, folder = run
    (tmp_path / "none").mkdir()
    assert rt_evidence.keep_failed("test_x", tmp_path / "none") == [] and not keep.exists()
    monkeypatch.delenv(rt_evidence.KEEP_ENV)
    assert rt_evidence.keep_failed("test_x", tmp_path) == []


def test_a_run_that_never_left_its_start_is_told_from_one_that_stood_on_its_way(run):
    log, _, folder = run
    never = [tick(0, "idle", [0.0, 0.0, 0.0]), tick(2.4, "idle", [0.0, 0.0, 0.0], "prepare:layer:missing"),
             {"t": "permit", "event": "latched", "reason": "prepare:layer:missing"},
             {"t": "cause", "where": "ready", "why": "core:relocalize_required"},
             {"t": "cause", "where": "emergency", "why": "x"}, tick(600, "idle", [0.0, 0.0, 0.0]),
             {"t": "permit", "event": "latched", "reason": "deadline"}, tick(600.1, None, None)]
    stood = [tick(0, "approach", [0.0, 0.0, 0.0]), tick(1, "approach", [0.5, 0.0, 0.0]),
             tick(300, "return_home", [1.9, 0.3, 0.2]), tick(301, "return_home", [1.9, 0.3, 0.2], "hold:obstacle"),
             tick(600, "return_home", [1.9, 0.3, 0.2])]
    for rows in (never, stood):
        rt_evidence.run_end("play_none", {"reason": "deadline_before_done"}, rows, folder)
    a, b = (json.loads(x) for x in log.read_text().splitlines())
    assert (a["moved"], a["stood_s"], a["last_phase"]) == (False, 600.0, "idle")
    assert (a["latched"], a["last_wait"], a["not_ready"]) == ("prepare:layer:missing", "prepare:layer:missing",
                                                              "core:relocalize_required")
    assert (b["moved"], b["stood_s"], b["last_phase"], b["last_wait"]) == (True, 300.0, "return_home", "hold:obstacle")
    assert b["last_pose"] == [1.9, 0.3, 0.2]


def test_a_run_s_frame_logs_are_written_in_memory_and_brought_back_to_its_folder(tmp_path, monkeypatch):
    """A line the control loop's process writes must not wait for a disk (ws1 29978: 221 ms in one such write)."""
    shm = tmp_path / "shm"
    shm.mkdir()
    monkeypatch.setattr(rt_evidence, "MEMORY", shm)
    run = tmp_path / "run"
    run.mkdir()
    logs = rt_evidence.memory_folder(run)
    assert logs.parent == shm
    (logs / "writes.jsonl").write_text("1\n")
    (logs / "accept.log").write_text("2\n")
    rt_evidence.bring_back(logs, run)
    assert (run / "writes.jsonl").read_text() == "1\n" and (run / "accept.log").read_text() == "2\n"
    assert list(shm.iterdir()) == []
    rt_evidence.bring_back(logs, run)  # a second close: nothing left to bring, no failure


def test_a_host_without_the_memory_folder_writes_the_logs_where_it_did(tmp_path, monkeypatch):
    monkeypatch.setattr(rt_evidence, "MEMORY", tmp_path / "none")
    assert rt_evidence.memory_folder(tmp_path) == tmp_path
    (tmp_path / "writes.jsonl").write_text("1\n")
    rt_evidence.bring_back(tmp_path, tmp_path)
    assert (tmp_path / "writes.jsonl").read_text() == "1\n"


def test_the_axis_log_is_read_to_its_last_whole_row(tmp_path):
    """The model writes the log while a test reads it (2026-12-22: a row cut at '-' ended a full run). Only the row after
    the last newline is left out; a broken one before it fails."""
    log = tmp_path / "axis.log"
    row = "1000 1000000 2 0.000000 0.000000 -0.500000 0.500000 77 0"
    for cut in ("", "2000 1000000 2 0.0", "2000 1000000 2 0.000000 0.000000 -", row.replace("1000 ", "2000 ", 1)):
        log.write_text(f"{row}\n{row} 0.010000\n{cut}")
        got = rt_evidence.axis_lines(log)
        assert [len(r) for r in got] == [9, 10] and got[0][5] == "-0.500000", cut
    log.write_text(f"{row}\n2000 1000000 2 0.0\n{row}\n")
    with pytest.raises(AssertionError, match="malformed axis-log row 1"):
        rt_evidence.axis_lines(log)
    log.write_text("")
    assert rt_evidence.axis_lines(log) == []


@pytest.mark.parametrize("kind, surface, height, verdict", [
    ("lifted", {}, 0.10, "confirm"), ("lifted", {}, 0.0, "reject"), ("settled", {}, 0.0, "confirm"),
    ("settled", {}, 0.122, "reject"), ("withdrawn", {}, 0.122, "confirm"),
    ("lifted", {"pick_surface_m": 0.13}, 0.24, "confirm"), ("lifted", {"pick_surface_m": 0.13}, 0.135, "reject"),
    ("settled", {"drop_surface_m": 0.10}, 0.10, "confirm"), ("settled", {"drop_surface_m": 0.10}, 0.15, "reject")])
def test_the_tests_operator_answers_from_the_forks_true_height(tmp_path, kind, surface, height, verdict):
    """Lead 2026-12-23 (HIL 1166799): a pallet 12 cm up was confirmed as down, and the forks were pulled out of it."""
    axis, later = tmp_path / "axis.log", 60 * S
    row = lambda h, ns: f"1 1000000 1 {0.05 + h:.6f} 0.000000 0.000000 0.000000 {ns} 0\n"  # noqa: E731
    axis.write_text(row(0.0, 1) + row(0.3, 2) * 200 + row(height, time.monotonic_ns() + later) + "9 9")
    assert rt_evidence.looked_at(axis, {"kind": kind, "serial": 1, **surface}) == verdict


def test_the_tests_operator_does_not_answer_from_an_old_row(tmp_path, monkeypatch):
    axis = tmp_path / "axis.log"
    axis.write_text("1 1000000 1 0.000000 0.000000 0.000000 0.000000 5 0\n" * 3)
    clock = iter(range(100))
    monkeypatch.setattr(rt_evidence.time, "monotonic", lambda: next(clock))
    with pytest.raises(AssertionError, match="stands still"):
        rt_evidence.looked_at(axis, {"kind": "settled"})
