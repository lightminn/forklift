"""rt_evidence.run_end: how a HIL run ended, on one line even when its test passes, and the record of one that stopped
short kept (lead 2026-12-17)."""

from __future__ import annotations

import gzip
import json
import os
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "integration"))
import rt_evidence  # noqa: E402

ROWS = [{"t": "tick", "phase": "approach"}, {"t": "tick", "phase": "return_home"},
        {"t": "permit", "event": "latched", "reason": "deadline"}, {"t": "warning", "kind": "obstacle_stop"},
        {"t": "warning", "kind": "obstacle_stop"}, {"t": "tick", "phase": None}]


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
