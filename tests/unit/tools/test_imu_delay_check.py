"""5b-2b (5b-2 plan step 6): tools/imu_delay_check.py reads an operating run's record and says whether the IMU delay
spread passed half the approved bound (the input to withdrawing the engineering basis before the next run), or that
it cannot tell."""

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools"))
import imu_delay_check as chk  # noqa: E402

MS = 1_000_000


def diag(final, *, n=100, max_ms=3.0, exceeded=False, mismatch=None):
    return {"t": "imu_delay_diag", "ns": 1, "final": final, "n": n, "bound_ns": 30 * MS, "half_bound_ns": 15 * MS,
            "max_ns": None if n == 0 else int(max_ms * MS), "p99_ns": None if n == 0 else int(max_ms * MS),
            "exceeded": None if n == 0 else exceeded, "mismatch_ns": mismatch, "stopped": None}


END = {"t": "end", "reason": "deadline", "record_incomplete": None}


def write(tmp_path, rows):
    p = tmp_path / "run.jsonl"
    p.write_text("".join(json.dumps(r) + "\n" for r in rows))
    return p


@pytest.mark.parametrize("rows, verdict, why", [
    ([diag(False), diag(True), END], "not_exceeded", None),
    ([diag(False, exceeded=True, max_ms=16), diag(True), END], "exceeded", None),  # a periodic row is enough
    ([diag(True, exceeded=True, mismatch=35 * MS), END], "exceeded", None),
    ([diag(False), diag(True)], "undecidable", "no_end_row"),
    ([diag(True), {**END, "record_incomplete": "queue_full"}], "undecidable", "record_incomplete"),
    ([diag(False), END], "undecidable", "no_final_diag"),
    ([diag(True, n=0), END], "undecidable", "no_judged_sample"),
    ([END], "undecidable", "no_final_diag"),
])
def test_the_verdict(tmp_path, rows, verdict, why):
    got = chk.check(write(tmp_path, rows))
    assert (got["verdict"], got["why"]) == (verdict, why)


def test_an_unreadable_row_is_undecidable(tmp_path):
    p = tmp_path / "run.jsonl"
    p.write_text(json.dumps(diag(True)) + "\n{not json\n" + json.dumps(END) + "\n")
    assert chk.check(p)["verdict"] == "undecidable" and chk.check(p)["why"] == "unreadable_row"


def test_the_cli_prints_the_verdict_and_exits_by_it(tmp_path, capsys):
    assert chk.main([str(write(tmp_path, [diag(True), END]))]) == 0
    assert json.loads(capsys.readouterr().out)["verdict"] == "not_exceeded"
    assert chk.main([str(write(tmp_path, [diag(True, exceeded=True, max_ms=20), END]))]) == 1
    capsys.readouterr()
    assert chk.main([str(write(tmp_path, [diag(True)]))]) == 2
    capsys.readouterr()
    assert chk.main([str(tmp_path / "missing.jsonl")]) == 2
    assert json.loads(capsys.readouterr().out)["why"] == "unreadable_record"


def test_a_final_row_with_a_malformed_verdict_is_undecidable(tmp_path):
    got = chk.check(write(tmp_path, [{**diag(True), "exceeded": "unknown"}, END]))
    assert (got["verdict"], got["why"]) == ("undecidable", "malformed_diag")


@pytest.mark.parametrize("final_kw, periodic_kw", [
    ({"n": "unknown"}, {}),        # Codex 5b-2b round 2 P3: a truthy non-count is no judged sample count
    ({"n": True}, {}),
    ({"n": -1}, {}),               # r3 P3: a sample count is not negative
    ({}, {"exceeded": 1}),        # 1 == True: a non-boolean verdict is malformed, not "not exceeded"
    ({}, {"exceeded": 0}),
])
def test_non_boolean_verdicts_and_non_integer_counts_are_undecidable(tmp_path, final_kw, periodic_kw):
    p = write(tmp_path, [diag(False, **periodic_kw), diag(True, **final_kw), END])
    assert chk.check(p)["verdict"] == "undecidable"
