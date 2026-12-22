"""tools/hwday/slam_delay_bench.py: the figures from the SLAM source's own events."""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "hwday"))
import slam_delay_bench as sdb  # noqa: E402

MS = 1_000_000


def scan(i, *, flo, offer, sent, back, why=None, phase="ready"):
    row = [{"t": "scan_sent", "ns": sent * MS, "scan_id": i, "key": [0, 7, i], "flo_ns": flo * MS, "phase": phase},
           {"t": "reply", "scan_id": i, "phase": phase, "flo_ns": flo * MS, "received_ns": back * MS,
            "passed": why is None, **({} if why is None else {"why": why})}]
    return row, {(0, 7, i): offer * MS}


def figures(*scans, end):
    events, offered = [], {}
    for row, at in scans:
        events += row
        offered.update(at)
    return sdb.summarize(events, offered, late_s=0.25, max_age_s=0.5, end_ns=end * MS)


def test_an_answers_delay_is_split_and_the_late_ones_are_counted():
    out = figures(scan(1, flo=0, offer=120, sent=120, back=200),
                  scan(2, flo=100, offer=220, sent=260, back=390, why="late"),
                  end=400)
    assert (out["answers"], out["late"], out["late_share"]) == (2, 1, 0.5)
    assert out["slam"]["max_ms"] == 130.0 and out["first_beam_to_offer"]["max_ms"] == 120.0
    assert out["wait_for_the_last_answer"]["max_ms"] == 40.0 and out["first_beam_to_answer"]["max_ms"] == 290.0
    assert out["late_share_at"]["0.25"] == 0.5 and out["late_share_at"]["0.30"] == 0.0


def test_the_start_checks_scans_are_left_out():
    out = figures(scan(1, flo=0, offer=100, sent=100, back=900, phase="scans"),
                  scan(2, flo=900, offer=1000, sent=1000, back=1050),
                  end=1100)
    assert out["answers"] == 1 and out["first_beam_to_answer"]["max_ms"] == 150.0


def test_the_truck_stands_while_its_newest_used_answer_is_too_old():
    """Used at 200 (first beam 0) and 1000 (first beam 800); the late one between them does not count: over 0.5 s old
    from 500 to 1000."""
    out = figures(scan(1, flo=0, offer=100, sent=100, back=200),
                  scan(2, flo=300, offer=400, sent=400, back=600, why="late"),
                  scan(3, flo=800, offer=900, sent=900, back=1000), end=1200)
    assert out["standing_s"] == pytest.approx(0.48, abs=0.021) and out["judged_s"] == pytest.approx(1.0, abs=0.03)


def test_no_answer_gives_no_share():
    out = sdb.summarize([], {}, late_s=0.25, max_age_s=0.5, end_ns=0)
    assert out["answers"] == 0 and out["late_share"] is None and out["standing_share"] is None
