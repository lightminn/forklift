"""tools/hwday/slam_delay_bench.py: the figures from the SLAM source's own events."""

import gzip
import json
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


def rows(*scans):
    events, offered = [], {}
    for row, at in scans:
        events += row
        offered.update(at)
    return events, offered


def figures(*scans):
    return sdb.summarize(*rows(*scans), late_s=0.25)


def test_an_answers_delay_is_split_and_the_late_ones_are_counted():
    out = figures(scan(1, flo=0, offer=120, sent=120, back=200),
                  scan(2, flo=100, offer=220, sent=260, back=390, why="late"))
    assert (out["answers"], out["late"], out["late_share"]) == (2, 1, 0.5)
    assert out["slam"]["max_ms"] == 130.0 and out["first_beam_to_offer"]["max_ms"] == 120.0
    assert out["wait_for_the_last_answer"]["max_ms"] == 40.0 and out["first_beam_to_answer"]["max_ms"] == 290.0
    assert out["late_share_at"]["0.25"] == 0.5 and out["late_share_at"]["0.30"] == 0.0


def test_the_start_checks_scans_are_left_out():
    out = figures(scan(1, flo=0, offer=100, sent=100, back=900, phase="scans"),
                  scan(2, flo=900, offer=1000, sent=1000, back=1050))
    assert out["answers"] == 1 and out["first_beam_to_answer"]["max_ms"] == 150.0


def test_an_answer_that_never_came_is_counted():
    (sent, _reply), at = scan(2, flo=100, offer=220, sent=260, back=0)
    out = figures(scan(1, flo=0, offer=120, sent=120, back=200), ([sent], at))
    assert (out["answers"], out["unanswered"]) == (1, 1)


def standing(*scans, ticks, boundary=None):
    """The events arriving by their time on the loop's ticks (ms)."""
    events = sorted(rows(*scans)[0], key=lambda e: e.get("received_ns", e.get("ns")))
    stand = sdb.Standing(0.5)
    for t in ticks:
        if t == boundary:
            stand.boundary(t * MS)
        stand.tick(t * MS, [e for e in events if e.get("received_ns", e.get("ns")) <= t * MS])
    return stand


def test_the_truck_stands_while_its_newest_used_answer_is_too_old():
    """Used at 200 (first beam 0) and 1000 (first beam 800); the late one between them does not count: over 0.5 s old
    from 520 to 980."""
    out = standing(scan(1, flo=0, offer=100, sent=100, back=200),
                   scan(2, flo=300, offer=400, sent=400, back=600, why="late"),
                   scan(3, flo=800, offer=900, sent=900, back=1000), ticks=range(0, 1201, 20)).figures()
    assert out["standing_s"] == 0.48 and out["judged_s"] == 1.0 and out["standing_share"] == pytest.approx(24 / 51, abs=1e-3)


def test_only_the_loops_own_ticks_are_judged():
    # answers at 201 and 504 ms: at 500 the first is not over the limit yet, at 520 the second is there
    out = standing(scan(1, flo=0, offer=100, sent=100, back=201), scan(2, flo=301, offer=400, sent=400, back=504),
                   ticks=range(200, 601, 20)).figures()
    assert out["standing_s"] == 0.0 and out["judged_s"] > 0.3


def test_a_source_boundary_takes_the_last_answers_word_away():
    stand = standing(scan(1, flo=0, offer=100, sent=100, back=200), ticks=range(200, 401, 20), boundary=300)
    assert stand.n == 5 and stand.figures()["boundaries"] == 1  # 200 to 280


def test_an_answer_whose_first_beam_was_before_the_boundary_is_not_used():
    ticks = range(200, 601, 20)
    stand = standing(scan(1, flo=0, offer=100, sent=100, back=200), scan(2, flo=280, offer=380, sent=380, back=420),
                     ticks=ticks, boundary=300)
    assert stand.n == 5
    stand = standing(scan(1, flo=0, offer=100, sent=100, back=200), scan(2, flo=300, offer=380, sent=380, back=420),
                     ticks=ticks, boundary=300)
    assert stand.n == 5 + 10  # from 420 on


def test_no_answer_gives_no_share():
    out = sdb.summarize([], {}, late_s=0.25)
    assert out["answers"] == 0 and out["late_share"] is None and sdb.Standing(0.5).figures()["standing_share"] is None


def test_the_cut_ends_the_record_at_its_seconds(tmp_path, monkeypatch):
    src, out = tmp_path / "survey.jsonl", tmp_path / "cut.jsonl.gz"
    whole = [{"t": "header"}, {"t": "state", "host_recv_ns": 0}, {"t": "survey_start", "host_ns": 1_000 * MS},
             {"t": "state", "host_recv_ns": 1_500 * MS}, {"t": "survey_scan", "host_recv_ns": 2_900 * MS},
             {"t": "state", "host_recv_ns": 3_100 * MS}, {"t": "survey_end", "host_ns": 9_000 * MS}, {"t": "footer"}]
    src.write_text("".join(json.dumps(x) + "\n" for x in whole))
    monkeypatch.setattr(sdb, "CUT_MORE_S", 1.0)
    assert sdb.main(["--cut", str(src), str(out), "--seconds", "1"]) == 0  # and 1 s more
    got = [json.loads(x) for x in gzip.decompress(out.read_bytes()).splitlines()]
    assert got == [*whole[:5], {"t": "survey_end", "host_ns": 3_000 * MS, "cut_s": 1.0}]
    played = tmp_path / "played.jsonl"
    played.write_bytes(gzip.decompress(out.read_bytes()))
    assert sdb.cut_refusal(played, src, 1.0) is None
    assert "1 s" in sdb.cut_refusal(played, src, 60.0)  # it ends before the run does
    other = tmp_path / "other.jsonl"
    other.write_text(json.dumps({"t": "header", "survey": {"name": "another"}}) + "\n")
    assert "another survey" in sdb.cut_refusal(played, other, 1.0)
    played.write_text("".join(json.dumps(x) + "\n" for x in [*whole[:5], {"t": "survey_end", "host_ns": 3_000 * MS}]))
    assert "neither" in sdb.cut_refusal(played, src, 1.0)  # an end that is not the survey's and says no seconds
    src.write_text("".join(json.dumps(x) + "\n" for x in whole[:5]))  # a copy that broke off
    with pytest.raises(SystemExit, match="breaks off"):
        sdb.main(["--cut", str(src), str(out), "--seconds", "60"])
    src.write_text("".join(json.dumps(x) + "\n" for x in whole))
    sdb.main(["--cut", str(src), str(out), "--seconds", "60"])  # longer than the record: its own end
    got = [json.loads(x) for x in gzip.decompress(out.read_bytes()).splitlines()]
    assert got == whole[:7]
    played.write_bytes(gzip.decompress(out.read_bytes()))
    assert sdb.cut_refusal(played, src, 60.0) is None  # the survey itself was no longer


def test_what_was_measured_so_far_is_on_the_disk_and_the_screen(tmp_path, capsys):
    kept = sdb.Kept(tmp_path, every_s=0.0)
    events, offered = rows(scan(1, flo=0, offer=120, sent=120, back=200))

    def so_far():
        return {"record_s": 1.0, **sdb.summarize(events, offered, late_s=0.25), **sdb.Standing(0.5).figures()}
    kept.tick(events, so_far)
    kept.wait()
    kept.tick(events, so_far)
    kept.wait()
    assert json.loads((tmp_path / "slam_delay.partial.json").read_text())["answers"] == 1
    assert len((tmp_path / "events.jsonl").read_text().splitlines()) == 2  # each once
    assert capsys.readouterr().out.count("SOFAR {") == 2


def test_the_loop_does_not_wait_for_the_disk(tmp_path, monkeypatch):
    import threading

    kept, go = sdb.Kept(tmp_path, every_s=0.0), threading.Event()
    monkeypatch.setattr(sdb.os, "fsync", lambda _fd: go.wait(10.0))
    events, offered = rows(scan(1, flo=0, offer=120, sent=120, back=200))
    kept.tick(events, lambda: {"record_s": 1.0, **sdb.summarize(events, offered, late_s=0.25),
                               **sdb.Standing(0.5).figures()})  # comes back while the disk still waits
    kept.tick(events, lambda: pytest.fail("the last one is still being written"))
    go.set()
    kept.wait()
    assert len((tmp_path / "events.jsonl").read_text().splitlines()) == 2
