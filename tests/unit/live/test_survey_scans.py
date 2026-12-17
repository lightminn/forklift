"""A survey record's scans judged once, the way the build and the registration read them
(docs/plans/2026-12-03-real-survey-map.md 2.1, 2.6): one fresh feed over the main record then its supplement, the
counts and the distinct adapter sources -- the same summary from the same files, whoever computes it."""

from __future__ import annotations

import json
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from forklift_core.live import survey_scans as ss
from forklift_core.sensors.lidar_cfg import load_lidar_config

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tests" / "fixtures" / "replay"))
import make_record as mr  # noqa: E402

CFG = load_lidar_config(mr.LIDAR_YAML)  # TEST ONLY: its bound applies to make_record's frames


@pytest.fixture(scope="module")
def frames(tmp_path_factory):
    path = tmp_path_factory.mktemp("rec") / "obs.jsonl"
    mr.write_record(path, seconds=3.0, imu=False, synthetic=False)
    return [(int(r["host_recv_ns"]), r["frame"]) for r in map(json.loads, path.read_text().splitlines())
            if r.get("t") == "scan"]


def _survey(path, frames, extra=()):
    rows = [{"t": "header"}, {"t": "survey_start", "host_ns": frames[0][0] - 1_000_000 if frames else 1}]
    rows += [{"t": "survey_scan", "host_recv_ns": ns, "frame": f} for ns, f in frames]
    rows += list(extra) + [{"t": "footer"}]
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    return path


def test_every_frame_is_judged_once_and_the_sources_are_listed(tmp_path, frames):
    s = ss.scan_summary([_survey(tmp_path / "survey.jsonl", frames)], CFG)
    assert s["kind"] == ss.SUMMARY and s["frames"] == len(frames)
    assert s["accepted"] + sum(s["refused"].values()) == len(frames)
    assert s["accepted"] > 0 and s["frame_bound"] == {"ok": s["accepted"]}
    assert len(s["sources"]) == 1 and s["synthetic_frames"] == 0
    assert json.loads(json.dumps(s)) == s  # written into the report as it is


def test_the_supplement_continues_the_same_feed(tmp_path, frames):
    whole = ss.scan_summary([_survey(tmp_path / "a.jsonl", frames)], CFG)
    split = ss.scan_summary([_survey(tmp_path / "m.jsonl", frames[:10]), _survey(tmp_path / "s.jsonl", frames[10:])],
                            CFG)
    # one feed: the supplement's frames are not a new stream's first frames (the window counts are per record)
    assert {**split, "slam_input_in_window": None} == {**whole, "slam_input_in_window": None}
    assert len(split["slam_input_in_window"]) == 2


def test_a_broken_frame_is_counted_not_fatal(tmp_path, frames):
    bad = [{"t": "survey_scan", "host_recv_ns": 1, "frame": "!!"},
           {"t": "survey_scan", "host_recv_ns": 2, "frame": "AAAA"}]
    s = ss.scan_summary([_survey(tmp_path / "survey.jsonl", frames, extra=bad)], CFG)
    assert s["frames"] == len(frames) + 2
    assert s["refused"].get("bad_base64") == 1 and s["refused"].get("bad_frame") == 1


def test_rows_can_be_given_while_they_are_read(tmp_path, frames):
    path = _survey(tmp_path / "survey.jsonl", frames)
    assert ss.scan_summary([ss.iter_rows(path)], CFG) == ss.scan_summary([path], CFG)


def test_a_row_that_does_not_parse_is_an_error(tmp_path, frames):
    path = _survey(tmp_path / "survey.jsonl", frames[:3])
    path.write_text(path.read_text() + '{"t": "survey_scan", "fr')
    with pytest.raises(ValueError, match="does not parse"):
        ss.scan_summary([path], CFG)


def test_a_receipt_gap_opens_a_generation_and_source_changes_are_counted(tmp_path, frames):
    """Codex code review P2: the summary sees what the operating source sees -- a receipt gap past ``SCAN_GAP_NS``
    (a new feed generation) and the adapter source changing along the stream, not only the set of sources."""
    import base64

    from forklift_core.live.real_sources import SCAN_GAP_NS
    from forklift_core.sensors import scan_feed as sf

    whole = ss.scan_summary([_survey(tmp_path / "a.jsonl", frames)], CFG)
    gap = 5 * SCAN_GAP_NS
    later = frames[:10] + [(ns + gap, f) for ns, f in frames[10:]]
    s = ss.scan_summary([_survey(tmp_path / "g.jsonl", later)], CFG)
    assert whole["recv_gaps"] == 0 and s["recv_gaps"] == 1
    assert "receive_gap" in s["generation_why"] and s != whole

    def with_source(f, **extra):
        h, r, i = sf.decode_frame(base64.b64decode(f))
        h["source"] = {**h["source"], **extra}
        return base64.b64encode(sf.encode_frame(h, r, i)).decode("ascii")

    flip = [(ns, with_source(f, host="other") if 10 <= k < 15 else f) for k, (ns, f) in enumerate(frames)]
    s = ss.scan_summary([_survey(tmp_path / "f.jsonl", flip)], CFG)
    assert s["source_changes"] == 2 and len(s["sources"]) == 2
    assert whole["source_changes"] == 0 and whole["slam_input"].get("ok") == whole["accepted"]


def test_a_quiet_lidar_at_either_end_of_the_survey_is_a_receipt_gap(tmp_path, frames):
    """Codex code re-review P2: no frame follows a lidar that went quiet before [survey end] (nor precedes one that
    was quiet after [survey start]) -- the window's edges count, as the operating source counts a quiet call."""
    from forklift_core.live.real_sources import SCAN_GAP_NS

    first, last = frames[0][0], frames[-1][0]
    end = {"t": "survey_end", "host_ns": last + 1_000_000}
    ok = ss.scan_summary([_survey(tmp_path / "a.jsonl", frames, extra=[end])], CFG)
    assert ok["recv_gaps"] == 0
    late_end = {"t": "survey_end", "host_ns": last + 2 * SCAN_GAP_NS}
    s = ss.scan_summary([_survey(tmp_path / "b.jsonl", frames, extra=[late_end])], CFG)
    assert s["recv_gaps"] == 1 and s["generations"] == ok["generations"]
    early = tmp_path / "c.jsonl"
    rows = [{"t": "header"}, {"t": "survey_start", "host_ns": first - 2 * SCAN_GAP_NS}]
    rows += [{"t": "survey_scan", "host_recv_ns": ns, "frame": f} for ns, f in frames] + [end]
    early.write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert ss.scan_summary([early], CFG)["recv_gaps"] == 1


def test_the_window_gaps_are_judged_on_the_times_not_the_rows_order(tmp_path, frames):
    """Codex code re-review 3 P2: a scan received 10 ms after the button but written before its row, the next one
    5 ms past the limit after the button -- the longest quiet stretch is 5 ms inside it, not a gap."""
    from forklift_core.live.real_sources import SCAN_GAP_NS

    ms = 1_000_000
    late = SCAN_GAP_NS + 5 * ms
    start = frames[0][0] - 10 * ms
    rows = [{"t": "header"}, {"t": "survey_scan", "host_recv_ns": frames[0][0], "frame": frames[0][1]},
            {"t": "survey_start", "host_ns": start},
            {"t": "survey_scan", "host_recv_ns": start + late, "frame": frames[1][1]},
            {"t": "survey_end", "host_ns": start + late + ms}]
    path = tmp_path / "o.jsonl"
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    assert ss.scan_summary([path], CFG)["recv_gaps"] == 0
    assert ss.window_gaps(0, 6, [3, 1], 4) == 0 and ss.window_gaps(0, 10, [5], 4) == 2
    assert ss.window_gaps(None, 10, [5], 1) == 0


def test_an_empty_record_keeps_its_place_in_the_window_counts():
    """Codex C2a review P3: one entry per record given, an empty one too (the walk yields nothing for it)."""
    assert ss.scan_summary([[], [{"t": "header"}]], CFG)["slam_input_in_window"] == [0, 0]


def test_the_lost_and_long_frames_of_the_survey_are_counted(tmp_path, frames):
    """Lead 2026-12-17: one scan lost while driving stands the truck -- how often the real lidar loses one is read from
    the survey's own record: the ids missing, the frames over the period, the oldest the newest scan got."""
    whole = ss.scan_losses([_survey(tmp_path / "a.jsonl", frames)], CFG)
    n = whole["frames"]
    assert n > 10 and (whole["lost"], whole["lost_in_a_row_max"], whole["too_long"], whole["old"]) == (0, 0, 0, 0)
    cut = frames[:20] + frames[21:]  # one frame never received
    one = ss.scan_losses([_survey(tmp_path / "b.jsonl", cut)], CFG)
    assert (one["frames"], one["lost"], one["lost_in_a_row_max"]) == (n - 1, 1, 1)
    assert one["age_max_s"] > whole["age_max_s"] + 0.05
    two = ss.scan_losses([_survey(tmp_path / "c.jsonl", frames[:20] + frames[23:])], CFG)
    assert (two["lost"], two["lost_in_a_row_max"], two["old"]) == (3, 3, 1)  # 0.4 s between scans: past 0.35 s
    short = ss.scan_losses([_survey(tmp_path / "d.jsonl", frames)], replace(CFG, scan_period_s=0.01))
    assert short["too_long"] == n  # over the period: the layer drops each of them


def test_the_frames_before_the_survey_started_are_not_its_losses(tmp_path, frames):
    path = _survey(tmp_path / "survey.jsonl", frames[:10] + frames[12:])
    rows = [json.loads(x) for x in path.read_text().splitlines()]
    start = next(r for r in rows if r["t"] == "survey_start")
    start["host_ns"] = frames[14][0] - 1
    path.write_text("".join(json.dumps(r) + "\n" for r in rows))
    got = ss.scan_losses([path], CFG)
    assert got["frames"] == len(frames) - 14 and got["lost"] == 0
