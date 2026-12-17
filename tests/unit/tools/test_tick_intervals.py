"""tools/hwday/tick_intervals.py (docs/plans/2026-12-17-jetson-loop-timing.md): an autonomy run's loop timing as the loop
itself counts it -- the first tick has no interval, the closing is another schedule -- and the board's own gaps."""

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools" / "hwday"))
import tick_intervals as ti  # noqa: E402


def ticks(intervals, t0=1_000_000_000, **kw):
    out, ns = [{"t": "tick", "ns": t0, "interval_s": None, "branch": "none", "phase": "idle", "permit": "OFF", "elapsed_s": 0.002, **kw}], t0
    for s in intervals:
        ns += round(s * 1e9)
        out.append({"t": "tick", "ns": ns, "interval_s": s, "branch": "auto", "phase": "transport", "permit": "DRIVING", "elapsed_s": 0.002, **kw})
    return out


def test_the_counts_over_each_limit_and_the_three_in_a_row():
    r = ti.summary(ticks([0.02, 0.031, 0.035, 0.04, 0.041, 0.02, 0.07, 0.02, 0.12]))
    t = r["ticks"]
    assert (t["n"], t["over_30ms"], t["over_60ms"], t["over_100ms"]) == (10, 6, 2, 1)
    assert t["three_in_a_row"] == 1  # four in a row are one of them: the count starts again after each
    assert t["max_ms"] == 120.0 and r["longest"][0]["interval_ms"] == 120.0 and r["longest"][0]["permit"] == "DRIVING"


def test_exactly_the_limit_is_not_over_and_the_closing_is_left_out():
    rows = ticks([0.03, 0.06, 0.1])
    rows.append({"t": "tick", "ns": rows[-1]["ns"] + 10**9, "interval_s": 1.0, "branch": "closing", "phase": "idle", "permit": "OFF"})
    t = ti.summary(rows)["ticks"]
    assert (t["over_30ms"], t["over_60ms"], t["over_100ms"], t["max_ms"]) == (2, 1, 0, 100.0)


def test_the_most_three_in_a_rows_in_a_minute():
    slow = [0.04] * 3 + [0.02] * 200  # one every 4.12 s
    t = ti.summary(ticks(slow * 20))["ticks"]
    assert t["three_in_a_row"] == 20 and t["most_in_60_s"] == 15


def test_the_boards_gaps_are_told_apart_from_the_hosts():
    st = [{"t": "state", "boot": 1, "mcu_us": u, "rx_ns": r} for u, r in ((0, 0), (10_000, 10_000_000), (20_000, 95_000_000))]
    st += [{"t": "state", "boot": 2, "mcu_us": 5, "rx_ns": 100_000_000}]  # another boot: no gap across it
    s = ti.summary(ticks([0.02]) + st)["states"]
    assert (s["n"], s["board_gap_max_ms"], s["host_gap_max_ms"]) == (4, 10.0, 85.0)


def test_a_cut_record_is_still_summed_and_says_so(tmp_path, capsys):
    f = tmp_path / "run.jsonl"
    f.write_text("\n".join(json.dumps(r) for r in ticks([0.02, 0.05])) + '\n{"t": "tick", "ns')
    assert ti.main([str(f), "--json", str(tmp_path / "o.json")]) == 0
    d = json.loads((tmp_path / "o.json").read_text())
    assert d["ticks"]["over_30ms"] == 1 and d["cut_lines"] == 1 and d["end"] is None
    assert "0.03" in capsys.readouterr().out


def test_no_tick_is_no_result(tmp_path):
    (tmp_path / "run.jsonl").write_text('{"t": "head"}\n')
    assert ti.main([str(tmp_path / "run.jsonl")]) == 2
