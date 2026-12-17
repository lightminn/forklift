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


def test_a_limit_is_compared_in_the_loops_own_nanoseconds():
    t = ti.summary(ticks([0.030000001] * 3 + [0.060000001]))["ticks"]
    assert (t["over_30ms"], t["over_60ms"], t["three_in_a_row"]) == (4, 1, 1)


def test_the_median_and_p99_are_numpys():
    t = ti.summary(ticks([0.02] * 99 + [0.12]))["ticks"]
    assert t["p50_ms"] == 20.0 and t["p99_ms"] == 21.0
    assert ti.summary(ticks([0.02, 0.08]))["ticks"]["p50_ms"] == 50.0


def test_a_dropped_row_breaks_a_row_of_three_and_is_counted():
    rows = ticks([0.04, 0.04, 0.02, 0.04])
    del rows[3]
    t = ti.summary(rows)["ticks"]
    assert t["three_in_a_row"] == 0 and t["rows_missing"] == 1


def test_a_long_interval_tells_what_the_run_was_doing_before_it():
    rows = ticks([0.02, 0.08])
    rows[-1].update(permit="LATCHED", branch="emergency", reason="loop_slow")
    top = ti.summary(rows)["longest"][0]
    assert top["permit_before"] == "DRIVING" and top["permit"] == "LATCHED" and top["reason"] == "loop_slow"


def test_one_tick_gives_no_interval_and_no_result(tmp_path):
    (tmp_path / "run.jsonl").write_text(json.dumps(ticks([])[0]) + "\n")
    assert ti.main([str(tmp_path / "run.jsonl")]) == 2


def test_the_longest_collection_and_the_memory_are_told():
    """Lead 2026-12-18: whether the 208 ms collection is gone, and how fast the process grows."""
    rows = ticks([0.02]) + [{"t": "pause", "kind": "gc", "host_ns": 1, "ms": 6.5, "generation": 2},
                            {"t": "pause", "kind": "gc", "host_ns": 2, "ms": 38.4, "generation": 2},
                            {"t": "pause", "kind": "fsync", "host_ns": 2, "ms": 99.0}]
    rows += [{**rows[1], "ns": int(h * 3600e9), "interval_s": 0.02, "rss_mb": m} for h, m in ((1.0, 200.0), (1.5, 230.0), (2.0, 210.0))]
    r = ti.summary(rows)
    assert r["gc"] == {"over_5ms": 2, "max_ms": 38.4}
    assert r["memory"] == {"first_mb": 200.0, "last_mb": 210.0, "max_mb": 230.0, "hours": 1.0, "mb_per_hour": 10.0}
    assert ti.summary(ticks([0.02]))["gc"] == {"over_5ms": 0, "max_ms": None} and ti.summary(ticks([0.02]))["memory"] is None


def test_a_record_short_of_rows_says_so():
    """Codex 2026-12-18: the last rows dropped leave no gap between two rows; the end tells them."""
    rows = ticks([0.02, 0.02]) + [{"t": "end", "verdict": "done", "reason": "mission_done", "ticks": 6, "record_incomplete": "queue_full"}]
    r = ti.summary(rows)["record"]
    assert r == {"tick_rows": 3, "ticks_run": 6, "incomplete": "queue_full"}
    rows.append({"t": "tick", "ns": rows[2]["ns"] + 1, "interval_s": 0.02, "branch": "closing"})  # the end counts none of them
    assert ti.summary(rows)["record"]["tick_rows"] == 3


def test_the_loops_own_slow_count_is_told_beside_the_recount():
    """40, 40, 80 ms: three in a row here, none for the loop, which ends the mission for the 80 (real_loop._slow_start)."""
    rows = ticks([0.04, 0.04, 0.08, 0.02])
    assert ti.summary(rows)["ticks"]["three_in_a_row"] == 1 and ti.summary(rows)["loop_slow"] == {"times": 0, "most_in_60_s": 0}
    rows += [{"t": "warning", "kind": "loop_slow", "count": n} for n in (1, 2, 1)] + [{"t": "warning", "kind": "start_off_tape", "count": 9}]
    assert ti.summary(rows)["loop_slow"] == {"times": 3, "most_in_60_s": 2}


def test_the_obstacle_maps_times_are_told_with_and_without_a_planning_map(tmp_path, capsys):
    rows = [{"t": "head", "kernels": {"mode": "numba", "warm_up_s": 1.0}}] + ticks([20, 20]) + [
        {"t": "layer_compute", "ms": ms, "planning": p, "scan_id": k, "first_use_ms": f}
        for k, (ms, p, f) in enumerate([(30.0, True, 60.0), (40.0, True, 70.0), (120.0, True, 150.0), (9.0, False, None)])
    ] + [{"t": "slow_hold", "event": e, "why_held": "layer_overdue"} for e in ("start", "end")] + [
        {"t": "slow_hold", "event": "start", "why_held": "loop_slow"}]
    m = ti.summary(rows)["maps"]
    assert m["planning"] == {"n": 3, "compute": {"p50_ms": 40.0, "max_ms": 120.0, "over_100ms": 1},
                             "first_use": {"p50_ms": 70.0, "max_ms": 150.0, "over_100ms": 1}}
    assert m["plain"]["n"] == 1 and m["plain"]["first_use"] is None and m["waits_over_1_s"] == 1
    path = tmp_path / "run.jsonl"
    path.write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    assert ti.main([str(path)]) == 0
    out = capsys.readouterr().out
    assert "during a mission: 3 computations, computing p50 40.0 max 120.0 ms (over 0.1 s 1)" in out
    assert "late for over a second while driving: 1 times; kernels numba" in out
