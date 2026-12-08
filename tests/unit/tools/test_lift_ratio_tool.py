"""tools/hwday/lift_ratio.py (lift L2a pre-measurement, docs/plans/2026-12-08-real-hwday-operating-lines.md 1.0): rest
segments of the lift's multi-turn count in a teleop / bring-up record, and from picked rests with their tape heights
``turns_per_m``, ``count_sign`` and, from the rows that rose, ``duty_sign``."""

import importlib.util
import json
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
spec = importlib.util.spec_from_file_location("lift_ratio", REPO / "tools" / "hwday" / "lift_ratio.py")
tool = importlib.util.module_from_spec(spec)
sys.modules["lift_ratio"] = tool  # dataclasses look their module up
spec.loader.exec_module(tool)

VALID = 0x02
TENTATIVE = 0x04
H = 3


def row(i, count, *, boot=7, epoch=0, status=VALID, duty_h=0, slot=None, t0_us=0):
    return {"t": "state", "boot_id": boot, "mcu_time_us": t0_us + i * 10_000, "state_slot": (i if slot is None else slot) & 0xFFFF,
            "lift_count": count, "lift_epoch": epoch, "lift_status": status, "lift_m": 0.0,
            "duty_e4": [0, 0, 0, duty_h]}


def track(plan, *, cpm=300 * 4096, sign=1, duty_sign=1, start=1000):
    """Rows at 100 Hz from ``[(height_m, rest_s), ...]``: a rest, then a 1 s move to the next height (raw duty
    ``duty_sign`` x 0.2 going up, x -0.1 going down)."""
    rows, i = [], 0
    h = plan[0][0]
    for target, rest in plan:
        steps = 100
        for k in range(1, steps + 1 if target != h else 1):
            hh = h + (target - h) * k / steps
            up = target > h
            duty = int(duty_sign * (2000 if up else -1000))
            rows.append(row(i, start + sign * round(hh * cpm), duty_h=duty))
            i += 1
        h = target
        for _ in range(int(rest * 100)):
            rows.append(row(i, start + sign * round(h * cpm)))
            i += 1
    return rows


def write(tmp_path, rows, name="teleop.jsonl"):
    p = tmp_path / name
    with p.open("w") as f:
        f.write(json.dumps({"t": "header"}) + "\n")
        for r in rows:
            f.write(json.dumps(r) + "\n")
            f.write(json.dumps({"cycle": 1}) + "\n")  # a teleop cycle row: no t, ignored
    return p


PLAN = [(0.0, 2.0), (0.05, 1.5), (0.10, 1.5), (0.15, 1.5), (0.20, 1.5), (0.245, 1.5)]


def test_rests_are_found_in_order_with_their_counts(tmp_path):
    rests = tool.find_rests(tool.load_states(write(tmp_path, track(PLAN))))
    assert len(rests) == len(PLAN)
    counts = [r.count for r in rests]
    assert counts == sorted(counts)
    assert counts[0] == 1000 and abs(counts[-1] - (1000 + 0.245 * 300 * 4096)) <= 1


def test_ratio_sign_and_duty_sign_from_picked_rests(tmp_path):
    for sign, dsign, wrap_start in ((1, 1, 1000), (-1, -1, 1000), (1, -1, 2**31 - 50_000), (-1, 1, -(2**31) + 5)):
        rows = track(PLAN, sign=sign, duty_sign=dsign, start=wrap_start)
        for r in rows:  # the wire's i32: wrap like the board's modular count
            r["lift_count"] = (r["lift_count"] + 2**31) % 2**32 - 2**31
        out = tool.main([str(write(tmp_path, rows, f"r{sign}{dsign}.jsonl")), "--pick", "0,1,2,3,4,5",
                         "--tape-cm", "0,5,10,15,20,24.5", "--json"])
        assert out["ok"] is True, out
        assert out["turns_per_m"] == pytest.approx(300.0, rel=1e-4)
        assert out["count_sign"] == sign
        assert out["duty_sign"] == dsign
        assert out["max_residual_cm"] < 0.05


def test_an_epoch_change_between_picks_is_refused(tmp_path):
    rows = track(PLAN)
    for r in rows[len(rows) // 2:]:
        r["lift_epoch"] = 1  # a loss in the middle: the turns lost meanwhile are unknown
    out = tool.main([str(write(tmp_path, rows)), "--pick", "0,1,5", "--tape-cm", "0,5,24.5", "--json"])
    assert out["ok"] is False and out["why"] == "lift_epoch_changed"


def test_tentative_rows_never_make_a_rest(tmp_path):
    rows = track([(0.0, 2.0)])
    for r in rows:
        r["lift_status"] = VALID | TENTATIVE
    assert tool.find_rests(tool.load_states(write(tmp_path, rows))) == []


def test_only_the_last_boot_is_read(tmp_path):
    rows = track([(0.0, 2.0)])
    rows2 = [dict(r, boot_id=8, lift_count=r["lift_count"] + 99) for r in track([(0.0, 2.0), (0.1, 2.0)])]
    rests = tool.find_rests(tool.load_states(write(tmp_path, rows + rows2)))
    assert [r.boot for r in rests] == [8, 8]


def test_two_or_repeated_picks_are_refused(tmp_path):
    """Two points always fit, and a repeated rest or tape adds no check (Codex lift-ratio r1 P2-3)."""
    rec = str(write(tmp_path, track(PLAN)))
    for picks, tapes in (("0,5", "0,24.5"), ("0,5,5", "0,24.5,24.5"), ("0,4,5", "0,24.5,24.5")):
        out = tool.main([rec, "--pick", picks, "--tape-cm", tapes, "--json"])
        assert out["ok"] is False and out["why"] == "need_three_different_rests"


def test_braking_rows_while_coasting_up_never_decide_the_sign(tmp_path):
    """Codex lift-ratio r1 P1: each rise driven by a small raising duty that ends with braking rows of the other sign
    while the forks still coast up. Only the run that leaves the rest with one sign counts."""
    rows = track(PLAN, duty_sign=1)
    for k, r in enumerate(rows):
        if r["duty_e4"][H] > 0:
            r["duty_e4"] = [0, 0, 0, 250]  # +2.5 %: drives the rise
    # the last four rising rows of each move: the PI brakes with -4 % while the count still rises
    for k in range(1, len(rows)):
        nxt = rows[k + 1] if k + 1 < len(rows) else None
        if rows[k]["duty_e4"][H] == 250 and (nxt is None or nxt["duty_e4"][H] != 250):
            for b in range(4):
                rows[k - b]["duty_e4"] = [0, 0, 0, -400]
    out = tool.main([str(write(tmp_path, rows)), "--pick", "0,1,2,3,4,5", "--tape-cm", "0,5,10,15,20,24.5",
                     "--json"])
    assert out["ok"] is True and out["duty_sign"] == 1 and out["powered_rises"] == 5


def test_one_powered_rise_or_disagreeing_rises_leave_the_sign_open(tmp_path):
    rows = track([(0.0, 2.0), (0.05, 1.5), (0.10, 1.5)])
    out = tool.main([str(write(tmp_path, rows, "a.jsonl")), "--pick", "0,1,2", "--tape-cm", "0,5,10", "--json"])
    assert out["duty_sign"] == 1 and out["powered_rises"] == 2
    first_move = [r for r in rows if r["duty_e4"][H] != 0][:100]
    for r in first_move:
        r["duty_e4"] = [0, 0, 0, -2000]  # the first rise with the other sign: they disagree
    out = tool.main([str(write(tmp_path, rows, "b.jsonl")), "--pick", "0,1,2", "--tape-cm", "0,5,10", "--json"])
    assert out["ok"] is True and out["duty_sign"] is None


def test_a_rise_started_inside_a_rest_then_braked_keeps_its_sign(tmp_path):
    """Codex lift-ratio r2 P1: the raising duty starts while the count is still inside the rest's span, the release
    brakes with the other sign while the forks coast up -- the braking run starts moving and never counts."""
    rows = []
    cnt, i = 1000, 0
    for _ in range(5):
        for _ in range(120):  # still
            rows.append(row(i, cnt)); i += 1
        for k in range(60):  # +2.5 %: first 10 rows creep inside the span, then rise
            cnt += 2 if k < 10 else 400
            rows.append(row(i, cnt, duty_h=250)); i += 1
        for _ in range(8):  # -4 % braking while still rising
            cnt += 150
            rows.append(row(i, cnt, duty_h=-400)); i += 1
    for _ in range(120):
        rows.append(row(i, cnt)); i += 1
    rec = write(tmp_path, rows)
    rests = tool.find_rests(tool.load_states(rec))
    assert len(rests) == 6
    out = tool.main([str(rec), "--pick", "0,2,5", "--tape-cm", "0,4.0,10", "--json"])
    assert out["ok"] is True and out["duty_sign"] == 1 and out["powered_rises"] == 5


def test_a_slow_powered_creep_then_braking_coast_is_not_a_rise(tmp_path):
    """Codex lift-ratio r3 P1: +2.5 % creeps 24 counts in 0.3 s (inside a rest's span), then -4 % brakes while the
    forks coast 58 counts up. The braking run does not start from unpowered forks."""
    rows, cnt, i = [], 1000, 0
    for _ in range(5):
        for _ in range(120):
            rows.append(row(i, cnt)); i += 1
        for _ in range(30):
            cnt += 1 if i % 5 else 0
            rows.append(row(i, cnt, duty_h=250)); i += 1
        for _ in range(29):
            cnt += 2
            rows.append(row(i, cnt, duty_h=-400)); i += 1
    for _ in range(120):
        rows.append(row(i, cnt)); i += 1
    states = tool.load_states(write(tmp_path, rows))
    assert tool._duty_sign(states, 0, 16384.0, 1) == (None, 0)


def test_a_holding_trickle_between_presses_keeps_two_rises(tmp_path):
    """Codex lift-ratio r3 P2: the console holds the released height, the PI asks +1 % while the forks rest."""
    rows = track([(0.0, 2.0), (0.05, 1.5), (0.10, 1.5)])
    for r in rows:
        if r["duty_e4"][H] == 0:
            r["duty_e4"] = [0, 0, 0, 100]
    out = tool.main([str(write(tmp_path, rows)), "--pick", "0,1,2", "--tape-cm", "0,5,10", "--json"])
    assert out["powered_rises"] == 2 and out["duty_sign"] == 1


def test_one_continuous_application_counts_once(tmp_path):
    """Codex lift-ratio r2 P2-1: one raising duty held through a pause is one rise, not two."""
    rows = track([(0.0, 2.0), (0.05, 1.5), (0.10, 1.5)])
    for r in rows[200:]:
        r["duty_e4"] = [0, 0, 0, 2000]  # held on through the middle rest
    out = tool.main([str(write(tmp_path, rows)), "--pick", "0,1,2", "--tape-cm", "0,5,10", "--json"])
    assert out["powered_rises"] == 1 and out["duty_sign"] is None


def test_a_dropped_row_and_a_wobble_keep_a_rest_but_a_clock_gap_splits_it(tmp_path):
    rows = track([(0.0, 1.2)])
    del rows[60]  # one STATE lost on the link
    for k, r in enumerate(rows):
        r["lift_count"] += (5, -5, 0)[k % 3]  # a resting KTH wobbling a few counts
    assert len(tool.find_rests(tool.load_states(write(tmp_path, rows, "a.jsonl")))) == 1
    rows = track([(0.0, 0.6)])
    later = track([(0.0, 0.6)], start=1000)
    for k, r in enumerate(later):  # 655.36 s later: the 16-bit slot reads as the next one
        r["mcu_time_us"] += 655_360_000 + 6_000_000
        r["state_slot"] = (len(rows) + k) & 0xFFFF
    assert tool.find_rests(tool.load_states(write(tmp_path, rows + later, "b.jsonl"))) == []


def test_pick_and_tape_counts_must_match(tmp_path):
    out = tool.main([str(write(tmp_path, track(PLAN))), "--pick", "0,1,2", "--tape-cm", "0,5", "--json"])
    assert out["ok"] is False and out["why"] == "pick_tape_mismatch"


def test_no_rise_leaves_duty_sign_undetermined(tmp_path):
    rows = track(PLAN)
    for r in rows:
        r["duty_e4"] = [0, 0, 0, 0]  # moved by hand: no H duty
    out = tool.main([str(write(tmp_path, rows)), "--pick", "0,2,5", "--tape-cm", "0,10,24.5", "--json"])
    assert out["ok"] is True and out["duty_sign"] is None


def test_listing_without_picks_prints_the_rests(tmp_path, capsys):
    tool.main([str(write(tmp_path, track(PLAN)))])
    text = capsys.readouterr().out
    assert text.count("\n") >= len(PLAN) and "count" in text


def test_several_bench_run_records_read_in_order(tmp_path):
    """The bench console writes a run.jsonl per pulse run (lead 2026-12-08): read in order as one boot's record."""
    rows = track(PLAN)
    cut = [0] + [k for k in range(1, len(rows)) if rows[k]["duty_e4"][H] != 0 and rows[k - 1]["duty_e4"][H] == 0]
    cut.append(len(rows))
    files = [str(write(tmp_path, rows[a:b], f"run{i}.jsonl")) for i, (a, b) in enumerate(zip(cut, cut[1:]))]
    assert len(files) == len(PLAN)
    out = tool.main([*files, "--pick", "0,1,2,3,4,5", "--tape-cm", "0,5,10,15,20,24.5", "--json"])
    assert out["ok"] is True and out["turns_per_m"] == pytest.approx(300.0, rel=1e-4)
