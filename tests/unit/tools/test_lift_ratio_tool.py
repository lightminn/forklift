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
    out = tool.main([str(write(tmp_path, rows)), "--pick", "0,5", "--tape-cm", "0,24.5", "--json"])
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


def test_two_picks_give_no_residual_check_and_say_so(tmp_path):
    out = tool.main([str(write(tmp_path, track(PLAN))), "--pick", "0,5", "--tape-cm", "0,24.5", "--json"])
    assert out["ok"] is True and out["warnings"] == ["two_points_no_check"]


def test_pick_and_tape_counts_must_match(tmp_path):
    out = tool.main([str(write(tmp_path, track(PLAN))), "--pick", "0,1,2", "--tape-cm", "0,5", "--json"])
    assert out["ok"] is False and out["why"] == "pick_tape_mismatch"


def test_no_rise_leaves_duty_sign_undetermined(tmp_path):
    rows = track(PLAN)
    for r in rows:
        r["duty_e4"] = [0, 0, 0, 0]  # moved by hand: no H duty
    out = tool.main([str(write(tmp_path, rows)), "--pick", "0,5", "--tape-cm", "0,24.5", "--json"])
    assert out["ok"] is True and out["duty_sign"] is None


def test_listing_without_picks_prints_the_rests(tmp_path, capsys):
    tool.main([str(write(tmp_path, track(PLAN)))])
    text = capsys.readouterr().out
    assert text.count("\n") >= len(PLAN) and "count" in text
