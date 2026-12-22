"""tools/hwday/steer_loop.py on made-up rolls: the side the wheel is on, the table by side, the play model's branches."""

import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools" / "hwday"))
import steer_loop as L  # noqa: E402

from forklift_core.plant import steer_link  # noqa: E402
from tools import steer_link_table  # noqa: E402

TABLE = steer_link.load(use="loose")


def swept(offset=0.0, noise=0.1, amplitude=15.0, legs=6):
    """Rolls of the sweep: the motor's track, the way rolled and the samples of a wheel that follows the 12-21 table."""
    way = np.concatenate([np.arange(-amplitude, amplitude, 0.1) * (1 if k % 2 == 0 else -1) for k in range(legs)])
    q = np.concatenate(([amplitude, 0.0], way))  # came from the left end first
    roll = np.concatenate(([0.0, 0.0], np.arange(len(way)) * 0.01))
    rng, wheel, rows, at = np.random.default_rng(1), 0.0, [], []
    for i, x in enumerate(q):
        wheel = TABLE.step(wheel, np.radians(x))
        if i > 30 and i % 12 == 0:
            leg = int((i - 2) // (len(way) / legs))
            rows.append({"q": float(x), "wheel": float(np.degrees(wheel)) + offset + rng.normal(0, noise), "way": 1 if leg % 2 == 0 else -1,
                         "s": float(roll[i])})
            at.append(i)
    return rows, q, roll, np.array(at)


def test_the_side_is_the_last_way_the_motor_went_past_the_play():
    q = np.array([0, 5, 10, 9, 5, 3, 0, -5, -4, 0, 2], float)
    num, side = L.passes(q)
    assert side.tolist() == [0, 0, 1, 1, 0, -1, -1, -1, -1, 0, 1]
    assert num[-1] == 3 and num[3] == num[2] and num[5] == num[2] + 1


def test_a_truck_on_the_old_table_reads_no_difference_and_an_offset_shows():
    for offset in (0.0, 1.0):
        rows, q, roll, at = swept(offset)
        cells = L.by_side(rows, q, at, TABLE)
        assert {side for side, _ in cells} == {"left", "right"}
        off = [d for v in cells.values() for _, d, _ in v]
        assert abs(np.mean(off) - offset) < 0.1 and np.std(off) < 0.3


def test_the_sweeps_table_is_the_link_it_was_rolled_with(tmp_path):
    rows, q, roll, at = swept(noise=0.2)
    x, up, down, _, _, held = L.fit(rows, q, roll, at)
    spans = L.reach(x, up, down, held, rows, q, at)
    assert spans["up"][0] > -14.0 and spans["up"][1] > 14.0 and spans["down"][0] < -14.0  # up is met only past the play
    (tmp_path / "loop.json").write_text(json.dumps(
        {"branches_deg": {n: L.table_points(x, y, spans[n]) for n, y in (("up", up), ("down", down))}}))
    out = tmp_path / "steer_link.yaml"
    assert steer_link_table.main([str(tmp_path / "loop.json"), "--label", "x", "--write", str(out)]) == 0
    got = steer_link.load(out)
    for b, (lo, hi) in ((0, spans["up"]), (1, spans["down"])):
        for k in np.arange(max(lo, -14.0), min(hi, 14.0), 2.0):
            assert abs(np.degrees(got.branch(b, np.radians(k)) - TABLE.branch(b, np.radians(k)))) < 0.8, (b, k)


def test_the_play_model_finds_the_branches():
    rows, q, roll, at = swept(noise=0.2)
    x, up, down, lag, miss, _ = L.fit(rows, q, roll, at)
    want = [[np.degrees(TABLE.branch(b, np.radians(k))) for k in x] for b in (0, 1)]
    assert np.max(np.abs(up[1:4] - want[0][1:4])) < 0.6 and np.max(np.abs(down[1:4] - want[1][1:4])) < 0.6, (up, down, want)
    assert np.sqrt(np.mean(miss ** 2)) < 0.4 and lag < 0.2
