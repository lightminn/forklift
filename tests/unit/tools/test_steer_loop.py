"""tools/hwday/steer_loop.py on made-up rolls: the side the wheel is on, the table by side, the play model's branches."""

import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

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


def _record(rolls, *, lost_at=None, right_later=0):
    """A state series and a gyro of straight-on rolls ``(metres, wheel deg)`` with 12 s stands between, 50 / 200 Hz:
    (st, right counts, lost flags, imu). ``right_later``: rows the right wheel goes on after the left stands."""
    from types import SimpleNamespace

    m, track, dt = 1e-4, 0.30, 0.02
    left, right, rate = [0.0], [0.0], [0.0]
    for metres, deg in rolls:
        rate += [0.0] * 600
        left += [left[-1]] * 600
        right += [right[-1]] * 600
        n = int(abs(metres) / 0.15 / dt)
        turn = metres * math.tan(math.radians(deg)) / L.WHEELBASE_M  # rad over the roll
        for _ in range(n):
            rate.append(turn / n / dt)
            left.append(left[-1] + (metres - turn * track / 2) / n / m)
            right.append(right[-1] + (metres + turn * track / 2) / n / m)
        for _ in range(right_later):
            rate.append(0.0)
            left.append(left[-1])
            right.append(right[-1] + 20)
    rate += [0.0] * 600
    left += [left[-1]] * 600
    right += [right[-1]] * 600
    t = (np.arange(len(left)) * dt * 1e9).astype(np.int64) + 10**12
    lost = np.zeros(len(t), bool)
    if lost_at is not None:
        lost[lost_at] = True
    st = L.sy.StateSeries(t, np.full(len(t), math.radians(0.9)), np.round(left).astype(int), np.ones(len(t), int),
                           enc_bad=np.zeros(len(t), bool))
    tg = np.arange(t[0], t[-1], int(5e6))
    w = np.interp(tg, t, rate)
    up = np.array([0.0, -1.0, 0.0])  # the optical frame's
    imu = SimpleNamespace(gyro_t_ns=tg, gyro=w[:, None] * up + 0.003, accel_t_ns=tg, accel=np.tile(9.81 * up, (len(tg), 1)))
    return st, np.round(right).astype(int), lost, imu, m, track


def test_each_roll_as_a_whole_has_its_wheel_angle_and_the_tips_way_aside():
    rows = L.rolls(*_record([(0.5, 0.4), (-0.5, 0.4), (0.5, -0.3)]))
    assert [round(r["gone_m"], 2) for r in rows] == [0.5, -0.5, 0.5]
    assert [r["wheel"] for r in rows] == pytest.approx([0.4, 0.4, -0.3], abs=0.03)
    psi = 0.5 * math.tan(math.radians(0.4)) / L.WHEELBASE_M
    assert rows[0]["tips_aside_m"] == pytest.approx(0.25 * psi + L.AXLE_TIP_M * psi, abs=2e-4)
    assert rows[0]["counts_deg"] == pytest.approx(rows[0]["turned_deg"], abs=0.02)


def test_a_roll_goes_on_until_both_wheels_stand_and_lost_counts_leave_it_out():
    rows = L.rolls(*_record([(0.5, 0.0)], right_later=30))  # 0.6 s and 6 cm of the right wheel alone
    assert rows[0]["gone_m"] == pytest.approx(0.53, abs=0.003)
    rows = L.rolls(*_record([(0.5, 0.0), (0.5, 0.0)], lost_at=700))
    assert "why" in rows[0] and "why" not in rows[1]


@pytest.mark.parametrize("wheels,says", [((0.3, -0.2, 0.6), "straight: go on"), ((0.9, 1.1, 0.6), "correct the straight angle"),
                                         ((0.9, -0.4, 0.0), "no insertion"), ((0.1, 0.1), "no verdict")])
def test_the_verdict_over_three_rolls(wheels, says):
    rows = [{"gone_m": 1.8, "wheel": 4.0}]
    for w in wheels:
        rows += [{"gone_m": 0.51, "wheel": w}, {"gone_m": -0.5, "wheel": 3.0}]
    assert says in L.verdict(rows)
    assert "no verdict" in L.verdict([*rows, {"gone_m": 0.5, "why": "counts lost"}])


def test_a_roll_that_went_back_on_the_way_or_the_record_cuts_is_left_out():
    st, right, lost, imu, m, track = _record([(0.5, 0.0), (0.5, 0.0)])
    back = np.zeros(len(st.t_ns), int)
    back[700:760] = -np.concatenate([np.arange(30), np.arange(30)[::-1]]) * 80  # 0.2 m back and on again
    st = L.sy.StateSeries(st.t_ns, st.q, st.count_l + back, st.boot, enc_bad=st.enc_bad)
    rows = L.rolls(st, right + back, lost, imu, m, track)
    assert rows[0]["why"].startswith("went both ways") and "why" not in rows[1]
    n = 1500  # into the second roll
    cut = L.sy.StateSeries(st.t_ns[:n], st.q[:n], st.count_l[:n], st.boot[:n], enc_bad=st.enc_bad[:n])
    assert L.rolls(cut, right[:n], lost[:n], imu, m, track)[-1]["why"] == "the record begins or ends in it"
