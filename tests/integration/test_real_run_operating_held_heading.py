"""docs/plans/2026-12-29-gyro-held-heading.md on the operating run: over the held 0.70 m before the pallet the truck turns as its
gyro says, where the wheels do not tell of 0.17 deg/s (1.7 deg in 10 s, the most of 2026-12-28)."""

import bisect
import json
import math

import pytest

pytest.importorskip("websockets")

from fake_d435i_owner import AxisTurn  # noqa: E402
from relook_hil import SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

UNSEEN = math.radians(0.17)
LATE_S = 0.1  # the fake's log is written some 50 ms behind, and the gyro's samples are taken for up to 40 ms older than they are


def turned(axis_log, ticks, looks, row):
    """Over one hold, (rad the run's odometry turned, rad the model truck really did, the seconds it rolled, rad/s it turned
    as the hold began)."""
    log = AxisTurn(axis_log)
    log.keep = True
    log.read()
    at = [q["ns"] for q in looks if q["mode"] == "holding" and q["phase"] == row["phase"] and q["ns"] <= row["ns"]]
    k = len(at) - 1
    while k > 0 and at[k] - at[k - 1] < 1_000_000_000:
        k -= 1
    odom = [(q["ns"], q["odom"][2]) for q in ticks if q.get("odom")]
    (a, was), (z, now) = ([q for q in odom if q[0] <= ns][-1] for ns in (at[k], row["ns"]))
    ns = [q[0] for q in log.rows]
    (_, y0, r0), (_, y1, r1), (_, before, _) = (log.rows[max(bisect.bisect_right(ns, n) - 1, 0)] for n in (a, z, a - 200_000_000))
    return now - was, y1 - y0, r1 - r0, abs(y0 - before) / 0.2


@pytest.mark.parametrize("gyro", [(0.0025, UNSEEN), (0.0025, 0.0), None], ids=["turning", "straight", "none"])
def test_the_held_way_is_turned_by_the_gyro(mcu_model, tmp_path, gyro):  # noqa: F811
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=1200,
                   placed=(0.03, 0.05, 1.5), gyro=gyro) as r:
        end, took = r.one_press(1200)
        rows, ticks, looks = r.rows("held_heading"), r.rows("tick"), r.rows("docking_slam")
        axis = r.run.axis_log
        told = [turned(axis, ticks, looks, q) for q in rows]
    unseen, D = 0.0 if gyro is None else gyro[1], math.degrees
    out = [{"off_deg": round(D(o - y - unseen * s), 3), "wheels_off_deg": round(D(o - y - unseen * s) - q["turned_deg"], 3),
            "rate_dps": round(D(w), 2)} for (o, y, s, w), q in zip(told, rows, strict=True)]
    print("HELD_HEADING", json.dumps({"gyro": gyro, "reason": end["reason"], "took_s": round(took, 1), "off": out, "rows": rows}))
    assert end["reason"] == "complete" and {"approach", "insert"} == {q["phase"] for q in rows}, (end, rows)
    for q, w in zip(rows, out, strict=True):
        if gyro is None:
            assert q["why"] == "no_stand" and q["turned_deg"] == 0.0, q
            continue
        assert q["why"] is None and q["gyro_s"] > 4 * q["wheels_s"] and q["errors"] == 0, q
        # three deviations of a bias out of half a second of this noise (0.014 deg/s), over the hold's seconds
        assert abs(w["off_deg"]) < 3 * 0.0143 * q["gyro_s"] + 0.05 + LATE_S * w["rate_dps"], (w, q)
