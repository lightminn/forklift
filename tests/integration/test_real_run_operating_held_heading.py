"""docs/plans/2026-12-29-gyro-held-heading.md on the operating run: over the held 0.70 m before the pallet the truck turns as its
gyro says, where the wheels do not tell of 0.17 deg/s (1.7 deg in 10 s, the most of 2026-12-28)."""

import json
import math

import pytest

pytest.importorskip("websockets")

from relook_hil import SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

UNSEEN = math.radians(0.17)
FAKE_LATE_S = 0.1  # the fake gyro turns once the loop has read the wheels (a tick or two), the real one with the truck


def turn_rate(ticks, at_ns):
    """How fast (deg/s) the wheels turned the truck over the 0.3 s before ``at_ns``."""
    got = [(q["ns"], q["odom"][2]) for q in ticks if q.get("odom") and at_ns - 3e8 <= q["ns"] <= at_ns]
    return abs(math.degrees(got[-1][1] - got[0][1])) / 0.3 if len(got) > 1 else 0.0


@pytest.mark.parametrize("gyro", [(0.0025, UNSEEN), (0.0025, 0.0), None], ids=["turning", "straight", "none"])
def test_the_held_way_is_turned_by_the_gyro(mcu_model, tmp_path, gyro):  # noqa: F811
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=1200,
                   placed=(0.03, 0.05, 1.5), gyro=gyro) as r:
        end, took = r.one_press(1200)
        rows, ticks = r.rows("held_heading"), r.rows("tick")
    print("HELD_HEADING", json.dumps({"gyro": gyro, "reason": end["reason"], "took_s": round(took, 1), "rows": rows}))
    assert end["reason"] == "complete" and rows and ticks, end
    for q in rows:
        if gyro is None:
            assert q["why"] == "no_stand" and q["turned_deg"] == 0.0, q
        else:
            assert q["why"] is None and q["gyro_s"] > 4 * q["wheels_s"] and q["errors"] == 0, q
    for q in rows if gyro is not None else ():
        began = q["ns"] - (q["gyro_s"] + q["wheels_s"]) * 1e9
        rate = max(turn_rate(ticks, began + k * 1e8) for k in range(-5, 6))  # (standing in the hold counts too: about there)
        off = q["turned_deg"] - math.degrees(gyro[1]) * q["gyro_s"]
        print("HELD_OFF", json.dumps({"off_deg": round(off, 3), "rate_dps": round(rate, 2)}))
        assert abs(off) < 0.15 + FAKE_LATE_S * rate, (q, rate)
