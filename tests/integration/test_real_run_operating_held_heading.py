"""docs/plans/2026-12-29-gyro-held-heading.md on the operating run: over the held 0.70 m before the pallet the truck turns as its
gyro says, where the wheels do not tell of 0.17 deg/s (1.7 deg in 10 s, the most of 2026-12-28)."""

import json
import math

import pytest

pytest.importorskip("websockets")

from relook_hil import SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

UNSEEN = math.radians(0.17)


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
    if gyro is not None:
        most = max(abs(q["turned_deg"]) for q in rows)
        assert most > 0.5 if gyro[1] else most < 0.3, rows
