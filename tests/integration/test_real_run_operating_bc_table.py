"""B with the measured steering table on the operating run (docs/plans/2026-12-22-operating-link-play.md 5): the MCU model
turns its wheels through the truck's loose link, the run steers through the table and judges B's sweep with the table's turns.

C's own mission with the table is test_real_run_operating_c_insert.py."""

import json

import pytest

pytest.importorskip("websockets")

from relook_hil import SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401


def test_b_is_driven_and_c_goes_near_with_the_table(mcu_model, tmp_path):
    """The table's wider turns stop neither B on its way to the stand nor C's move nearer from it."""
    with relooking(mcu_model, tmp_path, c_sure_m=SURE_M, c_far_frames=3, linked=True) as r:
        r.b_driven()
        r.look()
        end = r.ended()
        results, drives = r.rows("mission_result"), [q for q in r.rows("frame_queued") if q.get("purpose") == "drive"]
        print("RESULTS", json.dumps(results))
        assert end["state"] == "read" and end["moves"] in (1, 2) and end.get("unsure") is None, r.relook_rows()
        assert results[0]["reason"] == "approach_only_done", results
        assert results[0]["b_approach"]["arrival"]["position_error_m"] < 0.02, results[0]
        assert drives and all("steer_rad" in q for q in drives)  # the table's row: the motor's angle beside the wheels'
        assert not [x for x in r.rows("tick") if "b_sweep_bound" in str(x.get("reason"))]
