"""docs/plans/2026-12-25-one-press-camera.md: the operating run from one start -- the pallet put on the map 5 cm and 3 degrees off
where it stands, the way to its front, the camera's read, in, up, carried, down and out."""

import json
import math

import pytest

pytest.importorskip("websockets")

from relook_hil import pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

from forklift_core.localization.slam_pose import compose, invert  # noqa: E402

WHOLE_S = 1200
# (forward m, left m, turned deg) of the place on the map from the pallet's own
OFF = {"right_on": (0.0, 0.0, 0.0), "near_left": (-0.05, 0.05, 3.0), "far_right": (0.05, -0.05, -3.0),
       "left_turned_away": (0.0, 0.05, -3.0), "right_turned_away": (0.0, -0.05, 3.0)}


@pytest.mark.parametrize("off", OFF.values(), ids=OFF.keys())
def test_one_start_takes_a_pallet_placed_a_little_off(mcu_model, tmp_path, off):
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=0.70, c_far_frames=3, duration_s=WHOLE_S,
                   placed=off) as r:
        end, took = r.one_press(WHOLE_S)
        c = end.get("c_mission") or {}
        fit, looks = c.get("insert_end_fit") or {}, r.reads()
        lift = next((t for t in r.rows("tick") if t.get("phase") == "lift"), None)
        rel = None if lift is None else compose(invert(tuple(lift["rear"])), tuple(pallet_centre()))
        print("ONE_PRESS", json.dumps({"off": off, "reason": end["reason"], "took_s": round(took, 1), "looks": len(looks),
                                       "lens_m": [round(q["lens_to_face_m"], 3) for q in looks],
                                       "moves": len([q for q in r.relook_rows() if q["state"] == "moved"]),
                                       "sideways_mm": None if rel is None else round(rel[1] * 1000, 1),
                                       "turned_deg": None if rel is None else round(math.degrees(rel[2]), 2), "fit": fit}))
        assert end["reason"] == "complete", end
        assert "d5_pocket" not in (r.c.status.get("bypassed") or []) and r.reads("B") == []
        assert abs(rel[1]) < 0.02 and abs(math.degrees(rel[2])) < 2.0, rel
