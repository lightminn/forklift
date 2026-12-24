"""A C mission carried on past the lift (docs/plans/2026-12-23-c-load-pose.md): read from near, straight in from where the truck
stands, lifted, taken to the drop and put down, on the operating run."""

import json
import math

import pytest

pytest.importorskip("websockets")

from relook_hil import SURE_M, pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

from forklift_core.localization.slam_pose import compose, invert  # noqa: E402


# on the truck's lift no scan clears the cells under the body: the way back alone took over 350 s (2026-12-24)
WHOLE_S = 1200


def test_a_c_mission_that_carries_on_goes_straight_in_and_puts_the_pallet_down(mcu_model, tmp_path):
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=WHOLE_S) as r:
        r.b_driven()
        r.c_submitted(relooks=True)
        end = r.carried(WHOLE_S)
        c, ticks = end["c_mission"], r.rows("tick")
        print("WHOLE", json.dumps({"reason": end["reason"], "straight_in": c.get("straight_in"), "fit": c.get("insert_end_fit")}))
        assert end["reason"] == "complete", end
        assert c["straight_in"]["why"] is None, c["straight_in"]
        # the load's pose kept for the record: the bench's pallet from where the truck stood at the lift
        lift = next(t for t in ticks if t.get("phase") == "lift")
        x, y, yaw = compose(invert(tuple(lift["rear"])), tuple(pallet_centre()))
        rel = c["insert_end_fit"]["load_rel"]
        assert math.hypot(rel[0] - x, rel[1] - y) < 0.01 and abs(rel[2] - yaw) < 0.01, (rel, (x, y, yaw))
