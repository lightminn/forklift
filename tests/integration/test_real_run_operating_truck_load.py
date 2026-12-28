"""The truck's first operating runs (2026-12-28) again, on a host as loaded as its computer: the pallet, the start and the place
to put it down where they were, the control thread's calls and the maps as dear as there. 598103b89 ended in 13 s
(``computer_too_slow``) and e81b236f5 stood half the time and ended in 58 s."""

import json
import math
import os

import pytest

pytest.importorskip("websockets")

from relook_hil import DEPTH, SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401
from truck_load import told  # noqa: E402

from forklift_core.localization.slam_pose import compose, invert  # noqa: E402

WHOLE_S = 1200
# on the truck's map: the start (rear axle), the pallet's face and the place to put it down
START, FACE, DROP = (0.82, -0.56, math.radians(-1.5)), (2.37, -0.56, math.radians(-3.6)), (7.0, -0.85, math.radians(-3.6))
BOUNDS = (-1.5, 8.0, -2.5, 2.5)  # from the start; the bench site's end at 6 m, short of that place (6.18 m on)
SHAKE = (0.0217, 0.0176, 0.0113)  # one accelerometer sample's standard deviation, the truck's stand of 2026-12-28 (m/s^2)
CALL_US, LAYER_MS = (float(v) for v in os.environ.get("FK_TRUCK_LOAD", "0.45,115").split(","))


def test_the_whole_transport_on_a_computer_as_loaded_as_the_trucks(mcu_model, tmp_path):  # noqa: F811
    centre = compose(compose(invert(START), FACE), (DEPTH / 2, 0.0, 0.0))
    drop = [float(v) for v in compose(invert(START), DROP)]
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=WHOLE_S,
                   pallet=centre, placed=(0.0, 0.0, 0.0), bounds=BOUNDS, imu=SHAKE,
                   slow={"truck": {"call_us": CALL_US, "layer_ms": LAYER_MS}}) as r:
        try:
            end, took = r.one_press(WHOLE_S, drop=drop)
        finally:
            rows = r.run.rows()
            got = told(rows)
        print("ONE_PRESS", json.dumps({"reason": end["reason"], "took_s": round(took, 1)}))
        assert end["reason"] == "complete", end
        # the tilt watch on the truck's own reference and limits: running, and never what stood the truck
        assert "imu" not in end["bypassed"] and [x["qualified"] for x in rows if x.get("t") == "imu_c7"] == [True], end["bypassed"]
        assert not [x for x in rows if "watch_" in str(x.get("reason")) or "watch_" in str(x.get("why"))]
        # (``stood_share`` is 0.055 with no load at all: a leg's end, the pose let go after it, unseen cells beside the pallet)
        assert got["load_share"] < 0.05, got
