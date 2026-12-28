"""The truck's third operating run (2026-12-28, e4118cbc8) again: the loaded computer of test_real_run_operating_truck_load.py,
SLAM answers as late and as far apart as there, and two sectors ahead that never answer though the registered map has a wall
that way. It stood 65 % of its driving ticks (a pose older than 0.5 s, cells not seen) and ended 0.22 m short of the pallet's
approach."""

import json

import pytest

pytest.importorskip("websockets")

from relook_hil import DEPTH, SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401
from test_real_run_operating_truck_load import BOUNDS, CALL_US, DROP, FACE, LAYER_MS, START, WHOLE_S  # noqa: E402
from truck_load import told  # noqa: E402

from forklift_core.localization.slam_pose import compose, invert  # noqa: E402

# a scan's time at the SLAM there: with 0.10-0.18 s the old limit of 0.30 s on an answer's age gives the truck's own numbers
# (answers taken 0.28 s old and 0.28 s apart, 0.56 s before the next; 4239 of 6306 scans answered, 2331 taken). A scan is
# sent 15 ms younger here. One in twenty slower: a pose of 0.7-0.8 s before the next
ANSWER_S, SLOW = (0.115, 0.195), (20, 0.45)
SILENT_DEG, WALL_Y_M = (0.0, 40.0), 3.5
# the LiDAR just switched on, slower than any seen there (94 ms), with the truck's bound on its times: the fourth run
# (16:03) dropped nearly every scan at the 0.12 s then allowed and ended before it started
SCAN_S, BEAM_ERR_S = 0.100, 0.013


def test_the_whole_transport_with_the_trucks_late_poses_and_silent_sectors(mcu_model, tmp_path):  # noqa: F811
    centre = compose(compose(invert(START), FACE), (DEPTH / 2, 0.0, 0.0))
    drop = [float(v) for v in compose(invert(START), DROP)]
    with relooking(mcu_model, tmp_path, linked=True, whole=True, c_sure_m=SURE_M, c_far_frames=3, duration_s=WHOLE_S,
                   pallet=centre, placed=(0.0, 0.0, 0.0), bounds=BOUNDS, scan_ranges="nr1", beam_err_s=BEAM_ERR_S,
                   slow={"truck": {"call_us": CALL_US, "layer_ms": LAYER_MS, "wall_y_m": WALL_Y_M}}) as r:
        r.run.bridge.reply_span, r.run.bridge.reply_slow = ANSWER_S, SLOW
        r.run.scan.silent_deg, r.run.scan.span_s = SILENT_DEG, SCAN_S
        try:
            end, took = r.one_press(WHOLE_S, drop=drop)
        finally:
            rows = r.run.rows()
            got = told(rows)
            closed = [w for w in rows if w.get("t") == "warning" and w.get("kind") == "no_return_sector_closed"]
        print("ONE_PRESS", json.dumps({"reason": end["reason"], "took_s": round(took, 1), "closed": len(closed)}))
        assert end["reason"] == "complete", end
        assert closed  # silent as there, and told
        assert got["load_share"] < 0.05, got
