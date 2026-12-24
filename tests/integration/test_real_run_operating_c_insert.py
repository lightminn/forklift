"""B to its stand, C read there and C's own mission in to the lift on the operating run, with the measured steering table
(plan docs/plans/2026-12-23-c-start-from-stand.md): C's plan starts from where C is read, the pallet square to the truck's
start or turned."""

import json
import math

import pytest

pytest.importorskip("websockets")

from relook_hil import DEPTH, SURE_M, pallet_centre, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401


@pytest.mark.parametrize(("yaw_deg", "near"), [(0.0, False), (25.0, False), (0.0, True)])
def test_c_goes_in_and_lifts_from_where_it_is_read(mcu_model, tmp_path, yaw_deg, near):
    """``near``: the camera is sure inside ``SURE_M`` only, so C is read from nearer than B's stand
    (docs/plans/2026-12-23-c-near-read.md)."""
    camera = {"c_sure_m": SURE_M, "c_far_frames": 3} if near else {}
    with relooking(mcu_model, tmp_path, linked=True, yaw_deg=yaw_deg, duration_s=900 if yaw_deg else 300,
                   **camera) as r:
        r.b_driven()
        end = r.c_lifted(relooks=near)
        print("END", json.dumps(end))
        assert end["reason"] == "s10_lifted", end
        ticks = r.rows("tick")
        lift = next(t for t in ticks if t.get("phase") == "lift")
        x, y, yaw = pallet_centre(yaw_deg)
        rx, ry, ryaw = lift["rear"]
        aside = -math.sin(yaw) * (rx - x) + math.cos(yaw) * (ry - y)
        turned = math.remainder(ryaw - yaw, math.tau)
        c = r.rows("c_mission")[-1]["c"]
        print("STRAIGHT_IN", json.dumps(end["c_mission"].get("straight_in")))
        if near:  # in line with the pallet where it was read: straight in from there, nothing driven back
            assert end["c_mission"]["straight_in"]["why"] is None, end["c_mission"]["straight_in"]
            since = r.rows("c_mission")[-1]["ns"]  # C's own mission adopted
            back = [q for q in r.rows("frame_queued") if q.get("purpose") == "drive" and (q.get("speed_mps") or 0.0) < 0.0
                    and q["decided_ns"] >= since]
            assert not back, back[:3]
        tips = math.cos(yaw) * (rx - x) + math.sin(yaw) * (ry - y) + DEPTH / 2
        starts = [t["core_t"] for t in ticks if t.get("phase") == "approach"]
        print("LIFT", json.dumps({"yaw_deg": yaw_deg, "near": near, "aside_mm": 1000 * aside, "turned_deg": math.degrees(turned),
                                  "rear_past_face_m": tips, "start_s": starts[0], "lift_begun_s": lift["core_t"],
                                  "ended_s": end["ended_s"], "gap": c["gap"]}))
        # the blades' room beside the legs is 45 mm less what the turn takes over the deck's depth
        assert abs(aside + math.sin(turned) * 1.29) < 0.02 and abs(turned) < math.radians(2.0)
        assert not [t for t in ticks if any(w in str(t.get("reason")) for w in ("b_sweep_bound", "insert_yaw_bound",
                                                                               "insert_fit_bound", "c_region"))]
        writes = end["c_mission"]["insert_writes"]
        assert writes["last"]["envelope"]["kappa_basis"] == "steer_bound", writes  # through the measured table
