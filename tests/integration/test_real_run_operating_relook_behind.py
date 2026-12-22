"""What C's relook backs on: the LiDAR turns the whole way round, so behind the truck is judged as ahead is, at the
LiDAR's own height. Something seen close behind: the move is not planned. Nothing seen there at all: the drive permission
(only cells a beam crossed within the last 0.35 s) keeps the truck standing."""

import json
import time

import pytest

pytest.importorskip("websockets")

from relook_hil import relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

LIDAR_TO_TAIL_M = 0.21 + 0.17  # lidar.yaml's x and the layer's rear_m


def test_something_close_behind_keeps_the_relook_from_backing(mcu_model, tmp_path):
    with relooking(mcu_model, tmp_path, c_read_min_m=9.0) as r:
        r.b_driven()
        r.run.scan.behind_m = LIDAR_TO_TAIL_M + 0.12
        ticks = [t for t in r.rows("tick") if t.get("odom")]
        r.look()
        end = r.ended()
        rows = r.relook_rows()
        print("RELOOK", json.dumps(rows))
        assert [x["step_m"] for x in rows if x["state"] == "waiting"] == [pytest.approx(-0.10)], rows
        assert end["state"] == "person" and end["moves"] == 0 and end["why"].startswith("move_ended:"), end
        last = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        assert abs(last - ticks[-1]["odom"][0]) < 0.02, (ticks[-1]["odom"], last)


def test_no_return_from_behind_keeps_the_truck_standing(mcu_model, tmp_path):
    with relooking(mcu_model, tmp_path, c_read_min_m=9.0) as r:
        r.b_driven()
        r.run.scan.behind_unseen = True
        x0 = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        r.look()
        r.until(lambda: any(e["state"] == "submitted" for e in r.relook_rows()), 60)
        time.sleep(20.0)
        s = r.c.status
        print("RELOOK", json.dumps(r.relook_rows()[-1]), "MISSION", json.dumps(s.get("mission")), "PERMIT",
              json.dumps(s.get("permit")))
        reasons = {str(t.get("reason")) for t in r.rows("tick")[-900:]}
        print("REASONS", sorted(reasons))
        assert "hold:unknown" in reasons, reasons
        last = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        print("X", x0, last)
        assert abs(last - x0) < 0.02, (x0, last)
