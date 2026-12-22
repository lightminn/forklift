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
        since = time.monotonic_ns()
        r.run.scan.behind_m = LIDAR_TO_TAIL_M + 0.12
        ticks = [t for t in r.rows("tick") if t.get("odom")]
        r.look()
        end = r.ended()
        rows = r.relook_rows()
        print("RELOOK", json.dumps(rows))
        assert [x["step_m"] for x in rows if x["state"] == "waiting"] == [pytest.approx(-0.10)], rows
        assert end["state"] == "person" and end["moves"] == 0 and end["why"] == "move_ended:prepare:known:approach:straight_collision", end
        last = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        assert abs(last - ticks[-1]["odom"][0]) < 0.005 and not r.drives_after(since), (ticks[-1]["odom"], last)


@pytest.mark.parametrize("ranges", [None, "nr1"])
def test_no_return_from_behind_keeps_the_truck_standing(ranges, mcu_model, tmp_path):
    """``nr1``: the operating driver's own no-return beams (+inf), which clear a cell only in a 20 degree sector some
    return of the scan opens -- none does here. None: beams missing (NaN)."""
    with relooking(mcu_model, tmp_path, c_read_min_m=9.0, scan_ranges=ranges) as r:
        r.b_driven()
        since = time.monotonic_ns()
        r.run.scan.behind_unseen = True
        x0 = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        r.look()
        r.until(lambda: any(e["state"] == "submitted" for e in r.relook_rows()), 60)
        time.sleep(20.0)
        s = r.c.status
        print("RELOOK", json.dumps(r.relook_rows()[-1]), "MISSION", json.dumps(s.get("mission")), "PERMIT",
              json.dumps(s.get("permit")))
        # the frames came as the operating driver marks them, or unmarked (the layer warns once)
        assert any(w.get("kind") == "no_return_unsupported" for w in r.rows("warning")) is (ranges is None)
        closed = [w for w in r.rows("warning") if w.get("kind") == "no_return_sector_closed"]
        print("CLOSED", closed[:2])
        # nr1: the six 20 degree sectors behind (vehicle bearing, from -180) held no-return beams and stayed closed
        assert [w["sectors"] for w in closed][:1] == ([[0, 1, 2, 15, 16, 17]] if ranges == "nr1" else []), closed
        reasons = {str(t.get("reason")) for t in r.rows("tick")[-900:]}
        print("REASONS", sorted(reasons))
        assert "hold:unknown" in reasons, reasons
        last = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        print("X", x0, last)
        assert abs(last - x0) < 0.005 and not r.drives_after(since), (x0, last)
