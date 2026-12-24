"""What C's relook goes forward on (docs/plans/2026-12-23-c-near-read.md 3): something close behind the truck is in nobody's
way; nothing seen ahead at all: the drive permission (only cells a beam crossed lately) keeps the truck standing, unless
the driver says no return and the registered map has nothing there either."""

import json
import time

import pytest

pytest.importorskip("websockets")

from relook_hil import SURE_M, relooking  # noqa: E402
from test_real_run_hil import mcu_model  # noqa: E402,F401

LIDAR_TO_TAIL_M = 0.21 + 0.17  # lidar.yaml's x and the layer's rear_m


def test_something_close_behind_does_not_keep_the_relook_from_going_near(mcu_model, tmp_path):
    with relooking(mcu_model, tmp_path, c_sure_m=SURE_M, c_far_frames=3) as r:
        r.b_driven()
        r.run.scan.behind_m = LIDAR_TO_TAIL_M + 0.12
        r.look()
        end = r.ended()
        rows = r.relook_rows()
        print("RELOOK", json.dumps(rows))
        assert end["state"] == "read" and end["moves"] >= 1 and end.get("unsure") is None, rows
        assert min(x["step_m"] for x in rows if x["state"] == "submitted") > 0.0, rows


def _ahead_unseen(r):
    """No return from ahead from here on, a look asked for and its move submitted. (since when, the wheels' way then)"""
    r.b_driven()
    since = time.monotonic_ns()
    r.run.scan.ahead_unseen = True
    x0 = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
    r.look()
    r.until(lambda: any(e["state"] == "submitted" for e in r.relook_rows()), 60)
    return since, x0


def test_beams_missing_ahead_keep_the_truck_standing(mcu_model, tmp_path):
    """Beams missing (NaN) from a driver that does not mark them: nothing clears the ground ahead."""
    with relooking(mcu_model, tmp_path, c_sure_m=0.0, scan_ranges=None) as r:
        since, x0 = _ahead_unseen(r)
        time.sleep(20.0)
        s = r.c.status
        print("RELOOK", json.dumps(r.relook_rows()[-1]), "MISSION", json.dumps(s.get("mission")), "PERMIT",
              json.dumps(s.get("permit")))
        assert any(w.get("kind") == "no_return_unsupported" for w in r.rows("warning"))  # told once
        reasons = {str(t.get("reason")) for t in r.rows("tick")[-900:]}
        print("REASONS", sorted(reasons))
        assert "hold:unknown" in reasons, reasons
        last = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        print("X", x0, last)
        assert abs(last - x0) < 0.005 and not r.drives_after(since), (x0, last)


def test_no_return_from_ahead_is_driven_into_where_the_map_has_nothing_either(mcu_model, tmp_path):
    """The operating driver's own no-return beams (+inf): the registered map has nothing within the LiDAR's reach ahead,
    so the ground is clear (docs/plans/2026-12-24-far-empty-front.md). Before, six sectors stayed closed and the
    truck stood."""
    with relooking(mcu_model, tmp_path, c_sure_m=0.0, scan_ranges="nr1") as r:
        since, x0 = _ahead_unseen(r)
        r.until(lambda: any(e["state"] == "moved" for e in r.relook_rows()), 60)
        warned = {w.get("kind") for w in r.rows("warning")}
        assert not warned & {"no_return_unsupported", "no_return_sector_closed"}, warned
        last = [t for t in r.rows("tick") if t.get("odom")][-1]["odom"][0]
        print("X", x0, last)
        assert last - x0 > 0.05 and r.drives_after(since), (x0, last)
