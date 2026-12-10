"""B3-2 (docs/plans/2026-12-11-real-insert-depth-observe.md): the observer on the real loop's C mission -- the
proven stand before the insert gives ``P0`` through the loop's own STATE entries (settled evidence, lift, gens) and
the rig's raw scans, the transition into ``lift`` ends the insertion lifted on ``path_end``, and the row is decided
from a standing pair (A's approach has no stand: ``no_p0``, test_real_run_insert_depth.py and the HIL file)."""

import pytest

from forklift_core.live import insert_depth_real as idr

from test_insert_depth_real import Sync, SyncSaver
from test_real_loop_b_mission import ended, run_until, stages
from test_real_loop_c_mission import _to_check, c_open, c_rig, c_submitted  # noqa: F401


def observed(r, tmp_path):
    events = []
    r.loop.events = events.append
    r.loop.insert_depth = idr.InsertDepthObserver(mount=r.lidar_mount, run_id="t", out_dir=tmp_path, worker=Sync(),
                                                  saver=SyncSaver(), settings={}, revision=None)
    return events


def test_the_c_missions_stand_gives_p0_and_the_lift_decides_the_row(c_open, tmp_path):
    r = c_rig(rig_kw={"real_layer": True})
    events = observed(r, tmp_path)
    c_submitted(r)
    _to_check(r)
    run_until(r, lambda: r.core.ms.phase == "lift" or ended(r), limit=8000)
    assert r.core.ms.phase == "lift", (r.core.commands.end_reason, stages(r))
    r.tick(150)  # the verdict's pair is decided 1 s after the lift
    rows = [e for e in events if e.get("t") == "insert_depth_real"]
    finals = [e for e in rows if e.get("final")]
    assert len(finals) == 1, rows
    row = finals[0]
    assert row["end_reason"] == "path_end" and row["candidate"] is True, row
    assert row.get("reason") != "no_p0", row  # the proven stand before the insert is P0
    assert row.get("p0_scan_id") is not None and row.get("end_scan_id") is not None, row
    assert not [e for e in rows if str(e.get("reason", "")).startswith("exception")], rows
    # the loop's odometry between the pair is the rig's 0.45 m insert; the rig has no IMU (tilt_unknown) and its
    # box outline too little axis information for a verdict -- the match ran on the pair the wiring chose
    assert row["odom_travel_m"] == pytest.approx(0.45, abs=0.01) and row["npz"] == "insert_depth/t_1.npz", row
    assert (row["reason"], row["match_reason"]) == ("tilt_unknown", "axis_information"), row
