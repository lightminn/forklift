"""Stage B2a (docs/plans/2026-12-10-insert-depth-lidar-check.md): the observe-only insert-depth check in the mission
core -- P0 at the transition into the insert, the end scan at the insert arrival, the record and warning; the lift
as today and no call with the check off."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from test_core_arrival import make, track  # noqa: E402

from forklift_core.localization.insert_depth import _compose

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "localization"))
from test_insert_depth import RACK, scan  # noqa: E402

MOUNT = (1.0, 0.0, 0.0)


def scan_row(stamp, true_rear, odom_rear, scan_id):
    return {"stamp_s": stamp, "scan_id": scan_id, "points": scan(RACK, _compose(true_rear, MOUNT)),
            "odom_rear": odom_rear, "tilt": (0.0, 0.0), "truth_rear": true_rear}


def wired(phase="approach", near=None):
    core, ms, state, log = make(phase, near=near)
    box = {"scan": None, "odom_now": (0.0, 0.0, 0.0)}
    core.options.insert_depth_check = "observe"
    core.hooks.insert_depth_last_scan = lambda: {"scan": box["scan"], "odom_now": box["odom_now"],
                                                 "period_s": 0.1, "mount": MOUNT}
    core.hooks.rear = lambda: np.array([0.0, 0.0, 0.0])
    core.hooks.warn = log.hook("warn")
    core.hooks.record_json = lambda v: json.dumps(v, default=str)  # the INSERT_DEPTH line, not only transitions
    core.paths["insert"] = SimpleNamespace(poses=np.array([[0.0, 0.0, 0.0], [0.40, 0.0, 0.0]]))
    return core, ms, state, log, box


def test_a_full_insertion_is_recorded_ok_and_lifts():
    core, ms, state, log, box = wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    assert ms.phase == "insert"
    box["scan"], box["odom_now"] = scan_row(29.97, (0.40, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    row = state["insert_depth"][-1]
    assert row["verdict"] == "ok" and row["remaining_m"] == pytest.approx(0.0, abs=0.005)
    assert (row["p0_scan_id"], row["end_scan_id"], row["arrival_reason"]) == (7, 107, "path")
    assert ms.phase == "lift" and not [c for c in log if c[0] == "warn"]


def test_an_over_counted_insertion_warns_would_redrive_and_still_lifts():
    core, ms, state, log, box = wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    box["scan"], box["odom_now"] = scan_row(29.97, (0.36, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    row = state["insert_depth"][-1]
    assert row["verdict"] == "would_redrive" and row["remaining_m"] == pytest.approx(0.04, abs=0.005)
    assert ms.phase == "lift"
    assert [c[1][1] for c in log if c[0] == "warn"] == ["insert_depth_would_redrive"]


def test_a_stale_p0_or_end_scan_is_unmeasured():
    core, ms, state, log, box = wired()
    box["scan"] = scan_row(19.5, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)  # 0.5 s before the transition
    core.arrive(20.0, track())
    box["scan"], box["odom_now"] = scan_row(29.97, (0.40, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    assert (state["insert_depth"][-1]["verdict"], state["insert_depth"][-1]["reason"]) == ("unmeasured", "no_p0")
    core, ms, state, log, box = wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    core.arrive(30.0, track())  # the last scan is still P0's, 10 s old
    assert state["insert_depth"][-1]["reason"] == "no_end_scan" and ms.phase == "lift"


def test_a_protection_stop_is_not_a_candidate():
    near = {"arrival": None, "ticks": []}
    core, ms, state, log, box = wired(near=near)
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.transition("insert", 20.0)
    near["arrival"] = {"reason": "insert_end", "time_s": 29.9}
    box["scan"], box["odom_now"] = scan_row(29.97, (0.36, 0.0, 0.0), (0.36, 0.0, 0.0), 107), (0.36, 0.0, 0.0)
    core.arrive(30.0, track())
    row = state["insert_depth"][-1]
    assert (row["verdict"], row["arrival_reason"]) == ("not_candidate", "insert_end")


def test_with_the_check_off_nothing_is_read():
    core, ms, state, log = make("approach")
    core.arrive(20.0, track())
    core.arrive(30.0, track())
    assert "insert_depth" not in state and ms.phase == "lift"


def test_a_failing_check_is_unmeasured_and_the_insertion_still_lifts(monkeypatch):
    """Codex B2a review P2: an exception in the observe path ended the insertion (success false) where off lifted."""
    from forklift_core.localization import insert_depth

    def broken(*a, **k):
        raise np.linalg.LinAlgError("SVD did not converge")

    monkeypatch.setattr(insert_depth, "observe_insertion", broken)
    core, ms, state, log, box = wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    box["scan"], box["odom_now"] = scan_row(29.97, (0.40, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    row = state["insert_depth"][-1]
    assert (row["verdict"], row["reason"]) == ("unmeasured", "error: LinAlgError") and ms.phase == "lift"


def test_a_failing_p0_hook_is_unmeasured_and_the_insert_starts():
    core, ms, state, log, box = wired()

    def broken():
        raise KeyError("odom_now")

    core.hooks.insert_depth_last_scan = broken
    core.arrive(20.0, track())
    assert ms.phase == "insert"
    core.arrive(30.0, track())
    row = state["insert_depth"][-1]
    assert (row["verdict"], row["reason"]) == ("unmeasured", "error: KeyError") and ms.phase == "lift"


def test_a_failing_record_line_still_lifts():
    """Codex B2a impl review 2 P2: the INSERT_DEPTH line (and the import) sat outside the guard."""
    core, ms, state, log, box = wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    box["scan"], box["odom_now"] = scan_row(29.97, (0.40, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    echo = core.hooks.echo

    def broken(line):
        if line.startswith("INSERT_DEPTH"):
            raise OSError("log closed")
        return echo(line)

    core.hooks.echo = broken
    core.arrive(30.0, track())
    assert ms.phase == "lift" and len(state["insert_depth"]) == 1


# ---- stage B2b: the re-drive ------------------------------------------------------------------------------------

from forklift_core.control import TrackerConfig  # noqa: E402
from forklift_core.planning import PlanResult  # noqa: E402


def redrive_wired(rear=(0.0, 0.0, 0.0)):
    core, ms, state, log, box = wired()
    core.options.insert_depth_check = "redrive"
    core.options.near_capture_box_yaw_rad = 0.05
    core.options.grid_planning = False
    core.options.planner_config = SimpleNamespace(clearance_m=0.05)
    core.options.scenario = SimpleNamespace(bounds=SimpleNamespace(x_min_m=-10, x_max_m=10, y_min_m=-10, y_max_m=10))
    pose = {"rear": rear}
    core.hooks.rear = lambda: np.array(pose["rear"])
    core.hooks.path_record = lambda p: {"poses": np.asarray(p.poses).tolist()}
    core.hooks.write_paths = log.hook("write_paths")
    core.hooks.show_path = log.hook("show_path")
    core.hooks.truth_obstacles = lambda: []
    core.geometry = SimpleNamespace(loaded_footprint=SimpleNamespace(front_m=1.6, rear_m=0.3, half_width_m=0.4))
    poses = np.array([[0.0, 0.0, 0.0], [0.40, 0.0, 0.0]])
    core.paths["insert"] = PlanResult(True, "success", poses, np.ones(2, dtype=np.int8), np.zeros(2), 0.40, 0)
    core.paths["extract"] = PlanResult(True, "success", np.array([[0.40, 0.0, 0.0], [-0.20, 0.0, 0.0]]),
                                       -np.ones(2, dtype=np.int8), np.zeros(2), 0.60, 0)
    core.trackers["insert"] = SimpleNamespace(config=TrackerConfig(position_tolerance_m=0.008))
    core.trackers["extract"] = SimpleNamespace(config=TrackerConfig(position_tolerance_m=0.008))
    return core, ms, state, log, box, pose


def test_a_shortfall_installs_a_redrive_and_stays_in_the_insert():
    """Seed 42's shape: the encoders say 0.40 m, the truck drove 0.33 m: a straight of the least remaining less 5 mm
    from the truck's projection on the insert line; no lift yet."""
    core, ms, state, log, box, pose = redrive_wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    pose["rear"] = (0.40, 0.004, 0.0)  # the estimate believes it is at the goal
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    row = state["insert_depth"][-1]
    assert row["verdict"] == "redrive" and row["redrive_index"] == 0
    assert ms.phase == "insert" and ms.phase_started == 30.0
    straight = core.paths["insert"].poses
    assert straight[0][:2] == pytest.approx([0.40, 0.0], abs=1e-9)  # on the original line, not at the truck's 4 mm
    assert straight[-1][0] - straight[0][0] == pytest.approx(row["segment_m"], abs=1e-9)
    assert row["segment_m"] == pytest.approx(0.065, abs=0.005)
    assert core.trackers["insert"].config.position_tolerance_m == 0.008
    assert [c[0] for c in log].count("write_paths") == 1


def test_the_second_check_from_the_same_p0_lifts_when_ok():
    core, ms, state, log, box, pose = redrive_wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    pose["rear"] = (0.40, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    pose["rear"] = (0.47, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(39.97, (0.395, 0.0, 0.0), (0.47, 0.0, 0.0), 207), (0.47, 0.0, 0.0)
    core.arrive(40.0, track())
    row = state["insert_depth"][-1]
    assert (row["verdict"], row["redrive_index"], row["p0_scan_id"]) == ("ok", 1, 7)
    assert ms.phase == "lift"


def test_off_the_line_is_short_and_lifts():
    core, ms, state, log, box, pose = redrive_wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    pose["rear"] = (0.40, 0.08, 0.0)  # 8 cm off the insert line
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    row = state["insert_depth"][-1]
    assert (row["verdict"], row["reason"]) == ("short", "off_line") and ms.phase == "lift"


def test_after_a_redrive_the_extract_starts_where_the_truck_stands():
    core, ms, state, log, box, pose = redrive_wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    pose["rear"] = (0.40, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    pose["rear"] = (0.47, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(39.97, (0.395, 0.0, 0.0), (0.47, 0.0, 0.0), 207), (0.47, 0.0, 0.0)
    core.arrive(40.0, track())
    core.transition("extract", 45.0)
    ext = core.paths["extract"].poses
    assert ext[0][:2] == pytest.approx([0.47, 0.0], abs=1e-9) and ext[-1][:2] == pytest.approx([-0.20, 0.0])
    assert state["insert_depth_extract"]["clear"] is True


def test_a_blocked_extract_connection_ends_the_run():
    from forklift_core.planning import Rectangle

    core, ms, state, log, box, pose = redrive_wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    pose["rear"] = (0.40, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    pose["rear"] = (0.47, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(39.97, (0.395, 0.0, 0.0), (0.47, 0.0, 0.0), 207), (0.47, 0.0, 0.0)
    core.arrive(40.0, track())
    core.hooks.truth_obstacles = lambda: [Rectangle(2.15, 0.0, 0.2, 0.2, 0.0)]  # just past the lengthened nose
    with pytest.raises(RuntimeError, match="extract_connection"):
        core.transition("extract", 45.0)


def _redriven_then(core, box, pose, end_scan):
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    pose["rear"] = (0.40, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    pose["rear"] = (0.46, 0.0, 0.0)
    box["scan"], box["odom_now"] = end_scan, (0.46, 0.0, 0.0)
    core.arrive(40.0, track())


def test_a_redriven_insertion_without_an_end_scan_still_remakes_the_extract():
    """Codex B2b impl review 1 P1: no end scan after a re-drive left the old extract (from 0.40 m, truck at 0.46 m)
    unchecked; the pallet's protrusion is bounded by the last measured remaining depth (before the re-drive)."""
    core, ms, state, log, box, pose = redrive_wired()
    _redriven_then(core, box, pose, None)
    assert state["insert_depth"][-1]["reason"] == "no_end_scan" and ms.phase == "lift"
    first = state["insert_depth"][0]["remaining_m"]
    core.transition("extract", 45.0)
    assert core.paths["extract"].poses[0][:2] == pytest.approx([0.46, 0.0], abs=1e-9)
    assert state["insert_depth_extract"]["nose_extra_m"] == pytest.approx(first + 0.005, abs=1e-9)


def test_the_install_tick_commands_zero_wheels():
    """Codex B2b impl review 1 P2: the arrival's 0 passes the braking slew -- a gentle deceleration still sends some
    speed; the install tick is a step stop as an endpoint stop is."""
    core, ms, state, log, box, pose = redrive_wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    pose["rear"] = (0.40, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    assert core.endpoint_stop_t == 30.0


def test_a_failing_record_line_after_a_redrive_keeps_the_redrive():
    """Codex B2b impl review 2 P1: the INSERT_DEPTH line failing after the second re-drive was installed dropped the
    re-drive state and lifted with the old extract unchecked. A record failure changes no decision."""
    core, ms, state, log, box, pose = redrive_wired()
    box["scan"] = scan_row(19.95, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 7)
    core.arrive(20.0, track())
    echo = core.hooks.echo

    def broken(line):
        if line.startswith("INSERT_DEPTH"):
            raise OSError("log closed")
        return echo(line)

    core.hooks.echo = broken
    pose["rear"] = (0.40, 0.0, 0.0)
    box["scan"], box["odom_now"] = scan_row(29.97, (0.33, 0.0, 0.0), (0.40, 0.0, 0.0), 107), (0.40, 0.0, 0.0)
    core.arrive(30.0, track())
    assert ms.phase == "insert" and state["insert_depth"][-1]["verdict"] == "redrive"
    pose["rear"] = (0.46, 0.0, 0.0)
    box["scan"], box["odom_now"] = None, (0.46, 0.0, 0.0)
    core.arrive(40.0, track())
    assert ms.phase == "lift"
    core.transition("extract", 45.0)
    assert core.paths["extract"].poses[0][:2] == pytest.approx([0.46, 0.0], abs=1e-9)
