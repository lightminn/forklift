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
