"""8.1 follow-up 2 (docs/plans/2026-12-08-motion-hold-diagnostics.md D1): the permission keeps the branch each answer
came from and the tracker, when asked, its own leg-end judgement -- records the real core reads, nothing else."""

import math

import numpy as np
from test_drive_permission import BODY, CONFIG, FOOT, path_end, snapshot

from forklift_core.control.drive_permission import DrivePermission
from forklift_core.control.path_tracking import RearAxlePathTracker


def test_the_permission_names_the_branch_it_answered_from():
    perm = DrivePermission(CONFIG)
    perm.update(snapshot(), np.array([[0.0, 0.0, 0.0], [0.01, 0.0, 0.0]]), FOOT, BODY, current_pose=(0, 0, 0))
    path_end(perm, 0.05, 0.0)
    assert perm.last_answer["branch"] == "clear_end" and perm.last_answer["reached_end"] is True
    assert math.isclose(perm.last_answer["path_left"], 0.01)
    path_end(perm, 0.05, 0.008, cap=0.6)
    assert perm.last_answer["branch"] == "slack_end" and math.isclose(perm.last_answer["left_m"], 0.01)
    assert perm.allowed_speed(9.0, {"low": 0.0}, current_pose=(0, 0, 0), curvature_inv_m=0.0, direction=1,
                              footprint=FOOT, own_footprint=BODY, speed_cap_mps=0.6)[1].startswith("sensor_silent")
    assert perm.last_answer["branch"] == "sensor_silent" and perm.last_answer.get("arc_verified_m") is None


def test_the_tracker_keeps_its_leg_end_judgement_when_asked():
    x = np.linspace(0.0, 1.0, 21)
    poses = np.column_stack((np.concatenate((x, x[::-1][1:])), np.zeros(41), np.zeros(41)))
    directions = np.array([1] * 21 + [-1] * 20)
    tracker = RearAxlePathTracker(poses, directions, np.zeros(41))
    tracker.update([0.0, 0.0, 0.0], 0.0, 0.02)
    assert getattr(tracker, "last_endpoint", None) is None  # not asked: nothing kept
    tracker.keep_endpoint = True
    tracker.update([0.99, 0.0, 0.0], 0.0, 0.02)
    end = tracker.last_endpoint
    assert end["leg"] == 0 and end["remaining_m"] >= 0.0 and end["window_m"] > 0.0
    assert isinstance(end["at_endpoint"], bool) and "position_error_m" in end


def test_the_real_layers_early_returns_name_themselves():
    """Codex plan r1 P2-1: an early return of the real layer has no arc -- its own name replaces the last answer."""
    from types import SimpleNamespace

    from forklift_core.live.real_layer import RealLayer

    kw = dict(current_pose=(0.0, 0.0, 0.0), curvature_inv_m=0.0, direction=1, loaded=False, cap_mps=0.1)
    fake = SimpleNamespace(installing=lambda ignore: True, permission=SimpleNamespace(last_answer={"branch": "path"}))
    assert RealLayer.limit(fake, 1.0, **kw) == (0.0, "snapshot_installing")
    assert fake.permission.last_answer == {"branch": "snapshot_installing", "value": 0.0}
    fake = SimpleNamespace(installing=lambda ignore: False, timing_bypassed=False, scan_max_age_s=0.2,
                           _installed={"newest_scan_s": 0.0}, permission=SimpleNamespace(last_answer=None))
    assert RealLayer.limit(fake, 1.0, **kw) == (0.0, "scan_stale")
    assert fake.permission.last_answer["branch"] == "scan_stale"
