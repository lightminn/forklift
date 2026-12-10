"""Insert-depth check, stage B core (docs/plans/2026-12-10-insert-depth-lidar-check.md 3, stage B).

The scan taken standing still before an insertion (``P0``) is matched to the scan after the stop
(``scan_match.match_scans``, the odometry's travel as the guess) and the matched travel along the pallet entry axis
replaces the odometry's in the depth reached. Pure functions; the mission core holds the decision and the loops
supply the scans (later stages):

- ``axis_information``: the entry-axis information with lateral motion and yaw freed (the entry-axis column of the
  matcher's Jacobian projected off the span of the other two by SVD, so one wall square to the axis -- which fixes the
  axis but not lateral motion -- still counts; a forward component alone read 100 on a diagonal wall whose axis
  information was 0);
- ``measure_insertion``: the match, its own acceptance except that a ``degenerate`` refusal alone is re-judged on the
  entry axis (the conveyor insertions of stage A: right along the axis, refused by the smallest eigenvalue);
- ``confirm_shortfall``: before a re-drive, each line face of the end scan is left out in turn and the match redone;
  the shortfall stands only if every one stays measured on the axis and agrees (a face that moved with the truck
  otherwise gives a false shortfall at full inliers);
- ``remaining_depth``, ``is_candidate``, ``decide``: the arithmetic, the candidate rule and the verdicts.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from forklift_core.localization.scan_match import _information_rows, _normals, match_scans

# The entry-axis information bar: half the smallest value of stage A's recorded insertions (391 under the bench
# noise, rack and conveyor; plan 3 stage A rerun 2026-12-10); a corridor along the axis has none.
AXIS_MIN = 200.0
TRIGGER_M = 0.02  # a re-drive above this remaining depth (provisional: six recorded insertions, all within 0.005 m)
MATCH_UNCERTAINTY_M = 0.005  # stage A: the matched travel within 0.005 m of the truth in every recorded insertion
MAX_REDRIVES = 2
AGREE_M = 0.01  # a leave-one-face-out match agrees with the full one within this


def axis_information(reference, live, pose, axis=(1.0, 0.0), inlier_m: float = 0.05) -> float:
    jac, _, _, _, _ = _information_rows(reference, _normals(reference), live, pose, inlier_m)
    if len(jac) < 3:
        return 0.0
    u = np.asarray(axis, float)
    v = np.array([-u[1], u[0]])
    col_a = jac[:, :2] @ u
    others = np.column_stack((jac[:, :2] @ v, jac[:, 2]))
    left, sing, _ = np.linalg.svd(others, full_matrices=False)
    left = left[:, sing > 1e-6 * max(float(sing.max()), 1e-12)]
    a = col_a - left @ (left.T @ col_a)
    return float(a @ a)


@dataclass(frozen=True)
class InsertMeasure:
    verdict: str  # "measured" | "unmeasured"
    reason: str
    matched_m: float | None  # the matched travel along the entry axis
    axis_information: float
    pose: tuple | None  # the end scan in P0's laser frame


def _solve(p0, end, guess, axis, inlier_m, axis_min):
    m = match_scans(p0, end, initial=guess, inlier_m=inlier_m)
    if not m.accepted and m.reason != "degenerate":
        return None, m.reason, 0.0
    info = axis_information(p0, end, m.pose, axis, inlier_m)
    if info < axis_min:
        return None, "axis_information", info
    return m.pose, "ok", info


def measure_insertion(p0, end, odom_travel_m: float, *, axis=(1.0, 0.0), inlier_m: float = 0.05,
                      axis_min: float = AXIS_MIN) -> InsertMeasure:
    u = np.asarray(axis, float)
    guess = (float(odom_travel_m * u[0]), float(odom_travel_m * u[1]), 0.0)
    pose, why, info = _solve(np.asarray(p0, float), np.asarray(end, float), guess, axis, inlier_m, axis_min)
    if pose is None:
        return InsertMeasure("unmeasured", why, None, info, None)
    return InsertMeasure("measured", "ok", float(pose[0] * u[0] + pose[1] * u[1]), info, tuple(pose))


def _faces(points):
    from forklift_core.localization.scan_faces import surfaces

    labels = surfaces(points)
    return [labels == k for k in np.unique(labels[labels >= 0])]


def confirm_shortfall(p0, end, measure: InsertMeasure, *, axis=(1.0, 0.0), inlier_m: float = 0.05,
                      axis_min: float = AXIS_MIN, agree_m: float = AGREE_M) -> bool:
    if measure.verdict != "measured":
        return False
    p0, end = np.asarray(p0, float), np.asarray(end, float)
    u = np.asarray(axis, float)
    for out in _faces(end):
        rest = end[~out]
        if len(rest) < 30:
            return False
        pose, _, _ = _solve(p0, rest, measure.pose, axis, inlier_m, axis_min)
        if pose is None or abs(float(pose[0] * u[0] + pose[1] * u[1]) - measure.matched_m) > agree_m:
            return False
    return True


def remaining_depth(target_m: float, depth_at_p0_m: float, matched_m: float) -> float:
    """Target less the depth reached: the depth at P0 (signed; the tips before the face are negative) plus the matched
    travel since P0."""
    return float(target_m - (depth_at_p0_m + matched_m))


def is_candidate(end_reason: str) -> bool:
    """Only an insertion that ended at its path end; a stop by the carriage-edge clearance or any pocket, obstacle or
    forward-limit protection is not re-driven (plan review 1 P1)."""
    return end_reason == "path_end"


@dataclass(frozen=True)
class Decision:
    action: str  # "done" | "redrive"
    verdict: str | None  # "ok" | "short" | "unmeasured" when done
    segment_m: float


def decide(remaining_m: float | None, *, redrives: int, drivable_m: float, trigger_m: float = TRIGGER_M,
           uncertainty_m: float = MATCH_UNCERTAINTY_M, stopping_allowance_m: float = 0.0,
           max_redrives: int = MAX_REDRIVES) -> Decision:
    """``drivable_m``: what the forward limit (the real C protection's, the insertion rule and the carriage limit)
    still leaves. ``ok`` when the remaining depth's upper bound is within the trigger (after zero, one or two
    re-drives); ``short`` after the last re-drive or when no segment is drivable; ``unmeasured`` lifts as today."""
    if remaining_m is None:
        return Decision("done", "unmeasured", 0.0)
    if remaining_m + uncertainty_m <= trigger_m:
        return Decision("done", "ok", 0.0)
    if redrives >= max_redrives:
        return Decision("done", "short", 0.0)
    segment = min(remaining_m - stopping_allowance_m, drivable_m)
    if segment <= 0.0:
        return Decision("done", "short", 0.0)
    return Decision("redrive", None, float(segment))
