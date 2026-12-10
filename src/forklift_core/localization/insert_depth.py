"""Insert-depth check, stage B core (docs/plans/2026-12-10-insert-depth-lidar-check.md 3, stage B).

The scan taken standing still before an insertion (``P0``) is matched to the scan after the stop
(``scan_match.match_scans``, the odometry's travel as the guess) and the matched travel along the pallet entry axis
replaces the odometry's in the depth reached. Pure functions; the mission core holds the decision and the loops
supply the scans (later stages):

- ``axis_information``: the entry-axis information with lateral motion and yaw freed (the entry-axis column of the
  matcher's Jacobian projected off the span of the other two by SVD, so one wall square to the axis -- which fixes the
  axis but not lateral motion -- still counts; a forward component alone read 100 on a diagonal wall whose axis
  information was 0);
- ``match_insertion``: the match, its own acceptance except that a ``degenerate`` refusal alone is re-judged on the
  entry axis (the conveyor insertions of stage A: right along the axis, refused by the smallest eigenvalue), from
  three guesses that must agree;
- ``measure_insertion``: that, with each line face of either scan left out in turn and the match redone -- the value
  stands only if every one stays measured on the axis and agrees (a face that moved with the truck otherwise gives a
  false shortfall or a false ``ok`` at full inliers);
- ``remaining_depth``, ``is_candidate``, ``decide``: the arithmetic, the candidate rule and the verdicts.
"""

from __future__ import annotations

from dataclasses import dataclass

import time

import numpy as np

from forklift_core.localization.scan_faces import surfaces
from forklift_core.localization.scan_match import _information_rows, _nearest, _normals, match_scans, transform_points

# The entry-axis information bar: half the smallest value of stage A's recorded insertions (391 under the bench
# noise, rack and conveyor; plan 3 stage A rerun 2026-12-10); a corridor along the axis has none.
AXIS_MIN = 200.0
TRIGGER_M = 0.02  # a re-drive above this remaining depth (provisional: six recorded insertions, all within 0.005 m)
MATCH_UNCERTAINTY_M = 0.005  # stage A: the matched travel within 0.005 m of the truth in every recorded insertion
MAX_REDRIVES = 2
AGREE_M = 0.01  # a leave-one-face-out match agrees with the full one within this
TIME_LIMIT_S = 15.0  # one check's CPU: 0.5-2.9 s on ws1 (job 27115), the Jetson perhaps 3-4x; over it, unmeasured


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
    matched_m: float | None  # the matched travel along the entry axis: the lowest of the full match and the leave-outs
    axis_information: float
    pose: tuple | None  # the end scan in P0's laser frame
    highest_m: float | None = None  # the highest of the same matches (``decide`` judges both ends)


def _solve(p0, end, guess, axis, inlier_m, axis_min):
    m = match_scans(p0, end, initial=guess, inlier_m=inlier_m)
    if not m.accepted and m.reason != "degenerate":
        return None, m.reason, 0.0
    info = axis_information(p0, end, m.pose, axis, inlier_m)
    if info < axis_min:
        return None, "axis_information", info
    return m.pose, "ok", info


GUESS_OFFSETS_M = (0.0, -0.1, 0.1)  # stage A: a guess up to 0.12 m off came back to the truth in every insertion


def _along(pose, u):
    return float(pose[0] * u[0] + pose[1] * u[1])


def match_insertion(p0, end, odom_travel_m: float, *, axis=(1.0, 0.0), inlier_m: float = 0.05,
                    axis_min: float = AXIS_MIN, agree_m: float = AGREE_M,
                    guess_offsets_m=GUESS_OFFSETS_M) -> InsertMeasure:
    """The match from the odometry's travel and from it offset along the axis (Codex B1 review P2: with repeated
    parallel faces a single guess converges on its own wrong correspondence): at least two must converge and all that
    converge agree on the axis within ``agree_m``; the first converged (the odometry's when it converges) is reported."""
    p0, end = np.asarray(p0, float), np.asarray(end, float)
    u = np.asarray(axis, float)
    found, why, best_info = [], None, 0.0
    for off in guess_offsets_m:
        t = odom_travel_m + off
        pose, reason, info = _solve(p0, end, (float(t * u[0]), float(t * u[1]), 0.0), axis, inlier_m, axis_min)
        best_info = max(best_info, info)
        if pose is None:
            why = why or reason
            continue
        found.append((pose, info))
    if len(found) < 2:
        return InsertMeasure("unmeasured", why or "one_guess", None, best_info, None)
    along = [_along(p, u) for p, _ in found]
    if max(along) - min(along) > agree_m:
        return InsertMeasure("unmeasured", "guesses_disagree", None, best_info, None)
    pose, info = found[0]
    return InsertMeasure("measured", "ok", along[0], info, tuple(pose))


# A thing that moves with the truck is at most this across (the assumption the spin guard wrote down); the parts
# left out are sized to it. Whole faces failed both ways: stage A's recorded insertions each had one face ahead
# 10.6-13.3 m long (hall wall, rack front, conveyor) carrying nearly all the entry-axis information -- left out, all
# 24 measurements were refused though each was within 0.004 m of the truth -- while a short thing in line with a long
# wall merged into its face and was never left out (Codex B1 review 2).
OBJECT_M = 3.0


def _short(points, mask):
    q = points[mask]
    return float(np.hypot(*(q.max(0) - q.min(0)))) <= OBJECT_M


def _faces(points):
    """The units left out: each merged surface and each line piece before merging, up to ``OBJECT_M`` long (Codex B1
    review 2 P2: a short thing in line with a long wall merged into the wall's surface; as a piece it goes out alone).
    Not covered, a written limit: a short thing shifted under the face split (6 cm) in line with a wall and touching it
    is in no piece of its own. Discs sized to ``OBJECT_M`` covered it but measured only 10 of 18 recorded insertions
    under the bench noise at 2-6 s of CPU each (ws1 job 27103)."""
    units = []
    for labels in (surfaces(points), surfaces(points, pieces=True)):
        for k in np.unique(labels[labels >= 0]):
            mask = labels == k
            if _short(points, mask) and not any(np.array_equal(mask, o) for o in units):
                units.append(mask)
    # Codex B1 review 3 P2: two faces of one object moving together each kept the other's false axis when left out
    # alone. From each unit, the nearest others are added while the group still fits in ``OBJECT_M``; each group
    # goes out as well.
    out = list(units)
    centres = [points[u].mean(0) for u in units]
    for i, seed in enumerate(units):
        group = seed.copy()
        for j in sorted(range(len(units)), key=lambda j: float(np.hypot(*(centres[j] - centres[i])))):
            if j != i and _short(points, group | units[j]):
                group |= units[j]
        if not any(np.array_equal(group, o) for o in out):
            out.append(group)
    return out


def measure_insertion(p0, end, odom_travel_m: float, *, axis=(1.0, 0.0), inlier_m: float = 0.05,
                      axis_min: float = AXIS_MIN, agree_m: float = AGREE_M,
                      time_limit_s: float = TIME_LIMIT_S) -> InsertMeasure:
    """``match_insertion``, then each line face of the end scan and of P0 left out in turn and the match redone: the
    value stands only if every one stays measured on the axis and agrees (Codex B1 review P2: a face that moved with
    the truck gives a false shortfall -- or, moved towards it, a false ``ok`` -- at full inliers; a P0 face seen only
    as unlabelled pieces at the end must go out too). Faces and pieces up to ``OBJECT_M`` go out (``_faces``); longer
    ones are structure. A scan with no line face cannot be checked: unmeasured. Applied to every measurement, so an ``ok`` is
    as checked as a re-drive."""
    start = time.monotonic()
    m = match_insertion(p0, end, odom_travel_m, axis=axis, inlier_m=inlier_m, axis_min=axis_min, agree_m=agree_m)
    if m.verdict != "measured":
        return m
    # over the time limit the check is unmeasured -- warned by the caller, the insertion lifts as today (lead
    # 2026-12-10); checked before each leave-out, so one solve past the limit at most
    late = InsertMeasure("unmeasured", "time_limit", None, m.axis_information, None)
    p0, end = np.asarray(p0, float), np.asarray(end, float)
    u = np.asarray(axis, float)
    if not (surfaces(end) >= 0).any() or not (surfaces(p0) >= 0).any():
        return InsertMeasure("unmeasured", "no_faces", None, m.axis_information, None)
    end_faces, p0_faces = _faces(end), _faces(p0)
    # a P0 face goes out with the end points that match it at the full pose (else they have nothing left to match
    # and the inlier fraction alone refuses); an end face goes out alone (inliers are counted over the end points)
    owner = _nearest(p0, transform_points(end, m.pose))[0]
    trials = [(p0, end[~out]) for out in end_faces] + [(p0[~out], end[~out[owner]]) for out in p0_faces]
    lowest = highest = m.matched_m
    for ref, live in trials:
        if time.monotonic() - start >= time_limit_s:
            return late
        if len(ref) < 30 or len(live) < 30:
            return InsertMeasure("unmeasured", "one_face", None, m.axis_information, None)
        # half the bar: a leave-out corroborates the full match within agree_m, it is not a measurement of its own
        # (as the spin guard's leave-outs); a part that carried the axis alone still falls far below it
        pose, _, _ = _solve(ref, live, m.pose, axis, inlier_m, axis_min / 2)
        if pose is None or abs(_along(pose, u) - m.matched_m) > agree_m:
            return InsertMeasure("unmeasured", "one_face", None, m.axis_information, None)
        lowest, highest = min(lowest, _along(pose, u)), max(highest, _along(pose, u))
    # the depth reached is the lowest of the matches (Codex B1 review 2 P2: a moved face left out read 9 mm less,
    # inside the agreement bound, and the full match's value turned a 22 mm shortfall into ok); at worst a re-drive of
    # up to ``agree_m`` more, under the same caps
    return InsertMeasure("measured", "ok", lowest, m.axis_information, m.pose, highest)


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
           max_redrives: int = MAX_REDRIVES, remaining_least_m: float | None = None) -> Decision:
    """``drivable_m``: what the forward limit (the real C protection's, the insertion rule and the carriage limit)
    still leaves. ``ok`` when the remaining depth's upper bound is within the trigger (after zero, one or two
    re-drives) -- so a re-drive follows whenever that bound is over the trigger (remaining over 15 mm) and no
    insertion ends unconfirmed between 15 and 20 mm (Codex B1 review P2, the plan aligned); ``short`` after the last
    re-drive or when no segment is drivable; ``unmeasured`` lifts as today.

    ``remaining_m`` from the lowest match (``InsertMeasure.matched_m``), ``remaining_least_m`` from the highest
    (``highest_m``): when the two ends decide differently the check is unmeasured (Codex B1 review 3 P2: the lowest
    alone turned a 10 mm remainder, ok on the full match, into a 12 mm re-drive); a re-drive both agree on is the
    least remaining's."""
    if remaining_m is None:
        return Decision("done", "unmeasured", 0.0)
    if remaining_least_m is not None:
        far = decide(remaining_m, redrives=redrives, drivable_m=drivable_m, trigger_m=trigger_m,
                     uncertainty_m=uncertainty_m, stopping_allowance_m=stopping_allowance_m, max_redrives=max_redrives)
        near = decide(remaining_least_m, redrives=redrives, drivable_m=drivable_m, trigger_m=trigger_m,
                      uncertainty_m=uncertainty_m, stopping_allowance_m=stopping_allowance_m,
                      max_redrives=max_redrives)
        if (far.action, far.verdict) != (near.action, near.verdict):
            return Decision("done", "unmeasured", 0.0)
        return near
    if remaining_m + uncertainty_m <= trigger_m:
        return Decision("done", "ok", 0.0)
    if redrives >= max_redrives:
        return Decision("done", "short", 0.0)
    segment = min(remaining_m - stopping_allowance_m, drivable_m)
    if segment <= 0.0:
        return Decision("done", "short", 0.0)
    return Decision("redrive", None, float(segment))
