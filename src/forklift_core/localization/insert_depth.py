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

import dataclasses
from dataclasses import dataclass

import math
import time

import numpy as np

from forklift_core.localization.scan_faces import surfaces
from forklift_core.localization.scan_match import _information_rows, _normals, _query, match_scans, transform_points

# The entry-axis information bar: half the smallest value of stage A's recorded insertions (391 under the bench
# noise, rack and conveyor; plan 3 stage A rerun 2026-12-10); a corridor along the axis has none.
AXIS_MIN = 200.0
TRIGGER_M = 0.02  # a re-drive above this remaining depth (provisional: six recorded insertions, all within 0.005 m)
MATCH_UNCERTAINTY_M = 0.005  # stage A: the matched travel within 0.005 m of the truth in every recorded insertion
MAX_REDRIVES = 2
AGREE_M = 0.01  # a leave-one-face-out match agrees with the full one within this
TIME_LIMIT_S = 15.0  # one check's CPU: 0.14-0.18 s on the laptop with the shared k-d tree (8-10 s before)


def axis_information(reference, live, pose, axis=(1.0, 0.0), inlier_m: float = 0.05, *, normals=None,
                     nearest=None) -> float:
    normals = _normals(reference) if normals is None else normals
    jac, _, _, _, _ = _information_rows(reference, normals, live, pose, inlier_m, nearest=nearest)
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
    trial_poses: tuple = ()  # every match's pose, the full one first (stage B2a: each turned into rear-axle travel)


# A match the matcher calls not_converged is taken as settled when a second run from its end pose ends within these of
# it (the matcher's own settled-cycle bounds, doubled to a full gap): stage B2a's noisy Isaac scans left the pairings
# flipping in cycles longer than two with the pose still -- two runs 0.0-0.07 mm apart -- and refused 4 of 6 noise
# draws of a recorded insertion that every converged leave-out measured within 1 mm.
SETTLE_M = 2e-3
SETTLE_RAD = 2e-4
MIN_INLIER_FRACTION = 0.6  # match_scans' own acceptance bounds, applied to a settled match
MAX_MEDIAN_RESIDUAL_M = 0.03


SEARCH_REACH_M = 0.3  # the compiled search's square: match_scans' max_correspondence_m


def _compiled():
    """The compiled search (the Jetson has numba and no scipy), or None without a working numba."""
    try:
        from forklift_core.localization import near_numba  # noqa: PLC0415
    except Exception:  # noqa: BLE001 -- numba missing or not loadable here
        return None
    return near_numba if near_numba.compiled() else None


def search_name() -> str:
    """The neighbour search a check here runs: ``tree`` (scipy), ``numba`` or ``brute`` -- 8-12 s a check on the
    Jetson with ``brute`` (2026-12-22), for the records and the environment check."""
    try:
        from scipy.spatial import cKDTree  # noqa: F401, PLC0415
    except ImportError:
        return "brute" if _compiled() is None else "numba"
    return "tree"


def _reference(points):
    """A reference scan with its normals and a nearest-neighbour query, built once for the many matches against it
    (insert depth cost, lead 2026-12-11: the brute-force search and the normals recomputed in each of 48 matches took
    8.8 of 9.0 s). Each reference -- a P0 leave-out too -- has its own normals (Codex B2c review P2: the full scan's
    kept a left-out face's pull on its neighbours): its k = 6 nearest by a k-d tree, the brute force's covariance and
    eigenvector. Without scipy (Codex B2c review P2: not a declared dependency; the Jetson has none) the compiled search,
    which finds the same neighbours; without numba either, the brute force."""
    points = np.asarray(points, float).reshape(-1, 2)
    try:
        from scipy.spatial import cKDTree  # noqa: PLC0415 -- the real truck's low layer has it as well
    except ImportError:
        near = _compiled()
        if near is None or not len(points):
            return points, _normals(points), None
        query, neighbours = near.nearest(points, SEARCH_REACH_M, far=True), near.neighbours
    else:
        query = cKDTree(points).query

        def neighbours(pts, k):
            return query(pts, k=k)
    if len(points) >= 7:
        dist, ids = neighbours(points, 7)
        ids = ids[:, :6]
        # a tie between the sixth and seventh neighbours (the A2M12 driver quantises ranges to 0.25 mm): that row's
        # six as the full sort picks them, so its normal is the brute force's (Codex B2c review 2-3 P2)
        for row in np.flatnonzero(dist[:, 5] == dist[:, 6]):
            ids[row] = np.argsort(((points[row] - points) ** 2).sum(-1))[:6]
        q = points[ids]
        q = q - q.mean(1, keepdims=True)
        normals = np.linalg.eigh(np.einsum("nki,nkj->nij", q, q))[1][:, :, 0]
    else:
        normals = _normals(points)
    return points, normals, query


def _match(ref, end, guess, inlier_m):
    p0, normals, nearest = ref
    m = match_scans(p0, end, initial=guess, inlier_m=inlier_m, normals=normals, nearest=nearest)
    if m.reason != "not_converged":
        return m
    again = match_scans(p0, end, initial=m.pose, inlier_m=inlier_m, normals=normals, nearest=nearest)
    if again.reason != "not_converged":
        return again
    gap_m = math.hypot(again.pose[0] - m.pose[0], again.pose[1] - m.pose[1])
    gap_rad = abs(math.atan2(math.sin(again.pose[2] - m.pose[2]), math.cos(again.pose[2] - m.pose[2])))
    if (gap_m > SETTLE_M or gap_rad > SETTLE_RAD or again.inlier_fraction < MIN_INLIER_FRACTION
            or again.median_residual_m > MAX_MEDIAN_RESIDUAL_M):
        return again
    return dataclasses.replace(again, accepted=True, reason="settled")


def _solve(ref, end, guess, axis, inlier_m, axis_min):
    m = _match(ref, end, guess, inlier_m)
    if not m.accepted and m.reason != "degenerate":
        return None, m.reason, 0.0
    info = axis_information(ref[0], end, m.pose, axis, inlier_m, normals=ref[1], nearest=ref[2])
    if info < axis_min:
        return None, "axis_information", info
    return m.pose, "ok", info


GUESS_OFFSETS_M = (0.0, -0.1, 0.1)  # stage A: a guess up to 0.12 m off came back to the truth in every insertion


def _along(pose, u):
    return float(pose[0] * u[0] + pose[1] * u[1])


def match_insertion(p0, end, odom_travel_m: float, *, axis=(1.0, 0.0), inlier_m: float = 0.05,
                    axis_min: float = AXIS_MIN, agree_m: float = AGREE_M,
                    guess_offsets_m=GUESS_OFFSETS_M, reference=None) -> InsertMeasure:
    """The match from the odometry's travel and from it offset along the axis (Codex B1 review P2: with repeated
    parallel faces a single guess converges on its own wrong correspondence): at least two must converge and all that
    converge agree on the axis within ``agree_m``; the first converged (the odometry's when it converges) is reported."""
    p0, end = np.asarray(p0, float), np.asarray(end, float)
    ref = _reference(p0) if reference is None else reference
    u = np.asarray(axis, float)
    found, why, best_info = [], None, 0.0
    for off in guess_offsets_m:
        t = odom_travel_m + off
        pose, reason, info = _solve(ref, end, (float(t * u[0]), float(t * u[1]), 0.0), axis, inlier_m, axis_min)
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
    full = _reference(p0)
    m = match_insertion(p0, end, odom_travel_m, axis=axis, inlier_m=inlier_m, axis_min=axis_min, agree_m=agree_m,
                        reference=full)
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
    owner = _query(full[0], full[2])(transform_points(end, m.pose))[0]
    trials = [(full, end[~out]) for out in end_faces] + [(p0[~out], end[~out[owner]]) for out in p0_faces]
    lowest = highest = m.matched_m
    poses = [tuple(m.pose)]
    for ref, live in trials:
        if time.monotonic() - start >= time_limit_s:
            return late
        points_ = ref if isinstance(ref, np.ndarray) else ref[0]
        if len(points_) < 30 or len(live) < 30:  # both sides, as before the shared reference (Codex B2c review 2)
            return InsertMeasure("unmeasured", "one_face", None, m.axis_information, None)
        if isinstance(ref, np.ndarray):  # a P0 leave-out: its own tree and normals
            ref = _reference(ref)
        # half the bar: a leave-out corroborates the full match within agree_m, it is not a measurement of its own
        # (as the spin guard's leave-outs); a part that carried the axis alone still falls far below it
        pose, _, _ = _solve(ref, live, m.pose, axis, inlier_m, axis_min / 2)
        if pose is None or abs(_along(pose, u) - m.matched_m) > agree_m:
            return InsertMeasure("unmeasured", "one_face", None, m.axis_information, None)
        lowest, highest = min(lowest, _along(pose, u)), max(highest, _along(pose, u))
        poses.append(tuple(pose))
    # the depth reached is the lowest of the matches (Codex B1 review 2 P2: a moved face left out read 9 mm less,
    # inside the agreement bound, and the full match's value turned a 22 mm shortfall into ok); at worst a re-drive of
    # up to ``agree_m`` more, under the same caps
    return InsertMeasure("measured", "ok", lowest, m.axis_information, m.pose, highest, tuple(poses))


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


TILT_MAX_RAD = math.radians(0.15)  # stage B2a: 0.15 deg at the 1.05 m sensor moves its origin 2.7 mm


def _compose(a, b):
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s_ * b[1], a[1] + s_ * b[0] + c * b[1], a[2] + b[2])


def _inverse(a):
    c, s_ = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s_ * a[1], s_ * a[0] - c * a[1], -a[2])


def _axial(a, b, heading):
    """The signed distance from ``a`` to ``b`` along ``heading``."""
    return (b[0] - a[0]) * math.cos(heading) + (b[1] - a[1]) * math.sin(heading)


def observe_insertion(p0_points, end_points, *, p0_odom, end_odom, arrival_odom, p0_map_rear, goal, mount,
                      p0_tilt, end_tilt, candidate: bool, truth=None, tilt_max_rad: float = TILT_MAX_RAD,
                      redrives: int | None = None, prior: dict | None = None) -> dict:
    """Stage B2a's observe-only verdict for one insertion. ``p0_odom`` / ``end_odom``: the odometry rear axle at each
    scan's acquisition, ``arrival_odom`` at the arrival tick (the end scan is the last one at or before it);
    ``p0_map_rear``: the rear axle at ``P0`` in the map; ``goal``: the planned insert goal (map); ``mount``: the laser
    in the rear axle's frame; tilts (roll, pitch). The remaining depth is the signed distance along the goal heading
    from ``P0`` to the goal less the matched rear-axle travel and the odometry's motion after the end scan (Codex B2
    design review P1-1). ``truth`` (simulation): the truth rear axle at both scans, recorded only.

    Stage B2b: ``redrives`` (None: observe only, ``would_redrive``) -- the re-drives so far; the verdict is then
    ``redrive`` with a segment of the least remaining less the match uncertainty. ``prior`` (from the second check on):
    the previous check's ``end_odom`` and matched ``laser_rel``; the guess is that transform composed with the
    odometry's laser motion between the two end scans, not the odometry from P0 (Codex B2b plan review 1-2 P2)."""
    out = {"candidate": bool(candidate)}
    if truth is not None and truth.get("p0_rear") is not None and truth.get("end_rear") is not None:
        out["truth_travel_m"] = _axial(truth["p0_rear"], truth["end_rear"], goal[2])
    tilt = max(abs(float(end_tilt[0]) - float(p0_tilt[0])), abs(float(end_tilt[1]) - float(p0_tilt[1])))
    out["tilt_change_rad"] = tilt
    if tilt > tilt_max_rad:
        return {**out, "verdict": "unmeasured", "reason": "tilt"}
    laser_p0 = _compose(p0_odom, mount)
    rel = _compose(_inverse(laser_p0), _compose(end_odom, mount))  # the odometry's laser motion in P0's laser frame
    if prior is not None:
        leg = _compose(_inverse(_compose(tuple(prior["end_odom"]), mount)), _compose(end_odom, mount))
        rel = _compose(tuple(prior["laser_rel"]), leg)
    yaw_l = float(p0_map_rear[2]) + float(mount[2])
    axis = (math.cos(goal[2] - yaw_l), math.sin(goal[2] - yaw_l))
    out["odom_travel_m"] = rel[0] * axis[0] + rel[1] * axis[1]
    started = time.process_time()
    m = measure_insertion(p0_points, end_points, out["odom_travel_m"], axis=axis)
    out.update(cpu_s=time.process_time() - started, axis_information=m.axis_information, reason=m.reason)
    if m.verdict != "measured":
        return {**out, "verdict": "unmeasured"}
    out["laser_rel"] = [float(v) for v in m.trial_poses[0]]
    rear_in_laser = _inverse(mount)
    travels = []
    for pose in m.trial_poses:  # each match turned into the rear axle's motion along the axis (Codex B2a review P2-3)
        moved = _compose(pose, rear_in_laser)
        travels.append((moved[0] - rear_in_laser[0]) * axis[0] + (moved[1] - rear_in_laser[1]) * axis[1])
    odom_heading = float(goal[2]) - (float(p0_map_rear[2]) - float(p0_odom[2]))  # the goal heading in odometry
    after = _axial(end_odom, arrival_odom, odom_heading)
    to_goal = _axial(p0_map_rear, goal, goal[2])
    remaining, least = to_goal - (min(travels) + after), to_goal - (max(travels) + after)
    out.update(rear_travel_m=travels[0], rear_travel_lowest_m=min(travels), rear_travel_highest_m=max(travels),
               after_end_scan_m=after, to_goal_m=to_goal, remaining_m=remaining, remaining_least_m=least)
    if not candidate:
        return {**out, "verdict": "not_candidate"}
    if redrives is None:
        d = decide(remaining, remaining_least_m=least, redrives=0, drivable_m=math.inf)
        verdict = "would_redrive" if d.action == "redrive" else d.verdict
    else:  # never more travel from P0 than to the goal under the highest match, 5 mm short of it
        d = decide(remaining, remaining_least_m=least, redrives=int(redrives), drivable_m=max(least, 0.0),
                   stopping_allowance_m=MATCH_UNCERTAINTY_M)
        verdict = "redrive" if d.action == "redrive" else d.verdict
    return {**out, "verdict": verdict, "segment_m": d.segment_m}
