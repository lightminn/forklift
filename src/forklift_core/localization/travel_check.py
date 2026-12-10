"""The two-scan travel check against the encoders (docs/plans/2026-12-10-insert-depth-lidar-check.md 3b).

``check_travel`` matches a reference scan to a later one (``scan_match.match_scans``) from two guesses -- the
odometry's rear-axle step and zero travel along it -- and compares the matched travel with the odometry's along the
odometry's own direction only (a match may be loose sideways where the scene does not fix it). Verdicts:

- ``over``: the encoders counted more than the match by over ``threshold_m`` (a spin, an over-count);
- ``ok``: within it;
- ``held``: the pair cannot fix a direction (net travel under ``min_net_m``, forward and reverse mixed, turning faster
  than ``max_turn_rate`` during a scan);
- ``unmeasured``: no accepted match, the two guesses disagree, too little information along the travel, that
  or, for a shortfall, the match unmeasurable or different with any one surface left out.

``SpinGuard`` keeps the reference (held until ``ref_travel_m`` of raw travel), turns each sent scan's raw odometry
into the prior slam_toolbox searches around, and commits a candidate only when its scan is actually sent. The raw
odometry is never changed: the correction still comes from it (plan 3b, Codex review 4).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from forklift_core.localization.scan_match import _information_rows, _normals, match_scans


def _compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def _invert(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-(c * a[0] + s * a[1]), s * a[0] - c * a[1], -a[2])


def relative(a, b):
    """``b`` in ``a``'s frame."""
    return _compose(_invert(a), b)


@dataclass(frozen=True)
class TravelVerdict:
    verdict: str  # "ok" | "over" | "held" | "unmeasured"
    reason: str
    odom_m: float  # the odometry's rear-axle travel (along its own direction)
    matched_m: float | None  # the matched rear-axle travel along that direction
    over_m: float  # odom_m - matched_m (0 when not measured)
    axis_information: float | None


def surfaces(points: np.ndarray, *, gap_m: float = 0.2, split_m: float = 0.06, min_points: int = 6,
             min_length_m: float = 0.15, merge_rad: float = 0.087, merge_m: float = 0.05,
             smooth_beams: int = 5) -> np.ndarray:
    """Surface label per laser-frame point in beam order (-1: on no line). Runs split at gaps over ``gap_m``, each
    split at its farthest point from the chord while that is over ``split_m``; pieces of ``min_points`` and
    ``min_length_m`` are lines, and lines on one infinite line (normals within ``merge_rad``, offsets within
    ``merge_m``) are one surface -- a door is one wherever it sits in bearing, and an occluded face's two pieces are
    one (Codex plan review 6 P1, impl review 1 P1); a room's front and back walls are two."""
    n = len(points)
    labels = np.full(n, -1, dtype=int)
    if n == 0:
        return labels
    # Plan 3b (2026-12-10): under the bench-measured A2 noise (2-3 cm at 4-5 m) a 3 cm split broke walls into pieces too
    # short to be lines and every leave-out ran out of surface points. The segmentation reads each beam's range as the
    # median of ``smooth_beams`` neighbours (bearing kept) and splits over 6 cm; the labels index the raw points.
    if smooth_beams > 1 and n >= smooth_beams:
        r = np.hypot(points[:, 0], points[:, 1])
        a = np.arctan2(points[:, 1], points[:, 0])
        h = smooth_beams // 2
        rs = np.median(np.lib.stride_tricks.sliding_window_view(np.pad(r, h, mode="edge"), smooth_beams), axis=1)
        points = np.column_stack((rs * np.cos(a), rs * np.sin(a)))
    jumps = np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > gap_m) + 1
    stack = [(a_, b_) for a_, b_ in zip(np.r_[0, jumps], np.r_[jumps, n])]
    lines = []
    while stack:
        i, j = stack.pop()
        if j - i < min_points:
            continue
        p0, p1 = points[i], points[j - 1]
        chord = p1 - p0
        length = float(np.hypot(*chord))
        seg = points[i:j]
        if length < 1e-9:
            continue
        d = np.abs((seg[:, 0] - p0[0]) * chord[1] - (seg[:, 1] - p0[1]) * chord[0]) / length
        k = int(np.argmax(d))
        if d[k] > split_m and 0 < k < j - i - 1:
            stack += [(i, i + k + 1), (i + k, j)]
            continue
        if length < min_length_m:
            continue
        c = seg.mean(0)
        _, vec = np.linalg.eigh((seg - c).T @ (seg - c))
        nrm = vec[:, 0]
        theta = math.atan2(nrm[1], nrm[0]) % math.pi  # the normal's line, sign folded
        nrm = np.array([math.cos(theta), math.sin(theta)])
        lines.append((i, j, theta, float(nrm @ c)))
    parent = list(range(len(lines)))

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    for a_ in range(len(lines)):
        for b_ in range(a_ + 1, len(lines)):
            dt = abs(lines[a_][2] - lines[b_][2])
            dt = min(dt, math.pi - dt)
            off = lines[b_][3] if abs(lines[a_][2] - lines[b_][2]) <= math.pi / 2 else -lines[b_][3]
            if dt < merge_rad and abs(lines[a_][3] - off) < merge_m:
                parent[find(a_)] = find(b_)
    for idx, (i, j, _, _) in enumerate(lines):
        labels[i:j] = find(idx)
    return labels


def leave_out_units(points: np.ndarray, labels: np.ndarray, *, gap_m: float = 0.2, object_m: float = 3.0) -> list:
    """Masks of the points left out one at a time (Codex impl review 2-3 P1): for each run of points without a gap
    over ``gap_m`` whose extent is at most ``object_m``, every point within ``object_m`` of its centroid -- an object
    at most ``object_m`` across lies inside that disc whatever gaps split it in the scan (a box at a corner, a crate
    of short faces, an open frame's faces 0.43 m apart); in a longer run (a room's walls joined at their corners),
    each surface and each two surfaces meeting in beam order. A surface also goes out whole wherever it appears (a
    door across a gap). The assumption, written down: a thing that moves with the truck is at most ``object_m``
    across."""
    n = len(points)
    units = [labels == k for k in np.unique(labels[labels >= 0])]
    jumps = np.flatnonzero(np.hypot(*np.diff(points, axis=0).T) > gap_m) + 1
    for i, j in zip(np.r_[0, jumps], np.r_[jumps, n]):
        run = points[i:j]
        if j - i < 2:
            continue
        if float(np.hypot(*(run.max(0) - run.min(0)))) <= object_m:
            units.append(np.hypot(*(points - run.mean(0)).T) <= object_m)
            continue
        lab = labels[i:j]
        idx = np.flatnonzero(lab >= 0) + i
        pairs = {(min(int(labels[x]), int(labels[y])), max(int(labels[x]), int(labels[y])))
                 for x, y in zip(idx[:-1], idx[1:]) if labels[x] != labels[y]}
        units += [(labels == p) | (labels == q) for p, q in sorted(pairs)]
    return units


def _axis_rows(reference, normals, live, pose, axis, inlier_m):
    """Per inlier: the squared travel-axis information left once the other translation and yaw are freed (the axis
    column projected off the span of the other two, by SVD so a rank-deficient remainder still works)."""
    jac, _, inl, _, _ = _information_rows(reference, normals, live, pose, inlier_m)
    if len(jac) < 3:
        return np.zeros(0), inl
    u = np.asarray(axis, float)
    v = np.array([-u[1], u[0]])
    col_a = jac[:, :2] @ u
    others = np.column_stack((jac[:, :2] @ v, jac[:, 2]))
    left, sing, _ = np.linalg.svd(others, full_matrices=False)
    left = left[:, sing > 1e-6 * max(float(sing.max()), 1e-12)]
    a = col_a - left @ (left.T @ col_a)
    return a * a, inl


def check_travel(reference, live, odom_step, *, mount, threshold_m: float = 0.05, min_net_m: float = 0.1,
                 max_turn_rate: float = 0.2, mixed: bool = False, turn_rate: float = 0.0, agree_m: float = 0.02,
                 axis_min: float = 50.0, leave_out_min: float = 25.0, inlier_m: float = 0.05,
                 max_points: int = 400, budget_s: float | None = None) -> TravelVerdict:
    """``reference`` / ``live``: laser-frame points in beam order; ``odom_step``: the odometry's rear-axle step
    (x, y, yaw) in the reference rear-axle frame; ``mount``: the laser in the rear-axle frame. Each scan is thinned
    to at most ``max_points`` by beam stride (a match's cost grows faster than its points: 1600 took 1.1 s on one
    core, 400 took 0.03 s). With ``budget_s``, a check past it stops before its next match: ``unmeasured`` /
    ``budget`` (Codex impl review 2 P2: the scan it precedes has a 1 s reply limit)."""
    start = time.monotonic()
    dx, dy = float(odom_step[0]), float(odom_step[1])
    travel = math.hypot(dx, dy)
    if travel < min_net_m or mixed or abs(turn_rate) > max_turn_rate:
        why = "mixed_direction" if mixed else ("turning" if abs(turn_rate) > max_turn_rate else "short")
        return TravelVerdict("held", why, travel, None, 0.0, None)
    u = (dx / travel, dy / travel)
    reference, live = np.asarray(reference, float), np.asarray(live, float)
    reference = reference[::max(1, math.ceil(len(reference) / max_points))]
    stride = max(1, math.ceil(len(live) / max_points))
    live = live[::stride]  # the information bars stay in whole-scan units: a thinned scan's sum times its stride
    late = lambda: budget_s is not None and time.monotonic() - start >= budget_s  # noqa: E731
    inv = _invert(mount)
    to_laser = lambda rear: _compose(_compose(inv, rear), mount)  # noqa: E731
    to_rear = lambda laser: _compose(_compose(mount, laser), inv)  # noqa: E731
    lat = (dx - travel * u[0], dy - travel * u[1])
    guesses = (to_laser(tuple(odom_step)), to_laser((lat[0], lat[1], float(odom_step[2]))))
    axis_l = (math.cos(-mount[2]) * u[0] - math.sin(-mount[2]) * u[1],
              math.sin(-mount[2]) * u[0] + math.cos(-mount[2]) * u[1])
    if len(reference) < 30 or len(live) < 30:
        return TravelVerdict("unmeasured", "too_few_points", travel, None, 0.0, None)
    normals = _normals(reference)

    def solve(ref, ref_normals, pts, guess, bar=axis_min):
        m = match_scans(ref, pts, initial=guess, inlier_m=inlier_m)
        if not m.accepted and m.reason != "degenerate":
            return None, m.reason, None, None
        rows, _ = _axis_rows(ref, ref_normals, pts, m.pose, axis_l, inlier_m)
        info = float(rows.sum()) * stride
        if not m.accepted and info < bar:
            return None, "degenerate", info, None
        rear = to_rear(m.pose)
        return float(rear[0] * u[0] + rear[1] * u[1]), m.reason, info, m.pose

    first, why0, info0, pose0 = solve(reference, normals, live, guesses[0])
    if first is not None and info0 >= axis_min and travel - first <= threshold_m:
        return TravelVerdict("ok", "ok", travel, first, travel - first, info0)  # nothing to change: one match
    found = [(first, info0, pose0)] if first is not None else []
    if late():
        return TravelVerdict("unmeasured", "budget", travel, None, 0.0, None)
    second, why1, info1, pose1 = solve(reference, normals, live, guesses[1])
    if second is not None:
        found.append((second, info1, pose1))
    if not found:
        return TravelVerdict("unmeasured", why0 or why1 or "refused", travel, None, 0.0, None)
    if len(found) == 2 and abs(found[0][0] - found[1][0]) > agree_m:
        return TravelVerdict("unmeasured", "guesses_disagree", travel, None, 0.0, None)
    along, info, pose = found[0]
    if info < axis_min:
        return TravelVerdict("unmeasured", "axis_information", travel, along, 0.0, info)
    over = travel - along
    if over <= threshold_m:
        return TravelVerdict("ok", "ok", travel, along, over, info)
    # a correction is only made if no single structure carries it: with each object, surface or corner pair
    # (leave_out_units) left out the match must still be measurable (half the travel-axis bar: corroboration within agree_m, not a
    # measurement of its own) and agree; started from the accepted match (from the odometry guess a match without it
    # may not capture a 0.4 m error). Only surface points corroborate: points on no surface (an object of short faces)
    # would otherwise stay in every leave-out (Codex impl review 2 P1)
    labels = surfaces(live)
    for out in leave_out_units(live, labels):
        if late():
            return TravelVerdict("unmeasured", "budget", travel, along, 0.0, info)
        rest = live[(labels >= 0) & ~out]
        again = solve(reference, normals, rest, pose, leave_out_min)[0] if len(rest) >= 30 else None
        if again is None:
            return TravelVerdict("unmeasured", "one_structure", travel, along, 0.0, info)
        if abs(again - along) > agree_m:
            return TravelVerdict("unmeasured", "structure_dependent", travel, along, 0.0, info)
    if late():  # the last match may have ended past the budget (Codex impl review 3 P2)
        return TravelVerdict("unmeasured", "budget", travel, along, 0.0, info)
    return TravelVerdict("over", "ok", travel, along, over, info)


class SpinGuard:
    """The prior for each scan the bridge publishes (``on_scan``): raw + the offset, raw until ``ready``. Each scan
    SLAM processes is checked against the previous one it processed (or the first scan going back, after a reversal
    inside the pair) before it goes out, and the offset takes that pair's over-count -- so the prior's change between
    two processed scans is exactly what the match found wrong with that pair, and slam_toolbox, which starts from its
    last corrected pose plus the prior's change, never sees an error it already absorbed counted again (Codex impl
    review 1 P1). Synchronous: the check precedes the scan it judges. The raw odometry is never changed."""

    def __init__(self, *, mount, reverse_m: float = 0.01, max_turn_rate: float = 0.2, budget_s: float = 0.5,
                 **check_kw) -> None:
        self.mount = tuple(float(v) for v in mount)
        self.reverse_m, self.max_turn_rate = float(reverse_m), float(max_turn_rate)
        self.check_kw = {"budget_s": float(budget_s), **check_kw}
        self._active = False
        self._ref = None  # (scan_id, points, raw): the last processed scan, or the first going back after it
        self._path: list = []  # raw poses since the last processed scan
        self._turn = 0.0  # the largest turn rate between scans since the last processed scan
        self._last = None  # (raw, stamp) of the last scan
        self._offset = (0.0, 0.0)
        self.events: list = []

    def ready(self) -> None:
        """The SLAM instance is ready (its start scans went raw): offset 0, no reference."""
        self._active = True
        self._ref, self._path, self._turn, self._last, self._offset = None, [], 0.0, None, (0.0, 0.0)

    def stop(self) -> None:
        self._active = False

    def _with(self, raw):
        off = self._offset if self._active else (0.0, 0.0)
        return (raw[0] + off[0], raw[1] + off[1], raw[2])

    def on_scan(self, scan_id, points, raw_pose, stamp_s: float, *, processed: bool) -> tuple:
        """The prior to publish for this scan (as slam_toolbox's odometry TF)."""
        raw = tuple(float(v) for v in raw_pose)
        if not self._active:
            return raw
        if self._last is not None and stamp_s > self._last[1]:
            rate = abs(math.remainder(raw[2] - self._last[0][2], math.tau)) / (stamp_s - self._last[1])
            self._turn = max(self._turn, rate)
        self._last = (raw, float(stamp_s))
        if self._ref is not None and self._reversed(raw):
            self._ref, self._path = (scan_id, points, raw), [raw]  # still inside the pair
        else:
            self._path.append(raw)
        if not processed:
            return self._with(raw)
        if self._ref is not None:
            step = relative(self._ref[2], raw)
            t0 = time.monotonic()
            try:
                v = check_travel(self._ref[1], points, step, mount=self.mount, turn_rate=self._turn,
                                 max_turn_rate=self.max_turn_rate, **self.check_kw)
            except Exception as exc:  # noqa: BLE001 -- a failed check is a warning, never a stop
                v = TravelVerdict("unmeasured", f"error: {exc!r}"[:200], math.hypot(step[0], step[1]), None, 0.0, None)
            if v.verdict == "over":
                yaw = self._ref[2][2]
                ux, uy = step[0] / v.odom_m, step[1] / v.odom_m
                wx, wy = math.cos(yaw) * ux - math.sin(yaw) * uy, math.sin(yaw) * ux + math.cos(yaw) * uy
                self._offset = (self._offset[0] - v.over_m * wx, self._offset[1] - v.over_m * wy)
            self.events.append({"scan_id": scan_id, "ref_id": self._ref[0], "stamp_s": float(stamp_s),
                                "verdict": v.verdict, "reason": v.reason, "odom_m": v.odom_m,
                                "matched_m": v.matched_m, "over_m": v.over_m, "offset_m": self._offset,
                                "check_s": time.monotonic() - t0})
        self._ref, self._path, self._turn = (scan_id, points, raw), [raw], 0.0
        return self._with(raw)

    def _reversed(self, raw) -> bool:
        """The odometry went back against the reference's direction of travel (by more than ``reverse_m``)."""
        ref = self._ref[2]
        pts = self._path + [raw]
        end = relative(ref, pts[-2]) if len(pts) >= 2 else (0.0, 0.0, 0.0)
        length = math.hypot(end[0], end[1])
        if length < self.reverse_m:
            return False
        u = (end[0] / length, end[1] / length)
        along = [relative(ref, q)[0] * u[0] + relative(ref, q)[1] * u[1] for q in pts]
        return along[-1] < max(along) - self.reverse_m

    def record(self) -> dict:
        return {"offset_m": self._offset, "events": list(self.events), "active": self._active}
