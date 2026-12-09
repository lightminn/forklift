"""The two-scan travel check against the encoders (docs/plans/2026-12-10-insert-depth-lidar-check.md 3b).

``check_travel`` matches a reference scan to a later one (``scan_match.match_scans``) from two guesses -- the
odometry's rear-axle step and zero travel along it -- and compares the matched travel with the odometry's along the
odometry's own direction only (a match may be loose sideways where the scene does not fix it). Verdicts:

- ``over``: the encoders counted more than the match by over ``threshold_m`` (a spin, an over-count);
- ``ok``: within it;
- ``held``: the pair cannot fix a direction (net travel under ``min_net_m``, forward and reverse mixed, turning faster
  than ``max_turn_rate`` during a scan);
- ``unmeasured``: no accepted match, the two guesses disagree, too little information along the travel, that
  the match unmeasurable or different with any one bearing sector left out.

``SpinGuard`` keeps the reference (held until ``ref_travel_m`` of raw travel), turns each sent scan's raw odometry
into the prior slam_toolbox searches around, and commits a candidate only when its scan is actually sent. The raw
odometry is never changed: the correction still comes from it (plan 3b, Codex review 4).
"""

from __future__ import annotations

import math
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


def sectors(points: np.ndarray, axis) -> np.ndarray:
    """Bearing sector per laser-frame point about the travel axis: 0 ahead, 1 left, 2 behind, 3 right (90 degrees
    each, centred on the axis). One object -- a door, a box, a face cut by an occlusion -- sits in one; a room's front
    and back walls in two (gaps between returns did not separate structures: a closed room is one contour)."""
    if len(points) == 0:
        return np.zeros(0, dtype=int)
    rel = np.arctan2(points[:, 1], points[:, 0]) - math.atan2(axis[1], axis[0])
    rel = (rel + math.pi / 4) % (2 * math.pi)
    return (rel // (math.pi / 2)).astype(int) % 4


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
                 axis_min: float = 50.0, leave_out_min: float = 25.0,
                 inlier_m: float = 0.05) -> TravelVerdict:
    """``reference`` / ``live``: laser-frame points in beam order; ``odom_step``: the odometry's rear-axle step
    (x, y, yaw) in the reference rear-axle frame; ``mount``: the laser in the rear-axle frame."""
    dx, dy = float(odom_step[0]), float(odom_step[1])
    travel = math.hypot(dx, dy)
    if travel < min_net_m or mixed or abs(turn_rate) > max_turn_rate:
        why = "mixed_direction" if mixed else ("turning" if abs(turn_rate) > max_turn_rate else "short")
        return TravelVerdict("held", why, travel, None, 0.0, None)
    u = (dx / travel, dy / travel)
    reference, live = np.asarray(reference, float), np.asarray(live, float)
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
        info = float(rows.sum())
        if not m.accepted and info < bar:
            return None, "degenerate", info, None
        rear = to_rear(m.pose)
        return float(rear[0] * u[0] + rear[1] * u[1]), m.reason, info, m.pose

    found = []
    reasons = []
    for g in guesses:
        along, why, info, pose = solve(reference, normals, live, g)
        reasons.append(why)
        if along is not None:
            found.append((along, info, pose))
    if not found:
        return TravelVerdict("unmeasured", reasons[0] or "refused", travel, None, 0.0, None)
    if len(found) == 2 and abs(found[0][0] - found[1][0]) > agree_m:
        return TravelVerdict("unmeasured", "guesses_disagree", travel, None, 0.0, None)
    along, info, pose = found[0]
    if info < axis_min:
        return TravelVerdict("unmeasured", "axis_information", travel, along, 0.0, info)
    # no single bearing sector may carry the answer: with each left out the match must still be measurable (half the
    # travel-axis bar: corroboration within agree_m, not a measurement of its own) and give the same travel; started
    # from the accepted match (from the odometry guess a sector-less match may not capture a 0.4 m error)
    all_labels = sectors(live, axis_l)
    for k in np.unique(all_labels):
        rest = live[all_labels != k]
        again = solve(reference, normals, rest, pose, leave_out_min)[0] if len(rest) >= 30 else None
        if again is None:
            return TravelVerdict("unmeasured", "one_structure", travel, along, 0.0, info)
        if abs(again - along) > agree_m:
            return TravelVerdict("unmeasured", "structure_dependent", travel, along, 0.0, info)
    over = travel - along
    return TravelVerdict("over" if over > threshold_m else "ok", "ok", travel, along, over, info)


class SpinGuard:
    """The prior for each scan sent to SLAM; inactive (prior = raw) until ``ready``."""

    def __init__(self, *, mount, ref_travel_m: float = 0.3, ref_turn_rad: float = 0.5, **check_kw) -> None:
        self.mount = tuple(float(v) for v in mount)
        self.ref_travel_m, self.ref_turn_rad = float(ref_travel_m), float(ref_turn_rad)
        self.check_kw = check_kw
        self._active = False
        self._ref = None
        self._offset = (0.0, 0.0)
        self._pending: dict = {}
        self.events: list = []

    def ready(self) -> None:
        """The SLAM instance is ready (after its start scans, which go raw): offset 0, a fresh reference."""
        self._active = True
        self._ref = None
        self._offset = (0.0, 0.0)
        self._pending = {}

    def _with(self, raw, offset):
        return (float(raw[0]) + offset[0], float(raw[1]) + offset[1], float(raw[2]))

    def prior(self, scan_id, points, raw_pose, *, mixed: bool = False, turn_rate: float = 0.0) -> tuple:
        """The pose to publish as slam_toolbox's odometry TF for this scan; a candidate kept until ``commit``.
        ``mixed``: the odometry reversed direction since the reference (this scan is then the new reference)."""
        raw = tuple(float(v) for v in raw_pose)
        if not self._active:
            return raw
        if self._ref is None or mixed:
            # no reference yet, or the direction reversed since it: this scan becomes the reference, so the next pair is
            # one direction (b117all3: the spins came as the truck began to reverse; a held pair threw them away)
            self._pending[scan_id] = ("ref", points, raw, self._offset, None)
            return self._with(raw, self._offset)
        step = relative(self._ref[1], raw)
        if math.hypot(step[0], step[1]) < self.ref_travel_m and abs(step[2]) < self.ref_turn_rad:
            self._pending[scan_id] = ("none", None, raw, self._offset, None)
            return self._with(raw, self._offset)
        v = check_travel(self._ref[0], points, step, mount=self.mount, mixed=mixed, turn_rate=turn_rate,
                         **self.check_kw)
        offset = self._offset
        if v.verdict == "over":
            yaw = self._ref[1][2]
            ux, uy = step[0] / v.odom_m, step[1] / v.odom_m
            wx, wy = math.cos(yaw) * ux - math.sin(yaw) * uy, math.sin(yaw) * ux + math.cos(yaw) * uy
            offset = (offset[0] - v.over_m * wx, offset[1] - v.over_m * wy)
        self._pending[scan_id] = ("check", points, raw, offset, v)
        return self._with(raw, offset)

    def commit(self, scan_id) -> None:
        """The scan was written to the bridge: its candidate counts; every other waiting one is dropped."""
        entry = self._pending.pop(scan_id, None)
        self._pending = {}
        if entry is None:
            return
        kind, points, raw, offset, v = entry
        ref_id = self._ref[2] if self._ref is not None else None
        if kind in ("ref", "check"):
            self._ref = (points, raw, scan_id)
        self._offset = offset
        if v is not None:
            self.events.append({"scan_id": scan_id, "ref_id": ref_id, "verdict": v.verdict, "reason": v.reason, "odom_m": v.odom_m,
                                "matched_m": v.matched_m, "over_m": v.over_m, "offset_m": offset})

    def record(self) -> dict:
        return {"offset_m": self._offset, "events": list(self.events), "active": self._active}
