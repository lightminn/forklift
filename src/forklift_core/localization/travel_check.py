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
    """The prior for each scan sent to SLAM (``prior``: raw + the offset; raw until ``ready``) and the checks on the
    scans that reached the bridge (``sent``). The reference is the last scan a check ran to (or the first after
    ``ready``, or the first going back after a reversal); a check runs when the raw travel since it reaches
    ``ref_travel_m`` (or the turn ``ref_turn_rad``), inline or on ``executor`` (off the tick: the offset moves when
    the check lands, one check at a time). The raw odometry is never changed (plan 3b, Codex review 4)."""

    def __init__(self, *, mount, ref_travel_m: float = 0.3, ref_turn_rad: float = 0.5, executor=None,
                 reverse_m: float = 0.01, **check_kw) -> None:
        import threading

        self.mount = tuple(float(v) for v in mount)
        self.ref_travel_m, self.ref_turn_rad, self.reverse_m = float(ref_travel_m), float(ref_turn_rad), float(reverse_m)
        self.executor = executor
        self.check_kw = check_kw
        self._lock = threading.Lock()
        self._active = False
        self._epoch = 0
        self._ref = None  # (scan_id, points, raw)
        self._offset = (0.0, 0.0)
        self._running = False
        self._last = None  # (raw, stamp_s) of the last sent scan
        self._path: list = []  # raw poses sent since the reference
        self.events: list = []

    def ready(self) -> None:
        """The SLAM instance is ready (its start scans went raw): offset 0, no reference; a check still running from
        before is dropped when it lands."""
        with self._lock:
            self._active = True
            self._epoch += 1
            self._ref, self._offset, self._running, self._last, self._path = None, (0.0, 0.0), False, None, []

    def stop(self) -> None:
        """The SLAM instance is not (or no longer) ready: priors raw, nothing checked, until ``ready``."""
        with self._lock:
            self._active = False
            self._epoch += 1
            self._running = False

    def prior(self, raw_pose) -> tuple:
        """The pose to publish as slam_toolbox's odometry TF for a scan with this raw odometry."""
        with self._lock:
            off = self._offset if self._active else (0.0, 0.0)
        return (float(raw_pose[0]) + off[0], float(raw_pose[1]) + off[1], float(raw_pose[2]))

    def sent(self, scan_id, points, raw_pose, stamp_s: float) -> None:
        """A scan reached the bridge: maybe the reference, maybe checked against it."""
        raw = tuple(float(v) for v in raw_pose)
        with self._lock:
            if not self._active:
                return
            turn_rate = 0.0
            if self._last is not None and stamp_s > self._last[1]:
                turn_rate = abs(math.remainder(raw[2] - self._last[0][2], math.tau)) / (stamp_s - self._last[1])
            self._last = (raw, float(stamp_s))
            if self._ref is None:
                self._set_ref(scan_id, points, raw)
                return
            step = relative(self._ref[2], raw)
            if self._reversed(raw):
                self._set_ref(scan_id, points, raw)
                return
            self._path.append(raw)
            if self._running or (math.hypot(step[0], step[1]) < self.ref_travel_m and abs(step[2]) < self.ref_turn_rad):
                return
            self._running = True
            job = (self._epoch, self._ref, scan_id, points, raw, step, turn_rate)
        if self.executor is None:
            self._check(*job)
        else:
            self.executor.submit(self._check, *job)

    def _set_ref(self, scan_id, points, raw) -> None:
        self._ref, self._path = (scan_id, points, raw), [raw]

    def _reversed(self, raw) -> bool:
        """The odometry went back against the reference's direction of travel (by more than ``reverse_m``)."""
        ref = self._ref[2]
        pts = self._path + [raw]
        end = relative(ref, pts[-2]) if len(pts) >= 2 else (0.0, 0.0, 0.0)
        if math.hypot(end[0], end[1]) < self.reverse_m:
            return False
        u = (end[0] / math.hypot(end[0], end[1]), end[1] / math.hypot(end[0], end[1]))
        along = [relative(ref, q)[0] * u[0] + relative(ref, q)[1] * u[1] for q in pts]
        return along[-1] < max(along) - self.reverse_m

    def _check(self, epoch, ref, scan_id, points, raw, step, turn_rate) -> None:
        try:
            v = check_travel(ref[1], points, step, mount=self.mount, turn_rate=turn_rate, **self.check_kw)
        except Exception as exc:  # noqa: BLE001 -- a failed check is a warning, never a stop
            v = TravelVerdict("unmeasured", f"error: {exc}", math.hypot(step[0], step[1]), None, 0.0, None)
        with self._lock:
            self._running = False
            if epoch != self._epoch:
                return
            offset = self._offset
            if v.verdict == "over":
                yaw = ref[2][2]
                ux, uy = step[0] / v.odom_m, step[1] / v.odom_m
                wx, wy = math.cos(yaw) * ux - math.sin(yaw) * uy, math.sin(yaw) * ux + math.cos(yaw) * uy
                offset = (offset[0] - v.over_m * wx, offset[1] - v.over_m * wy)
                self._offset = offset
            self._set_ref(scan_id, points, raw)
            self.events.append({"scan_id": scan_id, "ref_id": ref[0], "verdict": v.verdict, "reason": v.reason,
                                "odom_m": v.odom_m, "matched_m": v.matched_m, "over_m": v.over_m, "offset_m": offset})

    def record(self) -> dict:
        with self._lock:
            return {"offset_m": self._offset, "events": list(self.events), "active": self._active}


class LinkGuard:
    """The runner's spin guard on the SLAM link: base-frame odometry and ranges in, the base-frame prior out; the
    check itself in the rear-axle frame with the laser ``rear_offset_m + laser_x_m`` ahead of the rear axle. Raw (and
    no checks) while the SLAM tracker warms up -- the start scans go raw, and a new instance starts afresh."""

    def __init__(self, *, rear_offset_m: float, laser_x_m: float, executor=None, match_range_m: float = 8.0,
                 **guard_kw) -> None:
        self.rear_offset_m = abs(float(rear_offset_m))
        self.match_range_m = float(match_range_m)
        self.guard = SpinGuard(mount=(self.rear_offset_m + float(laser_x_m), 0.0, 0.0), executor=executor, **guard_kw)
        self._ready = False

    def update(self, tracker_mode: str) -> None:
        ready = tracker_mode != "warming_up"
        if ready and not self._ready:
            self.guard.ready()
        elif not ready and self._ready:
            self.guard.stop()
        self._ready = ready

    def prior(self, odom_base) -> tuple:
        return self.guard.prior(odom_base)  # the offset is a translation: the same in the base and rear frames

    def sent(self, scan_id, stamp_s, ranges, angle_min_rad, angle_increment_rad, range_min_m, range_max_m,
             odom_base) -> None:
        from forklift_core.localization.global_match import scan_points

        x, y, yaw = (float(v) for v in odom_base)
        rear = (x - self.rear_offset_m * math.cos(yaw), y - self.rear_offset_m * math.sin(yaw), yaw)
        pts = scan_points(ranges, angle_min_rad, angle_increment_rad, range_min_m=range_min_m,
                          range_max_m=range_max_m, match_range_m=self.match_range_m)
        self.guard.sent(scan_id, pts, rear, stamp_s)

    def record(self) -> dict:
        return self.guard.record()
