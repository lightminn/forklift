"""The standing-look match of the real survey (plan 2026-10-27 A-v6 6.7, PR-4c: odom+match).

The real truck's survey has no SLAM pose and an encoder-only odometry. At each standing look the explorer client
matches the look's scans against the points of the looks it accepted before, starting from the pose it believes (the
odometry under its last correction), with the insert-depth check's matcher (``scan_match.match_scans`` and its own
acceptance: converged, inlier share, median residual, and the smallest information eigenvalue -- the three-direction
form of the insert-depth entry-axis check, so a corridor along one direction is refused, not half-corrected). A match
is taken only when every start about the believed pose the matcher accepts ends at the same pose, and its correction is
within what the odometry can have drifted since the last accepted one (capped); a refused
look keeps the believed pose and its points stay out of the reference (the caller warns and goes on, never stops).

Frame-agnostic: poses are (x, y, yaw) rear axles in whatever frame the caller works in (the site frame), the scans
in the LiDAR frame at ``mount`` (x, y, yaw in the rear-axle frame). Points of the truck itself (the mast, the forks:
fixed in the scan, they would pull the match toward no motion) inside the footprint grown by ``body_margin_m`` are
dropped before anything else.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from forklift_core.localization.scan_match import match_scans, transform_points
from forklift_core.planning.geometry import Footprint


@dataclass(frozen=True)
class StandingMatchConfig:
    range_min_m: float = 0.15
    range_max_m: float = 8.0  # the explorer map's own reach (ExploreConfig.max_mark_m)
    body_margin_m: float = 0.10
    thin_m: float = 0.05  # the reference kept one point per cell of this size
    # the correction an accepted match may make, against the odometry path d since the last accepted look:
    # position bound_m + bound_per_m * d, heading bound_rad + bound_rad_per_m * d (Isaac's odometry drifted 0.6 m and
    # 19 degrees over a 23 m survey, about 0.83 degrees a metre)
    bound_m: float = 0.15
    bound_per_m: float = 0.10
    bound_rad: float = math.radians(2.0)
    bound_rad_per_m: float = math.radians(2.0)
    # and never more than this (Codex PR-4c plan r1 P2-2: the matcher starts its pairs within 0.3 m, a bound that grew
    # past it with the path only admits wrong locks; the look stops keep the path between looks short)
    bound_max_m: float = 0.6
    bound_max_rad: float = math.radians(10.0)
    max_correspondence_m: float = 0.3
    # this much odometry path without an accepted match and the explorer goes home (Codex r1 P2-3: refusals in a row
    # leave the odometry to drift unchecked)
    lost_m: float = 10.0
    # the match from the believed pose and from it moved by these (each axis both ways): every one the matcher accepts
    # must end within agree_m / agree_rad of the believed start's, or the look is refused as not_unique (Codex r1
    # P2-1: one start and the smallest eigenvalue do not tell a repeated pattern's wrong lock)
    starts_m: float = 0.10
    starts_rad: float = math.radians(2.0)
    agree_m: float = 0.02
    agree_rad: float = math.radians(0.5)


@dataclass(frozen=True)
class LookMatch:
    status: str  # first (the reference begins here), accepted, refused
    reason: str  # ok, or why it was refused (a match_scans reason, not_unique, or bound)
    rear: tuple  # the rear axle to use for this look: the matched one when accepted, the believed one otherwise
    correction: tuple  # (dx, dy, dyaw) from the believed rear to the matched one (the match's own when refused)
    stats: dict = field(default_factory=dict)


class StandingMatcher:
    def __init__(self, footprint: Footprint, mount: tuple, config: StandingMatchConfig | None = None):
        self.fp = footprint
        self.mount = tuple(float(v) for v in mount)
        self.cfg = config or StandingMatchConfig()
        self.reference = np.zeros((0, 2))
        self._cells: set = set()
        self.driven_at_accept = 0.0
        self.counts = {"first": 0, "accepted": 0, "refused": 0}

    def rear_points(self, scans) -> np.ndarray:
        """The looks' scans ``[(ranges, angle_min_rad, angle_increment_rad), ...]`` as points in the rear-axle frame:
        finite, within the range limits, outside the truck's grown footprint."""
        cfg, out = self.cfg, []
        mx, my, myaw = self.mount
        for ranges, a0, da in scans:
            r = np.asarray(ranges, dtype=float)
            ang = myaw + float(a0) + float(da) * np.arange(r.size)
            ok = np.isfinite(r) & (r >= cfg.range_min_m) & (r <= cfg.range_max_m)
            px, py = mx + r[ok] * np.cos(ang[ok]), my + r[ok] * np.sin(ang[ok])
            fp, g = self.fp, cfg.body_margin_m
            body = (px <= fp.front_m + g) & (px >= -fp.rear_m - g) & (np.abs(py) <= fp.half_width_m + g)
            out.append(np.column_stack((px[~body], py[~body])))
        return np.concatenate(out) if out else np.zeros((0, 2))

    def _thin(self, points: np.ndarray) -> np.ndarray:
        """One point per ``thin_m`` cell (the first): the live look at the reference's density, so the scans of one
        stand put together do not count their information several times (Codex r1 P2-1)."""
        if not len(points):
            return points
        keys = np.floor(points / self.cfg.thin_m).astype(np.int64)
        _, first = np.unique(keys, axis=0, return_index=True)
        return points[np.sort(first)]

    def _add(self, points: np.ndarray) -> None:
        keys = np.floor(points / self.cfg.thin_m).astype(np.int64)
        keep = []
        for i, k in enumerate(map(tuple, keys)):
            if k not in self._cells:
                self._cells.add(k)
                keep.append(i)
        if keep:
            self.reference = np.vstack((self.reference, points[keep]))

    def _nearest(self):
        try:
            from scipy.spatial import (
                cKDTree,  # noqa: PLC0415 -- optional, as insert_depth uses it
            )
        except ImportError:
            return None
        tree = cKDTree(self.reference)
        return lambda pts: tree.query(pts)

    def lost(self, driven_m: float) -> bool:
        """No accepted match for ``lost_m`` of path (the first look counts as one)."""
        return float(driven_m) - self.driven_at_accept >= self.cfg.lost_m

    def look(self, believed_rear: tuple, scans, driven_m: float) -> LookMatch:
        """One standing look at ``believed_rear`` after ``driven_m`` of odometry path in all."""
        live = self._thin(self.rear_points(scans))
        believed = tuple(float(v) for v in believed_rear)
        if not len(self.reference):
            if len(live) < 10:
                self.counts["refused"] += 1
                return LookMatch("refused", "too_few_points", believed, (0.0, 0.0, 0.0), {"points": int(len(live))})
            self._add(transform_points(live, believed))
            self.driven_at_accept = float(driven_m)
            self.counts["first"] += 1
            return LookMatch("first", "ok", believed, (0.0, 0.0, 0.0),
                             {"points": int(len(live)), "reference": int(len(self.reference))})
        cfg = self.cfg
        nearest = self._nearest()

        def solve(start):
            return match_scans(self.reference, live, initial=start, max_correspondence_m=cfg.max_correspondence_m,
                               nearest=nearest)

        m = solve(believed)
        spread = []
        if m.accepted:
            for k, step in ((0, cfg.starts_m), (1, cfg.starts_m), (2, cfg.starts_rad)):
                for sign in (-1.0, 1.0):
                    start = list(believed)
                    start[k] += sign * step
                    o = solve(tuple(start))
                    if o.accepted:
                        spread.append((math.hypot(o.pose[0] - m.pose[0], o.pose[1] - m.pose[1]),
                                       abs(math.remainder(o.pose[2] - m.pose[2], 2 * math.pi))))
        dyaw = math.remainder(m.pose[2] - believed[2], 2 * math.pi)
        corr = (m.pose[0] - believed[0], m.pose[1] - believed[1], dyaw)
        d = max(0.0, float(driven_m) - self.driven_at_accept)
        shift, turn = math.hypot(corr[0], corr[1]), abs(dyaw)
        lim_m = min(cfg.bound_max_m, cfg.bound_m + cfg.bound_per_m * d)
        lim_rad = min(cfg.bound_max_rad, cfg.bound_rad + cfg.bound_rad_per_m * d)
        stats = {"points": int(len(live)), "reference": int(len(self.reference)),
                 "inlier_fraction": round(m.inlier_fraction, 4), "median_residual_m": round(m.median_residual_m, 5),
                 "min_information": round(m.min_information, 2), "iterations": m.iterations,
                 "shift_m": round(shift, 4), "turn_rad": round(turn, 5), "path_since_accept_m": round(d, 3),
                 "bound_m": round(lim_m, 4), "bound_rad": round(lim_rad, 5),
                 "starts_accepted": len(spread),
                 "spread_m": round(max((a for a, _ in spread), default=0.0), 4),
                 "spread_rad": round(max((b for _, b in spread), default=0.0), 5)}
        if not m.accepted:
            reason = m.reason
        elif any(a > cfg.agree_m or b > cfg.agree_rad for a, b in spread):
            reason = "not_unique"
        elif shift > lim_m or turn > lim_rad:
            reason = "bound"
        else:
            reason = "ok"
        if reason != "ok":
            self.counts["refused"] += 1
            return LookMatch("refused", reason, believed, corr, stats)
        rear = tuple(float(v) for v in m.pose)
        self._add(transform_points(live, rear))
        self.driven_at_accept = float(driven_m)
        self.counts["accepted"] += 1
        return LookMatch("accepted", "ok", rear, corr, stats)


def correction_of(corrected: tuple, odom: tuple) -> tuple:
    """C with ``corrected = C o odom`` (all (x, y, yaw) in one frame)."""
    c, s = math.cos(odom[2]), math.sin(odom[2])
    inv = (-c * odom[0] - s * odom[1], s * odom[0] - c * odom[1], -odom[2])
    return compose(corrected, inv)


def compose(a: tuple, b: tuple) -> tuple:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], 2 * math.pi))


__all__ = ["LookMatch", "StandingMatchConfig", "StandingMatcher", "compose", "correction_of"]
