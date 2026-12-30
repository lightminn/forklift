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
from dataclasses import dataclass, field, replace

import numpy as np

from forklift_core.localization.scan_match import (
    _normals,
    match_scans,
    transform_points,
)
from forklift_core.planning.geometry import Footprint

UNSETTLED_RESIDUAL_M = 0.03  # match_scans' own limit on the median residual, which it does not say of an unsettled match
# a match out of iterations that these many further steps leave within these of its end has settled: its pairings go round
# in a cycle longer than the two match_scans knows (a mock go-to stood 120 s, 43 looks refused so with every point on the
# walls; its scans, within their record's rounding, go round four poses 0.06 mm apart; bounds as the insert-depth check's)
SETTLE_STEPS = 8
SETTLE_M, SETTLE_RAD = 2e-3, 2e-4
MIN_INFORMATION = 50.0  # match_scans' own, applied to a settled match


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
    # which of a look's points count as seen before (the matcher's 0.6): those within 5 cm of a reference point, or by
    # wall -- 5 cm across the reference's surface, and along it no farther than ``beam_gaps`` of the beams that drew it
    # stand apart there (half a degree is 9 cm at 10 m). By points, a third of the right matches of the lab1 survey were
    # taken at 14 m, by wall two thirds, no wrong one either way (docs/plans/2026-12-22-explore-handover-match.md)
    count_by_wall: bool = False
    inlier_m: float = 0.05
    min_inlier_fraction: float = 0.6
    beam_gaps: float = 1.5
    rival_share: float = 0.75  # by wall: a place with this much of the taken one's share makes it ambiguous
    max_iterations: int = 40
    # this much odometry path without an accepted match and the explorer goes home (Codex r1 P2-3: refusals in a row
    # leave the odometry to drift unchecked)
    lost_m: float = 10.0
    # past this much path without one a survey that ends says so to the operator (``position_end``)
    sure_path_m: float = 3.0
    # the match from the believed pose and from it moved by these (each axis both ways): every one the matcher accepts
    # must end within agree_m / agree_rad of the believed start's, or the look is refused as not_unique (Codex r1
    # P2-1: one start and the smallest eigenvalue do not tell a repeated pattern's wrong lock)
    starts_m: float = 0.10
    starts_rad: float = math.radians(2.0)
    agree_m: float = 0.02
    agree_rad: float = math.radians(0.5)
    # and from the bound's own edge (eight directions, and the heading both ways, when the bound is at least twice the
    # near starts): an accepted
    # answer there that lies within the bound and away from the believed start's is a rival, and the look is refused as
    # ambiguous (Codex PR-4c r2 P2-6: on a 0.45 m repeat, all six near starts met at the wrong lock 0.45 m from the
    # truth while the truth was within the bound too)
    rivals: bool = True


@dataclass(frozen=True)
class LookMatch:
    status: str  # first (the reference begins here), accepted, refused
    reason: str  # ok, or why it was refused (a match_scans reason, not_unique, or bound)
    rear: tuple  # the rear axle to use for this look: the matched one when accepted, the believed one otherwise
    correction: tuple  # (dx, dy, dyaw) from the believed rear to the matched one (the match's own when refused)
    stats: dict = field(default_factory=dict)
    points: np.ndarray | None = field(default=None, repr=False)  # the look's thinned points, rear frame
    along: np.ndarray | None = field(default=None, repr=False)  # how far along a wall each still speaks for it (m)
    driven_m: float = 0.0


def _compiled():
    """The compiled search (the Jetson has numba and no scipy), or None without a working numba."""
    try:
        from forklift_core.localization import near_numba
    except Exception:  # noqa: BLE001 -- numba missing or not loadable here: scipy's tree, else the plain search
        return None
    return near_numba if near_numba.compiled() else None


def search_name() -> str:
    """The nearest-point search a look runs here: ``numba``, ``tree`` (scipy) or ``brute`` -- half a minute a look on
    the Jetson, unnoticed until the truck stood waiting (2026-12-22)."""
    if _compiled() is not None:
        return "numba"
    try:
        import scipy.spatial  # noqa: F401, PLC0415
    except ImportError:
        return "brute"
    return "tree"


def prepare() -> str:
    """The compiled search made ready (compiled, or read from its cache) and the search's name: a client runs it off
    its loop as it starts, so that its first look does not wait for the compiler."""
    near = _compiled()
    if near is not None:
        near.warm_up()
    return search_name()


class StandingMatcher:
    def __init__(self, footprint: Footprint, mount: tuple, config: StandingMatchConfig | None = None):
        self.fp = footprint
        self.mount = tuple(float(v) for v in mount)
        self.cfg = config or StandingMatchConfig()
        self.reference, self._along = np.zeros((0, 2)), np.zeros(0)
        self._cells: set = set()
        self._fit: tuple | None = None  # (reference, its normals, its nearest-point query)
        self.driven_at_accept = 0.0
        self.counts = {"first": 0, "accepted": 0, "refused": 0}
        self.frozen = False  # drive-to-spot plan D1: a reference preset from a built map never grows

    def rear_points(self, scans) -> np.ndarray:
        """The looks' scans ``[(ranges, angle_min_rad, angle_increment_rad[, rel]), ...]`` as points in the stand's
        rear-axle frame: finite, within the range limits, outside the truck's grown footprint. ``rel`` (x, y, yaw), if
        given, is the rear axle the scan was taken at in the stand's rear frame (its own odometry origin: the scans of
        one stand differ by up to 2 cm / 0.01 rad, 8 cm at 8 m -- Codex r2 P2-6)."""
        return self._points(scans)[0]

    def _points(self, scans) -> tuple[np.ndarray, np.ndarray]:
        """:meth:`rear_points`, and how far along a wall square to its beam each point speaks for the wall:
        ``beam_gaps`` of its own scan's beams at its range."""
        cfg, out, along = self.cfg, [], []
        mx, my, myaw = self.mount
        for scan in scans:
            ranges, a0, da = scan[:3]
            rel = scan[3] if len(scan) > 3 else None
            r = np.asarray(ranges, dtype=float)
            ang = myaw + float(a0) + float(da) * np.arange(r.size)
            ok = np.isfinite(r) & (r >= cfg.range_min_m) & (r <= cfg.range_max_m)
            px, py = mx + r[ok] * np.cos(ang[ok]), my + r[ok] * np.sin(ang[ok])
            fp, g = self.fp, cfg.body_margin_m
            body = (px <= fp.front_m + g) & (px >= -fp.rear_m - g) & (np.abs(py) <= fp.half_width_m + g)
            pts = np.column_stack((px[~body], py[~body]))
            out.append(pts if rel is None else transform_points(pts, tuple(float(v) for v in rel)))
            along.append(cfg.beam_gaps * abs(float(da)) * r[ok][~body])
        return (np.concatenate(out), np.concatenate(along)) if out else (np.zeros((0, 2)), np.zeros(0))

    def _first(self, points: np.ndarray) -> np.ndarray:
        """The index of one point per ``thin_m`` cell (the first)."""
        keys = np.floor(points / self.cfg.thin_m).astype(np.int64).reshape(-1, 2)
        return np.sort(np.unique(keys, axis=0, return_index=True)[1])

    def _thin(self, points: np.ndarray) -> np.ndarray:
        """One point per ``thin_m`` cell (the first): the live look at the reference's density, so the scans of one
        stand put together do not count their information several times (Codex r1 P2-1)."""
        return points[self._first(points)] if len(points) else points

    def look_points(self, scans) -> np.ndarray:
        """A look's points as the match takes them: the rear-axle frame, thinned."""
        return self._thin(self.rear_points(scans))

    def _share_by_wall(self, live: np.ndarray, pose: tuple, normals, nearest) -> float:
        """The share of a look's points on the reference's surfaces (``count_by_wall``)."""
        if not len(live):
            return 0.0
        ref, moved, cfg = self.reference, transform_points(live, pose), self.cfg
        if normals is None:
            normals = _normals(ref)
        if nearest is None:
            d2 = ((moved[:, None, :] - ref[None, :, :]) ** 2).sum(-1)
            j = d2.argmin(1)
            d = np.sqrt(d2[np.arange(len(moved)), j])
        else:
            d, j = nearest(moved)
            d, j = np.asarray(d), np.minimum(np.asarray(j), len(ref) - 1)
        across = np.abs(((moved - ref[j]) * normals[j]).sum(1))
        beside = np.sqrt(np.maximum(0.0, d * d - across * across))
        return float(((d < cfg.inlier_m) | ((across < cfg.inlier_m) & (beside <= self._along[j]))).mean())

    def _add(self, points: np.ndarray, along: np.ndarray | None = None) -> None:
        keys = np.floor(points / self.cfg.thin_m).astype(np.int64)
        keep = []
        for i, k in enumerate(map(tuple, keys)):
            if k not in self._cells:
                self._cells.add(k)
                keep.append(i)
        if keep:
            self.reference = np.vstack((self.reference, points[keep]))
            self._along = np.append(self._along, np.zeros(len(keep)) if along is None else along[keep])

    def fit(self) -> None:
        """The reference's fit made now, before the first look."""
        if len(self.reference) >= 10:
            self._fitted()

    @property
    def search(self) -> str:
        """``search_name``: what this matcher's looks run on."""
        return search_name()

    def _fitted(self) -> tuple:
        """(normals, nearest) of the reference, computed once per reference: a look solves up to 17 times against it, and
        each solve computed the normals again (a look took over 30 s on the Jetson, 2026-12-22)."""
        if self._fit is None or self._fit[0] is not self.reference:
            near = _compiled()
            self._fit = ((self.reference, _normals(self.reference), self._nearest()) if near is None else
                         (self.reference, near.normals(self.reference),
                          near.nearest(self.reference, self.cfg.max_correspondence_m)))
        return self._fit[1:]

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

    def preset(self, points) -> None:
        """Drive-to-spot plan D1: a fixed reference (the built map's wall points, the map frame); accepted looks are
        matched against it and never join it, and ``reset`` keeps it."""
        self.reference, self._along, self._cells = np.zeros((0, 2)), np.zeros(0), set()
        self._add(self._thin(np.asarray(points, dtype=float).reshape(-1, 2)))
        self.frozen = True

    def reset(self) -> None:
        """Forget the reference (the next look begins it again); a preset one stays."""
        if self.frozen:
            return
        self.reference, self._along, self._cells = np.zeros((0, 2)), np.zeros(0), set()

    def commit(self, res: LookMatch) -> None:
        """Take a look's answer: an accepted (or first) look's points join the reference at its rear axle and the
        path since the last accepted one starts again. Apart from :meth:`look` so a caller can drop an answer the
        truck moved under (Codex r2 P2-1: a discarded answer had already changed the reference)."""
        self.counts[res.status] += 1
        if res.status in ("first", "accepted") and res.points is not None:
            if not self.frozen:
                self._add(transform_points(res.points, res.rear), res.along)
            self.driven_at_accept = float(res.driven_m)

    def position_end(self, driven_m: float, last_status: str | None, *, odometry_broken: bool = False,
                     start_seen: bool = True) -> dict:
        """Whether the truck knows where it stands when a survey ends: ``uncertain`` when its last look was refused, or
        it drove more than ``sure_path_m`` since the last accepted one (or never had one) -- the odometry alone holds
        the pose then, and a truck that says it is home may stand elsewhere. ``odometry_broken``: its history began
        again or went away, so neither the pose nor the path since holds; ``start_seen`` false: no look was taken at
        the start T, and what was driven before the first one is in every pose. Told to the operator, nothing stops."""
        path = max(0.0, float(driven_m) - self.driven_at_accept)
        why = [name for name, held in (
            ("odometry_broken", odometry_broken),
            ("never_matched", not (self.counts["first"] or self.counts["accepted"])),
            ("no_start_reference", not start_seen),
            ("last_look_refused", last_status == "refused"),
            ("long_since_match", not odometry_broken and path > self.cfg.sure_path_m)) if held]
        return {"uncertain": bool(why), "why": why, "last_look": last_status,
                "path_since_match_m": None if odometry_broken else round(path, 2)}

    def look(self, believed_rear: tuple, scans, driven_m: float, *, commit: bool = True,
             also: tuple | None = None, wide: bool = True, floor: float | None = None) -> LookMatch:
        """One standing look at ``believed_rear`` after ``driven_m`` of odometry path in all; ``commit`` False leaves
        the matcher as it was until :meth:`commit`. ``also``: another place the truck may be at (a rear axle, the same
        bound about it): a match there that is not this look's own is a rival like one about ``believed_rear``. ``wide``
        False looks about it from its bound alone, as about ``believed_rear`` itself (10 starts for 85). ``floor``: the share
        asked for in place of ``min_inlier_fraction``, of the places that speak against it too."""
        res = self._look(believed_rear, scans, driven_m, also, wide, floor)
        if commit:
            self.commit(res)
        return res

    def _solve(self, live: np.ndarray, start: tuple, normals, nearest, asked: float | None = None):
        """One match of a look's points from ``start``, its share counted as ``count_by_wall`` says; ``asked``: how much of
        it is, in place of ``min_inlier_fraction``."""
        cfg = self.cfg
        asked = cfg.min_inlier_fraction if asked is None else asked
        floor = 0.0 if cfg.count_by_wall else asked
        m = match_scans(self.reference, live, initial=start, max_correspondence_m=cfg.max_correspondence_m,
                        max_iterations=cfg.max_iterations, normals=normals, nearest=nearest, inlier_m=cfg.inlier_m,
                        min_inlier_fraction=floor)
        if (m.reason == "not_converged" and m.median_residual_m <= UNSETTLED_RESIDUAL_M
                and m.min_information >= MIN_INFORMATION and m.inlier_fraction >= floor
                and self._settled(live, m.pose, normals, nearest)):
            m = replace(m, accepted=True, reason="settled")
        if not cfg.count_by_wall:
            return m
        share = self._share_by_wall(live, m.pose, normals, nearest)
        few = m.accepted and share < asked
        return replace(m, inlier_fraction=share, accepted=m.accepted and not few,
                       reason="few_inliers" if few else m.reason)

    def _settled(self, live: np.ndarray, pose: tuple, normals, nearest) -> bool:
        """Whether ``SETTLE_STEPS`` further steps from ``pose`` all stay beside it."""
        at = pose
        for _ in range(SETTLE_STEPS):
            at = match_scans(self.reference, live, initial=at, max_correspondence_m=self.cfg.max_correspondence_m,
                             max_iterations=1, normals=normals, nearest=nearest, inlier_m=self.cfg.inlier_m).pose
            if (math.hypot(at[0] - pose[0], at[1] - pose[1]) > SETTLE_M
                    or abs(math.remainder(at[2] - pose[2], 2 * math.pi)) > SETTLE_RAD):
                return False
        return True

    def solve_from(self, live: np.ndarray, start: tuple):
        """One match of ``look_points`` from ``start`` alone, without the looks about it that tell a rival (a check many
        times a second, beside another's answer)."""
        return self._solve(live, start, *self._fitted())

    def share_at(self, live: np.ndarray, pose: tuple) -> float:
        """The share of a look's points on the reference's surfaces with the truck's rear axle at ``pose``."""
        return self._share_by_wall(live, pose, *self._fitted())

    def _look(self, believed_rear: tuple, scans, driven_m: float, also: tuple | None = None, wide: bool = True,
              floor: float | None = None) -> LookMatch:
        live, along = self._points(scans)
        first = self._first(live) if len(live) else np.zeros(0, dtype=int)
        live, along = live[first], along[first]
        believed = tuple(float(v) for v in believed_rear)
        if not len(self.reference):
            if len(live) < 10:
                return LookMatch("refused", "too_few_points", believed, (0.0, 0.0, 0.0), {"points": int(len(live))},
                                 live, along, float(driven_m))
            return LookMatch("first", "ok", believed, (0.0, 0.0, 0.0),
                             {"points": int(len(live)), "reference": int(len(self.reference))}, live, along, float(driven_m))
        cfg = self.cfg
        normals, nearest = self._fitted() if len(self.reference) >= 10 else (None, None)

        def solve(start):
            return self._solve(live, start, normals, nearest, floor)

        def near_as_good(o):
            """Counted by wall, a place nearly as well on the walls as the one to be taken speaks against it too, not
            good enough to be taken itself or not: in a repeated room the true one was such a place, short of
            information, 0.59 on the walls, or going round within 0.3 mm without settling, and the wrong one stood
            alone (Codex r1-r3 P1: 0.52-0.59 m off)."""
            settled = o.reason in ("degenerate", "few_inliers")
            unsettled = o.reason in ("not_converged", "wide_cycle", "settled") and o.median_residual_m <= UNSETTLED_RESIDUAL_M
            return (cfg.count_by_wall and (settled or unsettled)
                    and o.inlier_fraction >= cfg.rival_share * m.inlier_fraction)

        def elsewhere(pose):
            return (math.hypot(pose[0] - m.pose[0], pose[1] - m.pose[1]) > cfg.agree_m
                    or abs(math.remainder(pose[2] - m.pose[2], 2 * math.pi)) > cfg.agree_rad)

        m = solve(believed)
        spread, near = [], []
        if m.accepted:
            for k, step in ((0, cfg.starts_m), (1, cfg.starts_m), (2, cfg.starts_rad)):
                for sign in (-1.0, 1.0):
                    start = list(believed)
                    start[k] += sign * step
                    o = solve(tuple(start))
                    if o.accepted and o.reason != "settled":  # that one speaks as an unsettled one always did
                        spread.append((math.hypot(o.pose[0] - m.pose[0], o.pose[1] - m.pose[1]),
                                       abs(math.remainder(o.pose[2] - m.pose[2], 2 * math.pi))))
                    elif near_as_good(o):
                        near.append(o.pose)
        dyaw = math.remainder(m.pose[2] - believed[2], 2 * math.pi)
        corr = (m.pose[0] - believed[0], m.pose[1] - believed[1], dyaw)
        d = max(0.0, float(driven_m) - self.driven_at_accept)
        shift, turn = math.hypot(corr[0], corr[1]), abs(dyaw)
        lim_m = min(cfg.bound_max_m, cfg.bound_m + cfg.bound_per_m * d)
        lim_rad = min(cfg.bound_max_rad, cfg.bound_rad + cfg.bound_rad_per_m * d)

        places = [believed] if also is None else [believed, tuple(float(v) for v in also)]

        def within(pose):
            return any(math.hypot(pose[0] - at[0], pose[1] - at[1]) <= lim_m
                       and abs(math.remainder(pose[2] - at[2], 2 * math.pi)) <= lim_rad for at in places)

        rivals = [pose for pose in near if within(pose) and elsewhere(pose)]
        if m.accepted and cfg.rivals and not spread_off(spread, cfg):
            edges = []
            if lim_m >= 2 * cfg.starts_m:
                # eight directions at the bound (Codex r3 P2-6: along the axes only, a repeat at 45 degrees slipped by)
                for k in range(8):
                    a = k * math.pi / 4
                    edges.append((lim_m * math.cos(a), lim_m * math.sin(a), 0.0))
            if lim_rad >= 2 * cfg.starts_rad:
                edges += [(0.0, 0.0, lim_rad), (0.0, 0.0, -lim_rad)]
            starts = [(believed[0] + dx, believed[1] + dy, believed[2] + dth) for dx, dy, dth in edges]
            # nothing about ``also`` was matched yet, and it may be off along and turned at once (Codex #1094 r2 P1): from
            # it, half way to the bound and at the bound, each at five headings
            ring = [(0.0, 0.0), *((f * lim_m * math.cos(k * math.pi / 4), f * lim_m * math.sin(k * math.pi / 4))
                                  for f in (0.5, 1.0) for k in range(8))]
            starts += [(q[0] + dx, q[1] + dy, q[2] + f * lim_rad)
                       for q in places[1:] for dx, dy in ring for f in (0.0, -0.5, 0.5, -1.0, 1.0)] if wide else \
                [(q[0] + dx, q[1] + dy, q[2] + dth) for q in places[1:] for dx, dy, dth in edges]
            for start in starts:
                o = solve(start)
                # with ``also`` even a place good enough to be taken has to fit about as well (the truck's room,
                # 2026-12-22: places 0.26-0.6 m off held 0.61-0.66 of the points against 0.87-0.91 at the truth, and
                # the operator was asked)
                worse = also is not None and floor is None and o.inlier_fraction < cfg.rival_share * m.inlier_fraction
                if (o.accepted and o.reason != "settled" and not worse or near_as_good(o)) and within(o.pose) and elsewhere(o.pose):
                    rivals.append(o.pose)
        stats = {"points": int(len(live)), "reference": int(len(self.reference)),
                 "inlier_fraction": round(m.inlier_fraction, 4), "median_residual_m": round(m.median_residual_m, 5),
                 "min_information": round(m.min_information, 2), "iterations": m.iterations,
                 "shift_m": round(shift, 4), "turn_rad": round(turn, 5), "path_since_accept_m": round(d, 3),
                 "bound_m": round(lim_m, 4), "bound_rad": round(lim_rad, 5),
                 "starts_accepted": len(spread),
                 "spread_m": round(max((a for a, _ in spread), default=0.0), 4),
                 "spread_rad": round(max((b for _, b in spread), default=0.0), 5),
                 "rivals": [[round(v, 4) for v in r] for r in rivals]}
        if not m.accepted:
            reason = m.reason
        elif spread_off(spread, cfg):
            reason = "not_unique"
        elif rivals:
            reason = "ambiguous"
        elif shift > lim_m or turn > lim_rad:
            reason = "bound"
        else:
            reason = "ok"
        if reason != "ok":
            return LookMatch("refused", reason, believed, corr, stats, live, along, float(driven_m))
        return LookMatch("accepted", "ok", tuple(float(v) for v in m.pose), corr, stats, live, along, float(driven_m))


def spread_off(spread: list, cfg: StandingMatchConfig) -> bool:
    return any(a > cfg.agree_m or b > cfg.agree_rad for a, b in spread)


def correction_of(corrected: tuple, odom: tuple) -> tuple:
    """C with ``corrected = C o odom`` (all (x, y, yaw) in one frame)."""
    c, s = math.cos(odom[2]), math.sin(odom[2])
    inv = (-c * odom[0] - s * odom[1], s * odom[0] - c * odom[1], -odom[2])
    return compose(corrected, inv)


def compose(a: tuple, b: tuple) -> tuple:
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.remainder(a[2] + b[2], 2 * math.pi))


__all__ = ["LookMatch", "StandingMatchConfig", "StandingMatcher", "compose", "correction_of"]
