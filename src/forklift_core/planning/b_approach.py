"""B's approach-only planning (docs/plans/2026-12-06-recognition-bc-open.md, 10b-2 "Plan the approach only" and
"Range hull").

B drives from the observation stand to the C stop point, ``c_stop_distance_m`` from the lens to the pallet face, and
nothing after it. The approach is ``plan_transport``'s approach search plus its final straight; the straight is
``min(alignment_straight_m, d_now - c_stop - 0.10)`` floored at ``B_MIN_STRAIGHT_M`` (a shorter one is planned at the
floor with ``b_too_close``; a plan that reverses warns ``b_reverse``).

The target obstacle is ``range_rectangle``: a rectangle in the range frame that contains the pallet footprint at
every position of the range's box and every yaw of its interval (a pallet picked by hand on the map: of the observed
pose's own error ``observed_pose_error_*`` around it, plan 2026-12-17). Its half extents use the exact maximum of the
rotated footprint's reach over the interval, so it is a superset of the plan's continuous Minkowski hull (1 degree
samples plus the sagitta) and is checked by the planner's rectangle collision as it is.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from dataclasses import dataclass, replace

import numpy as np

from forklift_core.planning.geometry import Footprint, Pose2D, Rectangle, collision_free_path
from forklift_core.planning.pallet_mission import (
    MissionPlan,
    PalletSite,
    SyntheticMissionGeometry,
    TransportScenario,
    _append_straight,
    _join_prefix,
    _keepout_of,
    _reversed_by,
    _search,
    _straight_path,
    _straight_plan,
    make_transport_planner_config,
    scenario_props,
    site_poses,
)

B_MIN_STRAIGHT_M = 0.30
B_STRAIGHT_MARGIN_M = 0.10


def b_straight_m(d_now_m: float, c_stop_m: float, alignment_m: float, floor_m: float = B_MIN_STRAIGHT_M,
                 margin_m: float = B_STRAIGHT_MARGIN_M) -> tuple[float, tuple[str, ...]]:
    """(straight length, warnings) for a start ``d_now_m`` from the lens to the face."""
    room = float(d_now_m) - float(c_stop_m) - float(margin_m)
    straight = min(float(alignment_m), room)
    if straight < floor_m:
        return float(floor_m), ("b_too_close",)
    return straight, ()


def b_geometry(geometry: SyntheticMissionGeometry, *, c_stop_distance_m: float, lens_to_fork_tip_m: float,
               straight_m: float) -> SyntheticMissionGeometry:
    """The mission geometry whose ``approach`` pose is B's stop: the lens ``c_stop_distance_m`` from the face."""
    gap = float(c_stop_distance_m) - float(lens_to_fork_tip_m)
    if not (math.isfinite(gap) and gap > 0.0 and math.isfinite(straight_m) and straight_m > 0.0):
        raise ValueError(f"b_geometry: the stop {c_stop_distance_m} m must lie beyond the fork tip "
                         f"({lens_to_fork_tip_m} m from the lens) and the straight {straight_m} m be positive")
    return replace(geometry, approach_gap_m=gap, alignment_straight_m=float(straight_m))


def lens_face_distance(geometry: SyntheticMissionGeometry, rear: Pose2D, pickup: PalletSite,
                       lens_to_fork_tip_m: float) -> float:
    """The lens-to-face distance along the pallet's axis of a rear-axle pose."""
    along = (pickup.x_m - rear.x_m) * math.cos(pickup.yaw_rad) + (pickup.y_m - rear.y_m) * math.sin(pickup.yaw_rad)
    return float(along - geometry.pallet_depth_m / 2 - geometry.axle_to_fork_tip_m + lens_to_fork_tip_m)


def _reach(a: float, b: float, half_rad: float) -> float:
    """max over |psi| <= half_rad of a*cos(psi) + b*|sin(psi)| (a, b >= 0)."""
    peak = math.atan2(b, a)
    psi = peak if peak <= half_rad else half_rad
    return a * math.cos(psi) + b * math.sin(psi)


def range_rectangle(centre, half_m: float, half_deg: float, depth_m: float, width_m: float, *,
                    grow_m: float = 0.0, grow_lateral_m: float | None = None) -> Rectangle:
    """The conservative target rectangle of a pick range (centre x, y, yaw; position box +-``half_m`` on both
    axes; yaw +-``half_deg``), grown by ``grow_m`` along the range's axis and ``grow_lateral_m`` (``grow_m`` when
    None) across it, on each side."""
    x, y, yaw = (float(v) for v in centre)
    half = math.radians(float(half_deg))
    grow_lat = float(grow_m) if grow_lateral_m is None else float(grow_lateral_m)
    if not (0.0 <= half < math.pi / 2 and half_m >= 0.0 and grow_m >= 0.0 and grow_lat >= 0.0):
        raise ValueError("range_rectangle: half_deg in [0, 90), half_m and the grows non-negative")
    along = float(half_m) + _reach(depth_m / 2, width_m / 2, half) + float(grow_m)
    lateral = float(half_m) + _reach(width_m / 2, depth_m / 2, half) + grow_lat
    return Rectangle(x, y, 2 * along, 2 * lateral, yaw)


BOUND_KEYS = ("tape_tolerance_m", "slam_pose_error_m", "slam_pose_error_rad", "slam_pose_error_qualified",
              "cross_track_max_m", "heading_max_deg", "stop_error_m", "observed_pose_error_m",
              "observed_pose_error_deg")


def b_clearance(bounds: dict | None, *, axle_to_fork_tip_m: float) -> tuple[float, float]:
    """(along, lateral) growth of the range rectangle (plan 10b-2 "Map-to-truck error enters the clearance"): along
    the axis the tape tolerance and the localization error; across it also B's cross-track bound and the fork tip's
    swing at the heading bound plus the localization heading error. A missing value raises ``clearance_unknown``."""
    if not isinstance(bounds, dict) or any(bounds.get(k) is None for k in BOUND_KEYS):
        raise ValueError("clearance_unknown")
    pos = float(bounds["tape_tolerance_m"]) + float(bounds["slam_pose_error_m"])
    swing = float(axle_to_fork_tip_m) * math.sin(math.radians(float(bounds["heading_max_deg"]))
                                                 + float(bounds["slam_pose_error_rad"]))
    return pos, pos + float(bounds["cross_track_max_m"]) + swing


def _corners(rear, footprint) -> np.ndarray:
    x, y, yaw = (float(v) for v in (rear.x_m, rear.y_m, rear.yaw_rad)) if hasattr(rear, "x_m") else (
        float(rear[0]), float(rear[1]), float(rear[2]))
    c, s = math.cos(yaw), math.sin(yaw)
    pts = [(footprint.front_m, footprint.half_width_m), (footprint.front_m, -footprint.half_width_m),
           (-footprint.rear_m, -footprint.half_width_m), (-footprint.rear_m, footprint.half_width_m)]
    return np.array([(x + c * u - s * v, y + s * u + c * v) for u, v in pts])


def _all_corners(poses, footprint) -> np.ndarray:
    """``_corners`` of every (x, y, yaw) of ``poses``, (n, 4, 2): the way's checks run inside a control tick."""
    p = np.asarray(poses, float).reshape(-1, 3)
    c, s = np.cos(p[:, 2:]), np.sin(p[:, 2:])
    u = np.array((footprint.front_m, footprint.front_m, -footprint.rear_m, -footprint.rear_m))
    v = np.array((footprint.half_width_m, -footprint.half_width_m, -footprint.half_width_m, footprint.half_width_m))
    return np.stack((p[:, :1] + c * u - s * v, p[:, 1:2] + s * u + c * v), axis=-1)


def _apart_at_least(poses, footprint, r: Rectangle) -> np.ndarray:
    """A lower bound of each pose's outline's distance to ``r``: the widest gap along either's two axes (<= 0: none)."""
    p = np.asarray(poses, float).reshape(-1, 3)
    c, s = math.cos(r.yaw_rad), math.sin(r.yaw_rad)
    d = _all_corners(p, footprint) - (r.x_m, r.y_m)
    a, b = c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]
    q = _rect_corners(r)[None] - p[:, None, :2]
    c, s = np.cos(p[:, 2:]), np.sin(p[:, 2:])
    u, v = c * q[..., 0] + s * q[..., 1], -s * q[..., 0] + c * q[..., 1]
    hl, hw = r.length_m / 2, r.width_m / 2
    return np.max((a.min(1) - hl, -hl - a.max(1), b.min(1) - hw, -hw - b.max(1),
                   u.min(1) - footprint.front_m, -footprint.rear_m - u.max(1),
                   v.min(1) - footprint.half_width_m, -footprint.half_width_m - v.max(1)), axis=0)


def _rect_corners(r: Rectangle) -> np.ndarray:
    c, s = math.cos(r.yaw_rad), math.sin(r.yaw_rad)
    hl, hw = r.length_m / 2, r.width_m / 2
    return np.array([(r.x_m + c * u - s * v, r.y_m + s * u + c * v)
                     for u, v in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))])


def _local(r: Rectangle, p) -> tuple[float, float]:
    c, s = math.cos(r.yaw_rad), math.sin(r.yaw_rad)
    dx, dy = float(p[0]) - r.x_m, float(p[1]) - r.y_m
    return c * dx + s * dy, -s * dx + c * dy


def _seg_dist(p, a, b) -> float:
    (px, py), (ax, ay) = p, a
    dx, dy = b[0] - ax, b[1] - ay
    dd = dx * dx + dy * dy
    t = 0.0 if dd == 0.0 else min(1.0, max(0.0, ((px - ax) * dx + (py - ay) * dy) / dd))
    return math.hypot(ax + t * dx - px, ay + t * dy - py)


TOUCH_M2 = 1e-9  # projections (m x the edge's length) as near as this to touching are asked as they always were


def _convex_overlap_asked(pa: np.ndarray, pb: np.ndarray) -> bool:
    for poly in (pa, pb):
        for i in range(len(poly)):
            e = poly[(i + 1) % len(poly)] - poly[i]
            n = np.array((-e[1], e[0]))
            a, b = pa @ n, pb @ n
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def _convex_overlap(pa: list, pb: list) -> bool | None:
    """Whether they overlap; None: they touch, or all but, and the last bit of the arithmetic would say."""
    touch = False
    for poly in (pa, pb):
        ax, ay = poly[-1]
        for bx, by in poly:
            nx, ny = ay - by, bx - ax
            a, b = [x * nx + y * ny for x, y in pa], [x * nx + y * ny for x, y in pb]
            apart = max(min(b) - max(a), min(a) - max(b))
            if apart > TOUCH_M2:
                return False
            touch = touch or apart > -TOUCH_M2
            ax, ay = bx, by
    return None if touch else True


def polygon_distance(pa: np.ndarray, pb: np.ndarray) -> float:
    """The distance between two convex polygons (0 when they touch or overlap)."""
    arrays, pa, pb = (pa, pb), pa.tolist(), pb.tolist()  # plain floats: asked several times a control cycle
    over = _convex_overlap(pa, pb)
    if over or (over is None and _convex_overlap_asked(*arrays)):
        return 0.0
    out = math.inf
    for p, q in ((pa, pb), (pb, pa)):
        ax, ay = q[-1]
        for bx, by in q:
            dx, dy = bx - ax, by - ay
            dd = dx * dx + dy * dy
            for px, py in p:  # ``_seg_dist``
                t = 0.0 if dd == 0.0 else ((px - ax) * dx + (py - ay) * dy) / dd
                t = 0.0 if t < 0.0 else 1.0 if t > 1.0 else t
                far = math.hypot(ax + t * dx - px, ay + t * dy - py)
                if far < out:
                    out = far
            ax, ay = bx, by
    return out


def fork_clearance(rear, footprint, hull: Rectangle) -> float:
    """The truck outline's (forks included) distance to the target rectangle at ``rear`` (0: touching)."""
    return polygon_distance(_corners(rear, footprint), _rect_corners(hull))


def hull_clear_of_reach(poses, footprint, hull: Rectangle, reach_m: float) -> bool:
    """Every pose's outline farther from the target rectangle than ``reach_m`` (the transmit sweep's hull test at
    each pose; Codex 10b-2 impl round 4 P2)."""
    poses, rc = np.asarray(poses, float), _rect_corners(hull)
    near = poses[~(_apart_at_least(poses, footprint, hull) > float(reach_m) + 1e-9)]  # the others are clear without it
    return all(polygon_distance(_corners(p, footprint), rc) > float(reach_m) for p in near)


def leaving(poses, directions, footprint, hull: Rectangle, reach_m: float) -> int:
    """How many poses at the head of a way are the straight back out of the pallet's reach (0: it does not start in it, or
    not so). There the outline passes over nothing but the floor it stands on and what is behind the truck
    (``_backs_off`` looks at that), so the pallet before it is not asked about; from the pose of this index on it is."""
    poses, back = np.asarray(poses, float), np.asarray(directions) < 0
    if len(poses) < 2 or not back[1] or hull_clear_of_reach(poses[:1], footprint, hull, reach_m):
        return 0
    x, y, yaw = poses[0]
    aside = (poses[:, 0] - x) * -math.sin(yaw) + (poses[:, 1] - y) * math.cos(yaw)
    straight = back & (np.abs(aside) < 1e-4) & (np.abs(poses[:, 2] - yaw) < 1e-4)
    straight[0] = True
    for n in range(1, len(poses)):
        if not straight[n]:
            return 0
        if hull_clear_of_reach(poses[n:n + 1], footprint, hull, reach_m):
            return n
    return 0


def clipped(hull: Rectangle, clip_m: float) -> Rectangle:
    """``hull`` with its near side (the one the truck goes in by) ``clip_m`` farther in."""
    c, s = math.cos(hull.yaw_rad), math.sin(hull.yaw_rad)
    return Rectangle(hull.x_m + clip_m / 2 * c, hull.y_m + clip_m / 2 * s, hull.length_m - clip_m, hull.width_m, hull.yaw_rad)


BACK_OFF_STEP_M = 0.01
# a start this near the pallet's line goes straight on where the planner's own clearance had no way: it stands as much off,
# at most, within what an arrival is allowed (3 cm, 0.05 rad)
LINE_M, LINE_RAD = 0.01, 0.01
READ_BACK_FAR_M = 1.2  # back to read, for a wall: the truck's camera reads the pallet for sure to here (58 of 61 looks at 0.8-1.25 m, 3 of 9 beyond, 2026-12-29)
LINE_LEAST_M = 0.005  # a part of it shorter than this is none: the rounding of a length is no way to drive
BACK_OFF_STRAIGHTS_M = (0.15, 0.05)  # the last straight where the usual one's beginning has something behind it
BACK_OFF_PAD_M = 0.03  # past the first distance the search starts from: an arrival a little short is still out


def _backs_off(start: Pose2D, footprint: Footprint, pallet: Rectangle, least: Rectangle | None, obstacles, bounds, clearance_m: float,
               occupancy, limit_m: float, upto=None) -> dict | None:
    """How far straight back a start inside the pallet's grown rectangle goes first (the brief's cases C and D):
    ``length_m``, ``clip_m`` (at most ``clip_most_m``) and ``blocked``; None: not at all. Behind it, everything but the pallet is kept
    ``clearance_m`` off, or not touched where the truck stands nearer than that already. With no room to come all the way
    out it goes as far as there is, and the pallet's near side is taken that much farther in (``clip_m``), never nearer
    to the pallet as it was put or seen than ``least``. ``upto``: on, once out, to the first distance it is true of."""
    from forklift_core.planning.grid_collision import make_checker

    others, whole = make_checker(obstacles, footprint, bounds, occupancy), make_checker([*obstacles, pallet], footprint, bounds, occupancy)

    def at(d):
        p = _reversed_by(start, d)
        return (p.x_m, p.y_m, p.yaw_rad)

    far, most = None, []
    for margin in (clearance_m, 0.0):
        run, k = [], 0
        while k * BACK_OFF_STEP_M <= limit_m + 1e-9 and others.free(at(k * BACK_OFF_STEP_M), margin):
            run.append(round(k * BACK_OFF_STEP_M, 6))
            k += 1
        out = next((d for d in run if d > 0.0 and whole.free(at(d), clearance_m)), None)
        if out is not None:
            far = {"length_m": min(out + BACK_OFF_PAD_M, run[-1]), "clip_m": 0.0, "blocked": False}
            if upto is not None:
                far["length_m"] = next((d for d in run if d >= far["length_m"] and upto(d)), run[-1])
            if not whole.free(at(far["length_m"]), clearance_m):
                far["length_m"] = out
            break
        most = run if len(run) > len(most) else most
    room = 0.0
    if least is not None:
        c, s = math.cos(pallet.yaw_rad), math.sin(pallet.yaw_rad)
        room = max(0.0, (least.x_m - pallet.x_m) * c + (least.y_m - pallet.y_m) * s + (pallet.length_m - least.length_m) / 2)
    if far is None:
        ends = [d for d in reversed(most) if others.free(at(d), clearance_m)]
        for i in range(1, int(math.floor(room / BACK_OFF_STEP_M + 1e-9)) + 1) if ends else ():
            clip = round(i * BACK_OFF_STEP_M, 6)
            if make_checker([clipped(pallet, clip)], footprint, bounds, None).free(at(ends[0]), clearance_m):
                far = {"length_m": ends[0], "clip_m": clip, "blocked": True}
                break
    if far is None:
        return None
    if far["length_m"] > 0.0:
        half = far["length_m"] / 2
        behind = Footprint(half, half, footprint.half_width_m)
        if not polygon_distance(_corners(_reversed_by(start, footprint.rear_m + half), behind), _rect_corners(pallet)) > 0.0:
            return None  # the pallet is behind the truck
    return {**far, "clip_most_m": room}


def _sees(rear, site, geometry, lens_to_fork_tip_m: float, half_rad: float) -> bool:
    """Both ends of the pallet's face within ``half_rad`` of the axis of the lens, the truck's rear axle at ``rear``."""
    lens = geometry.axle_to_fork_tip_m - lens_to_fork_tip_m
    c, s = math.cos(rear.yaw_rad), math.sin(rear.yaw_rad)
    x0, y0 = rear.x_m + lens * c, rear.y_m + lens * s
    for side in (0.5, -0.5):
        u, v = -geometry.pallet_depth_m / 2, side * geometry.pallet_width_m
        x = site.x_m + u * math.cos(site.yaw_rad) - v * math.sin(site.yaw_rad) - x0
        y = site.y_m + u * math.sin(site.yaw_rad) + v * math.cos(site.yaw_rad) - y0
        ahead, aside = x * c + y * s, y * c - x * s
        if not ahead > 0.0 or abs(math.atan2(aside, ahead)) > half_rad:
            return False
    return True


HULL_REACH_ROOM_M = 0.002  # the search's checks step along the way; the adoption looks at every pose
HALF_STEP_M = 0.03  # half the search's step: its middle pose is checked that much wider and stands that much farther back
STAND_STEP_M = 0.002


def search_hull(hull: Rectangle, reach_m: float, clearance_m: float) -> Rectangle:
    """The range rectangle as B's search is given it: grown by what the stop's reach the adoption asks for
    (``hull_clear_of_reach``) is more than the search's own clearance, so a way found is a way taken."""
    more = max(0.0, float(reach_m) + HULL_REACH_ROOM_M - float(clearance_m))
    return Rectangle(hull.x_m, hull.y_m, hull.length_m + 2 * more, hull.width_m + 2 * more, hull.yaw_rad)


def stand_back(stand, footprint, hull: Rectangle, *, need_m: float, reach_m: float, clearance_m: float) -> tuple:
    """(the stand, metres it moved back along its heading): the forks ``need_m`` clear of the range rectangle, and what
    the search looks at there clear of its own grown one (``search_hull``) -- the end with its clearance, the middle of
    its last step wider by half that step. (Only where the reach grows it: else the clearance is the search's alone.)"""
    c, s = math.cos(stand.yaw_rad), math.sin(stand.yaw_rad)

    def at(back):
        return Pose2D(stand.x_m - back * c, stand.y_m - back * s, stand.yaw_rad)

    keep = search_hull(hull, reach_m, clearance_m) if reach_m > clearance_m else None

    def met(back):
        return keep is not None and any(
            fork_clearance(at(back + half), Footprint(footprint.front_m + clearance_m + half,
                                                      footprint.rear_m + clearance_m + half,
                                                      footprint.half_width_m + clearance_m + half), keep) <= 0.0
            for half in (0.0, HALF_STEP_M))

    back = 0.0
    for _ in range(8):  # the clearance grows about one for one along the heading; a few steps settle it
        short = need_m - fork_clearance(at(back), footprint, hull)
        if short <= 0.0:
            break
        back += short
    for _ in range(200):
        if not met(back):
            break
        back += STAND_STEP_M
    return at(back), back


def b_envelope(start, stand, footprint, *, start_tol_m: float, grow_m: float) -> Rectangle:
    """The confirmation's conservative swept area without the planner (plan 10b-2 "Before confirmation"): in the
    stand's heading frame, from behind the start (its tolerance) to in front of the stand, as wide as the truck
    plus the start's and the stand's lateral offsets and the tolerance, grown by ``grow_m`` on every side."""
    yaw = float(stand.yaw_rad)
    c, s = math.cos(yaw), math.sin(yaw)

    def loc(p):
        return c * (p.x_m - stand.x_m) + s * (p.y_m - stand.y_m), -s * (p.x_m - stand.x_m) + c * (p.y_m - stand.y_m)

    sa, sl = loc(start)
    lo = min(sa, 0.0) - float(start_tol_m) - footprint.rear_m - grow_m
    hi = max(sa, 0.0) + footprint.front_m + grow_m
    half_w = footprint.half_width_m + abs(sl) + float(start_tol_m) + grow_m
    mid = (lo + hi) / 2
    return Rectangle(stand.x_m + c * mid, stand.y_m + s * mid, hi - lo, 2 * half_w, yaw)


def path_inside(poses, footprint, area: Rectangle, margin_m: float = 0.0) -> bool:
    """Every pose's outline inside ``area`` shrunk by ``margin_m``."""
    hl, hw = area.length_m / 2 - margin_m, area.width_m / 2 - margin_m
    c, s = math.cos(area.yaw_rad), math.sin(area.yaw_rad)
    d = _all_corners(poses, footprint) - (area.x_m, area.y_m)
    return bool((np.abs(c * d[..., 0] + s * d[..., 1]) <= hl + 1e-9).all()
                and (np.abs(-s * d[..., 0] + c * d[..., 1]) <= hw + 1e-9).all())


def path_deviation(poses, rear, segments=None) -> tuple[float, float]:
    """(cross-track m, |heading error| rad) of ``rear`` against the nearest segment of the path (B's off-path stop,
    plan 10b-2: the tracker's own errors refer to the leg's end); of ``segments`` alone when given."""
    p = np.asarray(poses, float)
    q = np.array((float(rear.x_m), float(rear.y_m))) if hasattr(rear, "x_m") else np.asarray(rear[:2], float)
    yaw = float(rear.yaw_rad) if hasattr(rear, "yaw_rad") else float(rear[2])
    best = (math.inf, 0.0)
    for i in range(max(len(p) - 1, 1)) if segments is None else segments:
        a, b = p[i, :2], p[min(i + 1, len(p) - 1), :2]
        d = _seg_dist(q, a, b)
        if d < best[0]:
            seg_yaw = math.atan2(b[1] - a[1], b[0] - a[0]) if (b - a).any() else float(p[i, 2])
            if math.cos(seg_yaw - float(p[i, 2])) < 0.0:
                seg_yaw += math.pi  # a reverse segment: the truck faces against its travel
            best = (d, abs(math.atan2(math.sin(yaw - seg_yaw), math.cos(yaw - seg_yaw))))
    return best


def path_deviations(poses, rears) -> list[tuple[float, float]]:
    """``path_deviation`` of each of ``rears``, to the last bit. The segments near each are found for all at once: a leg of
    metres against a predicted way, segment by segment, takes longer than a control tick."""
    p, q = np.asarray(poses, float), np.asarray(rears, float)
    a = p[:-1, :2] if len(p) > 1 else p[:, :2]
    d = p[1:, :2] - a if len(p) > 1 else np.zeros_like(a)
    dd = (d * d).sum(axis=1)
    rel = q[:, None, :2] - a
    t = np.clip((rel * d).sum(axis=2) / np.where(dd > 0.0, dd, 1.0), 0.0, 1.0)
    off = np.hypot(*np.moveaxis(t[..., None] * d - rel, 2, 0))
    near = off <= off.min(axis=1, keepdims=True) + 1e-9  # (the rounding of the two ways of reckoning lies far inside)
    return [path_deviation(p, tuple(map(float, r)), np.flatnonzero(n)) for r, n in zip(q, near, strict=True)]


def geometry_key(hull, area, stand) -> str:
    """The B confirmation's geometry version (Codex 10b-2 impl round 1 P1-2): what the console drew and the operator
    confirmed, mm / mrad rounded."""
    vals = [round(float(v) * 1000) for v in (*hull, *area, *stand)]
    return hashlib.sha256(json.dumps(vals).encode()).hexdigest()[:16]


def widened_area(area, poses, footprint, grow_m: float = 0.0):
    """The confirmed area of a plan adopted on a confirmed preview: ``area`` (a Rectangle) widened, along its own
    axes, to the outline of every pose of the preview grown by ``grow_m`` -- the transmit gate's stopping reach, so a
    path that visits its own extremum still clears the per-piece sweep (Codex 10b-2 impl round 2 P2-4) -- one
    rectangle, drawn with the preview."""
    g = max(0.0, float(grow_m))
    pts = _all_corners(poses, footprint).reshape(-1, 2)
    c, s = math.cos(area.yaw_rad), math.sin(area.yaw_rad)
    a_p = (pts[:, 0] - area.x_m) * c + (pts[:, 1] - area.y_m) * s
    l_p = -(pts[:, 0] - area.x_m) * s + (pts[:, 1] - area.y_m) * c
    box = _rect_corners(area)
    a_b = (box[:, 0] - area.x_m) * c + (box[:, 1] - area.y_m) * s
    l_b = -(box[:, 0] - area.x_m) * s + (box[:, 1] - area.y_m) * c
    a = np.concatenate([a_p - g, a_p + g, a_b])
    l_ = np.concatenate([l_p - g, l_p + g, l_b])
    ma, ml = (a.min() + a.max()) / 2, (l_.min() + l_.max()) / 2
    return Rectangle(area.x_m + c * ma - s * ml, area.y_m + s * ma + c * ml, a.max() - a.min(), l_.max() - l_.min(),
                     area.yaw_rad)


def b_path_hash(poses) -> str:
    """A plan's identity for the operator's preview (mm / mrad rounding)."""
    q = np.round(np.asarray(poses, float) * 1000.0).astype(np.int64)
    return hashlib.sha256(q.tobytes()).hexdigest()[:16]


_AROUND = np.radians(np.arange(0.0, 360.0, 0.5))  # with the outline's own four directions, where its growth is sharpest


def sweep_reach(footprint, *, speed_mps: float, latency_s: float, decel_mps2: float, kappa_max_inv_m: float,
                margin_m: float = 0.0) -> float:
    """How far out of the outline a full stop may bring any part of it, whatever the steering does meanwhile
    (``b_sweep_refusal``'s bound): with ``s`` the axle's way (``stop_way``), the heading turns by at most ``s kappa`` and the
    axle moves at most ``s`` along the first heading and ``s^2 kappa / 2`` across it (``_stop_span``'s motions). The most the
    outline grows in any one direction: its hull then lies inside the outline grown by that much all round. The old bound,
    ``s (1 + r kappa)``, was how far one point may move: it had the tips' swing to the side come forward too, 0.31 m for 0.20
    (docs/plans/2026-12-31-narrow-aisle-approach.md)."""
    s = stop_way(speed_mps=speed_mps, latency_s=latency_s, decel_mps2=decel_mps2, margin_m=margin_m)
    turn = min(s * abs(float(kappa_max_inv_m)), math.pi)
    corners = _corners((0.0, 0.0, 0.0), footprint)
    r = np.hypot(corners[:, 0], corners[:, 1])
    off = np.abs((np.arctan2(corners[:, 1], corners[:, 0]) - _AROUND[:, None] + math.pi) % (2.0 * math.pi) - math.pi)
    grown = (r * np.cos(np.maximum(0.0, off - turn))).max(axis=1) - (r * np.cos(off)).max(axis=1)
    return float((grown + s * np.abs(np.cos(_AROUND)) + s * turn / 2.0 * np.abs(np.sin(_AROUND))).max()) + SHAPE_MISS_M


def stop_way(*, speed_mps: float, latency_s: float, decel_mps2: float, margin_m: float = 0.0) -> float:
    """The rear axle's way through the full stop."""
    v = abs(float(speed_mps))
    return v * float(latency_s) + (v * v / (2.0 * float(decel_mps2)) if v > 0.0 else 0.0) + max(0.0, float(margin_m))


SHAPE_MISS_M = 0.001  # what the turns sampled below miss (r (dyaw)^2 / 8: under 0.3 mm)


def _stop_span(poses, footprint, axis_yaw: float, s_m: float, kappa_max_inv_m: float) -> tuple:
    """(lowest, highest), one per pose, of the outline's corners along the direction ``axis_yaw`` over every pose a stop
    from there may pass: the heading turned by at most ``s kappa``, the axle at most ``s`` along the first heading and
    ``s^2 kappa / 2`` across it -- whatever the steering does meanwhile, forward, back or one after the other."""
    p = np.asarray(poses, float).reshape(-1, 3)
    turn = min(abs(float(s_m) * float(kappa_max_inv_m)), math.pi / 2)
    n = max(9, 2 * int(math.ceil(turn / 0.02)) + 1)
    rel = p[:, 2][:, None] - float(axis_yaw)
    yaw = rel + np.linspace(-turn, turn, n)[None, :]
    corners = np.array(_corners((0.0, 0.0, 0.0), footprint), float)
    along = np.cos(yaw)[..., None] * corners[:, 0] - np.sin(yaw)[..., None] * corners[:, 1]
    at = p[:, 0] * math.cos(axis_yaw) + p[:, 1] * math.sin(axis_yaw)
    move = float(s_m) * np.abs(np.cos(rel[:, 0])) + float(s_m) * turn / 2 * np.abs(np.sin(rel[:, 0])) + SHAPE_MISS_M
    return at + along.min(axis=(1, 2)) - move, at + along.max(axis=(1, 2)) + move


def _box_spans(poses, footprint, box: Rectangle, s_m: float, kappa_max_inv_m: float) -> list:
    """Per axis of ``box``: (the shape's lowest and highest from the box' centre along it, the box' half size)."""
    out = []
    for yaw, half in ((box.yaw_rad, box.length_m / 2), (box.yaw_rad + math.pi / 2, box.width_m / 2)):
        at = box.x_m * math.cos(yaw) + box.y_m * math.sin(yaw)
        low, high = _stop_span(poses, footprint, yaw, s_m, kappa_max_inv_m)
        out.append((low - at, high - at, half))
    return out


def _off_hull(poses, footprint, hull: Rectangle, s_m: float, kappa_max_inv_m: float) -> np.ndarray:
    """``stop_shape_clear`` of each pose."""
    apart = np.zeros(len(np.asarray(poses, float).reshape(-1, 3)), bool)
    for low, high, half in _box_spans(poses, footprint, hull, s_m, kappa_max_inv_m):
        apart |= (low > half) | (high < -half)
    return apart


def _in_area(poses, footprint, area: Rectangle, s_m: float, kappa_max_inv_m: float) -> np.ndarray:
    """``stop_shape_inside`` of each pose."""
    inside = np.ones(len(np.asarray(poses, float).reshape(-1, 3)), bool)
    for low, high, half in _box_spans(poses, footprint, area, s_m, kappa_max_inv_m):
        inside &= (low >= -half) & (high <= half)
    return inside


def stop_shape_clear(poses, footprint, hull: Rectangle, s_m: float, kappa_max_inv_m: float) -> bool:
    """Whatever stop begins at any of ``poses``, the outline stays off ``hull`` (docs/plans/2026-12-23-c-near-read.md 2).
    ``sweep_reach`` is the most it grows in any direction; this is the shape itself, at the same way, delay,
    deceleration, margin and steering. One side of the hull parts them, or it is refused (never less than it is)."""
    apart = _off_hull(poses, footprint, hull, s_m, kappa_max_inv_m)
    return bool(len(apart)) and bool(apart.all())


def stop_shape_inside(poses, footprint, area: Rectangle, s_m: float, kappa_max_inv_m: float) -> bool:
    """Whatever stop begins at any of ``poses``, the outline stays inside ``area``."""
    return bool(_in_area(poses, footprint, area, s_m, kappa_max_inv_m).all())


def shape_clear_leaving(poses, footprint, hull: Rectangle, s_m: float, kappa_max_inv_m: float) -> bool:
    """``stop_shape_clear`` of a way straight back, from its first pose clear of ``hull`` on, its last among them."""
    off = _off_hull(poses, footprint, hull, s_m, kappa_max_inv_m)
    return bool(off.any()) and bool(off[int(np.argmax(off)):].all())


def straight_free(start, to_m: float, footprint, hull: Rectangle, area: Rectangle, *, s_m: float, kappa_max_inv_m: float,
                  need_m: float, step_m: float = 0.005) -> tuple[float, str | None]:
    """(how far of ``to_m``, signed, the truck may go straight from ``start``, what ends it): at every ``step_m`` any stop
    stays off ``hull`` and inside ``area``, and the outline ``need_m`` off ``hull``. Straight back it only leaves the
    ``hull``, which is asked from the first pose clear of it on (``leaving``'s rule): a truck standing in what a stop there
    could reach backs out of it, and is not kept there (truck 2026-12-28). All poses at once: it is asked inside a control
    tick, where one after the other took 50 ms (UBAI 2026-12-24)."""
    x, y, yaw = (float(v) for v in start)
    way = np.linspace(0.0, to_m, 2 + int(math.ceil(abs(to_m) / step_m)))
    poses = np.stack((x + way * math.cos(yaw), y + way * math.sin(yaw), np.full(len(way), yaw)), axis=1)
    off = _off_hull(poses, footprint, hull, s_m, kappa_max_inv_m)
    inside = _in_area(poses, footprint, area, s_m, kappa_max_inv_m)
    sure = _apart_at_least(poses, footprint, hull) >= need_m  # a lower bound of the distance; the exact one where it is less
    d, out = 0.0, to_m > 0.0
    for i, f in enumerate(way):
        clear = off[i] and (sure[i] or fork_clearance(poses[i], footprint, hull) >= need_m)
        if out and not clear:
            return d, "hull_too_close"
        out = bool(clear)
        if not inside[i]:
            return (d if out else 0.0), "outside_area"
        if out:
            d = float(f)
    return (d, None) if out else (0.0, "hull_too_close")


def b_sweep_refusal(rear, footprint, hull: Rectangle | None, area: Rectangle, *, speed_mps: float, latency_s: float,
                    decel_mps2: float, kappa_max_inv_m: float, margin_m: float = 0.0) -> str | None:
    """Both blades (the whole outline) through the full stop (plan 10b-2, Codex rounds 10-18): the rear axle may
    travel ``s = v * latency + v^2 / (2 a)`` along an arc of curvature at most ``kappa_max`` (the steering interval,
    seeded at the mechanical limits), and no part of the outline comes farther out of it than ``sweep_reach``. Refused
    (``b_sweep_bound``) when that reach meets the target rectangle or leaves the confirmed area. No ``hull``: the area alone."""
    corners = _corners(rear, footprint)
    x0 = (rear.x_m, rear.y_m) if hasattr(rear, "x_m") else (float(rear[0]), float(rear[1]))
    reach = sweep_reach(footprint, speed_mps=speed_mps, latency_s=latency_s, decel_mps2=decel_mps2,
                        kappa_max_inv_m=kappa_max_inv_m, margin_m=margin_m)
    if hull is not None and not polygon_distance(corners, _rect_corners(hull)) > reach:
        return "b_sweep_bound"
    if not path_inside([(x0[0], x0[1], rear.yaw_rad if hasattr(rear, "yaw_rad") else float(rear[2]))], footprint,
                       area, margin_m=reach):
        return "b_sweep_bound"
    return None


@dataclass(frozen=True)
class BApproach:
    plan: MissionPlan
    straight_m: float
    warnings: tuple
    geometry: SyntheticMissionGeometry
    d_now_m: float
    blocking_pallets: tuple = ()  # plan 2026-12-17: the other pallets a failed plan's way goes through
    other_gaps: dict | None = None  # name -> the truck's smallest distance to it on the path (None: none were given)
    out_of_time: bool = False  # a way round the other pallets was still being looked for when its time ended
    back_off: dict | None = None  # the straight back from a start too close to the pallet (``_backs_off``)
    short_late: bool = False  # a shorter last straight was still being looked for when its share of the time ended
    shut: dict | None = None  # what stands in the last straight, where no way can end (``shut_by``)


def shut_by(grid, shut: dict) -> tuple | None:
    """(x, y) of what the map has in B's last straight, None: nothing. ``shut``: ``end`` the straight's end (x, y, yaw), ``back_m``
    its length, ``truck`` the outline (front, rear, half width), ``clearance_m`` (docs/plans/2026-12-29-goes-on-when-cleared.md)."""
    if grid is None:
        return None
    ij = np.argwhere(np.asarray(grid.occupied))
    x, y, yaw = (float(v) for v in shut["end"])
    front, rear, half = (float(v) + float(shut["clearance_m"]) for v in shut["truck"])
    c, s, cell = math.cos(yaw), math.sin(yaw), grid.resolution_m / 2
    long, mid = (front + rear + float(shut["back_m"])) / 2, (front - rear - float(shut["back_m"])) / 2
    dx = (ij[:, 0] + 0.5) * grid.resolution_m + grid.origin_x_m - x - mid * c  # from the middle of all the straight sweeps
    dy = (ij[:, 1] + 0.5) * grid.resolution_m + grid.origin_y_m - y - mid * s
    # as ``rectangle_hits_squares``, which the search goes by: what it would not hit is not told as in the way
    ex, ey, turned = abs(c) * long + abs(s) * half + cell, abs(s) * long + abs(c) * half + cell, cell * (abs(c) + abs(s))
    on = (np.abs(dx) <= ex) & (np.abs(dy) <= ey) & (np.abs(c * dx + s * dy) <= long + turned) & (np.abs(c * dy - s * dx) <= half + turned)
    if not on.any():
        return None
    dx, dy = dx[on], dy[on]
    k = int(np.argmin(np.hypot(dx - np.median(dx), dy - np.median(dy))))  # a cell of it, never the room between two
    return x + mid * c + float(dx[k]), y + mid * s + float(dy[k])


def plan_approach(scenario: TransportScenario, config=None, *, geometry: SyntheticMissionGeometry,
                  target_pickup: PalletSite, start_rear: Pose2D, c_stop_distance_m: float, lens_to_fork_tip_m: float,
                  pickup_bounds=None, occupancy=None, docking_occupancy=None, pickup_obstacle: Rectangle | None = None,
                  deadline=None, trace: list | None = None, others=(), truck_parts=None,
                  budget_s: float | None = None, relook_m: float | None = None, relook_bend: dict | None = None,
                  permit_clearance_m: float = 0.0, stop_clearance_m: float = 0.0, back_off_m: float = 0.0,
                  back_off_least: Rectangle | None = None, back_off_any: bool = False, read_half_rad: float | None = None, read_far: bool = False,
                  turns_s: float = 0.0, turns_straight_m: float = BACK_OFF_STRAIGHTS_M[0], farther_m: float = 0.0,
                  _straight_m: float | None = None) -> BApproach:
    """B's approach alone (the ``plan_approach`` worker job): ``plan_transport``'s approach search and straight to
    the C stop point, no stage after it. ``pickup_obstacle``: the range rectangle (the scenario's pickup otherwise).

    ``others`` (``other_pallets.OtherPallet``, with ``truck_parts``): the pallets seen beside the target. The straight
    at the target is judged by the truck's real outline alone; the search keeps clear of them
    (``other_pallets.search_rectangles``), and its way is judged by the real outline too. With no such way, the way
    there would be without them names the ones it touches (``blocking_pallets``), or is taken when it touches none.
    ``other_pallet_close`` warns a way that the observation's error could make touch.

    ``relook_m`` (docs/design/2026-12-22-c-relook-mission-path.md 2.4): C's relook move instead -- a straight from
    the start along its own heading, forward when positive, back when negative, on the same obstacles, range rectangle
    and other pallets; no search and no way round. ``relook_bend`` (docs/plans/2026-12-28-steered-step.md): a step forward
    steered instead, where everything on it stays clear, else that straight -- ``bend`` the two curvatures, and what the adoption
    asks of its poses: ``area`` (a rectangle), ``stop`` (the way through a stop, the largest curvature), ``need_m`` of the outline.

    ``permit_clearance_m`` > 0 (docs/plans/2026-12-25-return-in-narrow.md 6): searched at this clearance, the
    permission's own, where the planner's is wider; the pallet itself is kept as far from as before. The relook
    move keeps it to its sides alone, and before it (behind it, going back) what it kept. The worker asks it after both grids had no way at the planner's. ``stop_clearance_m`` over it: what the last straight
    keeps before the truck all the same, so that it is not stood short of its stop (plan 2026-12-29-leaves-a-wall).

    ``back_off_m`` > 0 (docs/plans/2026-12-27-too-close-start.md): a start the pallet's rectangle leaves no search from goes
    straight back first, at most this far, and the way is searched from there (``_backs_off``; ``back_off_least``: the
    pallet's rectangle at its smallest, None: no way without coming all the way out). Any other start: as before; ``back_off_any``:
    one that anything else shuts in goes back first as well.

    ``read_half_rad`` (docs/plans/2026-12-27-too-close-read-first.md): no search: such a start's straight back alone, on to where
    the pallet's whole face is within this angle of the lens' axis, or as far as there is room (``b_reads_first``): the camera
    reads the pallet there, and the way is asked anew from it. ``read_far``: past ``READ_BACK_FAR_M`` too, for a wall.

    ``turns_s`` > 0: a way of short turns (``spot_turn``) instead of the search's, looked for this long, on to a short last
    straight of ``turns_straight_m`` (``b_short_turns``). For after the search had none.

    ``farther_m`` > 0 (docs/plans/2026-12-29-lines-up-again.md): the last straight this much longer than the usual, for a start
    right before the pallet or one with the room for it before it; where that has no way, the way there would be without."""
    from forklift_core.planning import other_pallets as op

    ask = {k: v for k, v in locals().items() if k not in ("op", "scenario", "config", "farther_m", "_straight_m")}
    config = config if config is not None else make_transport_planner_config()
    start = Pose2D(float(start_rear.x_m), float(start_rear.y_m), float(start_rear.yaw_rad))
    probe = b_geometry(geometry, c_stop_distance_m=c_stop_distance_m, lens_to_fork_tip_m=lens_to_fork_tip_m,
                       straight_m=geometry.alignment_straight_m)
    d_now = lens_face_distance(probe, start, target_pickup, lens_to_fork_tip_m)
    straight, warnings = b_straight_m(d_now, c_stop_distance_m, geometry.alignment_straight_m)
    if _straight_m is not None:
        straight, warnings = float(_straight_m), ()
    elif farther_m > 0.0 and relook_m is None and read_half_rad is None and not turns_s > 0.0:
        far = float(geometry.alignment_straight_m) + float(farther_m)
        # on its way already (a stop's replan) it does not go back for the longer straight
        if warnings or b_straight_m(d_now, c_stop_distance_m, far)[0] >= far:
            if isinstance(deadline, (int, float)):  # half of what is left: the usual one is asked after it
                now = time.monotonic()
                ask["deadline"] = now + (deadline - now) / 2
            got = plan_approach(scenario, config, **ask, _straight_m=far)
            if got.plan.success:
                return got
    if turns_s > 0.0:
        straight = min(straight, float(turns_straight_m))
    geo = b_geometry(geometry, c_stop_distance_m=c_stop_distance_m, lens_to_fork_tip_m=lens_to_fork_tip_m,
                     straight_m=straight)

    backed: dict = {}

    def note(stage, result):
        if trace is not None:
            trace.append({"stage": stage, "status": result.status, "length_m": float(result.length_m),
                          "expansions": int(result.expanded_nodes)})
        return result

    timed = []  # the shorter last straights whose share of the time ended: told beside the answer, the asker's other tries come first

    def done(plan):
        warn = tuple(warnings)
        if plan.success and np.any(np.asarray(plan.approach.directions) < 0):
            warn = warn + ("b_reverse",)
        if plan.success and backed:
            warn = warn + ("b_backs_off",)
            if backed.get("reads"):
                warn = warn + ("b_reads_first",)
        if plan.success and turns_s > 0.0:
            warn = warn + ("b_short_turns",)
        return BApproach(plan, straight, warn, geo, d_now, back_off=dict(backed) if backed else None, short_late=bool(timed))

    props = scenario_props(scenario)
    more = getattr(scenario, "others", None)  # the map's, beside what B saw (the same names once)
    if more is not None:
        names = {o.name for o in others}
        others = (*others, *(o for o in more.on("approach") if o.name not in names))
        truck_parts = truck_parts or more.parts
    if relook_m is not None:
        return _relook_straight(start, float(relook_m), props, pickup_obstacle, scenario, geo,
                                pickup_bounds if pickup_bounds is not None else scenario.bounds,
                                min(config.clearance_m, geo.approach_gap_m / 2), occupancy, others, truck_parts, note,
                                done, relook_bend, permit_clearance_m)
    search_props = scenario_props(scenario, **_keepout_of(geo))
    pickup = site_poses(target_pickup, geo)
    pallet = pickup_obstacle if pickup_obstacle is not None else Rectangle(
        scenario.pickup.x_m, scenario.pickup.y_m, geo.pallet_depth_m, geo.pallet_width_m, scenario.pickup.yaw_rad)
    bounds = pickup_bounds if pickup_bounds is not None else scenario.bounds
    clearance = min(config.clearance_m, geo.approach_gap_m / 2)
    if 0.0 < permit_clearance_m < clearance:
        more = 2 * (clearance - permit_clearance_m)
        pallet = replace(pallet, length_m=pallet.length_m + more, width_m=pallet.width_m + more)
        clearance = float(permit_clearance_m)
        if back_off_least is not None:
            back_off_least = replace(back_off_least, length_m=back_off_least.length_m + more, width_m=back_off_least.width_m + more)
    approach_config = replace(config, clearance_m=clearance)

    def search(start, pallet, also, limit, to=pickup):
        ask = (start, to["prealign"], search_props + [pallet, *also], geo.unloaded_footprint, bounds, approach_config)
        if turns_s > 0.0:
            from forklift_core.planning import spot_turn

            return spot_turn.plan(*ask, occupancy=occupancy, deadline=op.sooner(time.monotonic() + turns_s, limit))
        return _search(*ask, occupancy=occupancy, deadline=op.sooner(deadline, limit))

    def too_near() -> bool:
        """The pallet itself is what the start is too near to, not a wall beside the truck."""
        return not polygon_distance(_corners(start, geo.unloaded_footprint), _rect_corners(pallet)) > clearance

    def reads():
        """The straight back alone, to where the lens has the whole face; shut in by something else, no farther than it reads (``read_far``:
        as far as that takes, the place on the map come up to again where it is not read)."""
        from forklift_core.planning.grid_collision import make_checker

        far = float(back_off_m) if read_far or too_near() else min(float(back_off_m), READ_BACK_FAR_M - d_now)
        if far <= 0.0:
            return done(MissionPlan(False, "approach:invalid_start"))
        whole = make_checker([*search_props, pallet], geo.unloaded_footprint, bounds, occupancy)
        off = None if whole.free((start.x_m, start.y_m, start.yaw_rad), clearance) else _backs_off(start, geo.unloaded_footprint, pallet, back_off_least, search_props, bounds, clearance, occupancy,
                         far, upto=lambda d: _sees(_reversed_by(start, d), target_pickup, geo, lens_to_fork_tip_m,
                                                                 float(read_half_rad)))
        if off is None or not off["length_m"] > 0.0:
            return done(MissionPlan(False, "approach:invalid_start"))
        backed.update(off, reads=True)
        back = note("approach_back", _straight_path(start, _reversed_by(start, off["length_m"]), -1))
        return done(MissionPlan(True, "approach_only", approach=back))

    def on_the_line(also):
        """Straight on to the stand from a start in line with it but for ``LINE_M`` and ``LINE_RAD``, those let out evenly on the
        way: it ends on the stand itself, as every way asked for again does. None: not so, or not free."""
        nonlocal straight, geo
        stand = pickup["approach"]
        c, s = math.cos(stand.yaw_rad), math.sin(stand.yaw_rad)
        dx, dy = stand.x_m - start.x_m, stand.y_m - start.y_m
        ahead, aside, turned = c * dx + s * dy, c * dy - s * dx, math.remainder(stand.yaw_rad - start.yaw_rad, math.tau)
        if ahead <= LINE_LEAST_M or abs(aside) > min(LINE_M, LINE_RAD * ahead) or abs(turned) > LINE_RAD:
            return None

        def part(f0, f1):
            a, b = (Pose2D(start.x_m + f * dx, start.y_m + f * dy, 0.0) for f in (f0, f1))
            got = _straight_path(a, b, 1)
            got.poses[:, 2] = start.yaw_rad + turned * np.linspace(f0, f1, len(got.poses))
            return got

        def free(path, what, body, grid):
            return collision_free_path(path.poses, what, body, bounds, margin_m=clearance, max_step_m=0.04, occupancy=grid)

        first = 1.0 - straight / ahead if ahead - straight > LINE_LEAST_M else 0.0
        last, fp = part(first, 1.0), geo.unloaded_footprint
        docking = docking_occupancy if docking_occupancy is not None else occupancy
        # each part on what its own search is judged on (the first with the props' keepout); before the stop its own room
        if not free(last, props + [pallet, *also], fp, docking):
            return None
        if stop_clearance_m > clearance and not free(
                last, props, replace(fp, front_m=fp.front_m + stop_clearance_m - clearance), docking):
            return None
        if first > 0.0:
            before = part(0.0, first)
            if not free(before, search_props + [pallet, *also], fp, occupancy):
                return None
            last = _append_straight(before, last)
        if others and op.touched(op.gaps(last.poses, truck_parts, others)):
            return None  # searched as before: a way may have a shorter straight
        if ahead < straight:  # it stands on its last straight already: what is behind it is not on the way
            straight = ahead
            geo = b_geometry(geometry, c_stop_distance_m=c_stop_distance_m, lens_to_fork_tip_m=lens_to_fork_tip_m, straight_m=ahead)
        note("approach_line", last)
        if trace is not None:
            trace[-1]["clearance_m"] = float(clearance)
        return done(MissionPlan(True, "approach_only", approach=last))

    usual = straight, geo

    def way(also=(), limit=None):
        nonlocal straight, geo
        straight, geo = usual  # what a way before this one took is that way's
        if read_half_rad is not None:
            return reads()
        if permit_clearance_m > 0.0 and _straight_m is None and not turns_s > 0.0:
            # what the search has to come back by is too little to steer by beside a wall (docs/plans/2026-12-31-way-in-without-a-way.md)
            line = on_the_line(also)
            if line is not None:
                return line
        approach, pallet_, to = note("approach_search", search(start, pallet, also, limit)), pallet, pickup
        if approach.status == "invalid_start" and back_off_m > 0.0 and (back_off_any or too_near()):
            off = _backs_off(start, geo.unloaded_footprint, pallet, back_off_least, search_props, bounds, clearance, occupancy,
                             float(back_off_m))
            if off is not None:
                end = _reversed_by(start, off["length_m"])
                # with little room behind, the last straight may be shorter, and with too little for that the stand is as
                # much nearer as the pallet's near side
                last, clip = straight, off["clip_m"]
                asks = [(x, clip) for x in (straight, *(x for x in BACK_OFF_STRAIGHTS_M if x < straight))]
                short = BACK_OFF_STRAIGHTS_M[-1]
                while asks[-1][1] + short + BACK_OFF_STEP_M <= off["clip_most_m"]:
                    asks.append((short, asks[-1][1] + short + BACK_OFF_STEP_M))
                if _straight_m is not None:
                    asks = asks[:1]  # the longer straight or none: the usual ones are asked after it
                for last, clip in asks:
                    pallet_ = clipped(pallet, clip)
                    to = site_poses(target_pickup, b_geometry(
                        geometry, c_stop_distance_m=c_stop_distance_m - clip, lens_to_fork_tip_m=lens_to_fork_tip_m,
                        straight_m=last))
                    rest = note("approach_search", search(end, pallet_, also, limit, to))
                    if rest.status != "invalid_goal":
                        break
                backed.update(off, status=rest.status, straight_m=last, clip_m=clip)
                approach = rest
                if rest.success and off["length_m"] > 0.0:
                    approach = _join_prefix(_straight_path(start, end, -1), rest, dict(off), "start_backoff")
        elif approach.status == "invalid_goal" and _straight_m is None and not turns_s > 0.0:
            # the usual straight begins where something stands (the other side of an aisle under 2.45 m): a shorter one to the same stop
            for last in (x for x in BACK_OFF_STRAIGHTS_M if x < straight):
                geo_ = b_geometry(geometry, c_stop_distance_m=c_stop_distance_m, lens_to_fork_tip_m=lens_to_fork_tip_m, straight_m=last)
                to = site_poses(target_pickup, geo_)  # none has room: what stands in the shortest is what is told
                # half of the asker's time that is left at most: its other tries come after these (a way's ``limit`` is a share already)
                now, until = time.monotonic(), deadline
                if until is not None:
                    until = now + (until.seconds if hasattr(until, "seconds") else float(until) - now) / 2
                rest = note("approach_search", search(start, pallet, also, op.sooner(until, limit), to))
                if rest.status == "timeout":
                    timed.append(last)
                elif rest.status != "invalid_goal" and (rest.success or approach.status == "invalid_goal"):
                    approach, straight, geo = rest, last, geo_
                if rest.success:
                    break  # else the shorter one, too
        if trace is not None:
            trace[-1]["clearance_m"] = float(approach_config.clearance_m)

        def no_way(status):
            shut = None
            if status in ("invalid_goal", "straight_collision"):
                fp = geo.unloaded_footprint
                shut = {"end": [to["approach"].x_m, to["approach"].y_m, to["approach"].yaw_rad], "clearance_m": approach_config.clearance_m,
                        "back_m": math.dist(*((to[k].x_m, to[k].y_m) for k in ("prealign", "approach"))),
                        "truck": [fp.front_m, fp.rear_m, fp.half_width_m]}
                at = shut_by(occupancy, shut)
                shut = None if at is None else {**shut, "at": list(at)}  # the map's bounds or a pallet: nothing in the map to point at
            return replace(done(MissionPlan(False, f"approach:{status}")), shut=shut)

        if not approach.success:
            return no_way(approach.status)
        tail = note("approach_straight", _straight_plan(
            to["prealign"], to["approach"], 1, props + [pallet_], geo.unloaded_footprint, bounds,
            approach_config.clearance_m, docking_occupancy if docking_occupancy is not None else occupancy))
        if tail.success and stop_clearance_m > approach_config.clearance_m:  # the pallet itself has its room above
            hull = replace(geo.unloaded_footprint, front_m=geo.unloaded_footprint.front_m + stop_clearance_m
                           - approach_config.clearance_m)
            tail = note("approach_stop", _straight_plan(
                to["prealign"], to["approach"], 1, props, hull, bounds, approach_config.clearance_m,
                docking_occupancy if docking_occupancy is not None else occupancy))
        if not tail.success:
            return no_way(tail.status)
        return done(MissionPlan(True, "approach_only", approach=_append_straight(approach, tail)))

    if not others:
        return way()
    if not truck_parts:
        raise ValueError("plan_approach: the other pallets need the truck's parts")

    def refused(status, clear, late=False):
        return replace(done(MissionPlan(False, status)), blocking_pallets=op.touched(clear), other_gaps=clear,
                       out_of_time=bool(late))

    ends = [pickup["prealign"], pickup["approach"]]
    clear = op.gaps([(p.x_m, p.y_m, p.yaw_rad) for p in ends], truck_parts, others)

    def judge(got):
        poses = got.plan.approach.poses
        gone = op.gaps(poses, truck_parts, others)
        if op.touched(gone):
            return {"blocking": gone}
        return {"close": True} if op.near(poses, truck_parts, others) else {}

    if op.touched(clear):  # every way ends on this straight, but one that backs off first or has no room for it, and takes a shorter one
        got = way() if back_off_m > 0.0 else None
        if got is None or (got.back_off is None and got.straight_m == usual[0]) or not got.plan.success or "blocking" in (met := judge(got)):
            return refused("approach:straight_collision", clear)
        return replace(got, warnings=got.warnings + (("other_pallet_close",) if met else ()),
                       other_gaps=op.gaps(got.plan.approach.poses, truck_parts, others))

    # ``budget_s``: the stop replan's share for the ways round them (3b-1; None: other_pallets.DETOUR_S)
    got, met, first = op.ways(way, lambda g: g.plan.success, judge, others, geo.unloaded_footprint,
                               (start, pickup["prealign"]), approach_config.clearance_m, budget_s=budget_s,
                               poses=lambda g: g.plan.approach.poses, parts=truck_parts)
    if got is None:
        return refused("approach:path_collision" if first is None or first.plan.success else first.plan.status,
                       met["blocking"], met.get("out_of_time"))
    if not got.plan.success:
        return replace(got, out_of_time=bool(met.get("out_of_time")))
    more = (("other_pallet_close",) if met.get("close") else ()) + (("platform_unseen_side",) if met.get("past") else ())
    return replace(got, warnings=got.warnings + more, other_gaps=op.gaps(got.plan.approach.poses, truck_parts, others))


BENT_LESS_M = 0.02  # 10 mm was the most in 13 refused of 60 (mock, 2026-12-29)


def _relook_bent(start, d, bend, props, pallet, geo, bounds, clearance_m, occupancy, others, truck_parts, side_m):
    """The step steered (``step_bend.way``), or None where anything on it is not clear: judged by the whole outline, whose
    tail swings out, and by all that its adoption asks. The pallets beside it by the truck's parts. ``side_m``: as
    ``_relook_straight``'s. ``d`` is as far as a stop's shape lets the truck go straight, and the corner of a turned outline is
    some mm nearer the pallet: up to ``BENT_LESS_M`` less is asked before it is None (docs/plans/2026-12-28-steered-step.md)."""
    from forklift_core.planning import other_pallets as op, step_bend
    from forklift_core.planning.geometry import collision_free_path
    from forklift_core.planning.hybrid_astar import PlanResult

    fp, stop = geo.unloaded_footprint, tuple(float(v) for v in bend["stop"])
    for less in (v for v in np.arange(0.0, BENT_LESS_M + 1e-9, 0.005) if v == 0.0 or d - v >= step_bend.LEAST_M):
        poses, kappas = step_bend.way((start.x_m, start.y_m, start.yaw_rad), bend["bend"], d - less)
        if stop_shape_clear(poses, fp, pallet, *stop):
            break
    area = Rectangle(*(float(v) for v in bend["area"]))
    past = replace(fp, front_m=fp.front_m + clearance_m - side_m)
    if not (collision_free_path(poses, [pallet], fp, bounds, margin_m=clearance_m, max_step_m=0.04)
            and collision_free_path(poses, props, past, bounds, margin_m=side_m, max_step_m=0.04, occupancy=occupancy)
            and fork_clearance(poses[-1], fp, pallet) >= float(bend["need_m"])
            and stop_shape_clear(poses, fp, pallet, *stop) and stop_shape_inside(poses, fp, area, *stop)
            and not (others and truck_parts and op.touched(op.gaps(poses, truck_parts, others)))):
        return None
    return PlanResult(True, "success", poses, np.ones(len(poses), dtype=np.int8), kappas, float(d - less), 0)


def _relook_straight(start, d, props, pickup_obstacle, scenario, geo, bounds, clearance_m, occupancy, others, truck_parts,
                     note, done, bend=None, permit_clearance_m=0.0):
    """``plan_approach``'s relook branch: ``d`` m straight from ``start`` (+ forward, - back). Straight ahead the tail only
    passes where the body stood, so the way is judged from the rear axle on: the grown marks of something 0.12 m behind
    the tail reached into it and kept the truck from going forward. Straight back the front keeps no clearance.
    ``permit_clearance_m`` > 0, under the clearance: kept to its sides instead, off all but the pallet
    (docs/plans/2026-12-29-leaves-a-wall.md)."""
    from forklift_core.planning import other_pallets as op

    if not math.isfinite(d) or d == 0.0:
        raise ValueError("relook_m: a finite, non-zero distance")
    pallet = pickup_obstacle if pickup_obstacle is not None else Rectangle(
        scenario.pickup.x_m, scenario.pickup.y_m, geo.pallet_depth_m, geo.pallet_width_m, scenario.pickup.yaw_rad)
    side = min(permit_clearance_m, clearance_m) if permit_clearance_m > 0.0 else clearance_m
    if bend is not None and d > 0:
        path = _relook_bent(start, d, bend, props, pallet, geo, bounds, clearance_m, occupancy, others, truck_parts, side)
        if path is not None:
            got = done(MissionPlan(True, "approach_only", approach=note("relook_bent", path)))
            return replace(got, other_gaps=op.gaps(path.poses, truck_parts, others)) if others else got
    goal = Pose2D(start.x_m + d * math.cos(start.yaw_rad), start.y_m + d * math.sin(start.yaw_rad), start.yaw_rad)
    fp = geo.unloaded_footprint
    # (the check grows the shape by its margin again)
    fp = replace(fp, rear_m=0.0) if d > 0 else replace(fp, front_m=max(0.0, fp.front_m - clearance_m))
    way = 1 if d > 0 else -1
    path = _straight_plan(start, goal, way, [pallet], fp, bounds, clearance_m)
    if path.success:  # as far as before to where it goes; the sides alone keep less
        end = "front_m" if d > 0 else "rear_m"
        fp = replace(fp, **{end: getattr(fp, end) + clearance_m - side})
        path = _straight_plan(start, goal, way, props, fp, bounds, side, occupancy)
    note("relook_straight", path)
    if not path.success:
        return done(MissionPlan(False, f"approach:{path.status}"))
    got = done(MissionPlan(True, "approach_only", approach=path))
    if others:
        if not truck_parts:
            raise ValueError("plan_approach: the other pallets need the truck's parts")
        gaps = op.gaps(path.poses, truck_parts, others)
        if op.touched(gaps):
            return replace(done(MissionPlan(False, "approach:path_collision")), blocking_pallets=op.touched(gaps),
                           other_gaps=gaps)
        return replace(got, other_gaps=gaps)
    return got


__all__ = ["BOUND_KEYS", "B_MIN_STRAIGHT_M", "BApproach", "Rectangle", "b_clearance", "b_envelope", "b_geometry",
           "b_straight_m", "b_sweep_refusal", "clipped", "leaving", "fork_clearance", "lens_face_distance", "path_deviation", "path_inside", "plan_approach",
           "b_path_hash", "polygon_distance", "range_rectangle", "stop_shape_clear", "stop_shape_inside", "stop_way"]
