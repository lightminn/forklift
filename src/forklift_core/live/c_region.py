"""10b-3a-ii (docs/plans/2026-12-06-recognition-bc-open.md; design docs/design/2026-12-04-real-recognition-bc.md 5.3):
what a C registration freezes besides its pose.

- ``c_region``: the registered pallet outline under the face pose's uncertainty (the recognition term, the drift with
  the design's 10 mm / 0.5 deg floor), grown by the rasterizer's own margin (``raster_margin_m``). It is
  the C confirmation's rectangle and, in 10b-3b, the insert exemption and the bound the projected footprint is held to
  (``c_region_exceeded``).
- the nominal fork budget: the recognition, drift and tracker terms against the nominal fit's ``m_eff`` at the
  front-face plane (``fork_trial.lateral_fits``'s form). A shortfall or a term that cannot be computed is the warning
  ``d7_budget`` -- never a refusal (user principle 2026-12-05); the physical gates are 10b-3b's.

Pure functions; nothing here reads a clock."""

from __future__ import annotations

import dataclasses
import math

import numpy as np

from forklift_core.live import fork_trial as ft
from forklift_core.live.recognition_worker import compose
from forklift_core.perception.obstacle_grid import _reach_offsets

GAP_WARN_M = 0.025                       # plan 2026-12-21 2.3: a fit with less room than this is warned, not refused
DRIFT_FLOOR_M = 0.010                    # design 5.3: the drift allowance frozen into the region, at least
DRIFT_FLOOR_RAD = math.radians(0.5)
# how much farther than it stands the camera reads the face, by the lens's distance to it (m, m): the most over the D435i
# captures of 2026-10-16 against the tape (docs/validation/2026-12-23-c-start-from-stand/README.md)
READ_FAR_M = ((0.5, 1.0, 1.5), (0.022, 0.037, 0.077))
APPROACH_GAP_M = 0.10                    # the tips' nominal standoff before the face at the insertion start (5.3)
# the approach tracker's arrival tolerances, the nominal tracker terms until row 12b is measured: the mission core
# builds every non-observe tracker with position_tolerance_m 0.008 and the approach's yaw tolerance 0.02 rad, and the
# insertion starts from the pose it counts as arrived (tools/bundled_pallet_model.py APPROACH_ARRIVE_M / _YAW_RAD)
TRACKER_LATERAL_M = 0.008
# 10b-3b (lead 2026-12-06): the odometry terms over the C route have no measurement yet -- stated nominal values the
# mission carries with ``c_odom_terms_nominal``; never a refusal by themselves (a measured value replaces them)
E_REL_NOMINAL_RAD = math.radians(1.0)    # odometry yaw over the C route
DPSI_CMD_NOMINAL_RAD = 0.005             # yaw in a command's life
E_LAT_NOMINAL_M = 0.010                  # odometry lateral error
E_ALONG_NOMINAL_M = 0.010                # odometry along error
TRACKER_YAW_RAD = 0.02
YAW_STEPS = 41                           # the face yaw sampled over its error (a corner is not monotonic in yaw)
PAD_M = 1e-4                             # what the sampling may miss, at a few degrees of yaw: far below this
SEARCH_POINTS = 2001                     # the raster radius search: points per interval refined
SEARCH_TOL_M = 1e-9                      # ... down to this width (the radius is exact to it)
SEARCH_BUDGET = 64                       # intervals refined at most; past it an interval counts at its upper end
SUCCESSORS = 64                          # floats above a level top checked one by one before the radius snaps to it
# what ``_marks`` may add to a hit's rear distance by computing it from map coordinates (a few ulps of a coordinate:
# 1e-13 m at 100 m); the bound takes 1e-9 m, so a radius tied with a level top within it counts on the level above
ROUNDOFF_M = 1e-9


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _finite(name: str, v) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(f"{name}: expected a finite number, got {v!r}")
    return float(v)


def recognition_term(spread, decision: dict, *, axes_turn_rad: float) -> tuple:
    """(lateral, along, yaw rad) of the recognition in the chosen face's axes: each component the vote spread or the
    decision's spread limit (``c_spread_lateral_m`` / ``_along_m`` / ``_deg``), whichever is wider -- a narrow spread
    of a few frames is no tighter bound than the limit the decision judges with. The spread is measured in B's window
    axes; turned by ``axes_turn_rad`` into the face's it is never smaller (|a| cos t + |l| sin t)."""
    lim = (float(decision["c_spread_lateral_m"]), float(decision["c_spread_along_m"]),
           math.radians(float(decision["c_spread_deg"])))
    got = (0.0, 0.0, 0.0) if spread is None else (float(spread[0]), float(spread[1]), math.radians(float(spread[2])))
    lat, along, yaw = (max(abs(g), m) for g, m in zip(got, lim, strict=True))
    c, s = abs(math.cos(axes_turn_rad)), abs(math.sin(axes_turn_rad))
    return lat * c + along * s, along * c + lat * s, yaw


def drift_term(face_odom, corr_a, corr_b) -> tuple:
    """(lateral, along, yaw rad) the face moved between two corrections (``corr_a`` the observation's, ``corr_b`` the
    registration's): the signed displacement projected onto the face's axes under ``corr_b`` -- the registered axes
    the region and the budget are drawn in -- before the magnitudes are taken (Codex 3a-ii impl round 1 P2)."""
    fa, fb = compose(corr_a, face_odom), compose(corr_b, face_odom)
    c, s = math.cos(fb[2]), math.sin(fb[2])
    dx, dy = fb[0] - fa[0], fb[1] - fa[1]
    return abs(-s * dx + c * dy), abs(c * dx + s * dy), abs(_wrap(fb[2] - fa[2]))


def pose_error(recog, drift) -> tuple:
    """The face pose's uncertainty the region is drawn for: the recognition term plus the drift, the drift taken at
    least the design's allowance (10 mm, 0.5 deg) so a correction after the registration has room (Codex plan P2)."""
    return (float(recog[0]) + max(float(drift[0]), DRIFT_FLOOR_M), float(recog[1]) + max(float(drift[1]), DRIFT_FLOOR_M),
            float(recog[2]) + max(float(drift[2]), DRIFT_FLOOR_RAD))


def pose_rect(face, depth_m: float, width_m: float, *, lateral_m: float, along_m: float, yaw_rad: float,
              pad_m: float = PAD_M) -> tuple:
    """The rectangle (cx, cy, length, width, yaw) in the registered face's axes holding the outline (face plane to
    ``depth_m`` behind it, +-``width_m``/2) of every face pose within +-``along_m`` / +-``lateral_m`` of the registered
    face (its own axes) and turned about the face by up to +-``yaw_rad``: the yaw pivots on the face, as recognition
    measures it, not on the centre (Codex plan P2). Its own centre, so an asymmetric bound is kept."""
    x, y, yaw = (_finite("face", v) for v in face)
    depth, width = _finite("depth_m", depth_m), _finite("width_m", width_m)
    da, dl, dpsi = (abs(_finite(n, v)) for n, v in (("along_m", along_m), ("lateral_m", lateral_m),
                                                    ("yaw_rad", yaw_rad)))
    if depth <= 0 or width <= 0 or dpsi >= math.pi / 2:
        raise ValueError("depth and width must be positive and the yaw error under 90 deg")
    us, vs = [], []
    psis = [0.0] if dpsi == 0 else [-dpsi + 2 * dpsi * k / (YAW_STEPS - 1) for k in range(YAW_STEPS)]
    for psi in psis:
        c, s = math.cos(psi), math.sin(psi)
        for u in (0.0, depth):
            for v in (-width / 2, width / 2):
                ru, rv = c * u - s * v, s * u + c * v
                for a in (-da, da):
                    for b in (-dl, dl):
                        us.append(a + ru)
                        vs.append(b + rv)
    u0, u1, v0, v1 = min(us) - pad_m, max(us) + pad_m, min(vs) - pad_m, max(vs) + pad_m
    uc, vc = (u0 + u1) / 2, (v0 + v1) / 2
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * uc - s * vc, y + s * uc + c * vc, u1 - u0, v1 - v0, yaw)


def level_top(n: int, quantum: float) -> float:
    """The largest float ``r`` the grid's own quantizer (``_mark_disks``: ``ceil(r / quantum) * quantum``) puts on level
    ``n`` -- not ``n * quantum``, which in floating point may already round to ``n + 1`` (Codex 3a-ii impl round 5 P2:
    ``3 * 0.0125`` is 0.037500000000000006)."""
    r = n * quantum
    while math.ceil(r / quantum) > n:
        r = math.nextafter(r, -math.inf)
    while math.ceil(math.nextafter(r, math.inf) / quantum) <= n:
        r = math.nextafter(r, math.inf)
    return r


def _largest_consistent_radius(radii, top: float, quantum: float) -> float:
    """The largest ``radii(x)`` over ``0 <= x <= top`` with ``x <= radii(x)``, ``radii`` vectorised and monotone
    non-decreasing in ``x`` (it jumps at the A2 bound's steps), bounded above to ``SEARCH_TOL_M`` and resolved against
    the ``quantum`` (the quarter cell the grid rounds to) it may straddle (Codex 3a-ii impl rounds 3-4 P2: a bound
    past a level boundary rounds a whole level up). Scanned from the right: a consistent point is the last one, so
    its radius is the largest; between two points a consistent x needs ``radii(right) > left`` and has a radius below
    ``right`` when ``right`` is not consistent -- such an interval is refined, and one narrower than the tolerance
    (or past the refinement budget) counts at ``right`` unless none of it can exceed the top of the level just
    under ``right`` (``level_top``, the grid's own quantizer; impl round 5 P2)."""
    budget = [SEARCH_BUDGET]

    def at(x: float) -> float:
        return float(np.asarray(radii(np.array([x])), dtype=float)[0])

    def settle(lo: float, hi: float) -> float:
        b = level_top(math.ceil(hi / quantum) - 1, quantum)  # the top of the level just under ``hi``
        # every x in (lo, hi) at or below b has a radius <= radii(b) <= b; one above b would need radii to gain at
        # least its own distance from b, which a rise over (b, hi) smaller than (hi - b) rules out (the grid's
        # bounds are piecewise linear with sub-unit slope between steps of millimetres) -- in real arithmetic. In
        # the floats ``radii`` is evaluated in (the production order), a tie at b can leave the next floats
        # consistent too (Codex 3a-ii impl round 6 P2): the first ``SUCCESSORS`` above b are checked one by one, so
        # the snap never drops a consistent read on the higher level
        if not (lo <= b < hi and at(b) <= b and at(hi) - at(b) < hi - b):
            return hi
        x = b
        for _ in range(SUCCESSORS):
            x = math.nextafter(x, math.inf)
            if x >= hi:
                break
            if x <= at(x):
                return hi
        return b

    def search(lo: float, hi: float):
        xs = np.linspace(lo, hi, SEARCH_POINTS)
        rs = np.asarray(radii(xs), dtype=float)
        ok = xs <= rs
        for j in range(len(xs) - 1, -1, -1):
            if j < len(xs) - 1 and not ok[j + 1] and rs[j + 1] > xs[j]:
                if xs[j + 1] - xs[j] <= SEARCH_TOL_M or budget[0] <= 0:
                    return settle(float(xs[j]), float(xs[j + 1]))
                budget[0] -= 1
                got = search(float(xs[j]), float(xs[j + 1]))
                if got is not None:
                    return got
            if ok[j]:
                return float(rs[j])
        return None

    got = search(0.0, float(top))
    if got is None:
        raise ValueError("no consistent raster radius")  # x = 0 always is: radii(0) >= 0
    return got


def raster_margin_m(config, *, rho_m: float, range_m: float, lidar_m: float) -> dict:
    """How far beyond an object's true outline the obstacle grid (``config``: its ``GridConfig``) can mark OCCUPIED,
    for a hit ``rho_m`` from the rear axle and ``range_m`` from the laser (both of the true point) at the oldest age a
    hit is kept (``occupied_max_age_s``). The placement radius ``r`` is ``ObstacleGrid._marks``' own (the odometry
    bound plus ``2 rho sin(psi/2)`` plus ``sensor_bound_at`` once), evaluated at the *measured* hit, and the grid takes
    the truth to lie within it: a hit displaced ``x`` is consistent while ``x <= r(min(rho + x, max_mark_m + lidar_m),
    min(range + x, max_mark_m))``. ``r`` is the largest radius of any consistent read (Codex 3a-ii plan round 2 P2,
    impl round 1 P2: a fixed point reached from the truth stops on the short side of an A2 step, while a longer read
    the bound still covers has a step larger radius), found to ``SEARCH_TOL_M`` (impl round 3 P2). No read past
    ``max_mark_m`` marks, so the measured range is capped there and the measured hit's distance from the rear axle at
    ``max_mark_m`` plus the largest LiDAR offset ``lidar_m`` -- a nearer point read long keeps its own displacement
    (impl round 2 P2), and the radius stays finite whatever the heading bound (impl round 3 P2). ``_mark_disks`` rounds ``r`` up to a quarter
    cell and marks every cell ``_reach_offsets`` names -- the farthest corner of those cells from a hit anywhere in its
    own cell is ``far_m``. The margin is ``r + far_m``: a rectangle grown by it holds every cell the grid marks for
    that object, under the exemption's all-four-corners rule (design 5.3; Codex plan check P2). The grid's code is
    read, not copied. Inputs it cannot judge raise."""
    rho, rng, lid = float(rho_m), float(range_m), float(lidar_m)
    if not all(math.isfinite(v) and v >= 0.0 for v in (rho, rng, lid)):
        raise ValueError(f"rho_m, range_m and lidar_m must be finite and >= 0, got {rho_m!r}, {range_m!r}, {lidar_m!r}")
    bound = config.error.at(config.occupied_max_age_s)
    if bound is None:
        raise ValueError("occupied_max_age_s is past the age table")
    e, psi = bound

    cap = float(config.max_mark_m)  # a read past it marks nothing: the bound is never taken beyond it
    rho_cap = cap + lid  # nor is a marked hit farther than that from the rear axle
    def radii(x):
        # ``_marks``' own arithmetic and order: r_odo (= e at rho 0) + the range bound + 2 rho sin(psi / 2), its rho
        # computed from map coordinates and so up to ``ROUNDOFF_M`` over the cap (Codex 3a-ii impl round 7 P2); the
        # measured range is the scan's own number, compared with the cap as it is
        bound_ = np.asarray(config.sensor_bound_at(np.minimum(rng + x, cap)), dtype=float)
        return e + bound_ + 2 * (np.minimum(rho + x, rho_cap) + ROUNDOFF_M) * np.sin(psi / 2)

    # no radius above it, so no consistent x (a femtometre for the evaluation order)
    top = (e + float(config.sensor_bound_at(np.array(cap))) + 2 * (rho_cap + ROUNDOFF_M) * math.sin(psi / 2)
           + 1e-15)
    res = config.resolution_m
    r = _largest_consistent_radius(radii, top, res / 4)
    level = math.ceil(r / (res / 4)) * (res / 4)
    offsets = _reach_offsets(level / res)
    far = float(np.max(np.hypot((np.abs(offsets[:, 0]) + 1) * res, (np.abs(offsets[:, 1]) + 1) * res)))
    return {"radius_m": float(r), "level_m": float(level), "far_m": far, "margin_m": float(r + far),
            "age_s": float(config.occupied_max_age_s), "rho_m": rho, "range_m": rng}


def grow(rect, margin_m: float) -> tuple:
    """The rectangle grown by ``margin_m`` on every side."""
    cx, cy, length, width, yaw = (float(v) for v in rect)
    m = _finite("margin_m", margin_m)
    return (cx, cy, length + 2 * m, width + 2 * m, yaw)


def far_corner_m(rect, point) -> float:
    """The largest distance from ``point`` (x, y) to a corner of the rectangle."""
    cx, cy, length, width, yaw = (float(v) for v in rect)
    c, s = math.cos(yaw), math.sin(yaw)
    return max(math.hypot(cx + c * u - s * v - point[0], cy + s * u + c * v - point[1])
               for u in (-length / 2, length / 2) for v in (-width / 2, width / 2))


def nearer_m(rect, moved) -> float:
    """How much farther out (towards the truck, along ``rect``'s own axis) the rectangle reaches once ``moved`` (a map
    pose change, x y yaw) has taken it: its near corner's, turned or not; <= 0 when it went away."""
    cx, cy, length, width, yaw = (float(v) for v in rect)
    c, s = math.cos(yaw), math.sin(yaw)
    near = []
    for u in (-length / 2, length / 2):
        for v in (-width / 2, width / 2):
            x, y, _ = compose(moved, (cx + c * u - s * v, cy + s * u + c * v, yaw))
            near.append(c * (x - cx) + s * (y - cy))
    return -length / 2 - min(near)


def lens_to_face_m(rear, camera_xy, face) -> float:
    """The lens's distance to the face's plane, along the face's axis: ``rear`` the axle's pose, ``camera_xy`` (m ahead,
    m to the left) the lens from it."""
    return -relative_pose(compose(rear, (float(camera_xy[0]), float(camera_xy[1]), 0.0)), face)[0]


def approach_rect(rect, lens_to_face_m: float, along_m: float) -> tuple:
    """What the approach keeps the truck off: the outline under the pose's error (``pose_rect``), its near edge brought
    towards the truck by what a face read from ``lens_to_face_m`` may stand nearer (``READ_FAR_M``) past the reading's own
    along term ``along_m``. The region the insert clears (``grow``) is no obstacle: it holds the grid's spread too."""
    cx, cy, length, width, yaw = (float(v) for v in rect)
    more = max(0.0, float(np.interp(_finite("lens_to_face_m", lens_to_face_m), *READ_FAR_M)) - _finite("along_m", along_m))
    return (cx - more / 2 * math.cos(yaw), cy - more / 2 * math.sin(yaw), length + more, width, yaw)


def region_front_offset_m(rect, centre_pose, depth_m: float) -> float:
    """How far the region's near edge (the side the truck comes from, along the rectangle's axis) stands in front of
    the registered face -- the face being ``depth_m``/2 behind the pallet centre ``centre_pose`` (x, y, yaw) along its
    yaw; 10b-3b's grid gap is measured from the face (Codex 3b-1 impl P2-1)."""
    cx, cy, length, _, yaw = (float(v) for v in rect)
    x, y, pyaw = (float(v) for v in centre_pose)
    fx, fy = x - float(depth_m) / 2 * math.cos(pyaw), y - float(depth_m) / 2 * math.sin(pyaw)
    u_face = (fx - cx) * math.cos(yaw) + (fy - cy) * math.sin(yaw)
    return max(0.0, u_face + length / 2)


def inside(outer, inner, tol_m: float = ROUNDOFF_M) -> bool:
    """Whether every corner of the rectangle ``inner`` lies inside the rectangle ``outer`` (edges included)."""
    cx, cy, length, width, yaw = (float(v) for v in outer)
    c, s = math.cos(yaw), math.sin(yaw)
    ix, iy, il, iw, iyaw = (float(v) for v in inner)
    ci, si = math.cos(iyaw), math.sin(iyaw)
    for u in (-il / 2, il / 2):
        for v in (-iw / 2, iw / 2):
            dx, dy = ix + ci * u - si * v - cx, iy + si * u + ci * v - cy
            if abs(c * dx + s * dy) > length / 2 + tol_m or abs(-s * dx + c * dy) > width / 2 + tol_m:
                return False
    return True


def transition_check(frozen: dict, *, face_odom, correction, placed, config, lidar_m: float, depth_m: float,
                     width_m: float) -> dict:
    """10b-3b-2 (plan "The check", design 5.3): ``c_region`` judged on the current data at C's insert transition and
    first insert write. ``frozen``: the registration's region record (``rect``, ``recognition``, ``allowance``,
    ``correction``, ``sized_for``); ``correction``: the applied map <- odom correction now; ``placed``: the installed
    snapshot's placed scans ((x, y, yaw, age) in the map; None: the worker could not give them). Two comparisons:
    the correction since the registration moves the face by no more than the frozen ``allowance`` per component, and
    the current outline (the face re-projected now, under the recognition's error) grown by the raster margin the
    placed scans need now -- their farthest rear-to-corner distance, never past ``sized_for`` -- lies inside the
    frozen rectangle. {"why": None | "c_region_exceeded" | "c_region_unknown", "detail", the numbers}."""
    out: dict = {"why": None, "detail": None}
    if placed is None:
        return {**out, "why": "c_region_unknown", "detail": "placed_scans"}
    drift = drift_term(face_odom, frozen["correction"], correction)
    out["drift"] = [float(v) for v in drift]
    allowance = [float(v) for v in frozen["allowance"]]
    if any(d > a + ROUNDOFF_M for d, a in zip(drift, allowance, strict=True)):
        return {**out, "why": "c_region_exceeded", "detail": "allowance"}
    recog = [float(v) for v in frozen["recognition"]]
    rect = pose_rect(compose(correction, face_odom), depth_m, width_m, lateral_m=recog[0], along_m=recog[1],
                     yaw_rad=recog[2])
    margin = 0.0
    if placed:
        rho = max(far_corner_m(rect, (float(p[0]), float(p[1]))) for p in placed)
        age = max(float(p[3]) for p in placed)
        sized = frozen["sized_for"]
        out.update(rho_m=rho, age_s=age)
        if rho > float(sized["rho_m"]) + ROUNDOFF_M or age > float(sized["age_s"]) + ROUNDOFF_M:
            return {**out, "why": "c_region_exceeded", "detail": "sized_for"}
        try:
            margin = raster_margin_m(config, rho_m=rho, range_m=rho + float(lidar_m),
                                     lidar_m=float(lidar_m))["margin_m"]
        except ValueError:
            return {**out, "why": "c_region_unknown", "detail": "raster"}
    grown = grow(rect, margin)
    out.update(margin_m=float(margin), footprint=[float(v) for v in grown])
    if not inside(frozen["rect"], grown):
        return {**out, "why": "c_region_exceeded", "detail": "outside"}
    return out


def relative_pose(rear, face) -> tuple:
    """(along, lateral, yaw) of the rear axle in the face's axes: along < 0 before the face plane, lateral to the
    left of the pallet's centre line, yaw the truck's heading less the face's."""
    fx, fy, fyaw = (float(v) for v in face)
    dx, dy = float(rear[0]) - fx, float(rear[1]) - fy
    c, s = math.cos(fyaw), math.sin(fyaw)
    return c * dx + s * dy, -s * dx + c * dy, _wrap(float(rear[2]) - fyaw)


def fit_check(fit, *, rear, face, recog, envelope=(0.0, 0.0)) -> dict:
    """10b-3b-2 (plan "Refusal inputs"): the measured fork fit of the truck at ``rear`` against the pallet face
    ``face`` (map, the face's centre on its plane, yaw into the pallet). The truck's centre line meets the face plane
    at ``offset`` (the measured yaw's); the depth line's yaw is taken at both ends of the interval ``yaw_rel`` +-
    (the recognition's yaw + the envelope's), each judged by ``fork_trial.lateral_fits`` with the lateral budget = the recognition's lateral + the
    envelope's (``envelope``: (lateral m, yaw rad) the residual and candidate output may still move the truck; zero
    at a proven stand). Measured terms only -- the nominal odometry terms are the budget's warning, never here.
    {"why": None | "lateral" | "yaw", "offset_m", "yaw_rad", the interval}."""
    along, lateral, yaw = relative_pose(rear, face)
    reach = -along  # the face plane ahead of the rear axle
    lat_env, yaw_env = (abs(float(v)) for v in envelope)
    half = abs(float(recog[2])) + yaw_env
    cap = math.radians(ft.YAW_MAX_DEG)
    e_along = abs(float(recog[1]))
    # the face's along error moves the plane the centre line crosses: tan of the largest relative yaw the stop pose
    # can have (measured + recognition + envelope) x that error sideways (Codex r3; 3b-2 r1 P1: at the stop pose)
    budget = abs(float(recog[0])) + lat_env + math.tan(min(abs(yaw) + half, cap)) * e_along
    # a turn the envelope still allows swings the crossing point over the distance to the face plane -- the plane
    # up to the along error farther
    budget += math.tan(min(yaw_env, cap)) * (max(0.0, reach) + e_along)
    ends = [yaw - half, yaw + half]
    out = {"why": None, "along_m": along, "offset_m": lateral, "yaw_rad": yaw, "yaw_interval_rad": ends,
           "budget_m": budget}

    # where the centre line meets the face plane is the measured pose's (the recognition's yaw error turns the face
    # about its centre, not the truck); the interval's ends turn the blades along the depth line
    if not abs(math.degrees(yaw)) < ft.YAW_MAX_DEG:
        return {**out, "why": "yaw"}
    off = ft.offset_at_face_m(lateral, yaw_deg=math.degrees(yaw), reference_to_face_m=reach)
    out["offset_at_face_m"] = off

    def fits(y, b):
        if not abs(math.degrees(y)) < ft.YAW_MAX_DEG:
            return False
        return ft.lateral_fits(fit, offset_m=off, yaw_deg=math.degrees(y), budget_m=b)

    if fit is None:
        return {**out, "why": "lateral"}  # nothing to judge with is never a pass (lateral_fits' rule)
    if all(fits(y, budget) for y in ends):
        # the narrowest gap left over the budget at either end (plan 2026-12-21 2.3: under GAP_WARN_M it is warned)
        if fit.ready and fit.m_eff_m is not None:
            out["gap_m"] = min(ft.insert_gap_m(fit, offset_m=off, yaw_rad=y, budget_m=budget) for y in ends)
        return out
    straight_ = ft.lateral_fits(fit, offset_m=off, yaw_deg=0.0, budget_m=budget)
    return {**out, "why": "yaw" if straight_ else "lateral"}


def physical_reach_m(target_m: float, *, recog, drift, tracker: dict, blades) -> float:
    """10b-3b (Codex 3b-1 impl r2 P2-2): both blades' deepest point into the pallet at adoption, independent of the
    nominal budget and the approach gap -- ``fork_trial.max_reach_m`` with along = recognition + drift + the stop
    error, the yaw = recognition + drift + the tracker's, the lateral offset = recognition + drift + the tracker's;
    a term missing counts zero and no blades count no corner (a lower bound: what it refuses is past the depth for
    certain)."""
    def comp(t, i):
        return 0.0 if t is None else abs(float(t[i]))

    along = comp(recog, 1) + comp(drift, 1) + abs(float(tracker.get("stop_m") or 0.0))
    yaw = comp(recog, 2) + comp(drift, 2) + abs(float(tracker.get("yaw_rad") or 0.0))
    lateral = comp(recog, 0) + comp(drift, 0) + abs(float(tracker.get("lateral_m") or 0.0))
    corner = 0.0 if blades is None else ft.outer_corner_m(blades)
    return float(target_m) + along + (corner + lateral) * math.sin(min(yaw, math.pi / 2))


def c_budget(fit, *, recog, drift, tracker: dict, axle_to_fork_tip_m: float, target_m: float, blades,
             approach_gap_m: float = APPROACH_GAP_M) -> dict:
    """The nominal fork budget at the insertion start (design 5.3 in a live form): at the front-face plane,
    ``budget`` = recognition lateral + drift lateral + the tracker's lateral tolerance + the tracker's yaw carried
    from the rear axle to the face (``d_start`` = axle to tip + approach gap + the along errors; Codex plan P2); the
    depth-line yaw = the tracker's + the recognition's + the drift's; the reach is ``max_reach_m`` with those, and the
    check is ``lateral_fits`` of the fit at that reach. Not fitting, or a term missing: ``d7_budget``."""
    out: dict = {"tracker": dict(tracker), "approach_gap_m": float(approach_gap_m)}
    missing = [n for n, v in (("fork_fit", None if fit is None or fit.m_eff_m is None else fit), ("recognition", recog),
                              ("drift", drift), ("blades", blades), ("target", target_m)) if v is None]
    missing += [f"tracker.{k}" for k in ("lateral_m", "yaw_rad", "stop_m") if tracker.get(k) is None]
    if missing:
        return {**out, "missing": missing, "fits": None, "warnings": ["d7_budget"]}
    r_lat, r_along, r_yaw = (float(v) for v in recog)
    d_lat, d_along, d_yaw = (float(v) for v in drift)
    t_lat, t_yaw, t_stop = (float(tracker[k]) for k in ("lateral_m", "yaw_rad", "stop_m"))
    d_start = float(axle_to_fork_tip_m) + float(approach_gap_m) + r_along + d_along
    terms = {"recognition_m": r_lat, "drift_m": d_lat, "tracker_m": t_lat,
             "tracker_yaw_at_face_m": d_start * math.tan(t_yaw)}
    budget = sum(terms.values())
    yaw_deg = math.degrees(t_yaw + r_yaw + d_yaw)
    try:
        reach = ft.max_reach_m(float(target_m), along_error_m=r_along + d_along + t_stop, yaw_max_deg=yaw_deg,
                               blades=blades, lateral_offset_m=budget)
        fits = ft.lateral_fits(dataclasses.replace(fit, depth_line_m=reach), offset_m=0.0, yaw_deg=yaw_deg,
                               budget_m=budget)
    except ValueError as err:
        return {**out, "missing": [f"judge:{err}"], "fits": None, "warnings": ["d7_budget"]}
    need = budget + math.tan(math.radians(yaw_deg)) * reach
    return {**out, "terms_m": terms, "d_start_m": d_start, "budget_m": budget, "yaw_deg": yaw_deg, "reach_m": reach,
            "need_m": need, "m_eff_m": float(fit.m_eff_m), "fits": bool(fits), "missing": [],
            "warnings": [] if fits else ["d7_budget"]}


__all__ = ["APPROACH_GAP_M", "approach_rect", "lens_to_face_m", "nearer_m", "DRIFT_FLOOR_M", "DRIFT_FLOOR_RAD", "ROUNDOFF_M", "SEARCH_TOL_M", "TRACKER_LATERAL_M",
           "TRACKER_YAW_RAD", "c_budget", "fit_check", "physical_reach_m", "inside", "relative_pose", "transition_check", "region_front_offset_m", "compose", "drift_term", "far_corner_m", "grow", "level_top", "pose_error",
           "pose_rect",
           "raster_margin_m", "recognition_term"]
