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

DRIFT_FLOOR_M = 0.010                    # design 5.3: the drift allowance frozen into the region, at least
DRIFT_FLOOR_RAD = math.radians(0.5)
APPROACH_GAP_M = 0.10                    # the tips' nominal standoff before the face at the insertion start (5.3)
# the approach tracker's arrival tolerances, the nominal tracker terms until row 12b is measured: the mission core
# builds every non-observe tracker with position_tolerance_m 0.008 and the approach's yaw tolerance 0.02 rad, and the
# insertion starts from the pose it counts as arrived (tools/bundled_pallet_model.py APPROACH_ARRIVE_M / _YAW_RAD)
TRACKER_LATERAL_M = 0.008
TRACKER_YAW_RAD = 0.02
YAW_STEPS = 41                           # the face yaw sampled over its error (a corner is not monotonic in yaw)
PAD_M = 1e-4                             # what the sampling may miss, at a few degrees of yaw: far below this
RANGE_STEP_M = 1e-3                      # the measured ranges searched for the raster radius (the bound's own error)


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


def raster_margin_m(config, *, rho_m: float, range_m: float) -> dict:
    """How far beyond an object's true outline the obstacle grid (``config``: its ``GridConfig``) can mark OCCUPIED,
    for a hit ``rho_m`` from the rear axle and ``range_m`` from the laser (both of the true point) at the oldest age a
    hit is kept (``occupied_max_age_s``). The placement radius ``r`` is ``ObstacleGrid._marks``' own (the odometry
    bound plus ``2 rho sin(psi/2)`` plus ``sensor_bound_at`` once), evaluated at the *measured* hit, and the grid takes
    the truth to lie within it: a hit displaced ``x`` is consistent while ``x <= r(rho + x, min(range + x,
    max_mark_m))``. ``r`` is the largest radius of any consistent read (Codex 3a-ii plan round 2 P2, impl round 1 P2: a
    fixed point reached from the truth stops on the short side of an A2 step, while a longer read the bound still
    covers has a step larger radius). Only the measured range the bound is taken at is capped by ``max_mark_m`` (no
    read past it marks): a nearer point read at it keeps its own displacement and distance from the rear axle (impl
    round 2 P2). With the bound capped ``r`` grows by ``2 sin(psi/2) < 1`` per metre of ``x``, so the consistent reads
    end below ``r_top / (1 - 2 sin(psi/2))``; they are searched every ``RANGE_STEP_M`` up to there, the gap above the
    last consistent step bounded by the next step itself. ``_mark_disks`` rounds ``r`` up to a quarter
    cell and marks every cell ``_reach_offsets`` names -- the farthest corner of those cells from a hit anywhere in its
    own cell is ``far_m``. The margin is ``r + far_m``: a rectangle grown by it holds every cell the grid marks for
    that object, under the exemption's all-four-corners rule (design 5.3; Codex plan check P2). The grid's code is
    read, not copied. Inputs it cannot judge raise."""
    rho, rng = float(rho_m), float(range_m)
    if not (math.isfinite(rho) and rho >= 0.0 and math.isfinite(rng) and rng >= 0.0):
        raise ValueError(f"rho_m and range_m must be finite and >= 0, got {rho_m!r}, {range_m!r}")
    bound = config.error.at(config.occupied_max_age_s)
    if bound is None:
        raise ValueError("occupied_max_age_s is past the age table")
    e, psi = bound

    cap = float(config.max_mark_m)  # a read past it marks nothing: the bound is never taken beyond it
    slope = 2 * math.sin(psi / 2)
    if not slope < 1.0:
        raise ValueError("the heading bound leaves no finite raster radius")
    top = (e + slope * rho + float(config.sensor_bound_at(np.array(cap)))) / (1.0 - slope)
    xs = np.append(np.arange(0.0, top, RANGE_STEP_M), top)
    rs = e + slope * (rho + xs) + np.asarray(config.sensor_bound_at(np.minimum(rng + xs, cap)), dtype=float)
    k = int(np.flatnonzero(xs <= rs + 1e-12)[-1])  # x = 0 is always consistent
    # the radius is monotone in x: a consistent read between xs[k] and xs[k+1] has a radius under xs[k+1]
    r = float(rs[k]) if k == len(xs) - 1 else max(float(rs[k]), float(xs[k + 1]))
    res = config.resolution_m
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


__all__ = ["APPROACH_GAP_M", "DRIFT_FLOOR_M", "DRIFT_FLOOR_RAD", "RANGE_STEP_M", "TRACKER_LATERAL_M",
           "TRACKER_YAW_RAD", "c_budget", "compose", "drift_term", "far_corner_m", "grow", "pose_error", "pose_rect",
           "raster_margin_m", "recognition_term"]
