# src/forklift_core/perception/bundled_recognition.py
"""Recognition of the bundled toy pallet (design docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md 3).

The known-shape path cannot see this pallet near: its legs stand 10-20 mm behind the deck's front edge, so one plane
through the front fails the face-scale cap (or, when it passes, sits on the legs). This module reads the front as two
layers in one face frame -- one yaw, one lateral origin, a depth offset for the deck edge and one per leg -- and
checks each leg's setback against the measured ones. Nothing here is used by the EPAL 6 / T11 path.

Frames: base_link points (x forward, y left, z up). The insertion direction ``n`` points from the camera into the
pallet; ``u`` = left of it. ``s = p . n`` (depth along the insertion), ``u = p . left``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from forklift_core.perception.bundled_pallet import BundledPalletSpec


@dataclass(frozen=True)
class BundledParams:
    yaw_half_deg: float = 6.0          # yaw searched around the initial estimate
    yaw_coarse_deg: float = 0.5
    yaw_fine_deg: float = 0.1
    bin_m: float = 0.01                # lateral bins of the front envelope
    env_quantile: float = 10.0         # percentile of s per bin: the front-most surface
    env_tol_m: float = 0.004           # points this far behind the envelope (+ env_tol_sigma noise sigmas) are support
    env_tol_sigma: float = 2.5
    noise_k: float = 0.006             # depth sigma = noise_k * range^2 (team D435i, provisional)
    deck_band_lo_m: float = 0.003      # deck band: entry height + this .. overall height - deck_band_hi_m
    deck_band_hi_m: float = 0.006      # keeps the flat top (seen from above) out by height
    leg_band_lo_m: float = 0.010       # leg band: this .. entry height - leg_band_hi_m
    leg_band_hi_m: float = 0.005
    leg_edge_margin_m: float = 0.005   # leg zones shrunk this much each side (mixed edge pixels)
    deck_min_span: float = 0.7         # the deck support spans at least this share of the deck width
    deck_min_points: int = 40
    leg_min_points: int = 12
    max_face_scale_m: float = 0.01     # the known-shape cap (FitParams.max_face_scale_m), per layer, not relaxed
    ray_margin_k: float = 0.015        # FitParams.ray_margin_k
    setback_tol_m: float = 0.005       # observed vs measured setback, + setback_tol_k * range^2
    setback_tol_k: float = 0.004
    floor_margin_m: float = 0.40       # local floor: floor points this far around the pallet's footprint ...
    floor_clear_m: float = 0.03        # ... but not within this of it
    floor_band_m: float = 0.03         # candidate floor points: |z| under this in the stated mount
    floor_min_points: int = 200


@dataclass(frozen=True)
class LayeredFront:
    ok: bool
    reason: str | None
    yaw_rad: float = math.nan           # the insertion direction in base_link
    face_centre_xy: tuple = (math.nan, math.nan)  # the deck's front edge at the face's lateral centre
    deck_offset_m: float = math.nan     # d0
    leg_offsets_m: tuple = ()           # d1..d3, viewer order (right, centre, left)
    setbacks_seen_m: tuple = ()         # d_i - d0, viewer order
    face: str | None = None             # 'a' or 'b': the measured face the setbacks match
    deck_span_m: float = 0.0
    deck_scale_m: float = math.nan
    floor: tuple = ()                   # local floor (a, b, c): z = a x + b y + c
    counts: dict | None = None


def _fail(reason: str, **kw) -> LayeredFront:
    return LayeredFront(False, reason, **kw)


def local_floor(scene_pts: np.ndarray, centre_xy, n, spec: BundledPalletSpec, params: BundledParams):
    """Plane z = a x + b y + c through the floor around the pallet's footprint (in front, beside and behind it, out
    of the footprint itself; three trimming rounds), or None. centre_xy: the front face's centre, n: the insertion."""
    left = np.array([-n[1], n[0]])
    rel = scene_pts[:, :2] - centre_xy
    s, u = rel @ n, rel @ left
    m, c, half = params.floor_margin_m, params.floor_clear_m, spec.deck_width_m / 2
    near = (s >= -m) & (s <= spec.deck_depth_m + m) & (np.abs(u) <= half + m)
    footprint = (s >= -c) & (s <= spec.deck_depth_m + c) & (np.abs(u) <= half + c)
    p = scene_pts[near & ~footprint & (np.abs(scene_pts[:, 2]) <= params.floor_band_m)]
    coef = None
    for _ in range(3):
        if len(p) < params.floor_min_points:
            return None
        a = np.column_stack((p[:, 0], p[:, 1], np.ones(len(p))))
        coef, *_ = np.linalg.lstsq(a, p[:, 2], rcond=None)
        r = p[:, 2] - a @ coef
        cut = max(3.0 * float(np.percentile(np.abs(r), 50)) / 0.6745, 0.002)
        p = p[np.abs(r) <= cut]
    return tuple(float(v) for v in coef) if len(p) >= params.floor_min_points else None


def _heights(pts, floor):
    a, b, c = floor
    return (pts[:, 2] - (a * pts[:, 0] + b * pts[:, 1] + c)) / math.sqrt(1 + a * a + b * b)


def _envelope(s, tol, quantile):
    """The support of the front-most surface: points within tol behind the quantile of s."""
    if len(s) == 0:
        return np.zeros(0, bool)
    return s <= np.percentile(s, quantile) + tol


def _layers(pts_xy, deck, legs_h, theta, spec, params, tol):
    """Deck and leg support and the cost at yaw theta. deck / legs_h: boolean masks of pts_xy by height band."""
    n = np.array([math.cos(theta), math.sin(theta)])
    left = np.array([-n[1], n[0]])
    s, u = pts_xy @ n, pts_xy @ left
    ds, du = s[deck], u[deck]
    if len(ds) < params.deck_min_points:
        return None
    bins = np.floor(du / params.bin_m).astype(int)
    keep = np.zeros(len(ds), bool)
    for b in np.unique(bins):
        idx = np.nonzero(bins == b)[0]
        keep[idx] = _envelope(ds[idx], tol, params.env_quantile)
    sup_s, sup_u = ds[keep], du[keep]
    if len(sup_s) < params.deck_min_points:
        return None
    d0 = float(np.median(sup_s))
    u_lo, u_hi = float(np.min(sup_u)), float(np.max(sup_u))
    u0 = (u_lo + u_hi) / 2
    cost = float(np.mean(np.abs(sup_s - d0)))
    ls, lu = s[legs_h], u[legs_h]
    half = min(spec.column_width_top_m, spec.column_width_bottom_m) / 2 - params.leg_edge_margin_m
    legs, leg_res, leg_n = [], [], []
    for c in (-spec.column_spacing_m, 0.0, spec.column_spacing_m):  # viewer order: right, centre, left
        zone = np.abs(lu - (u0 + c)) <= half
        zs = ls[zone]
        sup = zs[_envelope(zs, tol, params.env_quantile)] if len(zs) else zs
        leg_n.append(int(len(sup)))
        if len(sup) == 0:
            legs.append(math.nan)
            continue
        di = float(np.median(sup))
        legs.append(di)
        leg_res.append(np.abs(sup - di))
        cost += float(np.mean(np.abs(sup - di)))
    return {"theta": theta, "n": n, "left": left, "d0": d0, "u0": u0, "span": u_hi - u_lo, "cost": cost,
            "deck_res": np.abs(sup_s - d0), "legs": legs, "leg_n": leg_n, "leg_res": leg_res,
            "deck_n": int(len(sup_s))}


def _initial_direction(pallet_pts, camera):
    xy = pallet_pts[:, :2]
    d = xy - xy.mean(0)
    face_dir = np.linalg.eigh(d.T @ d)[1][:, -1]
    n = np.array([face_dir[1], -face_dir[0]])
    if (np.median(xy, axis=0) - camera[:2]) @ n < 0:
        n = -n
    return n


def fit_layered_front(pallet_pts: np.ndarray, scene_pts: np.ndarray, camera, spec: BundledPalletSpec,
                      params: BundledParams = BundledParams()) -> LayeredFront:
    """The bundled pallet's front from its points (base_link, Nx3) and the scene's (for the local floor)."""
    if not isinstance(spec, BundledPalletSpec):
        raise TypeError("fit_layered_front takes a BundledPalletSpec")
    pallet_pts = np.asarray(pallet_pts, float)
    camera = np.asarray(camera, float)
    if len(pallet_pts) < params.deck_min_points:
        return _fail("too_few_points")
    n0 = _initial_direction(pallet_pts, camera)
    s0 = pallet_pts[:, :2] @ n0
    left0 = np.array([-n0[1], n0[0]])
    front_xy = n0 * float(np.percentile(s0, 5)) + left0 * float(np.median(pallet_pts[:, :2] @ left0))
    floor = local_floor(np.asarray(scene_pts, float), front_xy, n0, spec, params)
    if floor is None:
        return _fail("no_local_floor")
    h = _heights(pallet_pts, floor)
    deck = (h >= spec.entry_height_m + params.deck_band_lo_m) & (h <= spec.overall_height_m - params.deck_band_hi_m)
    legs_h = (h >= params.leg_band_lo_m) & (h <= spec.entry_height_m - params.leg_band_hi_m)
    reach = float(np.hypot(*(front_xy - camera[:2])))
    sigma = params.noise_k * reach * reach
    tol = params.env_tol_m + params.env_tol_sigma * sigma
    xy = pallet_pts[:, :2]
    theta0 = math.atan2(n0[1], n0[0])

    def search(centre, half, step):
        best = None
        for k in range(-int(round(half / step)), int(round(half / step)) + 1):
            got = _layers(xy, deck, legs_h, centre + math.radians(k * step), spec, params, tol)
            if got is not None and not any(math.isnan(v) for v in got["legs"]) and (
                    best is None or got["cost"] < best["cost"]):
                best = got
        return best

    best = search(theta0, params.yaw_half_deg, params.yaw_coarse_deg)
    if best is not None:
        best = search(best["theta"], params.yaw_coarse_deg, params.yaw_fine_deg) or best
    if best is None:
        whole = _layers(xy, deck, legs_h, theta0, spec, params, tol)
        if whole is None:
            return _fail("deck_too_few_points", floor=floor)
        return _fail("leg_missing", floor=floor)
    counts = {"deck": best["deck_n"], "legs": best["leg_n"]}
    common = dict(floor=floor, counts=counts, deck_span_m=best["span"])
    if best["span"] < params.deck_min_span * spec.deck_width_m:
        return _fail("deck_span_short", **common)
    if min(best["leg_n"]) < params.leg_min_points:
        return _fail("leg_missing", **common)
    cap = max(params.max_face_scale_m, 0.5 * params.ray_margin_k * reach * reach)
    deck_scale = max(float(np.percentile(best["deck_res"], 25)) / 0.3186, 0.002)
    if deck_scale > cap:
        return _fail("deck_scale", deck_scale_m=deck_scale, **common)
    for res in best["leg_res"]:
        if max(float(np.percentile(res, 25)) / 0.3186, 0.002) > cap:
            return _fail("leg_scale", deck_scale_m=deck_scale, **common)
    seen = tuple(d - best["d0"] for d in best["legs"])
    stol = params.setback_tol_m + params.setback_tol_k * reach * reach
    match = None
    for face, sb in (("a", spec.setback_a_m), ("b", spec.setback_b_m)):
        want = (sb[2], sb[0], sb[1])  # [centre, left, right] -> viewer order (right, centre, left)
        err = max(abs(o - w) for o, w in zip(seen, want, strict=True))
        if err <= stol and (match is None or err < match[1]):
            match = (face, err)
    n, left = best["n"], best["left"]
    centre_xy = n * best["d0"] + left * best["u0"]
    out = dict(yaw_rad=float(best["theta"]), face_centre_xy=(float(centre_xy[0]), float(centre_xy[1])),
               deck_offset_m=best["d0"], leg_offsets_m=tuple(best["legs"]), setbacks_seen_m=seen,
               deck_scale_m=deck_scale, **common)
    if match is None:
        return _fail("setback_mismatch", **out)
    return LayeredFront(True, None, face=match[0], **out)


__all__ = ["BundledParams", "LayeredFront", "fit_layered_front", "local_floor"]
