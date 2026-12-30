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

from forklift_core.perception import fast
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
    # the blocking check reaches closer to the deck's underside than the leg band: rays entering just under the deck
    # are the only ones that see the blade's height deep in (Codex round 7 P1: 60 -> 63 mm saw a bar at 170 mm)
    block_band_hi_m: float = 0.002
    # the interior rows' places are estimates: a ray is left out of blocking when its expected return would change
    # with those legs anywhere within this much of the estimate (Codex round 7 P2-1)
    interior_tol_m: float = 0.03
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
    # 3.3 evidence against the model's expected depth (provisional; tuned on the dev band only)
    ray_margin_m: float = 0.03         # FitParams.ray_margin_m: m = max(ray_margin_m, ray_margin_k * t^2)
    material_fill: float = 0.6         # deck front edge and front-row legs: share of rays returning where expected
    seen_through_max: float = 0.12     # FitParams.shape_seen_through_max: share passing behind that material
    opening_margin_m: float = 0.005    # opening corridors shrunk this much each side
    opening_min_pixels: int = 30       # per opening, observed rays
    opening_blocked_max: float = 0.10  # share of opening rays stopped before expected inside the footprint
    opening_verify_frac: float = 0.8   # B: an opening is through when rays return as expected this far in ...
    opening_verify_min_pixels: int = 5  # ... (beyond it by the ray margin, so noise cannot carry a blocked one)
    opening_verify_cover: float = 0.5  # ... over at least this share of the corridor's 1 cm lateral bins
    lane_half_m: float = 0.0375        # the blade's lane in each opening: blade 55 mm + 10 mm each side (Codex r5 P1)
    lane_bin_min_px: int = 5           # every 1 cm bin of the lane observed by this many rays ...
    lane_blocked_max: float = 0.3      # ... none blocked beyond this share
    lane_blocked_cluster: int = 4      # ... nor this many blocked returns in any 2 x 2 cm (lateral x height) block
    lane_through_min_px: int = 3       # B: a lane bin (at the verify depth) is observable with this many rays that
    lane_observable_min: float = 0.5   # the measured model lets through; that share of the bins must be, and each
                                       # observable one needs a through ray
    exterior_in_m: float = 0.02        # deck-height strip this far beyond each end of the face ...
    exterior_out_m: float = 0.06
    exterior_max: float = 0.2          # ... may return on the face plane at most this share
    exterior_min_pixels: int = 10      # per side; fewer = unobserved = not registrable
    # what returns there makes it a wider thing only where the strip's first so much returns too: past a gap it is another
    # thing beside the pallet (docs/validation/2026-12-29-made-looks.md). 0 = the whole strip alone
    exterior_near_m: float = 0.01
    deck_span_tol_m: float = 0.03      # the deck support may not be wider than the deck by more
    floor_height_max_m: float = 0.015  # 3.5 floor check at the candidate site: stated vs local floor
    floor_tilt_max_deg: float = 1.5
    c_max_reach_m: float = 1.1         # C registers within this lens-to-face distance (1.0 m along + range lateral)
    # read-frame speed, not a judgement value (plan 2026-12-08 read-frame exact speedups 2.1): the model's expected
    # returns computed only on the rays that can enter a count -- the same dict either way
    evidence_ray_subset: bool = False
    # read-frame speed, not a judgement value (plan 2026-12-09 GPU RANSAC count): the proposer's RANSAC inlier counts
    # on the GPU, the same counts by construction; no GPU in the process = the CPU loop
    ransac_count_gpu: bool = False
    # the camera's height and tilt taken from the frame's own floor before anything is proposed (``floor_refit``;
    # plan 2026-12-21 recognition start over refusal 2.1)
    floor_refit: bool = True
    # C: what stands where the blades will pass (``blade_way``, along the path adopted) in place of the dense-returns
    # rule above, which the scattered returns at the legs' edges set off (plan 2026-12-21 2.2). B keeps that rule
    blade_way: bool = True
    # C: the pallet's place found in so many frames of the standing look together, by its whole shape
    # (``whole_pallet``) in place of its front edge frame by frame; 0: the front edge
    whole_frames: int = 3
    # where that look is for, (x, y, yaw, half_m, half_deg) in base_link: the worker's, never the site's file
    look_at: tuple | None = None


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
    setback_err_m: float = math.nan     # largest |observed - measured| setback of the nearest face
    reach_m: float = math.nan           # camera to the face centre, horizontal


def _fail(reason: str, **kw) -> LayeredFront:
    return LayeredFront(False, reason, **kw)


def local_floor(scene_pts: np.ndarray, centre_xy, n, spec: BundledPalletSpec, params: BundledParams):
    """Plane z = a x + b y + c through the floor around the pallet's footprint (in front, beside and behind it, out
    of the footprint itself; three trimming rounds), or None. centre_xy: the front face's centre, n: the insertion."""
    left = np.array([-n[1], n[0]])
    scene_pts = scene_pts[np.abs(scene_pts[:, 2]) <= params.floor_band_m]
    rel = scene_pts[:, :2] - centre_xy
    s, u = rel @ n, rel @ left
    m, c, half = params.floor_margin_m, params.floor_clear_m, spec.deck_width_m / 2
    near = (s >= -m) & (s <= spec.deck_depth_m + m) & (np.abs(u) <= half + m)
    footprint = (s >= -c) & (s <= spec.deck_depth_m + c) & (np.abs(u) <= half + c)
    p = scene_pts[near & ~footprint]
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
    if np.ndim(quantile) != 0:
        return s <= np.percentile(s, quantile) + tol
    at = (len(s) - 1) * (quantile / 100.0)
    lo = min(int(at), len(s) - 1)
    hi = min(lo + 1, len(s) - 1)
    part = np.partition(s, (lo, hi))
    return s <= _between(part[lo], part[hi], at - lo) + tol


def _between(a, b, t):
    """``np.percentile``'s own interpolation between two neighbours, the same numbers (its call is ten times this)."""
    d = b - a
    return np.where(t >= 0.5, b - d * (1 - t), a + d * t)


def _binned_envelope(s, bins, tol, quantile):
    """``_envelope`` within every bin, from one sort of all of them: the numbers ``np.percentile`` gives bin by bin."""
    keep = np.zeros(len(s), bool)
    if len(s) == 0:
        return keep
    if np.ndim(quantile) != 0:  # a quantile list (the loader accepts one): the per-bin loop, as it was (impl r1 P2-8)
        for b in np.unique(bins):
            idx = np.nonzero(bins == b)[0]
            keep[idx] = _envelope(s[idx], tol, quantile)
        return keep
    order = np.argsort(s, kind="stable")
    order = order[np.argsort(bins[order], kind="stable")]  # by bin, each bin's values rising
    sb, rising = bins[order], s[order]
    starts = np.flatnonzero(np.r_[True, sb[1:] != sb[:-1]])
    lengths = np.diff(np.r_[starts, len(sb)])
    at = (lengths - 1) * (quantile / 100.0)
    lo = np.minimum(at.astype(int), lengths - 1)
    hi = np.minimum(lo + 1, lengths - 1)
    q = _between(rising[starts + lo], rising[starts + hi], at - lo)
    keep[order] = rising <= np.repeat(q, lengths) + tol
    return keep


def _layers(pts_xy, deck, legs_h, theta, spec, params, tol):
    """Deck and leg support and the cost at yaw theta. deck / legs_h: boolean masks of pts_xy by height band."""
    n = np.array([math.cos(theta), math.sin(theta)])
    left = np.array([-n[1], n[0]])
    s, u = pts_xy @ n, pts_xy @ left
    ds, du = s[deck], u[deck]
    if len(ds) < params.deck_min_points:
        return None
    bins = np.floor(du / params.bin_m).astype(int)
    keep = _binned_envelope(ds, bins, tol, params.env_quantile)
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
                      params: BundledParams = BundledParams(), *, stage: str = "C", memo: dict | None = None) -> LayeredFront:
    """The bundled pallet's front from its points (base_link, Nx3) and the scene's (for the local floor).

    ``stage`` "C" checks every layer (3.2 1-5). "B" (3.3, Codex round 4 P2-4) fits the same common pose but only
    records the legs' scale and setbacks (``face`` = the nearer measured face, ``setback_err_m``): at B range the
    depth noise is larger than the setback. The proposer's fallback uses "B" -- it proposes, it does not register.
    ``memo``: the same points' dict across stages; the pose search, the same for both, is kept in it."""
    if stage not in ("B", "C"):
        raise ValueError(f"stage: 'B' or 'C', got {stage!r}")
    if not isinstance(spec, BundledPalletSpec):
        raise TypeError("fit_layered_front takes a BundledPalletSpec")
    pallet_pts = np.asarray(pallet_pts, float)
    camera = np.asarray(camera, float)
    if len(pallet_pts) < params.deck_min_points:
        return _fail("too_few_points")
    if memo is not None and "search" in memo:
        floor, reach, best = memo["search"]
    else:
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
        if memo is not None:
            memo["search"] = floor, reach, best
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
    leg_scales = [max(float(np.percentile(res, 25)) / 0.3186, 0.002) for res in best["leg_res"]]
    common["counts"] = dict(counts, leg_scale_m=leg_scales)
    if stage == "C" and max(leg_scales) > cap:
        return _fail("leg_scale", deck_scale_m=deck_scale, **common)
    seen = tuple(d - best["d0"] for d in best["legs"])
    stol = params.setback_tol_m + params.setback_tol_k * reach * reach
    nearest = None
    for face, sb in (("a", spec.setback_a_m), ("b", spec.setback_b_m)):
        want = (sb[2], sb[0], sb[1])  # [centre, left, right] -> viewer order (right, centre, left)
        err = max(abs(o - w) for o, w in zip(seen, want, strict=True))
        if nearest is None or err < nearest[1]:
            nearest = (face, err)
    n, left = best["n"], best["left"]
    centre_xy = n * best["d0"] + left * best["u0"]
    out = dict(yaw_rad=float(best["theta"]), face_centre_xy=(float(centre_xy[0]), float(centre_xy[1])),
               deck_offset_m=best["d0"], leg_offsets_m=tuple(best["legs"]), setbacks_seen_m=seen,
               deck_scale_m=deck_scale, setback_err_m=float(nearest[1]),
               reach_m=float(np.hypot(*(centre_xy - camera[:2]))), **common)
    if best["span"] > spec.deck_width_m + params.deck_span_tol_m:
        return _fail("deck_span_long", **out)
    if stage == "C" and nearest[1] > stol:
        return _fail("setback_mismatch", **out)
    return LayeredFront(True, None, face=nearest[0], **out)


# --- 3.3 evidence against the model's expected depth ---------------------------------------------------------------

NONE, FLOOR, DECK_FRONT, DECK_OTHER, LEG_FRONT, LEG_INNER = 0, 1, 2, 3, 4, 5


def _yaw_rot(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _slab(origin, dirs, centre, size, yaw, turned=None):
    """First entry t of rays (N x 3, unit optical z) into a yawed box, inf if missed, and whether it entered through
    the box's local -x face. ``turned``: ``dirs @ rot`` for this yaw, already computed (rows of it, see
    ``bundled_evidence``)."""
    rot = _yaw_rot(yaw)
    o = (np.asarray(origin, float) - centre) @ rot
    d = dirs @ rot if turned is None else turned
    half = np.asarray(size, float) / 2
    if (k := fast.kernels()) is not None and np.isfinite(o).all():
        return k.slab(np.ascontiguousarray(d), o, half)
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (-half - o) / d, (half - o) / d
    lo, hi = np.fmin(t1, t2), np.fmax(t1, t2)
    par = np.abs(d) < 1e-12
    inside = np.abs(o) <= half
    lo = np.where(par, np.where(inside, -np.inf, np.inf), lo)
    hi = np.where(par, np.where(inside, np.inf, -np.inf), hi)
    x, y, z = lo.T  # column by column: a reduction over an axis of three costs several times this
    entry, leave = np.maximum(np.maximum(x, y), z), np.minimum(np.minimum(hi[:, 0], hi[:, 1]), hi[:, 2])
    hit = (entry <= leave) & (entry > 0)
    front = (x >= y) & (x >= z) & (d[:, 0] > 0)
    return np.where(hit, entry, np.inf), front


def model_boxes(spec: BundledPalletSpec, fit: LayeredFront, *, interior: bool = True, interior_grow_m: float = 0.0):
    """The pallet's boxes at the fitted pose: (role, centre xyz, size, yaw), role ``top_deck`` / ``leg_front`` (the
    row toward the camera) / ``leg_inner``. The face toward the camera is the model's -x face: face b's model is
    turned by pi first (the boxes are symmetric, so only their centres move). Heights sit on the local floor at the
    pallet's centre. ``interior=False`` leaves out the middle and back rows (their places are not measured: Codex
    round 4 P2-3); ``interior_grow_m`` widens them by that much on every side in plan (the range their unmeasured
    places may take)."""
    from forklift_core.perception.bundled_pallet import bundled_boxes

    n = np.array([math.cos(fit.yaw_rad), math.sin(fit.yaw_rad)])
    centre = np.asarray(fit.face_centre_xy, float) + n * spec.deck_depth_m / 2
    yaw = fit.yaw_rad
    flip = -1.0 if fit.face == "b" else 1.0
    front_row = "leg_x2" if fit.face == "b" else "leg_x0"
    a, b, c = fit.floor
    z0 = a * centre[0] + b * centre[1] + c
    cy, sy = math.cos(yaw), math.sin(yaw)
    out = []
    for box in bundled_boxes(spec):
        role = "top_deck" if box.name == "top_deck" else (
            "leg_front" if box.name.startswith(front_row) else "leg_inner")
        if not interior and role == "leg_inner":
            continue
        x, y, z = box.centre_m
        x, y = flip * x, flip * y
        size = box.size_m
        if role == "leg_inner" and interior_grow_m:
            size = (size[0] + 2 * interior_grow_m, size[1] + 2 * interior_grow_m, size[2])
        out.append((role, np.array([centre[0] + cy * x - sy * y, centre[1] + sy * x + cy * y, z0 + z]),
                    size, yaw))
    return out


def expected_returns(origin, dirs, boxes, floor, turned=None, slabs=None):
    """Model first-return t (unit optical z rays) and what it hits: NONE / FLOOR / DECK_FRONT / DECK_OTHER /
    LEG_FRONT (front-row legs) / LEG_INNER. ``turned``: ``dirs @ rot`` for the boxes' common yaw (see ``_slab``).
    ``slabs``: a dict for the same rays, a box already met is not met again."""
    a, b, c = floor
    o = np.asarray(origin, float)
    den = dirs[:, 2] - a * dirs[:, 0] - b * dirs[:, 1]
    with np.errstate(divide="ignore", invalid="ignore"):
        tf = (a * o[0] + b * o[1] + c - o[2]) / den
    t = np.where((den < 0) & (tf > 0), tf, np.inf)
    label = np.where(np.isfinite(t), FLOOR, NONE)
    for name, centre, size, yaw in boxes:
        key = (*map(float, centre), *map(float, size), yaw)
        met = None if slabs is None else slabs.get(key)
        tb, front = _slab(o, dirs, centre, size, yaw, turned) if met is None else met
        if slabs is not None:
            slabs[key] = tb, front
        near = tb < t
        if name == "top_deck":
            lab = np.where(front, DECK_FRONT, DECK_OTHER)
        elif name == "leg_front":
            lab = np.full(len(tb), LEG_FRONT)
        else:
            lab = np.full(len(tb), LEG_INNER)
        t = np.where(near, tb, t)
        label = np.where(near, lab, label)
    return t, label


def _share(num, den):
    return float(num) / float(den) if den else math.nan


def _evidence_rays(o, d, turned, uc, hc, crosses, fit: LayeredFront, spec: BundledPalletSpec,
                   params: BundledParams) -> np.ndarray:
    """The rays ``bundled_evidence`` can count (plan 2026-12-08 read-frame exact speedups 2.1), two families:

    * crossing the face plane inside an opening corridor at the leg or blocking band, or inside an exterior strip at
      the deck band -- the same expressions on the same values as the counts in ``bundled_evidence``, whose ray sets
      (corridor, corridor_blk, used, blocked, hit, in_way, through, reach, expect, strip, on_face) are all subsets;
    * meeting, at t > 0, the box (in the pallet's yaw) around the interior model's boxes, 1 mm out: a ray the model
      labels DECK_FRONT / LEG_FRONT (material_n / material_fill / seen_through) first meets one of them there.

    A ray outside both enters no count. ``turned``: ``d @ rot`` for the fit's yaw."""
    sp = spec.column_spacing_m
    half_open = (sp - max(spec.column_width_top_m, spec.column_width_bottom_m)) / 2 - params.opening_margin_m
    band = (hc >= params.leg_band_lo_m) & (hc <= spec.entry_height_m - params.leg_band_hi_m)
    band_blk = (hc >= params.leg_band_lo_m) & (hc <= spec.entry_height_m - params.block_band_hi_m)
    corridor = np.zeros(len(uc), bool)
    for centre_u in (-sp / 2, sp / 2):
        corridor |= np.abs(uc - centre_u) <= half_open
    deck_band = (hc >= spec.entry_height_m + params.deck_band_lo_m) & (
        hc <= spec.overall_height_m - params.deck_band_hi_m)
    halfw = spec.deck_width_m / 2
    strip = np.zeros(len(uc), bool)
    for sign in (-1.0, 1.0):
        strip |= (sign * uc >= halfw + params.exterior_in_m) & (sign * uc <= halfw + params.exterior_out_m)
    face = crosses & (((band | band_blk) & corridor) | (deck_band & strip))
    rot = _yaw_rot(fit.yaw_rad)
    boxes = model_boxes(spec, fit, interior=True)
    ref = np.asarray(boxes[0][1], float)
    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for _, centre, size, _ in boxes:
        local = (np.asarray(centre, float) - ref) @ rot
        lo = np.minimum(lo, local - np.asarray(size, float) / 2)
        hi = np.maximum(hi, local + np.asarray(size, float) / 2)
    lo, hi = lo - 1e-3, hi + 1e-3
    ol = (o - ref) @ rot
    with np.errstate(divide="ignore", invalid="ignore"):
        t1, t2 = (lo - ol) / turned, (hi - ol) / turned
    near, far = np.fmin(t1, t2), np.fmax(t1, t2)
    par = np.abs(turned) < 1e-12
    inside = (ol >= lo) & (ol <= hi)
    near = np.where(par, np.where(inside, -np.inf, np.inf), near)
    far = np.where(par, np.where(inside, np.inf, -np.inf), far)
    entry = np.maximum(np.maximum(near[:, 0], near[:, 1]), near[:, 2])
    leave = np.minimum(np.minimum(far[:, 0], far[:, 1]), far[:, 2])
    return face | ((entry <= leave) & (leave > 0))


def _evidence_window(rays, o, fit: LayeredFront, spec: BundledPalletSpec, params: BundledParams):
    """The part of the image (row and column slices) every ray of ``_evidence_rays`` lies in: a ray that counts passes
    through the hull of the face's plane from exterior strip to exterior strip and the pallet's boxes, so it lies inside
    their picture (2 pixels out). The whole image where that hull is not wholly before the camera, or the rays are no
    pinhole grid."""
    whole = (slice(None), slice(None))
    if rays.ndim != 3 or min(rays.shape[:2]) < 2:
        return whole
    rows, cols = rays.shape[:2]
    r0 = rays[0, 0]
    du, dv = (rays[0, -1] - r0) / (cols - 1), (rays[-1, 0] - r0) / (rows - 1)
    if np.abs(r0 + (cols - 1) * du + (rows - 1) * dv - rays[-1, -1]).max() > 1e-6:
        return whole
    n = np.array([math.cos(fit.yaw_rad), math.sin(fit.yaw_rad)])
    left = np.array([-n[1], n[0]])
    f = np.asarray(fit.face_centre_xy, float)
    a, b, c = fit.floor
    half = spec.deck_width_m / 2 + params.exterior_out_m + 0.01 + max(0.0, -params.opening_margin_m)
    tilt = math.sqrt(1 + a * a + b * b)
    # the boxes stand on the floor at the pallet's centre, the bands on the floor where the ray crosses: the slack covers both
    slack = 0.01 + math.hypot(a, b) * (spec.deck_depth_m + half)
    entry, top = spec.entry_height_m, spec.overall_height_m
    low = min(0.0, params.leg_band_lo_m, entry + params.deck_band_lo_m)
    high = max(top, top - params.deck_band_hi_m, entry - params.leg_band_hi_m, entry - params.block_band_hi_m)
    pts = []
    for s_ in (-0.01, spec.deck_depth_m + 0.02):
        for u_ in (-half, half):
            xy = f + s_ * n + u_ * left
            z = a * xy[0] + b * xy[1] + c
            pts += [(*xy, z + low * tilt - slack), (*xy, z + high * tilt + slack)]
    w = np.linalg.solve(np.column_stack((du, dv, r0)), (np.asarray(pts) - o).T)  # P - o = t (r0 + u du + v dv)
    if w[2].min() <= 0.05:
        return whole
    u, v = w[0] / w[2], w[1] / w[2]
    return tuple(slice(max(0, int(math.floor(k.min())) - 2), max(0, int(math.ceil(k.max())) + 3)) for k in (v, u))


def evidence_ray_mask(depth_m, rays, origin, fit: LayeredFront, spec: BundledPalletSpec,
                      params: BundledParams = BundledParams()) -> np.ndarray:
    """The rays (flattened) whose expected returns ``evidence_ray_subset`` computes; for checks."""
    o = np.asarray(origin, float)
    d = np.asarray(rays, float).reshape(-1, 3)
    n = np.array([math.cos(fit.yaw_rad), math.sin(fit.yaw_rad)])
    left = np.array([-n[1], n[0]])
    f = np.asarray(fit.face_centre_xy, float)
    a, b, c = fit.floor
    norm = math.sqrt(1 + a * a + b * b)
    dn = d[:, :2] @ n
    with np.errstate(divide="ignore", invalid="ignore"):
        tc = ((f - o[:2]) @ n) / dn
    pc = o + tc[:, None] * d
    uc = (pc[:, :2] - f) @ left
    hc = (pc[:, 2] - (a * pc[:, 0] + b * pc[:, 1] + c)) / norm
    return _evidence_rays(o, d, d @ _yaw_rot(fit.yaw_rad), uc, hc, (dn > 0) & (tc > 0), fit, spec, params)


def bundled_evidence(depth_m, rays, origin, fit: LayeredFront, spec: BundledPalletSpec,
                     params: BundledParams = BundledParams()) -> dict:
    """3.3: rays compared with the fitted model. ``depth_m`` / ``rays``: the scene's optical-z depth and base-frame
    rays (unit optical z). Returns the shares and per-opening counts the B / C rules read."""
    if not fit.floor or math.isnan(fit.yaw_rad):
        raise ValueError("bundled_evidence needs a fitted pose")
    o = np.asarray(origin, float)
    depth_m, rays = np.asarray(depth_m, float), np.asarray(rays, float)
    if params.evidence_ray_subset:
        win = _evidence_window(rays, o, fit, spec, params)
        depth_m, rays = depth_m[win], rays[win]
    d = rays.reshape(-1, 3)
    t_obs = depth_m.reshape(-1)
    n = np.array([math.cos(fit.yaw_rad), math.sin(fit.yaw_rad)])
    left = np.array([-n[1], n[0]])
    f = np.asarray(fit.face_centre_xy, float)
    a, b, c = fit.floor
    norm = math.sqrt(1 + a * a + b * b)
    # where each ray crosses the face plane (s = 0): lateral u and height above the local floor
    dn = d[:, :2] @ n
    with np.errstate(divide="ignore", invalid="ignore"):
        tc = ((f - o[:2]) @ n) / dn
    pc = o + tc[:, None] * d
    uc = (pc[:, :2] - f) @ left
    hc = (pc[:, 2] - (a * pc[:, 0] + b * pc[:, 1] + c)) / norm
    crosses = (dn > 0) & (tc > 0)
    # the model: the interior rows' places are estimates, so a ray whose expected return depends on them is not
    # used for blocking or for the opening's depth (Codex round 4 P2-3)
    turned = None
    if params.evidence_ray_subset:  # from here on the rays that can count alone: no count reads another
        turned = d @ _yaw_rot(fit.yaw_rad)
        keep = _evidence_rays(o, d, turned, uc, hc, crosses, fit, spec, params)
        d, t_obs, dn, tc, uc, hc, crosses, turned = (v[keep] for v in (d, t_obs, dn, tc, uc, hc, crosses, turned))

    slabs = {}

    def expect(boxes):
        return expected_returns(o, d, boxes, fit.floor, turned=turned, slabs=slabs)
    t_full, lab = expect(model_boxes(spec, fit, interior=True))
    t_front, _ = expect(model_boxes(spec, fit, interior=False))
    t_grown, _ = expect(model_boxes(spec, fit, interior_grow_m=params.interior_tol_m))
    with np.errstate(invalid="ignore"):
        s_front = (o[:2] + np.where(np.isfinite(t_front), t_front, 0.0)[:, None] * d[:, :2] - f) @ n
    t_ref = np.where(np.isfinite(t_full), t_full, 0.0)
    margin = np.maximum(params.ray_margin_m, params.ray_margin_k * t_ref * t_ref)
    seen = np.isfinite(t_obs) & (t_obs > 0)
    with np.errstate(invalid="ignore"):
        r = t_obs - t_full
        interior_dep = ~(np.abs(t_full - t_front) <= margin) | ~(np.abs(t_grown - t_front) <= margin)
    p_obs = o + np.where(seen, t_obs, 0.0)[:, None] * d
    s_obs = (p_obs[:, :2] - f) @ n
    h_obs = (p_obs[:, 2] - (a * p_obs[:, 0] + b * p_obs[:, 1] + c)) / norm
    ev: dict = {}
    # (1) material: the deck's front edge and the front-row legs
    mat = seen & np.isin(lab, (DECK_FRONT, LEG_FRONT))
    ev["material_n"] = int(mat.sum())
    ev["material_fill"] = _share((mat & (np.abs(r) <= margin)).sum(), mat.sum())
    ev["seen_through"] = _share((mat & (r > margin)).sum(), mat.sum())
    # (2)(3) the two openings, viewer order (right, left), relative to the face centre
    sp = spec.column_spacing_m
    half_open = (sp - max(spec.column_width_top_m, spec.column_width_bottom_m)) / 2 - params.opening_margin_m
    band = (hc >= params.leg_band_lo_m) & (hc <= spec.entry_height_m - params.leg_band_hi_m)
    band_blk = (hc >= params.leg_band_lo_m) & (hc <= spec.entry_height_m - params.block_band_hi_m)
    verify = params.opening_verify_frac * spec.deck_depth_m
    # the through test's margin from the observed range, not the model's (Codex round 5 P2-2)
    t_seen = np.where(seen, t_obs, 0.0)
    margin_s = np.maximum(params.ray_margin_m, params.ray_margin_k * t_seen * t_seen) * np.abs(dn)
    with np.errstate(divide="ignore", invalid="ignore"):
        t_at = tc + verify / dn
    u_at = (o[:2] + t_at[:, None] * d[:, :2] - f) @ left
    n_bins = max(1, int(math.ceil(2 * half_open / params.bin_m)))
    n_lane = max(1, int(math.ceil(2 * params.lane_half_m / params.bin_m)))
    # equal lane bins (75 mm / 8 = 9.4 mm): a 5 mm remainder bin at the lane's edge held a quarter of the rays and
    # its share jumped on a pallet (dev band 2026-12-04, seed 1200033)
    lane_w = 2 * params.lane_half_m / n_lane
    # which lane bins the measured front layer lets a ray reach at the verify depth: from the model alone, so a
    # return missing there fails the bin instead of removing it (Codex round 6 P1-2)
    t_fr = np.where(np.isfinite(t_front), t_front, 0.0)
    margin_front_s = np.maximum(params.ray_margin_m, params.ray_margin_k * t_fr * t_fr) * np.abs(dn)
    u_obs = (p_obs[:, :2] - f) @ left
    openings = []
    for centre_u in (-sp / 2, sp / 2):
        corridor = crosses & band & (np.abs(uc - centre_u) <= half_open)
        corridor_blk = crosses & band_blk & (np.abs(uc - centre_u) <= half_open)
        used = corridor_blk & seen & ~interior_dep
        blocked = used & (r < -margin) & (s_obs < spec.deck_depth_m)
        # through: the ray returned freely past the verify depth (observed, less the margin) and was still inside
        # the corridor there -- an observed depth, not the model's (Codex round 4 P2-1)
        through = corridor & seen & (s_obs - margin_s >= verify) & (np.abs(u_at - centre_u) <= half_open)
        bins = np.floor((uc[through] - (centre_u - half_open)) / params.bin_m).astype(int)
        # the blade's lane bin by bin: a narrow plate where the blade goes is refused even when the opening's
        # share is small (Codex round 5 P1)
        lane_bin = np.floor((uc - (centre_u - params.lane_half_m)) / lane_w).astype(int)
        in_lane = np.abs(uc - centre_u) <= params.lane_half_m
        # through, bin by bin at the verify depth (where the ray is then): at a yaw the column hides part of the
        # lane's depth from the camera, so only the bins the measured model lets rays reach are asked for
        at_bin = np.floor((u_at - (centre_u - params.lane_half_m)) / lane_w).astype(int)
        at_lane = np.abs(u_at - centre_u) <= params.lane_half_m
        reach = corridor & ~interior_dep & at_lane & (s_front - margin_front_s >= verify)
        # blocked returns gathered where they land (lateral x height, 1 cm cells, any 2 x 2 block): a bar across the
        # blade's height is thin in every lateral bin's share but dense where it stands (Codex round 6 P1-1)
        hit = blocked & (np.abs(u_obs - centre_u) <= params.lane_half_m) & (h_obs > 0) & (
            h_obs < spec.entry_height_m)
        cluster = 0
        if hit.any():
            iu = np.floor((u_obs[hit] - (centre_u - params.lane_half_m)) / params.bin_m).astype(int)
            ih = np.floor(h_obs[hit] / params.bin_m).astype(int)
            grid = np.zeros((iu.max() + 2, ih.max() + 2), int)
            np.add.at(grid, (iu, ih), 1)
            cluster = int((grid[:-1, :-1] + grid[1:, :-1] + grid[:-1, 1:] + grid[1:, 1:]).max())
        # per lane bin: (rays the model sends through the face there, of them returned, blocked, rays the model
        # lets reach the verify depth in the bin, through ones)
        expect = corridor_blk & ~interior_dep & in_lane
        # a blocked return counts only when it landed in the lane: a ray that crossed the face in the lane and met
        # an interior leg beside it (the rows are not measured, the yaw carries the ray sideways) is not in the
        # blade's way (dev band 2026-12-04, seed 1200033). The share keeps one ray set and one coordinate: the
        # bin where the ray crossed the face, for both its count and its blocked ones (Codex round 8 P2-1)
        in_way = blocked & (np.abs(u_obs - centre_u) <= params.lane_half_m)
        lane = [(int((expect & (lane_bin == k)).sum()), int((used & in_lane & (lane_bin == k)).sum()),
                 int((in_way & in_lane & (lane_bin == k)).sum()), int((reach & (at_bin == k)).sum()),
                 int((through & at_lane & (at_bin == k)).sum())) for k in range(n_lane)]
        openings.append({"observed": int(used.sum()), "blocked": _share(blocked.sum(), used.sum()), "lane": lane,
                         "blocked_cluster": cluster,
                         "through_px": int(through.sum()),
                         "through_cover": len(set(bins.tolist()) & set(range(n_bins))) / n_bins,
                         "through_depth_m": float(np.max(s_obs[through] - margin_s[through])) if through.any()
                         else 0.0})
    ev["openings"] = openings
    # (4) beyond each end of the face at deck height: a wider thing with the same legs
    deck_band = (hc >= spec.entry_height_m + params.deck_band_lo_m) & (
        hc <= spec.overall_height_m - params.deck_band_hi_m)
    halfw = spec.deck_width_m / 2
    ext = []
    for sign in (-1.0, 1.0):
        strip = crosses & deck_band & seen & (sign * uc >= halfw + params.exterior_in_m) & (
            sign * uc <= halfw + params.exterior_out_m)
        on_face = strip & (np.abs(s_obs) <= margin_s) & (h_obs >= spec.entry_height_m - margin_s)
        ext.append({"observed": int(strip.sum()), "share": _share(on_face.sum(), strip.sum())})
        if params.exterior_near_m > 0:
            end = halfw + params.exterior_in_m + params.exterior_near_m
            near = strip & (sign * uc < end)
            # by where it returned: slantwise a ray goes through the gap and meets the thing's side past it -- and a deck a
            # little behind the face a few mm past the near part (Codex 2026-12-29 P2-1)
            on = on_face & near & (sign * u_obs < end + 0.006)
            ext[-1] |= {"near": int(near.sum()), "near_share": _share(on.sum(), near.sum())}
    ev["exterior"] = ext
    # 3.5 floor check at the candidate site: stated floor (z = 0) vs the local one
    ev["floor_height_m"] = float(a * f[0] + b * f[1] + c)
    ev["floor_tilt_deg"] = math.degrees(math.atan(math.hypot(a, b)))
    return ev


@dataclass(frozen=True)
class BundledCandidate:
    """One proposal read as the bundled pallet at one frame (3.3-3.4). ``identity`` is ``confirmed_shape`` only when
    every rule of its stage passed; ``reasons`` lists the failed ones. ``shape_reasons`` is the same without the
    inherited B opening evidence (row 0's standalone negatives are counted on it, Codex round 4 P2-5)."""
    proposal_id: str
    stage: str
    identity: str
    reasons: tuple
    shape_reasons: tuple
    fit: LayeredFront
    evidence: dict | None
    openings_through: bool = False  # B: both openings proven through (what C inherits)

    @property
    def face_centre_xy(self):
        return self.fit.face_centre_xy

    @property
    def yaw_rad(self):
        return self.fit.yaw_rad


def _lane_through(lane, params: BundledParams) -> bool:
    observable = [t for *_, r, t in lane if r >= params.lane_through_min_px]
    return len(observable) >= params.lane_observable_min * len(lane) and all(t >= 1 for t in observable)


def _dense_px(stage: str, params: BundledParams) -> float:
    """The dense-returns rule's count at ``stage``: none at C while the blades' own way is judged."""
    return math.inf if stage == "C" and params.blade_way else params.lane_blocked_cluster


def judge_evidence(stage: str, fit: LayeredFront, ev: dict | None, spec: BundledPalletSpec,
                   params: BundledParams = BundledParams(), *, b_openings_through: bool | None = None):
    """(reasons, shape_reasons, openings_through) for one fitted frame under the stage's rules (3.3)."""
    if stage not in ("B", "C"):
        raise ValueError(f"stage: 'B' or 'C', got {stage!r}")
    out = [] if fit.ok else [fit.reason]
    if ev is None:
        out = out or ["no_evidence"]
        return tuple(out), tuple(out), False
    if not ev["material_fill"] >= params.material_fill:
        out.append("material_fill")
    if not ev["seen_through"] <= params.seen_through_max:
        out.append("seen_through")
    ops, dense = ev["openings"], _dense_px(stage, params)
    if any(o["observed"] < params.opening_min_pixels for o in ops):
        out.append("opening_unobserved")
    elif any(e >= params.lane_bin_min_px and u < params.lane_bin_min_px for o in ops for e, u, *_ in o["lane"]):
        out.append("lane_unobserved")  # the model sends rays there but they did not return (dropout)
    elif any(o["blocked"] > params.opening_blocked_max for o in ops) or any(
            b > params.lane_blocked_max * u for o in ops for _, u, b, *_ in o["lane"]) or any(
            o["blocked_cluster"] >= dense for o in ops):
        out.append("opening_blocked")
    if any(e["observed"] < params.exterior_min_pixels for e in ev["exterior"]):
        out.append("exterior_unobserved")
    elif any(e["share"] > params.exterior_max and not (e.get("near", 0) >= params.exterior_min_pixels
                                                       and e["near_share"] <= params.exterior_max) for e in ev["exterior"]):
        out.append("exterior")
    if abs(ev["floor_height_m"]) > params.floor_height_max_m or ev["floor_tilt_deg"] > params.floor_tilt_max_deg:
        out.append("floor_mismatch")
    if stage == "B":
        through = all(o["through_px"] >= params.opening_verify_min_pixels
                      and o["through_cover"] >= params.opening_verify_cover
                      and _lane_through(o["lane"], params) for o in ops)
        if not through:
            out.append("opening_not_through")
        shape = tuple(out)
        # an unmeasured recognition field blocks registration (design 2), not the shape reading
        return shape + (("spec_provisional",) if spec.provisional else ()), shape, not shape
    if not fit.reach_m <= params.c_max_reach_m:
        out.append("c_too_far")
    shape = tuple(out)
    if not b_openings_through:
        out.append("b_openings_unverified")
    if spec.provisional:
        out.append("spec_provisional")
    return tuple(out), shape, False


def opening_blockage(ev: dict | None) -> tuple:
    """Per opening: (observed rays, blocked share, densest 2 x 2 cm block, ((returned, blocked) per lane bin)) -- the
    numbers ``registration_blocked`` reads, kept for the record (design 6.5, user 2026-12-07: whether a blocked-share
    threshold goes in is decided from this distribution at the real lens height). No rule reads it."""
    if ev is None:
        return ()
    # the share at full precision (a rounded 0.1000 hides a refusal past 0.10) and None with no ray (strict JSON)
    return tuple((int(o["observed"]), float(o["blocked"]) if math.isfinite(o["blocked"]) else None,
                  int(o["blocked_cluster"]), tuple((int(u), int(b)) for _, u, b, *_ in o["lane"]))
                 for o in ev["openings"])


def registration_blocked(ev: dict | None, params: BundledParams = BundledParams(), *, stage: str = "B") -> bool:
    """A registration blockage from the same evidence as ``judge_evidence``, read for every opening on its own (plan
    docs/plans/2026-12-05-recognition-attempt.md 1): an unobserved opening never hides a blocked other one. The dense
    rule (``lane_blocked_cluster`` returns in one 2 x 2 cm block) holds however few rays the opening returned; the share
    rules need their samples -- the opening share ``opening_min_pixels`` rays, a lane bin ``lane_bin_min_px`` -- so one
    stray return cannot refuse a registration. At C the dense rule gives way to ``blade_way``."""
    if ev is None:
        return False
    for o in ev["openings"]:
        if o["blocked_cluster"] >= _dense_px(stage, params):
            return True
        if o["observed"] >= params.opening_min_pixels and o["blocked"] > params.opening_blocked_max:
            return True
        if any(u >= params.lane_bin_min_px and b > params.lane_blocked_max * u for _, u, b, *_ in o["lane"]):
            return True
    return False


def bundled_candidates(scene, spec: BundledPalletSpec, *, stage: str, b_openings_through: bool | None = None,
                       params: BundledParams = BundledParams(), proposals=None, shared: dict | None = None) -> list[BundledCandidate]:
    """Every geometric proposal of one frame read as the bundled pallet under ``stage``'s rules. No truth, no ROI:
    the whole frame (the C window is applied by the caller on the result, design 5). ``shared``: the same frame's and
    the same ``proposals``' dict across stages (``bundled_decision.read_frame``)."""
    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception.instance_fit import camera_xyz, pixel_rays, proposal_points

    rays = pixel_rays(scene)
    cam = camera_xyz(scene)
    depth = np.asarray(scene.depth_m, float)
    ok = np.isfinite(depth) & (depth > 0)
    scene_pts = cam + depth[ok, None] * rays[ok]
    found = G.propose(scene, bundled=spec, bundled_params=params).proposals if proposals is None else proposals
    out = []
    for prop in found:
        pts, _ = proposal_points(scene, rays, prop.mask, 1)
        memo = None if shared is None else shared.setdefault(prop.proposal_id, {})
        fit = fit_layered_front(pts, scene_pts, cam, spec, params, stage=stage, memo=memo)
        ev = None
        if not math.isnan(fit.yaw_rad):  # the same pose and face, the same evidence: the stage only judges it
            ev = None if memo is None else memo.get(("evidence", fit.face))
            if ev is None:
                ev = bundled_evidence(depth, rays, cam, fit, spec, params)
            if memo is not None:
                memo["evidence", fit.face] = ev
        reasons, shape, through = judge_evidence(stage, fit, ev, spec, params, b_openings_through=b_openings_through)
        out.append(BundledCandidate(prop.proposal_id, stage, "unconfirmed" if reasons else "confirmed_shape",
                                    reasons, shape, fit, ev, through))
    return out


DECISION_KEYS = ("n_b_frames", "b_cluster_m", "b_cluster_deg", "b_vote_share", "n_c_frames", "c_cluster_m",
                 "c_cluster_deg", "c_vote_share", "c_spread_lateral_m", "c_spread_along_m", "c_spread_deg",
                 "c_ambiguous_share", "c_search_half_m", "c_search_half_deg", "range_half_m", "range_half_deg",
                 "pick_half_m", "pick_half_deg", "b_distance_min_m", "b_distance_max_m")


def load_recognition_config(path, *, data: bytes | None = None) -> dict:
    """``config/real/recognition_bundled.yaml``: the two distances, the decision rules and BundledParams. Unknown or
    missing keys are refused (the file and the code must not drift apart). ``data``: the file's bytes already read
    (hashed by the caller), parsed instead of opening ``path`` again."""
    import dataclasses

    import yaml

    if data is not None:
        raw = yaml.safe_load(data.decode("utf-8"))
    else:
        with open(path) as fh:
            raw = yaml.safe_load(fh)
    want = {"b_observe_distance_m", "c_stop_distance_m", "decision", "format_params", "b_bounds"}
    if not isinstance(raw, dict) or set(raw) != want:
        raise ValueError(f"{path}: keys must be {sorted(want)}")
    for k in ("b_observe_distance_m", "c_stop_distance_m"):
        if not isinstance(raw[k], (int, float)) or not raw[k] > 0:
            raise ValueError(f"{path}: {k} must be a positive distance (lens to face, metres)")
    if not raw["c_stop_distance_m"] < raw["b_observe_distance_m"]:
        raise ValueError(f"{path}: C stops nearer than B observes")
    if set(raw["decision"]) != set(DECISION_KEYS):
        raise ValueError(f"{path}: decision keys must be {list(DECISION_KEYS)}")
    lo, hi = raw["decision"]["b_distance_min_m"], raw["decision"]["b_distance_max_m"]
    if not lo <= raw["b_observe_distance_m"] <= hi:
        raise ValueError(f"{path}: B observes inside its distance cells [{lo}, {hi}] m")
    from forklift_core.planning.b_approach import BOUND_KEYS

    bb = raw["b_bounds"]
    if not isinstance(bb, dict) or set(bb) != set(BOUND_KEYS):
        raise ValueError(f"{path}: b_bounds keys must be {list(BOUND_KEYS)}")
    for k in BOUND_KEYS:
        if k == "slam_pose_error_qualified":
            if not isinstance(bb[k], bool):
                raise ValueError(f"{path}: b_bounds.{k} must be true or false")
        elif isinstance(bb[k], bool) or not isinstance(bb[k], (int, float)) or not bb[k] >= 0:
            raise ValueError(f"{path}: b_bounds.{k} must be a non-negative number")
    fp = raw["format_params"]
    if not isinstance(fp, dict) or set(fp) != {"bundled"}:
        raise ValueError(f"{path}: format_params holds the bundled format only (EPAL 6 / T11 are not touched)")
    names = {f.name for f in dataclasses.fields(BundledParams)}
    unknown = set(fp["bundled"]) - (names - {"look_at"})
    if unknown:
        raise ValueError(f"{path}: not BundledParams fields: {sorted(unknown)}")
    return {"b_observe_distance_m": float(raw["b_observe_distance_m"]),
            "c_stop_distance_m": float(raw["c_stop_distance_m"]),
            "decision": dict(raw["decision"]), "params": BundledParams(**fp["bundled"]),
            "b_bounds": dict(bb)}


__all__ = ["BundledCandidate", "BundledParams", "DECISION_KEYS", "LayeredFront", "bundled_candidates",
           "bundled_evidence", "evidence_ray_mask", "expected_returns", "fit_layered_front", "judge_evidence", "load_recognition_config",
           "local_floor", "model_boxes"]


