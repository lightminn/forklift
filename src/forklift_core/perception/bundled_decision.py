# src/forklift_core/perception/bundled_decision.py
"""The operating path's B and C decisions for the bundled pallet over one still window's frames.

Designs: docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md 5 (the rules) and
docs/design/2026-12-04-real-recognition-bc.md 3.3 (the split). ``judge_b`` is two steps: ① ``read_frame`` per frame
-- every proposal read as the bundled pallet in ``base_link``, with the proposer's ``oversize`` objects; independent of
any map correction -- and ② ``range_stage`` -- the reads moved into the range's frame, the range's position / yaw
widths, an ``oversize`` inside it, the B distance cells and the vote. ② is geometry only, so the live loop re-runs it
under the current correction at commit, registration and every gate. ``judge_c`` keeps the window around the handed-over
B face (body frame, no correction) and ``range_check_c`` re-checks only the chosen C face. The same functions serve the
hardware-day rejudge tool. No truth, ROI or placement is an input.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

import numpy as np

from forklift_core.perception.bundled_pallet import BundledPalletSpec
from forklift_core.perception.bundled_recognition import BundledParams, bundled_candidates


@dataclass(frozen=True)
class Entry:
    """One proposal of one frame read as the bundled pallet: the deck's front-edge centre and the insertion yaw in the
    frame the read is expressed in; ``lens_to_face_m`` (along the insertion) does not depend on that frame."""
    x: float
    y: float
    yaw: float
    identity: str
    reasons: tuple
    openings_through: bool
    lens_to_face_m: float


@dataclass(frozen=True)
class Oversize:
    """An object too wide to be a pallet: its centre, its largest distance from it and -- when known -- its observed
    outline as 2 cm cells (x, y). The range check uses the outline; a circle of ``extent_m`` would swell a long wall
    toward the camera too (Codex 10a round 2 P2-1)."""
    x: float
    y: float
    extent_m: float
    cells: tuple = ()


@dataclass(frozen=True)
class FrameRead:
    entries: tuple
    oversize: tuple = ()


@dataclass(frozen=True)
class Range:
    """A pick range: centre (x, y), the approach / insertion yaw, half widths (position m, yaw deg)."""
    x: float
    y: float
    yaw: float
    half_m: float
    half_deg: float


@dataclass(frozen=True)
class Cluster:
    x: float
    y: float
    yaw: float
    votes: int
    openings_through: bool


@dataclass(frozen=True)
class BDecision:
    status: str          # candidate | several | none | b_unresolved | b_distance_out
    clusters: tuple
    dropped: dict = field(default_factory=dict)


@dataclass(frozen=True)
class CDecision:
    status: str          # c_result | c_unresolved | c_ambiguous
    face: tuple | None   # (x, y, yaw) in the B face's frame of reference (the body frame at the handover)
    votes: int = 0
    ambiguous: int = 0
    spread: tuple | None = None  # (lateral, along, yaw deg) of the winning cluster


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _apply(pose, x, y):
    px, py, pyaw = (float(v) for v in pose)
    c, s = math.cos(pyaw), math.sin(pyaw)
    return px + c * x - s * y, py + s * x + c * y


def moved(read: FrameRead, pose) -> FrameRead:
    """``read`` expressed in the frame where ``pose`` is the read frame's origin (e.g. base -> odom)."""
    pyaw = float(pose[2])
    ents = []
    for e in read.entries:
        x, y = _apply(pose, e.x, e.y)
        ents.append(replace(e, x=x, y=y, yaw=_wrap(e.yaw + pyaw)))
    over = []
    for o in read.oversize:
        x, y = _apply(pose, o.x, o.y)
        over.append(replace(o, x=x, y=y, cells=tuple(_apply(pose, cx, cy) for cx, cy in o.cells)))
    return FrameRead(tuple(ents), tuple(over))


def _oversize_hits(rng: Range, o: Oversize) -> bool:
    if o.cells:
        return any(_in_box(rng, cx, cy, CELL_M / 2 * math.sqrt(2)) for cx, cy in o.cells)
    return _in_box(rng, o.x, o.y, o.extent_m)


CELL_M = 0.02


def pallet_centre(face, deck_depth_m: float):
    """The registered pose (design 4.1): the face centre carried half the deck depth along the insertion."""
    x, y, yaw = (float(v) for v in face)
    return (x + math.cos(yaw) * deck_depth_m / 2, y + math.sin(yaw) * deck_depth_m / 2, yaw)


def _local(rng: Range, x: float, y: float):
    c, s = math.cos(rng.yaw), math.sin(rng.yaw)
    dx, dy = x - rng.x, y - rng.y
    return c * dx + s * dy, -s * dx + c * dy


def _in_box(rng: Range, x: float, y: float, reach_m: float = 0.0) -> bool:
    """Within the range's position box, or -- with ``reach_m`` -- within that distance of it (an object's extent)."""
    a, b = _local(rng, x, y)
    da, db = max(abs(a) - rng.half_m, 0.0), max(abs(b) - rng.half_m, 0.0)
    return math.hypot(da, db) <= reach_m + 1e-12


SHARE_TOL = 1e-3  # the shares are written to four places (2/3 as 0.6667): a count at the exact fraction is that fraction


def _frames(reads, decision: dict, key: str) -> int:
    n = int(decision[key])
    if len(reads) != n:
        raise ValueError(f"{len(reads)} frames where {key} = {n}: the vote counts against the configured frames")
    return n


def _face_check(face, box: Range) -> str | None:
    """A face against a box by the face centre itself: the C search window around the handed-over B face (design
    5.2), which is a face-to-face comparison."""
    x, y, yaw = (float(v) for v in face)
    d = abs(math.degrees(_wrap(yaw - box.yaw)))
    if d > 90.0:
        return "face_direction"
    if not _in_box(box, x, y) or d > box.half_deg + 1e-9:
        return "outside_recognition_range"
    return None


def range_check_c(face, rng: Range, *, deck_depth_m: float) -> str | None:
    """A face against the pick range (design 3.3, 10th edition): the range is centred on the pallet's centre as placed
    on the tape, so the box holds the face carried half the deck depth along the insertion -- the registered point
    (``pallet_centre``) -- not the face itself (10b plan independent review P1-1: a face 0.10 m in front of the centre
    passed while the pallet centre lay 0.25 m off). The direction is the face's own yaw."""
    return _face_check(pallet_centre(face, deck_depth_m), rng)


def _cluster(votes, cluster_m: float, cluster_deg: float):
    """votes: [(frame index, Entry)] in a fixed order -> [[(frame, Entry)]]; an entry joins the first cluster whose
    seed is within the position and yaw bounds; one frame gives a cluster one vote."""
    groups: list[list] = []
    for k, e in votes:
        for g in groups:
            s = g[0][1]
            if (math.hypot(e.x - s.x, e.y - s.y) <= cluster_m + 1e-12
                    and abs(math.degrees(_wrap(e.yaw - s.yaw))) <= cluster_deg + 1e-9):
                if all(k != kk for kk, _ in g):
                    g.append((k, e))
                break
        else:
            groups.append([(k, e)])
    return groups


def _median(group, axes: Range):
    """The cluster's median along ``axes`` (the range's insertion and lateral axes, the yaw from its approach), carried
    back: the same votes give the same pose whatever frame they are expressed in (Codex 10a round 1 P2-4)."""
    loc = [_local(axes, e.x, e.y) for _, e in group]
    a = float(np.median([v[0] for v in loc]))
    b = float(np.median([v[1] for v in loc]))
    d = float(np.median([_wrap(e.yaw - axes.yaw) for _, e in group]))
    c, s = math.cos(axes.yaw), math.sin(axes.yaw)
    return axes.x + c * a - s * b, axes.y + s * a + c * b, _wrap(axes.yaw + d)


def range_stage(reads, rng: Range, decision: dict, *, deck_depth_m: float) -> BDecision:
    """② of ``judge_b``: the reads (already in the range's frame) -> the B decision; an entry is in the range by its
    pallet centre (``range_check_c``)."""
    n = _frames(reads, decision, "n_b_frames")
    lo, hi = float(decision["b_distance_min_m"]), float(decision["b_distance_max_m"])
    dropped = {"unconfirmed": 0, "outside_range": 0, "face_direction": 0, "distance": 0}
    # an oversize object reaching into the range (its extent, not only its centre; P8b design 3.5)
    if any(_oversize_hits(rng, o) for r in reads for o in r.oversize):
        return BDecision("b_unresolved", (), dropped)
    votes = []
    for k, r in enumerate(reads):
        for e in r.entries:
            if e.identity != "confirmed_shape":
                dropped["unconfirmed"] += 1
                continue
            why = range_check_c((e.x, e.y, e.yaw), rng, deck_depth_m=deck_depth_m)
            if why == "face_direction":
                dropped["face_direction"] += 1
                continue
            if why is not None:
                dropped["outside_range"] += 1
                continue
            if not lo - 1e-9 <= e.lens_to_face_m <= hi + 1e-9:
                dropped["distance"] += 1
                continue
            votes.append((k, e))
    share = float(decision["b_vote_share"])
    groups = [g for g in _cluster(votes, float(decision["b_cluster_m"]), float(decision["b_cluster_deg"]))
              if len(g) / n >= share - SHARE_TOL]
    clusters = tuple(Cluster(*_median(g, rng), len(g), all(e.openings_through for _, e in g)) for g in groups)
    if not clusters:
        return BDecision("b_distance_out" if dropped["distance"] and not votes else "none", (), dropped)
    return BDecision("candidate" if len(clusters) == 1 else "several", clusters, dropped)


def c_decide(reads, b_face, window, decision: dict) -> CDecision:
    """C over its frames (reads in the frame of ``b_face``): window, one vote per frame, ambiguity, majority, spread."""
    half_m, half_deg = (float(v) for v in window)
    win = Range(float(b_face[0]), float(b_face[1]), float(b_face[2]), half_m, half_deg)
    n = _frames(reads, decision, "n_c_frames")
    votes, ambiguous = [], 0
    for k, r in enumerate(reads):
        inside = [e for e in r.entries if e.identity == "confirmed_shape"
                  and _face_check((e.x, e.y, e.yaw), win) is None]
        if len(inside) >= 2:
            ambiguous += 1
        elif inside:
            votes.append((k, inside[0]))
    if ambiguous / n > float(decision["c_ambiguous_share"]) + SHARE_TOL:
        return CDecision("c_ambiguous", None, 0, ambiguous)
    groups = _cluster(votes, float(decision["c_cluster_m"]), float(decision["c_cluster_deg"]))
    if not groups:
        return CDecision("c_unresolved", None, 0, ambiguous)
    best = max(groups, key=len)
    if len(best) / n < float(decision["c_vote_share"]) - SHARE_TOL:
        return CDecision("c_unresolved", None, len(best), ambiguous)
    along = [_local(win, e.x, e.y)[0] for _, e in best]
    lateral = [_local(win, e.x, e.y)[1] for _, e in best]
    yaws = [math.degrees(_wrap(e.yaw - win.yaw)) for _, e in best]
    spread = (max(lateral) - min(lateral), max(along) - min(along), max(yaws) - min(yaws))
    if (spread[0] > float(decision["c_spread_lateral_m"]) + 1e-12 or spread[1] > float(decision["c_spread_along_m"])
            + 1e-12 or spread[2] > float(decision["c_spread_deg"]) + 1e-9):
        return CDecision("c_unresolved", None, len(best), ambiguous, spread)
    return CDecision("c_result", _median(best, win), len(best), ambiguous, spread)


def read_frame(scene, spec: BundledPalletSpec, *, stage: str, params: BundledParams = BundledParams(),
               b_openings_through: bool | None = None) -> FrameRead:
    """① one frame in ``base_link``: every proposal read under the stage's rules, plus the proposer's oversize."""
    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception.instance_fit import camera_xyz

    found = G.propose(scene, bundled=spec, bundled_params=params)
    cands = bundled_candidates(scene, spec, stage=stage, b_openings_through=b_openings_through, params=params,
                               proposals=found.proposals)
    cam = np.asarray(camera_xyz(scene), float)
    ents = []
    for c in cands:
        f = c.fit
        if math.isnan(f.yaw_rad):
            continue
        fx, fy = (float(v) for v in f.face_centre_xy)
        along = (fx - cam[0]) * math.cos(f.yaw_rad) + (fy - cam[1]) * math.sin(f.yaw_rad)
        ents.append(Entry(fx, fy, float(f.yaw_rad), c.identity, tuple(c.reasons), bool(c.openings_through),
                          float(along)))
    over = tuple(Oversize(float(o.centre_xy[0]), float(o.centre_xy[1]), float(o.extent_m),
                          _outline(scene, o.centre_xy))
                 for o in found.failures if o.reason == "oversize" and o.centre_xy is not None)
    return FrameRead(tuple(ents), over)


def _outline(scene, centre_xy) -> tuple:
    """The oversize component's observed cells: the proposer's components labelled again the same way (its private
    labelling, read only -- the proposer itself is not changed) and the one whose median is this failure's centre."""
    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception.instance_fit import camera_xyz, pixel_rays

    gp = G.GeometricParams()
    depth = np.asarray(scene.depth_m, dtype=float)
    valid = np.isfinite(depth) & (depth > 0)
    cam = camera_xyz(scene)
    points = cam + np.where(valid, depth, 0.0)[..., None] * pixel_rays(scene)
    r = np.hypot(points[..., 0] - cam[0], points[..., 1] - cam[1])
    keep = valid & (r <= gp.range_max_m) & (points[..., 2] > gp.floor_a_m + gp.floor_b_per_m * r * r)
    labels = G._components(keep, depth, gp)  # noqa: SLF001
    want = np.asarray(centre_xy, float)
    for lab in np.unique(labels[labels >= 0]):
        xy = points[labels == lab][:, :2]
        if len(xy) >= gp.min_pixels and np.allclose(np.median(xy, axis=0), want, atol=1e-9):
            cells = np.unique(np.floor(xy / CELL_M).astype(int), axis=0)
            return tuple((float((i + 0.5) * CELL_M), float((j + 0.5) * CELL_M)) for i, j in cells)
    return ()


def judge_b(frames, spec: BundledPalletSpec, range_base: Range, decision: dict,
            params: BundledParams = BundledParams()) -> BDecision:
    """B over the window's frames, all in ``base_link`` (one still pose): ① then ② with the range moved there."""
    return range_stage([read_frame(s, spec, stage="B", params=params) for s in frames], range_base, decision,
                       deck_depth_m=spec.deck_depth_m)


def judge_c(frames, spec: BundledPalletSpec, b_face_base, window, decision: dict,
            params: BundledParams = BundledParams(), *, b_openings_through: bool | None) -> CDecision:
    """C over the window's frames around the handed-over B face (body frame; the truck has not moved since)."""
    reads = [read_frame(s, spec, stage="C", params=params, b_openings_through=b_openings_through) for s in frames]
    return c_decide(reads, b_face_base, window, decision)


__all__ = ["BDecision", "CDecision", "Cluster", "Entry", "FrameRead", "Oversize", "Range", "c_decide", "judge_b",
           "judge_c", "moved", "pallet_centre", "range_check_c", "range_stage", "read_frame"]
