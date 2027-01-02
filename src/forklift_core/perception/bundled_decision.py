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
from forklift_core.perception.bundled_recognition import (BundledParams, LayeredFront, bundled_candidates,
                                                          opening_blockage, registration_blocked)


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
    blocked: bool = False        # the registration blockage of this read (``registration_blocked``)
    evidence_only: bool = False  # a failed fit with a finite face pose: never a vote, only a member's evidence
    blockage: tuple = ()         # ``opening_blockage`` of this read, for the record only (design 6.5)
    deck_span_m: float | None = None  # how wide the deck was read; no rule here reads it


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
    counts: dict = field(default_factory=dict)  # per-reason counts of reads that are no entry or only evidence
    floor: object = None  # ``floor_refit.FloorRefit`` of this frame; None = read by the stated floor as it is
    # C: the returns at the blades' height (``blade_way.low_points``), in the read's own frame whatever ``moved`` made
    # of the entries
    low: object = field(default=None, compare=False, repr=False)
    ahead: object = field(default=None, compare=False, repr=False)  # C: ``blade_way.ahead_cells``, in the read's own frame


@dataclass(frozen=True)
class Range:
    """A pick range: centre (x, y), the approach / insertion yaw, half widths (position m, yaw deg). ``picked``: a
    rough pick by hand searched widely (plan 2026-12-17) -- every object seen is listed and none is suggested when the
    operator has a choice."""
    x: float
    y: float
    yaw: float
    half_m: float
    half_deg: float
    picked: bool = False


@dataclass(frozen=True)
class Cluster:
    x: float
    y: float
    yaw: float
    votes: int
    openings_through: bool
    confidence: str = "high"     # high: the strict pass; low: the low-confidence pass or a short window
    flags: tuple = ()            # missed accuracy rules (warnings) and pick gates, sorted
    rank: int = 0
    shape: bool = True           # a confirmed or spec-only vote
    blocked: int = 0             # members with a registration blockage
    registrable: bool = True     # no pick gate: outside_recognition_range, face_direction
    suggested: bool = False      # the first registrable row by rank; never registered by itself
    range_votes: tuple = ()      # (gate, member count) for the record
    members: int = 0
    reasons: tuple = ()          # (reason, count) over the members, evidence-only and blocked counted too
    reads: tuple = field(default=(), compare=False, repr=False)  # (frame, Entry) of each vote: which readings it is


@dataclass(frozen=True)
class BDecision:
    status: str          # candidate | several | low_confidence | none
    clusters: tuple
    dropped: dict = field(default_factory=dict)
    counts: dict = field(default_factory=dict)  # fit failures, evidence-only reads, oversize (and in the range)
    frames: tuple = ()   # (got, wanted)


@dataclass(frozen=True)
class CDecision:
    status: str          # c_result | c_unresolved | c_ambiguous
    face: tuple | None   # (x, y, yaw) in the frame of the reads and the B face
    votes: int = 0
    ambiguous: int = 0
    spread: tuple | None = None  # (lateral, along, yaw deg) of the winning cluster
    # Codex 10b-3a impl round 1: the shortfalls as warnings, the blockage near the chosen face, the frames got
    flags: tuple = ()
    confidence: str = "high"
    blocked: int = 0
    frames: tuple = ()   # (got, wanted)
    reasons: dict = field(default_factory=dict)  # the unconfirmed votes' reasons (the fallback pool)
    rivals: tuple = ()   # Rival reads (frame of the reads): projected again at commit and register
    blockage: tuple = ()  # (frame, blocked, Entry.blockage) per member of the chosen face, the record only (6.5)
    non_pallet: bool = False  # a read in the window held for not a pallet (NON_PALLET): no relook (5 design 2.1)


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
    return FrameRead(tuple(ents), tuple(over), dict(read.counts), read.floor, read.low, read.ahead)


def blockage_record(blockage) -> list:
    """``CDecision.blockage`` as JSON: one row per member, its frame, whether it is a blocked member (the gate's own
    verdict) and per opening the observed rays, the blocked share (None with no ray), the densest block and the lane
    bins' [returned, blocked] (design 6.5)."""
    return [{"frame": int(k), "blocked": bool(b),
             "openings": [{"observed": o, "share": s, "cluster": c, "lanes": [list(v) for v in lanes]}
                          for o, s, c, lanes in ops]} for k, b, ops in blockage]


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
    """The cluster's median along ``axes`` (the range's insertion and lateral axes), carried back: the same votes give
    the same pose whatever frame they are expressed in (Codex 10a round 1 P2-4). The yaw is taken around the
    cluster's first vote, not the range's yaw: votes at +179 and -179 deg give 180, not 0 (plan 2026-12-05 1)."""
    loc = [_local(axes, e.x, e.y) for _, e in group]
    a = float(np.median([v[0] for v in loc]))
    b = float(np.median([v[1] for v in loc]))
    ref = group[0][1].yaw
    d = float(np.median([_wrap(e.yaw - ref) for _, e in group]))
    c, s = math.cos(axes.yaw), math.sin(axes.yaw)
    return axes.x + c * a - s * b, axes.y + s * a + c * b, _wrap(ref + d)


# B's pick gates. A member's registration blockage is not one (plan 2026-12-07, lead (i-b)): on the real bundled
# pallet B cannot resolve the openings at 1.5-2 m (the D435i's edge mixing reads the empty pocket as blocked), so B
# registers the approach with the warning b_opening_blocked and hands over openings_through False; C's own blockage
# (``c_gate``) and its low confidence on the unverified handoff carry the insertion.
GATES = ("outside_recognition_range", "face_direction")


def _near_entry(a, b, cluster_m, cluster_deg) -> bool:
    return (math.hypot(a.x - b.x, a.y - b.y) <= cluster_m + 1e-12
            and abs(math.degrees(_wrap(a.yaw - b.yaw))) <= cluster_deg + 1e-9)


def _same_ground(a, b, cluster_m) -> bool:
    """One place whatever the turn; not the faces of two pallets back to back."""
    return math.hypot(a.x - b.x, a.y - b.y) <= cluster_m + 1e-12 and abs(_wrap(a.yaw - b.yaw)) < math.pi / 2


def _group_all(entries, cluster_m, cluster_deg):
    """[(frame, Entry)] -> [[(frame, Entry)]] keeping every entry (the members), seeded like ``_cluster``."""
    groups: list[list] = []
    for k, e in entries:
        for g in groups:
            if _near_entry(e, g[0][1], cluster_m, cluster_deg):
                g.append((k, e))
                break
        else:
            groups.append([(k, e)])
    return groups


def _accepted(votes, groups, cluster_m, cluster_deg) -> list:
    """Per group of ``_cluster``, every vote it accepted before one vote per frame: the first group whose seed is
    within the bounds, as ``_cluster`` assigns them (Codex bundle-3 impl round 1 P1 / round 2 P2-2)."""
    out = [[] for _ in groups]
    for k, e in votes:
        for i, g in enumerate(groups):
            if _near_entry(e, g[0][1], cluster_m, cluster_deg):
                out[i].append((k, e))
                break
    return out


def _members(core, every, cluster_m, cluster_deg):
    """The cluster's accepted entries plus every other entry (evidence-only too) within the bounds of one of them --
    one hop: an entry added as evidence never carries the link further, so a neighbour's blockage stays its own."""
    out = list(core)
    seen = {(k, id(e)) for k, e in core}
    for k, e in every:
        if (k, id(e)) not in seen and any(_near_entry(e, m, cluster_m, cluster_deg) for _, m in core):
            out.append((k, e))
            seen.add((k, id(e)))
    return out


def _shape(e) -> bool:
    return e.identity == "confirmed_shape" or tuple(e.reasons) == ("spec_provisional",)


def _cluster_of(votes, members, rng: Range, *, n, share, lo, hi, deck_depth_m, low, extra=()):
    confirmed = [v for v in votes if v[1].identity == "confirmed_shape"]
    pose = _median(confirmed or votes, rng)
    flags = set(extra)
    if low:
        for _, e in votes:
            rs = set(e.reasons)
            if e.identity != "confirmed_shape" and rs - {"spec_provisional"}:
                flags.add("unconfirmed")
            flags.update(rs & {"opening_unobserved", "spec_provisional"})
            if not lo - 1e-9 <= e.lens_to_face_m <= hi + 1e-9:
                flags.add("distance")
        if len(votes) / n < share - SHARE_TOL:
            flags.add("vote_short")
    gate = range_check_c(pose, rng, deck_depth_m=deck_depth_m)
    if gate is not None:
        flags.add(gate)
    blocked = sum(1 for _, e in members if e.blocked)
    if blocked:
        flags.add("b_opening_blocked")
    # a blocked member hands over unverified too (Codex plan 2026-12-07 round 2 P1): nine confirmed votes beside one
    # blocked member must not give C a verified opening
    through = all(e.openings_through for _, e in votes) and not blocked
    if not through:
        flags.add("b_openings_unverified")
    rv: dict = {}
    reasons: dict = {}  # the chosen cluster's own per-reason counts (plan 2: the registration record)
    for _, e in members:
        for r in (("evidence_only",) if e.evidence_only else ()) + tuple(e.reasons) + (
                ("blocked",) if e.blocked else ()):
            reasons[r] = reasons.get(r, 0) + 1
        if not e.evidence_only:
            why = range_check_c((e.x, e.y, e.yaw), rng, deck_depth_m=deck_depth_m)
            if why is not None:
                rv[why] = rv.get(why, 0) + 1
    return Cluster(*pose, len(votes), through, confidence="low" if low else "high", flags=tuple(sorted(flags)),
                   shape=any(_shape(e) for _, e in votes), blocked=blocked,
                   registrable=not flags & set(GATES), range_votes=tuple(sorted(rv.items())), members=len(members), reads=tuple(votes),
                   reasons=tuple(sorted(reasons.items())))


def rank_clusters(clusters, rng: Range, deck_depth_m: float) -> tuple:
    """① shape evidence, ② pallet-centre distance to the range centre, ③ votes, ④ the order given; the first
    registrable row is suggested (never a non-registrable one)."""
    def key(item):
        i, c = item
        px, py, _ = pallet_centre((c.x, c.y, c.yaw), deck_depth_m)
        return (not c.shape, math.hypot(px - rng.x, py - rng.y), -c.votes, i)

    order = [c for _, c in sorted(enumerate(clusters), key=key)]
    out, suggested = [], rng.picked and sum(c.registrable for c in clusters) > 1  # the operator chooses
    for r, c in enumerate(order):
        sug = c.registrable and not suggested
        suggested = suggested or sug
        out.append(replace(c, rank=r, suggested=sug))
    return tuple(out)


def _counts(reads, rng: Range) -> dict:
    out: dict = {}
    for r in reads:
        for k, v in r.counts.items():
            out[k] = out.get(k, 0) + int(v)
        for e in r.entries:
            if e.evidence_only:
                out["evidence_only"] = out.get("evidence_only", 0) + 1
            for why in e.reasons:  # every read's own reasons, in a cluster or not (Codex round 2 P2-3)
                out[f"reason:{why}"] = out.get(f"reason:{why}", 0) + 1
        for o in r.oversize:
            out["oversize"] = out.get("oversize", 0) + 1
            if _oversize_hits(rng, o):
                out["oversize_in_range"] = out.get("oversize_in_range", 0) + 1
    return out


def range_stage(reads, rng: Range, decision: dict, *, deck_depth_m: float, frames_wanted: int | None = None
                ) -> BDecision:
    """② of ``judge_b``: the reads (already in the range's frame) -> the B decision; an entry is in the range by its
    pallet centre (``range_check_c``). Plan docs/plans/2026-12-05-recognition-attempt.md 1: the strict pass first and
    unchanged; only when it gives nothing, a low-confidence pass over every entry with a finite pose. Both passes flag
    the registration blockage of any member. ``frames_wanted``: a window cut short at the deadline -- the frames got
    are the denominator, every candidate is low confidence with ``frames_short``. ``rng.picked``: the low-confidence
    pass runs beside a strict pass that found something too, and each object is listed once (``_one_per_object``)."""
    if frames_wanted is None:
        n = _frames(reads, decision, "n_b_frames")
        wanted = n
    else:
        n, wanted = len(reads), int(frames_wanted)
        if not 0 < n <= wanted:
            raise ValueError(f"{n} frames of {wanted} wanted")
    short = n < wanted
    lo, hi = float(decision["b_distance_min_m"]), float(decision["b_distance_max_m"])
    share = float(decision["b_vote_share"])
    cm, cdeg = float(decision["b_cluster_m"]), float(decision["b_cluster_deg"])
    counts = _counts(reads, rng)
    every = [(k, e) for k, r in enumerate(reads) for e in r.entries
             if all(math.isfinite(v) for v in (e.x, e.y, e.yaw))]
    kw = dict(n=n, share=share, lo=lo, hi=hi, deck_depth_m=deck_depth_m)
    # the strict pass, unchanged (an oversize object reaching into the range gives nothing here)
    dropped = {"unconfirmed": 0, "outside_range": 0, "face_direction": 0, "distance": 0}
    groups = []
    if not counts.get("oversize_in_range"):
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
        found = _cluster(votes, cm, cdeg)
        taken = _accepted(votes, found, cm, cdeg)
        groups = [(g, a) for g, a in zip(found, taken) if len(g) / n >= share - SHARE_TOL]
    if groups:
        clusters = [_cluster_of(g, _members(a, every, cm, cdeg), rng, low=short,
                                extra=("frames_short",) if short else (), **kw) for g, a in groups]
        if rng.picked:
            used = {(k, id(e)) for _, acc in groups for k, e in acc}
            rest = [v for v in every if (v[0], id(v[1])) not in used]
            rows = [(c, frozenset(k for k, _ in acc)) for c, (_, acc) in zip(clusters, groups)]
            clusters = _one_per_object(rows + _low_clusters(rest, rng, counts, cm, cdeg, short, kw), deck_depth_m,
                                       dropped)
        clusters = rank_clusters(clusters, rng, deck_depth_m)
        status = "low_confidence" if short else ("candidate" if len(clusters) == 1 else "several")
        return BDecision(status, clusters, dropped, counts, (n, wanted))
    rows = _low_clusters(every, rng, counts, cm, cdeg, short, kw)
    clusters = _one_per_object(rows, deck_depth_m, dropped) if rng.picked else [c for c, _ in rows]
    if not clusters:
        return BDecision("none", (), dropped, counts, (n, wanted))
    return BDecision("low_confidence", rank_clusters(clusters, rng, deck_depth_m), dropped, counts, (n, wanted))


def _low_clusters(every, rng: Range, counts: dict, cm: float, cdeg: float, short: bool, kw: dict) -> list:
    """The low-confidence pass: one vote per frame per cluster, the fewest reasons first (a confirmed one first).
    (cluster, the frames it was read in) each."""
    pool = sorted((v for v in every if not v[1].evidence_only),
                  key=lambda v: (v[0], v[1].identity != "confirmed_shape", len(v[1].reasons)))
    extra = tuple(f for f, on in (("frames_short", short), ("oversize_in_range", counts.get("oversize_in_range")))
                  if on)
    clusters = []
    for g in _group_all(pool, cm, cdeg):
        firsts, frames = [], set()
        for k, e in g:
            if k not in frames:
                frames.add(k)
                firsts.append((k, e))
        clusters.append((_cluster_of(firsts, _members(g, every, cm, cdeg), rng, low=True, extra=extra, **kw),
                         frozenset(frames)))
    return clusters


SAME_OBJECT_M = 0.20  # two pallets' centres stand at least a deck depth (0.295 m) apart


def _one_per_object(rows, deck_depth_m: float, dropped: dict) -> list:
    """``rows`` (cluster, its frames): readings of one object as its best one -- registrable, then high confidence, then
    shape evidence, then votes, then the order given; the others are counted (``same_object``). One object: pallet
    centres within ``SAME_OBJECT_M``, and neither row read in a frame beside any other row -- such a frame shows two
    objects, wherever their clusters' centres end up, and all of them stay (Codex rounds 1-4)."""
    at = [pallet_centre((c.x, c.y, c.yaw), deck_depth_m) for c, _ in rows]
    n = range(len(rows))
    beside = [any(rows[i][1] & rows[k][1] for k in n if k != i) for i in n]
    order = sorted(n, key=lambda i: (not rows[i][0].registrable, rows[i][0].confidence != "high",
                                     not rows[i][0].shape, -rows[i][0].votes, i))
    kept: list = []
    for i in order:
        if not beside[i] and any(not beside[k] and math.hypot(at[i][0] - at[k][0], at[i][1] - at[k][1]) <= SAME_OBJECT_M
                                 for k in kept):
            dropped["same_object"] = dropped.get("same_object", 0) + 1
            continue
        kept.append(i)
    return [rows[i][0] for i in sorted(kept)]


SAME_PLACE_M = 0.05  # B's own cluster width (b_cluster_m): a reading this near an object's first is it again
OTHER_MIN_FRAMES = 2  # one frame's reading alone is no obstacle


@dataclass(frozen=True)
class Seen:
    """An object read as a pallet, wherever it stands: its face in the reads' frame and the readings it is."""
    face: tuple
    reads: tuple  # (frame, Entry) each


def _pairs(cost: dict) -> dict:
    """j -> i, one to one over the allowed pairs ``cost`` ((i, j) -> distance): as many as there can be, and of those
    the least distance in all (shortest augmenting paths; a greedy nearest first can leave a pair out)."""
    of_j: dict = {}
    while True:
        of_i = {i: j for j, i in of_j.items()}
        best = {("i", i): (0.0, None) for i, _ in cost if i not in of_i}
        for _ in range(2 * len(cost) + 1):
            moved = False
            for (i, j), d in cost.items():
                a, b, w = (("j", j), ("i", i), -d) if of_j.get(j) == i else (("i", i), ("j", j), d)
                if a in best and best[a][0] + w < best.get(b, (math.inf,))[0] - 1e-12:
                    best[b], moved = (best[a][0] + w, a), True
            if not moved:
                break
        ends = [(best["j", j][0], j) for j in {j for _, j in cost} if j not in of_j and ("j", j) in best]
        if not ends:
            return of_j
        at = ("j", min(ends)[1])
        while at is not None:  # back along the path: every "i" on it takes the "j" after it
            before = best[at][1]
            of_j[at[1]] = before[1]
            at = best[before][1]


def seen_pallets(reads, *, deck_depth_m: float) -> tuple:
    """Every object read as a pallet in ``OTHER_MIN_FRAMES`` frames (plan 2026-12-17: what the paths keep clear of,
    whatever the placement range says). Frame by frame, the readings with their pallet centre within ``SAME_OBJECT_M``
    of an object's first are that object, one to one (``_pairs``): the ones read again in place (``SAME_PLACE_M``)
    first, then as many of the others as there can be -- two in one frame are two, in whatever order they came (Codex
    rounds 3-5 P1). An object's place is the median along its median yaw. A face judged not to be a pallet's is left out, a blocked opening is not."""
    not_one = set(HARD_REASONS) - {"opening_blocked"}
    groups: list[tuple] = []  # (the first's centre, [(frame, Entry)])
    for k, r in enumerate(reads):
        new = [(pallet_centre((e.x, e.y, e.yaw), deck_depth_m), e) for e in r.entries
               if not e.evidence_only and not set(e.reasons) & not_one
               and all(math.isfinite(v) for v in (e.x, e.y, e.yaw))]
        cost = {(i, j): d for i, g in enumerate(groups) for j, (at, _) in enumerate(new)
                if (d := math.hypot(at[0] - g[0][0], at[1] - g[0][1])) <= SAME_OBJECT_M}
        used = _pairs({q: d for q, d in cost.items() if d <= SAME_PLACE_M})
        used |= _pairs({(i, j): d for (i, j), d in cost.items() if j not in used and i not in used.values()})
        for j, i in used.items():
            groups[i][1].append((k, new[j][1]))
        groups += [(at, [(k, e)]) for j, (at, e) in enumerate(new) if j not in used]
    out = []
    for _, g in groups:
        if len(g) < OTHER_MIN_FRAMES:
            continue
        ref = g[0][1]
        yaw = ref.yaw + float(np.median([_wrap(e.yaw - ref.yaw) for _, e in g]))
        out.append(Seen(_median(g, Range(ref.x, ref.y, yaw, 0.0, 0.0)), tuple(g)))
    return tuple(out)


# what the frame shows is no pallet or no way in. ``floor_mismatch`` is not one (plan 2026-12-21 2.3): the pallet stands
# where it was read, and the difference is told as a warning
def mostly_blocked(reads) -> bool:
    """C: the opening is blocked in more than half of the frames that read the face -- one frame's is left out (plan
    2026-12-21 2.3). ``reads``: (frame, blocked, ...) per member (``CDecision.blockage``); a frame may hold several."""
    frames = {k for k, *_ in reads}
    return 2 * len({k for k, blocked, *_ in reads if blocked}) > len(frames)


HARD_REASONS = ("material_fill", "seen_through", "exterior", "opening_blocked")
UNSEEN = ("opening_unobserved", "lane_unobserved")  # of the openings: not seen, neither free nor blocked
OPENINGS = ("b_openings_unverified", *UNSEEN, "opening_blocked")  # what is said of the openings alone
NON_PALLET = ("material_fill", "seen_through", "exterior")  # what says the thing read is not a pallet at all


def _in_window(face, win: Range, centre_depth_m: float | None) -> bool:
    """A read in C's window: by its face (the first C), or by its pallet centre against a window on B's centre
    (``centre_depth_m``, the relook's: design docs/design/2026-12-22-c-relook-mission-path.md 2.5)."""
    if centre_depth_m is not None:
        face = pallet_centre(face, centre_depth_m)
    return _face_check(face, win) is None


@dataclass(frozen=True)
class Rival:
    """One rival read of C's frames: its face and the frame it was seen in. Kept one by one, never as a group median,
    so the verdict does not depend on the order or the number of reads (Codex 10b-3a impl round 2 P1)."""
    face: tuple
    frame: int


def rival_status(rivals, window: Range, rng: Range | None, deck_depth_m: float | None, *, cluster_m: float,
                 cluster_deg: float, centre_depth_m: float | None = None) -> str | None:
    """The rival reads in the window or with their pallet centre in the placement range: two of them from different
    frames within ``cluster_m`` / ``cluster_deg`` of each other refuse (``c_ambiguous``), any other is the warning
    ``c_competitor_seen``, none is None (plan 10b-3a; Codex 10b-3a plan check P1-1). The reads are frozen; the caller
    projects them with the correction of its own moment (plan check P1-2). Pairwise, so independent of order."""
    eligible = [rv for rv in rivals
                if _in_window(rv.face, window, centre_depth_m) or (
                    rng is not None and deck_depth_m is not None
                    and range_check_c(rv.face, rng, deck_depth_m=deck_depth_m) is None)]
    for i, a in enumerate(eligible):
        ea = Entry(*a.face, "", (), True, 0.0)
        for b in eligible[i + 1:]:
            if b.frame != a.frame and _near_entry(ea, Entry(*b.face, "", (), True, 0.0), cluster_m, cluster_deg):
                return "c_ambiguous"
    return "c_competitor_seen" if eligible else None


def _tie_key(e: Entry, win: Range, centre_depth_m: float | None = None):
    """A same-face vote's order: the fewest reasons, then the nearest to B's face in its own frame (distance, |yaw|,
    lateral, along, signed yaw) -- the same under any correction that moves the reads and B's face together, and
    total for distinct poses (Codex 10b-3a impl round 5 P2: equal and opposite yaws). On the relook's window the
    read's pallet centre against B's (Codex c-relook impl round 1 P2-2)."""
    x, y = (e.x, e.y) if centre_depth_m is None else pallet_centre((e.x, e.y, e.yaw), centre_depth_m)[:2]
    a, b = _local(win, x, y)
    d = _wrap(e.yaw - win.yaw)
    return len(e.reasons), round(math.hypot(a, b), 9), round(abs(d), 9), round(b, 9), round(a, 9), round(d, 9)


LEGS_SHARE = 0.5


def c_decide(reads, b_face, window, decision: dict, *, rng: Range | None = None, deck_depth_m: float | None = None,
             frames_wanted: int | None = None, centre_depth_m: float | None = None,
             openings_apart: bool = False) -> CDecision:
    """C over its frames (reads, ``b_face`` and ``rng`` in one frame): window, one vote per frame, identity, spread.

    Plan docs/plans/2026-12-06-recognition-bc-open.md 10b-3a (Codex 10b-3a impl round 1 and plan check). The votes are
    the window's confirmed faces, or without one every finite read there without an observed physical contradiction
    (``HARD_REASONS``). The members are every finite read near a vote of the chosen cluster; a blocked one is the
    physical gate (``blocked``). Every other non-evidence-only read is a rival (``rival_status``) -- but one that stands
    where the chosen cluster does and is only turned otherwise: two pallets do not stand in one place (``_same_ground``;
    the truck's looks of 2026-12-22 and 23 from 1.4-1.8 m, one pallet read -3 to +5 deg, were called two). Such a read is a
    member -- its openings count into ``blocked`` -- and, in two frames or more, part of the spread. Shortfalls warn on
    the unique link -- ``c_unconfirmed``, ``c_low_votes``, ``c_spread_wide``, ``frames_short`` -- all low confidence.

    ``openings_apart`` (docs/plans/2026-12-23-c-near-read.md 4): what is said of the openings alone (``OPENINGS``) takes
    no frame's vote for the place away. Seen blocked is ``blocked`` as ever; not seen in most votes warns
    ``openings_unseen``, which says nothing of the place. Where fewer than two frames agree that way, the reads that
    doubt the legs' depth alone count too, half the frames agreeing at least (``c_legs_unseen``, a warning)."""
    half_m, half_deg = (float(v) for v in window)
    # the relook's window on B's pallet centre (``centre_depth_m``): B's centre and each read's (design 2.5)
    anchor = b_face if centre_depth_m is None else pallet_centre(b_face, centre_depth_m)
    win = Range(float(anchor[0]), float(anchor[1]), float(anchor[2]), half_m, half_deg)
    if frames_wanted is None:
        n = _frames(reads, decision, "n_c_frames")
        wanted = n
    else:
        n, wanted = len(reads), int(frames_wanted)
        if not 0 < n <= wanted:
            raise ValueError(f"{n} frames of {wanted} wanted")
    frames = (n, wanted)
    cm, cdeg = float(decision["c_cluster_m"]), float(decision["c_cluster_deg"])

    def finite(e):
        return all(math.isfinite(v) for v in (e.x, e.y, e.yaw))

    def in_win(e):
        return _in_window((e.x, e.y, e.yaw), win, centre_depth_m)

    every = [(k, e) for k, r in enumerate(reads) for e in r.entries if finite(e)]
    apart = set(OPENINGS) if openings_apart else set()

    def settled(e):
        return e.identity == "confirmed_shape" or (openings_apart and bool(e.reasons) and set(e.reasons) <= apart)

    def legs_alone(e):
        return e.evidence_only and not e.blocked and set(e.reasons) - {"b_openings_unverified"} == {"setback_mismatch"}

    confirmed = any(settled(e) and not e.evidence_only and in_win(e) for _, e in every)

    def votable(e):
        if e.evidence_only or not in_win(e):
            return False
        return settled(e) if confirmed else not set(e.reasons) & (set(HARD_REASONS) - apart)

    def grouped(votable):
        votes, ambiguous = [], 0
        for k, r in enumerate(reads):
            inside = [e for e in r.entries if finite(e) and votable(e)]
            # same-face fits of one frame are one face only when every pair agrees within c_cluster (Codex 10b-3a impl
            # round 2 P2-3, round 3 P2: no chaining through a middle fit); the vote is the fewest reasons, ties broken in
            # B's face frame -- nearest to B's face -- so the map correction cannot change the choice (round 4 P2)
            if any(not _near_entry(a, b, cm, cdeg) for i, a in enumerate(inside) for b in inside[i + 1:]):
                ambiguous += 1
            elif inside:
                votes.append((k, min(inside, key=lambda e: _tie_key(e, win, centre_depth_m))))
        return _cluster(votes, cm, cdeg), ambiguous

    groups, ambiguous = grouped(votable)
    legs = False
    sure = grouped(lambda e: in_win(e) and not e.evidence_only and settled(e))[0] if openings_apart else ()
    if openings_apart and max(map(len, sure), default=0) < 2:
        # the round tool's rule (tools/hwday/pallet_look.py KIND, docs/validation/2026-12-25-operating-near-read.md):
        # the legs' 14 mm drown in a noisy depth while the face stands where a sure read puts it
        more, amb = grouped(lambda e: in_win(e) and (not e.evidence_only and settled(e) or legs_alone(e)))
        if max(map(len, more), default=0) >= max(2, LEGS_SHARE * n - SHARE_TOL):
            groups, ambiguous, legs = more, amb, True
    if ambiguous / n > float(decision["c_ambiguous_share"]) + SHARE_TOL:
        return CDecision("c_ambiguous", None, 0, ambiguous, frames=frames)
    if not groups:
        # a read in the window held for not a pallet: the person, never a relook (design 2.1)
        non_pallet = any(in_win(e) and not e.evidence_only and set(e.reasons) & set(NON_PALLET) for _, e in every)
        return CDecision("c_unresolved", None, 0, ambiguous, frames=frames, non_pallet=non_pallet)
    best = max(groups, key=len)
    # the same pallet, however it was turned: what it says of the openings counts, a failed fit's evidence too (Codex P1)
    members = [(k, e) for k, e in every
               if any(_near_entry(e, v, cm, cdeg) or _same_ground(e, v, cm) for _, v in best)]
    member_ids, best_ids = {id(e) for _, e in members}, {id(e) for _, e in best}
    rivals = tuple(Rival((e.x, e.y, e.yaw), k) for k, e in every
                   if (not e.evidence_only or legs and legs_alone(e)) and id(e) not in member_ids)
    # its reads the chosen cluster did not take, the other clusters' votes among them
    voted = {id(e) for g in groups for _, e in g}
    turned = [(k, e) for k, e in members if id(e) not in best_ids and (not e.evidence_only or legs and legs_alone(e))
              and (id(e) in voted or not any(_near_entry(e, v, cm, cdeg) for _, v in best))]
    rv = rival_status(rivals, win, rng, deck_depth_m, cluster_m=cm, cluster_deg=cdeg, centre_depth_m=centre_depth_m)
    if rv == "c_ambiguous":
        return CDecision("c_ambiguous", None, len(best), ambiguous, frames=frames, rivals=rivals)
    face = _median(best, win)
    flags = ["c_competitor_seen"] if rv else []
    # a turn read otherwise in two frames or more is the turn not known yet (Codex P2): wide, looked at from nearer
    read = [*best, *(turned if len({k for k, _ in turned}) > 1 else ())]
    along = [_local(win, e.x, e.y)[0] for _, e in read]
    lateral = [_local(win, e.x, e.y)[1] for _, e in read]
    yaws = [math.degrees(_wrap(e.yaw - win.yaw)) for _, e in read]
    spread = (max(lateral) - min(lateral), max(along) - min(along), max(yaws) - min(yaws))
    reasons: dict = {}
    if legs:
        flags.append("c_legs_unseen")
    elif not confirmed:
        flags.append("c_unconfirmed")
        for _, e in best:
            for why in e.reasons:
                reasons[why] = reasons.get(why, 0) + 1
    if not legs and len(best) / n < float(decision["c_vote_share"]) - SHARE_TOL:
        flags.append("c_low_votes")
    if (spread[0] > float(decision["c_spread_lateral_m"]) + 1e-12 or spread[1] > float(decision["c_spread_along_m"])
            + 1e-12 or spread[2] > float(decision["c_spread_deg"]) + 1e-9):
        flags.append("c_spread_wide")
    if n < wanted:
        flags.append("frames_short")
    blocked = sum(1 for _, e in members if e.blocked)
    if openings_apart and 2 * sum(1 for _, e in best if set(e.reasons) & set(UNSEEN)) > len(best):
        flags.append("openings_unseen")
    low = any(f not in ("c_competitor_seen", "openings_unseen", "c_legs_unseen") for f in flags)
    return CDecision("c_result", face, len(best), ambiguous, spread, tuple(flags), "low" if low else "high",
                     blocked, frames, reasons, rivals, tuple((k, e.blocked, e.blockage) for k, e in members))


ALONE_FLOOR_M = 0.02  # what is lower is the floor it stands on
ALONE_M = 0.05  # kept beside and behind the pallet looked for: how far off it is taken to stand, and its edges' blur


def _alone(scene, face, spec: BundledPalletSpec):
    """``scene`` without what stands on the floor beside or behind the pallet whose face is at ``face``: another pallet 7-12 cm from it
    is one thing with it in the depth picture, and no pallet's shape (HIL 2027-01-02). What is before it stays."""
    from forklift_core.perception.instance_fit import camera_xyz, pixel_rays

    depth = np.asarray(scene.depth_m, float)
    p = np.asarray(camera_xyz(scene), float) + np.where(np.isfinite(depth), depth, 0.0)[..., None] * pixel_rays(scene)
    (x, y, w), c, s = face, math.cos(face[2]), math.sin(face[2])
    along, across = (p[..., 0] - x) * c + (p[..., 1] - y) * s, (p[..., 1] - y) * c - (p[..., 0] - x) * s
    other = (along > spec.deck_depth_m + ALONE_M) | (np.abs(across) > spec.deck_width_m / 2 + ALONE_M)
    return replace(scene, depth_m=np.where(other & (p[..., 2] > ALONE_FLOOR_M), np.nan, depth))


def read_frame(scene, spec: BundledPalletSpec, *, stage: str, params: BundledParams = BundledParams(),
               b_openings_through: bool | None = None, crop=None, shared: dict | None = None, oversize: bool = True, only=None) -> FrameRead:
    """① one frame in ``base_link``: every proposal read under the stage's rules, plus the proposer's oversize.
    ``crop``: the proposer's ``ProposalCrop`` (None = as before, byte for byte). A component it keeps is labelled
    and read whole as before, so ``_outlines`` (all components) needs no crop. With ``params.floor_refit`` the frame is
    read over its own floor (``FrameRead.floor`` says how far off the stated one was), by the stated one where none is
    found. Stage ``W``: no pallet is read, only the returns at the blades' height (the look just before the insert).
    A tuple of scenes is a standing look's few frames: C's place comes from all of them as one, and a tuple of reads comes
    back, one a frame (``_whole``).
    ``shared``: an empty dict for one frame read under more than one stage with the same ``spec``, ``params`` and ``crop``:
    its floor, proposals, fits and evidence are made once (``shared["scene"]``: the frame over its own floor).
    ``oversize`` False: not asked for, ``FrameRead.oversize`` is empty and the rest the same.
    ``only``: the face (x, y, yaw) of the pallet looked for: what stands beside and behind it is no part of it (``_alone``), whatever
    else touches it in the picture; the floor and the openings are read as ever."""
    from forklift_core.perception import blade_way
    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception.floor_refit import refit
    from forklift_core.perception.instance_fit import camera_xyz

    shared = {} if shared is None else shared
    if isinstance(scene, tuple):
        return _whole(scene, spec, params, b_openings_through)
    if "scene" not in shared:
        shared["scene"] = refit(scene) if params.floor_refit else (scene, None)
    scene, floor = shared["scene"]
    low = blade_way.low_points(scene) if stage in ("C", "W") and params.blade_way else None
    if stage == "W":
        return FrameRead((), floor=floor, low=low)
    ahead = blade_way.ahead_cells(scene) if stage == "C" else None
    if ("found", oversize) not in shared:  # the stage before may not have asked for what is too wide
        shared["found", oversize] = G.propose(scene if only is None else _alone(scene, only, spec), bundled=spec, bundled_params=params, crop=crop, oversize=oversize)
    found = shared["found", oversize]
    cands = bundled_candidates(scene, spec, stage=stage, b_openings_through=b_openings_through, params=params,
                               proposals=found.proposals, shared=shared.setdefault("fits", {}))
    cam = np.asarray(camera_xyz(scene), float)
    ents, counts = [], {}
    for c in cands:
        f = c.fit
        if not f.ok:
            # a failed fit is counted, never a vote (plan 2026-12-05 1); one with a finite face pose and evidence stays
            # as an evidence-only entry for its neighbours' blockage check
            key = f"fit:{f.reason}"
            counts[key] = counts.get(key, 0) + 1
        if math.isnan(f.yaw_rad) or (not f.ok and c.evidence is None):
            continue
        fx, fy = (float(v) for v in f.face_centre_xy)
        if not (math.isfinite(fx) and math.isfinite(fy)):
            continue
        along = (fx - cam[0]) * math.cos(f.yaw_rad) + (fy - cam[1]) * math.sin(f.yaw_rad)
        ents.append(Entry(fx, fy, float(f.yaw_rad), c.identity, tuple(c.reasons), bool(c.openings_through),
                          float(along), blocked=registration_blocked(c.evidence, params, stage=stage), evidence_only=not f.ok,
                          blockage=opening_blockage(c.evidence),
                          deck_span_m=None if f.deck_span_m is None else float(f.deck_span_m)))
    big = [o for o in found.failures if o.reason == "oversize" and o.centre_xy is not None]
    outlines = _outlines(scene, [o.centre_xy for o in big], found=found) if big else ()
    over = tuple(Oversize(float(o.centre_xy[0]), float(o.centre_xy[1]), float(o.extent_m), cells)
                 for o, cells in zip(big, outlines))
    return FrameRead(tuple(ents), over, counts, floor, low, ahead)


def _whole(scenes: tuple, spec: BundledPalletSpec, params: BundledParams, through: bool | None) -> tuple:
    """C's reads of a standing look's few frames, one a frame: the place is found in all of them as one, by the pallet's
    whole shape about ``params.look_at`` (``whole_pallet``). Whether a pallet stands there, whether its openings are free
    and what stands at the blades' height is every frame's own to say, as with the front's fit: a median would drop what
    only some of them saw (Codex 2026-12-29 P1). What the evidence holds for no pallet, and a place of which neither the
    openings nor the sides returned anything, stays as evidence alone: no vote (on 2026-12-21..28's records no look at
    the pallet was such; two places on bare ground were)."""
    from forklift_core.perception import blade_way, whole_pallet
    from forklift_core.perception.bundled_recognition import bundled_evidence, judge_evidence
    from forklift_core.perception.floor_refit import refit
    from forklift_core.perception.instance_fit import camera_xyz, pixel_rays

    one = whole_pallet.one_scene(scenes)
    one, floor = refit(one) if params.floor_refit else (one, None)
    found = whole_pallet.locate(one, spec, params.look_at)
    cam, rays, quick, out = np.asarray(camera_xyz(one), float), pixel_rays(one), replace(params, evidence_ray_subset=True), []
    for scene in scenes:
        scene = replace(scene, base_from_optical=one.base_from_optical)  # the camera stands still: one floor under all
        ents, counts = [], {} if found else {"whole:nothing_measured": 1}
        for (x, y, yaw), _ in found:
            fit = LayeredFront(True, None, yaw_rad=yaw, face_centre_xy=(x, y), face="a", floor=(0.0, 0.0, 0.0),
                               reach_m=math.hypot(x - cam[0], y - cam[1]))
            ev = bundled_evidence(scene.depth_m, rays, cam, fit, spec, quick)
            why, _, open_ = judge_evidence("C", fit, ev, spec, params, b_openings_through=through)
            none = bool(set(why) & set(NON_PALLET)) or {"opening_unobserved", "exterior_unobserved"} <= set(why)
            if none:
                counts["whole:no_pallet"] = counts.get("whole:no_pallet", 0) + 1
            ents.append(Entry(x, y, yaw, "unconfirmed" if why else "confirmed_shape", why, open_,
                              (x - cam[0]) * math.cos(yaw) + (y - cam[1]) * math.sin(yaw), evidence_only=none,
                              blocked=registration_blocked(ev, params, stage="C"), blockage=opening_blockage(ev)))
        out.append(FrameRead(tuple(ents), (), counts, floor=floor, low=blade_way.low_points(scene) if params.blade_way else None,
                             ahead=blade_way.ahead_cells(scene)))
    return tuple(out)


def _outlines(scene, centres, found=None) -> tuple:
    """Each oversize component's observed cells: the proposer's components labelled again the same way (its private
    labelling, read only -- the proposer itself is not changed), and for each centre the first component, in label
    order, of at least ``min_pixels`` whose median is that centre; () when none is.

    One labelling serves every oversize of the frame, and the components are grouped by one stable sort of their
    labels instead of a full-image mask per label: each group holds its pixels in the same row-major order as
    ``points[labels == lab]``, so its median and cells are the same (plan 2026-12-08 read-frame exact speedups 2.2;
    the per-oversize form took about 0.5 s of a 1.6 s offline read).

    ``found``: the proposer's ``GeometricResult`` on this scene. When it was labelled with these same params, its
    whole-frame labels and points are those this labelling would make (the same points, keep and rule; neither is
    changed after), so they are read instead of labelled again; the label order and the first-match rule stay."""
    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception.instance_fit import camera_xyz, pixel_rays

    gp = G.GeometricParams()
    if found is not None and found.labels is not None and found.points is not None and found.params == gp:
        labels, points = np.asarray(found.labels).ravel(), found.points
    else:
        depth = np.asarray(scene.depth_m, dtype=float)
        valid = np.isfinite(depth) & (depth > 0)
        cam = camera_xyz(scene)
        points = cam + np.where(valid, depth, 0.0)[..., None] * pixel_rays(scene)
        r = np.hypot(points[..., 0] - cam[0], points[..., 1] - cam[1])
        keep = valid & (r <= gp.range_max_m) & (points[..., 2] > gp.floor_a_m + gp.floor_b_per_m * r * r)
        labels = G._components(keep, depth, gp).ravel()  # noqa: SLF001
    pix = np.flatnonzero(labels >= 0)
    order = np.argsort(labels[pix], kind="stable")
    pix, labs = pix[order], labels[pix][order]
    starts = np.flatnonzero(np.r_[True, labs[1:] != labs[:-1]])
    ends = np.r_[starts[1:], len(labs)]
    xy_all = points.reshape(-1, 3)[:, :2]
    groups = []  # (xy, median) of every component of min_pixels or more, in label order
    for a, b in zip(starts, ends):
        if b - a >= gp.min_pixels:
            xy = xy_all[pix[a:b]]
            groups.append((xy, np.median(xy, axis=0)))
    out = []
    for centre in centres:
        want = np.asarray(centre, float)
        cells = ()
        for xy, med in groups:
            if np.allclose(med, want, atol=1e-9):
                cells = tuple((float((i + 0.5) * CELL_M), float((j + 0.5) * CELL_M)) for i, j in _cells(xy))
                break
        out.append(cells)
    return tuple(out)


def _cells(xy) -> np.ndarray:
    """``np.unique(np.floor(xy / CELL_M).astype(int), axis=0)``: the same rows in the same (i, then j) order, through
    one integer key per row. The row form sorts a structured view, which holds the GIL: one C 848 oversize outline
    took about 270 ms on the Jetson (2026-12-07), a stall of the control loop sharing the process on a fallback read;
    the integer sort releases it."""
    ij = np.floor(np.asarray(xy, float) / CELL_M).astype(int)
    lo = ij.min(axis=0)
    off = (ij - lo).astype(np.int64)
    width = int(off[:, 1].max()) + 1
    keys = np.unique(off[:, 0] * width + off[:, 1])
    return np.stack((keys // width, keys % width), axis=1).astype(ij.dtype) + lo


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


__all__ = ["BDecision", "CDecision", "Cluster", "Entry", "FrameRead", "HARD_REASONS", "Oversize", "Range", "Rival",
           "c_decide", "judge_b", "rival_status",
           "judge_c", "moved", "pallet_centre", "range_check_c", "range_stage", "read_frame"]
