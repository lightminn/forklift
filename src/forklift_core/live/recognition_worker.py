# src/forklift_core/live/recognition_worker.py
"""The still-observation candidate worker (design docs/design/2026-12-04-real-recognition-bc.md 3).

A ``recognize`` request opens a ``Collector`` on the current stop window; each tick it asks the camera ring for N
consecutive frames whose whole acquisition lies in the window (the upper bound follows now) and, once N are in, the
loop freezes every input (``Frozen``) and hands it to the ``Worker`` thread. ``compute`` runs the shared judges
(``perception.bundled_decision``) -- the same functions the rejudge tool calls -- and stores the faces in odom:

* origins: the judges answer in ``base_link``; ``loop.odom_pose`` is the rear axle. Every observation transform uses
  the base pose ``base_from_rear(odom_rear, rear_offset)`` (``slam_odom_base``), never the rear axle (0.34 m apart);
* B: the frame reads go to odom with that base pose (``proposals_odom``) and the range stage runs on them under the
  frozen correction; the loop re-runs it under the current one at commit, registration and every gate;
* C: the window is the handed-over B face in the body frame (the truck has not moved since), the chosen C face is
  re-checked against the pick range under the correction.

``commit_check`` is what the loop asks inside the ring's ``commit_if_valid`` (3.4). Nothing here reads a clock but the
``Worker``, for the record alone (``Result.took_ns``).
"""

from __future__ import annotations

import itertools
import math
import queue
import threading
import time
from dataclasses import dataclass, field, replace
from types import MappingProxyType

from forklift_core.perception import blade_way
from forklift_core.perception import bundled_decision as bd

D5_STILL_M = 0.01  # real_loop's still tolerances (the projection drift allowed, design 4.3-2)
D5_STILL_RAD = math.radians(0.5)
B_STATUSES = ("candidate", "several", "low_confidence")


# --- SE(2) -----------------------------------------------------------------------------------------------------------
def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b) -> tuple:
    ax, ay, ayaw = (float(v) for v in a)
    bx, by, byaw = (float(v) for v in b)
    c, s = math.cos(ayaw), math.sin(ayaw)
    return (ax + c * bx - s * by, ay + s * bx + c * by, _wrap(ayaw + byaw))


def inverse(a) -> tuple:
    x, y, yaw = (float(v) for v in a)
    c, s = math.cos(yaw), math.sin(yaw)
    return (-(c * x + s * y), -(-s * x + c * y), _wrap(-yaw))


def base_pose(odom_rear, rear_offset_m: float) -> tuple:
    """The base_link pose in odom from the rear-axle odometry pose (``start_reloc.base_from_rear``)."""
    x, y, yaw = (float(v) for v in odom_rear)
    return (x + rear_offset_m * math.cos(yaw), y + rear_offset_m * math.sin(yaw), yaw)


def projection_drift(points_odom, corr_a, corr_b) -> tuple:
    """Largest map position difference of ``points_odom`` under two corrections, and the yaw difference (4.3-2: the
    projected points, not the transform -- a 0.4 deg turn moves a pallet 3 m out by 21 mm)."""
    pos = 0.0
    for p in points_odom:
        a, b = compose(corr_a, p), compose(corr_b, p)
        d = math.hypot(a[0] - b[0], a[1] - b[1])
        pos = max(pos, d if math.isfinite(d) else math.inf)  # max() would drop a NaN: fail closed (Codex 10a r4)
    yaw = abs(_wrap(float(corr_a[2]) - float(corr_b[2])))
    return pos, yaw if math.isfinite(yaw) else math.inf


# --- records ---------------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Handoff:
    """What C reads from the durable B handover (4.5): the B face in the body frame, B's opening evidence, its serial."""
    b_face_base: tuple
    b_openings_through: bool
    parent_serial: int
    # B's registered face in odom: the C window's centre, carried into the map with the freeze's correction like B's
    # range stage (Codex 10b-3a impl round 1 P2-4); without it, ``b_face_base`` on the frozen base
    b_face_odom: tuple | None = None


@dataclass(frozen=True)
class Frozen:
    """Every input of one observation, frozen on the tick N frames were in (3.2)."""
    stage: str
    pallet_id: str
    stop_id: object
    frames: tuple
    t_first_ns: int
    t_last_ns: int
    token: tuple                 # (camera_generation, frame_gen) of the window
    odom_rear: tuple             # the tick's odometry pose (rear axle; one pose in a still window)
    rear_offset_m: float
    correction: tuple            # map <- odom applied at the freeze
    reloc_key: tuple
    mount_record: object
    spec: object
    spec_hash: str
    config_hash: str
    range_map: bd.Range
    range_revision: int
    decision: dict
    params: object
    handoff: Handoff | None = None
    deck_depth_m: float | None = None  # the pallet centre's projected drift (4.3-2); None = the spec's
    start_ref_odom: tuple | None = None  # the mission's start reference in odom (B: the observe tape; C: the handover)
    #                                       -- required: a missing one would skip its drift check (Codex round 3 P2-2)
    frames_wanted: int | None = None     # B: a window cut short at the deadline -- the frames got of these wanted
    # C's relook (docs/design/2026-12-22-c-relook-mission-path.md 2.5): (half_m, half_deg) on B's pallet centre; None:
    # the first C's window on B's face (the decision's c_search_half_*). One definition for the read, the rivals
    # judged again and the register.
    relook_window: tuple | None = None
    openings_apart: bool = False  # ``bundled_decision.c_decide``'s: a run whose C goes near to read (``real_c_relook``)

    def __post_init__(self):
        # frozen means frozen: a later change to the caller's decision dict must not reach a queued job (Codex P3)
        object.__setattr__(self, "decision", MappingProxyType(dict(self.decision)))
        depth = self.deck_depth_m if self.deck_depth_m is not None else getattr(self.spec, "deck_depth_m", None)
        if depth is None or not float(depth) > 0:
            raise ValueError("deck_depth_m: the spec's deck depth is needed for the pallet centre's drift check")
        object.__setattr__(self, "deck_depth_m", float(depth))
        if (self.start_ref_odom is None or len(tuple(self.start_ref_odom)) != 3
                or not all(math.isfinite(float(v)) for v in self.start_ref_odom)):
            raise ValueError("start_ref_odom: the mission's start reference (finite x, y, yaw in odom) is required")
        object.__setattr__(self, "start_ref_odom", tuple(float(v) for v in self.start_ref_odom))


@dataclass(frozen=True)
class Candidate:
    candidate_id: str
    stage: str
    pallet_id: str
    face_odom: tuple
    stop_id: object
    token: tuple
    reloc_key: tuple
    correction_at_observation: tuple
    mount_record: object
    parent_serial: int | None
    votes: int
    openings_through: bool = False
    # B (plan docs/plans/2026-12-05-recognition-attempt.md 1): frozen with the observation's own judgement; the range
    # and face gates are judged again on the projected face (``b_gate``), never by a re-vote
    confidence: str = "high"
    flags: tuple = ()
    rank: int = 0
    shape: bool = True
    blocked: int = 0
    range_votes: tuple = ()
    members: int = 0
    reasons: tuple = ()
    spread: tuple | None = None  # C: (lateral, along, yaw deg) of its votes, for the fork error budget (10b-3a)
    rivals: tuple = ()  # C: bd.Rival reads frozen in odom, projected again at commit and register (10b-3a)
    blockage: tuple = ()  # C: bd.CDecision.blockage, the members' blocked shares for the record (design 6.5)
    # C: each frame's returns at the blades' height, in odom (``blade_way``; () = not kept), and how many of the frames
    # saw into both openings
    low: tuple = field(default=(), compare=False, repr=False)
    low_seen: int = 0


@dataclass(frozen=True)
class Result:
    frozen: Frozen
    status: str                  # B: candidate | several | low_confidence | none; C: c_result | ...
    candidates: tuple
    proposals_odom: tuple        # B: the frame reads in odom (the range stage's input); C: ()
    dropped: dict = field(default_factory=dict)
    warnings: dict = field(default_factory=dict)  # the read's own (its frames'), this observation's only
    counts: dict = field(default_factory=dict)    # B: fit failures, evidence-only reads, oversize (the record)
    frames: tuple = ()                            # B: (got, wanted)
    seen: tuple = ()                              # B: every pallet read, in range or not (``SeenPallet``)
    relook: bool = False  # C: a candidate for moving to look again (design 2.1); the loop's own checks decide
    low: tuple = field(default=(), compare=False, repr=False)  # C: ``Candidate.low`` of a look that made no candidate too
    ahead: tuple = field(default=(), compare=False, repr=False)  # C without a candidate: each frame's ``blade_way.ahead_cells``
    two_seen: bool = False  # C without a candidate: a frame of it held two different pallets
    look_for: str | None = None  # C with ``openings_apart``: what the look again is for ("place" | "openings" | "blocked")
    # how long the worker had it, and what of that the frames' reads took: for the record alone
    took_ns: tuple | None = field(default=None, compare=False, repr=False)


@dataclass(frozen=True)
class SeenPallet:
    """A pallet B read, whatever the placement range says (plan 2026-12-17 other pallets): its row's candidate ID, or
    its own name when it has no row, and its face in odom."""
    name: str
    face_odom: tuple
    frames: int


def seen_of(seen, rows, back) -> tuple:
    """``bd.seen_pallets``' objects in odom (``back``), each named by the row it shares readings with -- the most
    first, one to one; one that shares none keeps its own name, however near a row stands (Codex round 3 P2-3).
    ``rows``: (candidate_id, its ``Cluster``)."""
    ids = [{(k, id(e)) for k, e in s.reads} for s in seen]
    shared = sorted(((-len(q & {(k, id(e)) for k, e in c.reads}), i, j)
                     for i, q in enumerate(ids) for j, (_, c) in enumerate(rows)))
    names: dict = {}
    for n, i, j in shared:
        if n < 0 and i not in names and rows[j][0] not in names.values():
            names[i] = rows[j][0]
    return tuple(SeenPallet(names.get(i) or f"S{next(_ids)}", compose(back, s.face), len(s.reads))
                 for i, s in enumerate(seen))


# --- the computation (off the tick) ----------------------------------------------------------------------------------
def _default_read(frames, spec, stage, params, through):
    kw = {} if params is None else {"params": params}
    return [bd.read_frame(f, spec, stage=stage, b_openings_through=through, **kw) for f in frames]


_ids = itertools.count(1)


def compute(fz: Frozen, *, read=_default_read) -> Result:
    """``read`` may hand back its frames' quality warnings as the returned list's ``warnings`` (the recognition feed):
    they ride on this result alone (Codex feed round 4 P2-1)."""
    seen: dict = {}

    def reading(*args):
        out = read(*args)
        seen["w"] = getattr(out, "warnings", None)
        return out

    res = _compute(fz, read=reading)
    w = seen.get("w")
    return replace(res, warnings=dict(w)) if w else res


def look_params(fz):
    """The reader's params of a look: C's with the place its window is about, in the truck's own frame. ``fz``: a ``Frozen``, or what
    of one is known before its frames are."""
    params = fz.params
    if fz.stage != "C" or fz.handoff is None or not getattr(params, "whole_frames", 0):
        return params
    half_m, half_deg = c_window(fz)[0]
    return replace(params, look_at=(*compose(inverse(base_pose(fz.odom_rear, fz.rear_offset_m)), b_face_odom(fz)), half_m, min(half_deg, SEARCH_DEG)))


def _compute(fz: Frozen, *, read) -> Result:
    if fz.stage not in ("B", "C"):
        raise ValueError(f"stage: 'B' or 'C', got {fz.stage!r}")
    base = base_pose(fz.odom_rear, fz.rear_offset_m)
    through = None if fz.handoff is None else fz.handoff.b_openings_through
    reads = read(fz.frames, fz.spec, fz.stage, look_params(fz), through)
    if fz.stage == "B":
        odom = tuple(bd.moved(r, base) for r in reads)
        in_map = [bd.moved(r, fz.correction) for r in odom]
        dec = bd.range_stage(in_map, fz.range_map, fz.decision,
                             deck_depth_m=fz.deck_depth_m, frames_wanted=fz.frames_wanted)
        back = inverse(fz.correction)
        rows = dec.clusters if dec.status in B_STATUSES else ()
        cands = tuple(
            Candidate(f"B{next(_ids)}", "B", fz.pallet_id, compose(back, (c.x, c.y, c.yaw)), fz.stop_id, fz.token,
                      fz.reloc_key, fz.correction, fz.mount_record, None, c.votes, c.openings_through,
                      confidence=c.confidence, flags=tuple(f for f in c.flags if f not in B_GATES_PROJECTED),
                      rank=c.rank, shape=c.shape, blocked=c.blocked, range_votes=c.range_votes, members=c.members,
                      reasons=c.reasons)
            for c in rows)
        return Result(fz, dec.status, cands, odom, dict(dec.dropped), counts=dict(dec.counts), frames=dec.frames,
                      seen=seen_of(bd.seen_pallets(in_map, deck_depth_m=fz.deck_depth_m),
                                   [(c.candidate_id, q) for c, q in zip(cands, rows, strict=True)], back))
    if fz.handoff is None:
        raise ValueError("C needs the handover record")
    window, centre = c_window(fz)
    # in the map at the freeze's correction, as B's range stage: the window on B's registered face, the competitors
    # against the placement range (Codex 10b-3a impl round 1 P1-2, P2-4)
    h = fz.handoff
    rng = c_range(fz, fz.correction)
    reads_map = [bd.moved(bd.moved(r, base), fz.correction) for r in reads]
    dec = bd.c_decide(reads_map, compose(fz.correction, b_face_odom(fz)), window, fz.decision, rng=rng,
                      deck_depth_m=fz.deck_depth_m, frames_wanted=fz.frames_wanted, centre_depth_m=centre,
                      openings_apart=fz.openings_apart)
    frames = dec.frames
    low = tuple(blade_way.moved(r.low, base).astype("f4") for r in reads if r.low is not None)
    if dec.status != "c_result":
        # nothing read, none of it held for not a pallet: moving may read it (design 2.1). Two places told: looked at again
        # too -- a foot before the one pallet had it so (docs/validation/2026-12-29-made-looks.md)
        return Result(fz, dec.status, (), (), frames=frames, low=low,
                      relook=not dec.non_pallet, two_seen=dec.ambiguous > 0 or dec.status == "c_ambiguous",
                      ahead=tuple(r.ahead for r in reads))
    face_odom = compose(inverse(fz.correction), dec.face)
    why = bd.range_check_c(dec.face, rng, deck_depth_m=fz.deck_depth_m)
    if why is not None:
        return Result(fz, why, (), (), frames=frames)
    need = int(getattr(fz.params, "opening_min_pixels", 30))
    saw = {k for k, _, ops in dec.blockage if ops and all(o[0] >= need for o in ops)}
    cand = Candidate(f"C{next(_ids)}", "C", fz.pallet_id, face_odom, fz.stop_id, fz.token, fz.reloc_key,
                     fz.correction, fz.mount_record, h.parent_serial, dec.votes, bool(h.b_openings_through),
                     confidence=dec.confidence,
                     flags=tuple(dec.flags), blocked=dec.blocked, reasons=tuple(sorted(dec.reasons.items())),
                     spread=dec.spread, members=len(dec.blockage), blockage=dec.blockage,
                     low=low, low_seen=len(saw),
                     rivals=tuple(bd.Rival(compose(inverse(fz.correction), rv.face), rv.frame) for rv in dec.rivals))
    # the openings blocked in most reads: a candidate for moving (the loop asks its other register checks, 2.1)
    blocked = c_gate(cand) == "opening_blocked"
    look_for = None
    if fz.openings_apart:
        look_for = ("place" if set(cand.flags) & {"c_unconfirmed", "c_low_votes", "c_spread_wide"} else
                    "blocked" if blocked else "openings" if "openings_unseen" in cand.flags else None)
    return Result(fz, "c_result", (cand,), (), frames=frames, low=low, relook=blocked or look_for is not None, look_for=look_for)


def rerun_range(res: Result, correction, range_map: bd.Range, decision: dict) -> bd.BDecision:
    """B's range stage on the stored odom reads under ``correction`` (design 3.3), by the pallet centre."""
    return bd.range_stage([bd.moved(r, correction) for r in res.proposals_odom], range_map, decision,
                          deck_depth_m=res.frozen.deck_depth_m)


B_GATES_PROJECTED = ("outside_recognition_range", "face_direction")  # judged again on the projected face


def b_gate(cand: Candidate, res: Result, correction) -> str | None:
    """A B candidate's pick gates now (plan 2026-12-05 1): its frozen face projected with ``correction`` -- the same
    pose the display and the registration use -- against the range and the approach direction. A lost gate holds
    that row only. A member's registration blockage is a warning (``b_opening_blocked``), not a gate: B registers the
    approach only (plan 2026-12-07)."""
    fz = res.frozen
    why = bd.range_check_c(compose(correction, cand.face_odom), fz.range_map, deck_depth_m=fz.deck_depth_m)
    return why


RELOOK_WINDOW = (0.15, 15.0)  # m, deg about B's pallet centre: B's own error 12 cm / 15 deg inside it (plan 3.2)
# about a pallet a person put on the map and no camera has seen yet (docs/plans/2026-12-25-one-press-camera.md)
# -- as far turned as B takes a picked one (``pick_half_deg``): the search finds it at 40 deg, and 20 threw the right place away
# (docs/validation/2026-12-29-made-looks.md)
MAP_WINDOW = (0.30, 45.0)
SEARCH_DEG = 20.0  # the whole shape's search begins so far either way and goes on from there


def c_window(fz: Frozen) -> tuple:
    """((half_m, half_deg), centre_depth_m): the first C's window on B's face (None), or the relook's on B's pallet
    centre (the deck depth; design 2.5)."""
    if fz.relook_window is not None:
        return (float(fz.relook_window[0]), float(fz.relook_window[1])), float(fz.deck_depth_m)
    return (float(fz.decision["c_search_half_m"]), float(fz.decision["c_search_half_deg"])), None


def b_face_odom(fz: Frozen) -> tuple:
    """The C window's anchor: B's registered face in odom as the handoff froze it, or ``b_face_base`` on the frozen
    base when the handoff carries none."""
    h = fz.handoff
    if h.b_face_odom is not None:
        return tuple(h.b_face_odom)
    return compose(base_pose(fz.odom_rear, fz.rear_offset_m), h.b_face_base)


def c_range(fz: Frozen, correction) -> bd.Range:
    """The placement range C is judged against under ``correction``: the taped one, fixed in the map -- or, for a pallet
    picked by hand (plan 2026-12-17), the taped range's widths around B's registered pallet, which moves with the
    correction as the faces do (Codex round 1 P2-4), never the wide search."""
    wide = fz.relook_window is not None and fz.relook_window[0] >= MAP_WINDOW[0]  # a record's too, whose turn was 20
    if not fz.range_map.picked and not wide:
        return fz.range_map
    half = (float(fz.decision["range_half_m"]), float(fz.decision["range_half_deg"]))
    if wide:  # nobody has seen it yet: as far around the place on the map as the look itself takes it
        half = tuple(max(a, float(b)) for a, b in zip(half, fz.relook_window, strict=True))
    return bd.Range(*bd.pallet_centre(compose(correction, b_face_odom(fz)), fz.deck_depth_m), *half, picked=True)


def c_rival_status(cand: Candidate, res: Result, correction) -> str | None:
    """The frozen rival reads projected with ``correction`` (Codex 10b-3a plan check P1-2): ``c_ambiguous``,
    ``c_competitor_seen`` or None -- the one verdict for the refusal and the warning (impl round 2 P2-2)."""
    fz = res.frozen
    (half_m, half_deg), centre = c_window(fz)
    b_face = compose(correction, b_face_odom(fz))
    anchor = b_face if centre is None else bd.pallet_centre(b_face, centre)
    win = bd.Range(*anchor, half_m, half_deg)
    rivals = [bd.Rival(compose(correction, rv.face), rv.frame) for rv in cand.rivals]
    return bd.rival_status(rivals, win, c_range(fz, correction), fz.deck_depth_m, cluster_m=float(fz.decision["c_cluster_m"]),
                           cluster_deg=float(fz.decision["c_cluster_deg"]), centre_depth_m=centre)


def c_rivals_why(cand: Candidate, res: Result, correction) -> str | None:
    """The refusal of ``c_rival_status``."""
    return "c_ambiguous" if c_rival_status(cand, res, correction) == "c_ambiguous" else None


def handoff_warnings(res: Result) -> list:
    """``b_openings_unverified`` for a C observed on a B handoff that did not see the openings through (plan
    2026-12-07): the frozen handoff's fact, so it needs no correction (Codex impl round 4 P2-1)."""
    h = res.frozen.handoff
    return ["b_openings_unverified"] if res.frozen.stage == "C" and h is not None and not h.b_openings_through else []


def c_warnings(res: Result, correction) -> list:
    """A C result's warnings beside ``drift_warnings``: the projected rival warning (``c_competitor_seen``) and
    ``handoff_warnings``."""
    cs = [c for c in res.candidates if c.stage == "C"]
    out = ["c_competitor_seen"] if any(c_rival_status(c, res, correction) == "c_competitor_seen" for c in cs) else []
    # the blades' way was not seen in enough frames: look again before registering (plan 2026-12-21 2.2; moving to
    # look again is stage 5's)
    if any(c.low and c.low_seen < blade_way.FRAMES for c in cs):
        out.append("blade_way_unseen")
    return out + handoff_warnings(res)


def c_gate(cand: Candidate) -> str | None:
    """A C candidate's physical gate: its openings broadly blocked in most of the reads (plan 2026-12-21 2.3); what the
    blades themselves would meet is judged on the path adopted (``blade_way``)."""
    return "opening_blocked" if bd.mostly_blocked(cand.blockage) else None


def b_ranked(res: Result, correction) -> dict:
    """candidate_id -> (rank, suggested) under ``correction``: shape evidence, pallet-centre distance to the range
    centre, votes, the observation's order; the first registrable row is suggested. The IDs never change; a new rank
    is only shown (plan 2026-12-05 1)."""
    fz = res.frozen
    rows = []
    for i, c in enumerate(res.candidates):
        px, py, _ = bd.pallet_centre(compose(correction, c.face_odom), fz.deck_depth_m)
        rows.append(((not c.shape, math.hypot(px - fz.range_map.x, py - fz.range_map.y), -c.votes, i), c))
    out, suggested = {}, False
    gates = {c.candidate_id: b_gate(c, res, correction) for c in res.candidates}
    if fz.range_map.picked and sum(g is None for g in gates.values()) > 1:
        suggested = True  # picked by hand and more than one to choose from: the operator's choice, none suggested
    for r, (_, c) in enumerate(sorted(rows, key=lambda t: t[0])):
        sug = not suggested and gates[c.candidate_id] is None
        suggested = suggested or sug
        out[c.candidate_id] = (r, sug)
    return out


def drift_warnings(res: Result, correction) -> list:
    """The projected drift of a B result under ``correction`` (design 4.3-2): a warning, not a refusal, since the
    2026-12-05 rule (plan 1: drift alone and new ranks keep the candidate)."""
    fz = res.frozen
    points = [c.face_odom for c in res.candidates]
    points += [bd.pallet_centre(c.face_odom, fz.deck_depth_m) for c in res.candidates]
    points += [base_pose(fz.odom_rear, fz.rear_offset_m), tuple(fz.odom_rear), fz.start_ref_odom]
    pos, yaw = projection_drift(points, fz.correction, correction)
    return ["correction_moved"] if pos > D5_STILL_M + 1e-12 or yaw > D5_STILL_RAD + 1e-12 else []


def _near(face_odom, cluster, correction) -> bool:
    mx, my, myaw = compose(correction, face_odom)
    return (math.hypot(cluster.x - mx, cluster.y - my) <= D5_STILL_M + 1e-12
            and abs(_wrap(cluster.yaw - myaw)) <= D5_STILL_RAD)


def same_conclusion(res: Result, dec: bd.BDecision, correction) -> bool:
    """The re-run gives the whole same conclusion: the same status, as many clusters, and the stored candidates matched
    one to one within the still tolerance -- a second cluster appearing (candidate -> several), or two stored ones
    landing on one new cluster while another appears, is a change the operator must see (Codex 10a rounds 1-2)."""
    if dec.status != res.status or len(dec.clusters) != len(res.candidates):
        return False
    near = [[_near(c.face_odom, cl, correction) for cl in dec.clusters] for c in res.candidates]
    # a perfect bipartite matching (augmenting paths), not the first greedy one and not capped (Codex 10a r3-4)
    return _perfect_matching(near)


def _perfect_matching(near) -> bool:
    n = len(near)
    owner = [-1] * n  # cluster -> candidate

    def augment(i, seen):
        for j in range(n):
            if near[i][j] and not seen[j]:
                seen[j] = True
                if owner[j] < 0 or augment(owner[j], seen):
                    owner[j] = i
                    return True
        return False

    return all(augment(i, [False] * n) for i in range(n))


def recheck(cand: Candidate, res: Result, correction) -> str | None:
    """The range re-check of one candidate under ``correction``. B: none here -- its identity is the frozen member set
    and nothing is re-voted (plan 2026-12-05 1); its gates are ``b_gate``. C: the chosen face only."""
    fz = res.frozen
    if cand.stage == "B":
        return None
    if bd.range_check_c(compose(correction, cand.face_odom), c_range(fz, correction),
                        deck_depth_m=fz.deck_depth_m) is not None:
        return "range_changed"
    return c_rivals_why(cand, res, correction)


def commit_check(res: Result, *, covers: bool, reloc_key, mount_record, correction) -> str | None:
    """Inside ``ring.commit_if_valid`` (3.4): the window still open, the same relocalization and mount; for C also the
    correction within the projected drift and the face in the range. B's drift is a warning (``drift_warnings``) and
    its conclusion is not re-run (plan 2026-12-05 1: a correction cannot change which entries cluster together)."""
    fz = res.frozen
    if not covers:
        return "stop_changed"
    if tuple(reloc_key) != tuple(fz.reloc_key):
        return "relocalized"
    if mount_record != fz.mount_record:
        return "mount_changed"
    if fz.stage == "B":
        return None
    # C's drift is a warning as B's (``drift_warnings``; Codex 10b-3a impl round 1 P2-2); its chosen face's range
    # re-check stays
    for c in res.candidates:
        why = recheck(c, res, correction)
        if why is not None:
            return why
    return None


# --- the tick side -----------------------------------------------------------------------------------------------------
class Collector:
    """N consecutive frames inside the open window, the upper bound following now (3.2). The frames start no earlier
    than the observe request (design 3.2, 10th edition: a pallet set down while the truck stood would otherwise be
    judged on frames from before it was placed); the window itself is still checked open from its own start, and the
    deadline runs from the request (Codex 10a round 1 P2-6)."""

    def __init__(self, *, stage: str, stop_id, t_start_ns: int, requested_ns: int, n: int, timeout_ns: int,
                 grace_ns: int = 0):
        self.stage, self.stop_id = stage, stop_id
        self.t_start, self.n = int(t_start_ns), int(n)
        self.t_from = max(self.t_start, int(requested_ns))
        self.deadline = int(requested_ns) + int(timeout_ns)
        # past the deadline the ring answers nothing while a frame received by then is still copying (Codex bundle-3
        # impl round 1 P2): asked again each tick for at most this long (the ring's copies expire within one gap)
        self.grace = int(grace_ns)

    def tick(self, *, now_ns: int, covers, frames_in):
        """``frames_in(t0, t1, n, min_n=None)``. Past the deadline: one ring call over the fixed span from the request
        to the deadline with ``min_n=1`` -- the longest run there (plan 2026-12-05 1); a full one is a normal result,
        a shorter one is judged on the frames got (``frames_short``), none is ``frames_short`` as before."""
        now = int(now_ns)
        if not covers(self.stop_id, self.t_start, now):
            return ("failed", "stop_ended")
        if now > self.deadline:
            frames = list(frames_in(self.t_from, self.deadline, self.n, min_n=1))
            if frames:
                return ("frames", frames[: self.n])
            return None if now <= self.deadline + self.grace else ("failed", "frames_short")
        frames = list(frames_in(self.t_from, now, self.n))
        if len(frames) >= self.n:
            return ("frames", frames[: self.n])
        return None


class CandidateTable:
    def __init__(self, *, ttl_ns: int):
        self.ttl = int(ttl_ns)
        self._rows: dict[str, tuple] = {}

    def add(self, cand: Candidate, *, now_ns: int) -> None:
        self._rows[cand.candidate_id] = (cand, int(now_ns) + self.ttl)

    def get(self, candidate_id: str, *, now_ns: int):
        row = self._rows.get(candidate_id)
        if row is None:
            return "candidate_unknown"
        return "candidate_expired" if int(now_ns) > row[1] else row[0]

    def clear(self) -> None:
        self._rows.clear()

    def __iter__(self):
        return iter(c for c, _ in self._rows.values())


class Worker:
    """One daemon thread running ``compute`` on submitted ``Frozen`` inputs; results come back in order.
    ``record``: ``recognition_record.ObservationRecorder`` (or None), handed each input and its result after the
    compute -- it only queues them."""

    def __init__(self, *, read=_default_read, record=None):
        self._read = read
        self._record = record
        self._in: queue.Queue = queue.Queue()
        self._out: queue.Queue = queue.Queue()
        self._thread = threading.Thread(target=self._run, name="recognition-worker", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while True:
            fz = self._in.get()
            if fz is None:
                return
            began, reads = time.monotonic_ns(), [0]

            def read(*args, reads=reads):
                t0 = time.monotonic_ns()
                try:
                    return self._read(*args)
                finally:
                    reads[0] += time.monotonic_ns() - t0

            try:
                res = compute(fz, read=read)
            except Exception as exc:  # noqa: BLE001 -- the loop shows it; the worker stays up
                res = Result(fz, f"error:{type(exc).__name__}", (), ())
            res = replace(res, took_ns=(time.monotonic_ns() - began, reads[0]))
            self._out.put(res)
            if self._record is not None:
                try:
                    self._record(fz, res)  # queued only, after the result is out (lead 2026-12-08)
                except Exception:  # noqa: BLE001 -- the record never stops the worker
                    pass

    def submit(self, fz: Frozen) -> None:
        self._in.put(fz)

    def poll(self) -> list:
        out = []
        while True:
            try:
                out.append(self._out.get_nowait())
            except queue.Empty:
                return out

    def wait(self, *, timeout_s: float):
        try:
            return self._out.get(timeout=timeout_s)
        except queue.Empty:
            return None

    def close(self) -> None:
        self._in.put(None)
        self._thread.join(timeout=5.0)


__all__ = ["Candidate", "CandidateTable", "Collector", "D5_STILL_M", "D5_STILL_RAD", "Frozen", "Handoff", "Result",
           "Worker", "b_face_odom", "b_gate", "b_ranked", "base_pose", "c_gate", "c_rival_status", "c_rivals_why",
           "c_warnings", "commit_check", "compose",
           "compute", "drift_warnings", "look_params",
           "inverse", "projection_drift", "recheck", "rerun_range", "same_conclusion"]
