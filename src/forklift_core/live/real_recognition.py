# src/forklift_core/live/real_recognition.py
"""The real loop's still-observation path (10b-1, plan docs/plans/2026-12-04-p8b-real-b-wiring.md 2-4; design
docs/design/2026-12-04-real-recognition-bc.md 3-4).

``RealLoop`` owns one ``Recognition`` when the run has recognition on (``None`` otherwise: nothing here runs and the
loop behaves as before). Each tick it updates the stop window from the loop's still span, runs the open observation's
``Collector`` through the camera ring, hands the frozen inputs to the worker, and puts a result into the candidate
table inside ``ring.commit_if_valid`` after ``commit_check``. A B registration is made inside ``commit_if_valid`` too
(plan 3.2): the stored candidate's currency is checked under the lock and the pallet centre under the *current*
correction is what gets registered.

The two protocols the loop is given (plan 2.1, 2.2; the camera ring comes with 5b, the range source with 8):

* ``ring.window(t0_ns, t1_ns, n) -> Window | None``, ``ring.commit_if_valid(token, now_ns, commit) -> bool``,
  ``ring.token_valid(token, now_ns) -> bool``;
* ``ranges.recognition_range(pallet_id) -> (bd.Range, revision, b_observe_rear) | None``.

10b-1 opened observation and the B registration; 10b-2 the B submit. 10b-3a opens C observe and register on the B
end's in-memory handoff (``parent_moved`` / ``parent_invalid`` when it no longer holds); the C submit stays
``c_mission_not_open`` until 10b-3b. Nothing here reads a clock.

Bundle 3 (plan docs/plans/2026-12-05-recognition-attempt.md): the attempt instead of the refusal. A low-confidence
result makes candidates too; several are chosen by the operator by ID (the first registrable one by rank is only
suggested); the range and face gates are judged on each candidate's frozen face projected with the current
correction, and a blocked member refuses it; drift, the low-confidence flags and ``frames_short`` are warnings on the
row and the registration. Refusals and warnings travel as separate values everywhere.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field, replace
from types import SimpleNamespace
from typing import Any, Callable

from forklift_core.live import recognition_worker as rw
from forklift_core.live.stop_window import StopWindowTracker
from forklift_core.perception import bundled_decision as bd

SCOPE = {"A": "insert", "B": "approach", "C": "insert"}  # design 4.2: what a confirmation of each stage covers
_UNSEEN = object()


@dataclass(frozen=True)
class Window:
    """One ring query's answer, kept together (plan 2.1): the frames and the token, times and mount they came with."""
    frames: tuple
    token: tuple
    t_first_ns: int
    t_last_ns: int
    mount_record: Any


@dataclass
class Setup:
    """What a run with recognition on gives the loop (10b-1: the rigs; 5b and 8 bring the real ring and ranges)."""
    ring: Any
    ranges: Any
    spec: Any
    spec_hash: str
    config_hash: str
    decision: dict
    rear_offset_m: float
    mount_now: Callable[[], Any]          # the camera mount record now (design 4.3-4)
    params: Any = None
    worker: Any = None                    # submit(Frozen) / poll() -> [Result]; None: a ``recognition_worker.Worker``
    n_b: int = 10
    n_c: int = 15
    timeout_ns: int = 5_000_000_000      # observe_timeout_s (provisional 5 s)
    copy_grace_ns: int = 0               # past the deadline, how long a frame still copying is waited for (the ring's gap)
    ttl_ns: int = 60_000_000_000         # candidate_ttl_s (provisional 60 s)
    # 10b-2: B's approach-only plan -- the lens's stop distance from the face, the lens's base_link (x, y) and the
    # clearance the range rectangle grows by (tape, localization, cross-track and braking; None: clearance_unknown)
    c_stop_distance_m: float | None = None
    camera_xy: tuple | None = None
    b_bounds: dict | None = None          # recognition_bundled.yaml b_bounds (None: clearance_unknown)
    # the feed's quality warnings (2026-12-05 feed plan), given this observation's frame warnings; shown as they are
    warnings: Callable[..., dict] | None = None
    # 10b-3a-ii: the C insertion's lateral fit while no fork trial is taken (``fork_trial.nominal_result`` on the
    # estimated or measured pocket walls) and the blades it was drawn for; None: the budget's ``d7_budget`` (missing)
    fork_fit: Any = None
    fork_blades: tuple | None = None
    # the look at the blades' way just before the insert (``real_recognition_feed.WayLook``); None: not looked again
    way_look: Any = None
    # the pallet's deck read while the forks go in (``real_recognition_feed.DeckLook``); None: not read
    deck_look: Any = None
    # C's first frames read while its later ones are taken (``real_recognition_feed.ReadAhead``); None: all of them at the end
    read_ahead: Any = None
    # how high the forks stand by the camera (``fork_look.ForkLook``); None: by the lift's drive time alone
    fork_look: Any = None
    # a file (a ``Path``) that keeps C's step forward straight while it is there (docs/plans/2026-12-28-steered-step.md)
    straight_step: Any = None
    # with this file there the forks go in also where the camera has them end near a leg (docs/plans/2026-12-29-lines-up-again.md)
    goes_in_aside: Any = None


class SyncWorker:
    """``compute`` at submit, the result at the next poll: the rigs' and the replay's deterministic worker."""

    def __init__(self, *, read=None):
        self._read, self._out = read, []

    def submit(self, fz) -> None:
        try:
            self._out.append(rw.compute(fz) if self._read is None else rw.compute(fz, read=self._read))
        except Exception as exc:  # noqa: BLE001 -- as the thread worker: shown, not raised
            self._out.append(rw.Result(fz, f"error:{type(exc).__name__}", (), ()))

    def poll(self) -> list:
        out, self._out = self._out, []
        return out


@dataclass
class View:
    """The loop's facts at one instant (the recognition path reads nothing else of the loop)."""
    now_ns: int
    correction: tuple | None       # map <- odom applied now (None: none yet)
    odom_rear: tuple
    reloc_key: tuple


@dataclass
class Origin:
    """Where a pallet's current registration came from (plan 3.4): kept after it goes invalid, so a recognition pose
    is never read as an A pose."""
    stage: str
    register_serial: int
    targets_revision: int
    candidate_id: str | None = None


@dataclass
class Registration:
    """A B/C registration (design 4.1): what 4.3's validity is checked against."""
    pallet_id: str
    stage: str
    candidate: rw.Candidate
    result: rw.Result
    register_serial: int
    targets_revision: int
    correction: tuple
    pose: tuple
    range_revision: int
    extra: dict = field(default_factory=dict)


ACCURACY_GATES = rw.B_GATES_PROJECTED + ("opening_blocked",)
# 10b-3b-2: C and C_reverse open with their gates (a reverse in C's approach is the ``case_reverse_unapproved``
# warning); kept as the operating switch that closes them again (``c_mission_not_open``) should a run need it
C_MISSION_OPEN = True
_REGISTRABLE = {"B": rw.B_STATUSES, "C": ("c_result",)}


def truck_parts(geometry, blades=None) -> list:
    """The truck's outline from the rear axle as (front, rear, half width, lateral offset): the body to the carriage's
    front and the two fork blades (the configured ones, else the nominal real fork)."""
    from forklift_core.live import fork_trial as ft

    fp, tip = geometry.unloaded_footprint, float(geometry.axle_to_fork_tip_m)
    return [[tip - float(geometry.carriage_limit_m), float(fp.rear_m), float(fp.half_width_m), 0.0],
            *([tip, 0.0, float(w) / 2, float(y)] for y, w in (blades or ft.NOMINAL_REAL_FORK["blades"]))]


class Recognition:
    def __init__(self, setup: Setup, *, session: str, approved: bool, emit: Callable | None = None,
                 evidence_pending: bool = False):
        self.s = setup
        # bundle 3 (plan 1): a run given a recognition Setup registers B; the B/C missions stay refused until 10b-2/3
        self.approved = bool(approved)
        self._emit = emit
        self.evidence_pending = bool(evidence_pending)  # an operating run: 10b-4's evidence not yet in (a warning)
        self._result_warnings: dict[str, list] = {}  # candidate_id -> the result's warnings at its commit
        self._observe_of: dict[str, int] = {}  # candidate_id -> the observation that made it (round 1 P3)
        self._handoff_of: dict[str, int] = {}  # C candidate_id -> the handoff generation it was observed under
        self.tracker = StopWindowTracker(session)
        self.table = rw.CandidateTable(ttl_ns=setup.ttl_ns)
        self.worker = setup.worker if setup.worker is not None else rw.Worker()
        self._ids = itertools.count(1)
        self._map_ids = itertools.count(1)
        self._frame_warnings: dict = {}  # the current observation's frame warnings (the recognition feed)
        self._collector: rw.Collector | None = None
        self._ctx: dict | None = None           # the open observation's own inputs (pallet, range, revision)
        self._job: rw.Frozen | None = None      # the frozen inputs handed to the worker, its result awaited
        self._came: rw.Result | None = None     # its result, come at the last tick: taken in at this one (``_reckoned``)
        self.observe: dict | None = None        # real_status.recognition.observe
        self.observed_low: tuple | None = None  # (observe_id, what the last C look saw at the blades' height, in odom)
        self.observed_ahead: tuple | None = None  # (observe_id, that look's ``blade_way.ahead_cells`` where it read nothing)
        self.observed_camera: tuple | None = None  # (observe_id, camera token, mount record) of the last observation
        self._results: dict[str, rw.Result] = {}
        self.origin: dict[str, Origin] = {}
        self.registration: Registration | None = None
        # plan 2026-12-17 other pallets: what else the registered B observation saw ({"pallet_id", "rows"}), kept
        # through C's own observation, which drops B's candidates; gone with a new B or A registration of it or a
        # new placement
        self.others: dict | None = None
        # 10b-2 (plan decision 2, handoff): the B end's row, in memory (handoff_not_durable); every new registration
        # and every invalidation bumps the generation and drops it
        self.openings_apart = False  # the loop's ``real_c_relook``: C's place is sure apart from its openings
        self.handoff: dict | None = None
        self.handoff_gen = 0
        # 10b-3b-3 (R7): the retry record of a C whose hold expired before the insert -- the loop issues it after the
        # stand, binds it to the one relocalization that follows and guards it; it stands in for the B handoff of
        # that C registration only
        self.c_retry: dict | None = None
        self.c_retry_last: dict | None = None  # why the last record ended (the console's line), until a new one
        # 10b-3a-ii (Codex impl round 1 P2): the loop's own C region check (``RealLoop._c_region_why``), so a C row is
        # shown registrable only when the loop would freeze its region; None: the recognition side's checks alone
        self.c_preflight: Callable | None = None
        self._now_ns: int | None = None  # the newest tick's or request's own time
        self._boundary: Any = _UNSEEN  # the console lease the table was made under (Codex 10b-1 round 1 P2-5)

    # --- the tick ------------------------------------------------------------------------------------------------
    def tick(self, view: View, still_serial: int | None) -> None:
        self._now_ns = int(view.now_ns)
        self.tracker.update(view.now_ns, still_serial, view.reloc_key)
        # the results first: one handed over this tick is applied at a later tick, under that tick's facts
        came, self._came = self._came, None
        for res in ([] if came is None else [came]) + list(self.worker.poll()):
            if res.frozen is not self._job:
                continue  # an observation superseded since (a new one keeps its own)
            if res is not came and self._reckoned(res, view):
                self._came = res
                continue
            self._job = None
            self._apply(res, view)
        if self._collector is not None:
            self._collect(view)

    def _reckoned(self, res: rw.Result, view: View) -> bool:
        """A C read has just come: what its taking in and its judgement ask of it is reckoned now (the loop keeps the
        answer, ``_c_raster``) and it is taken in at the next tick, as if it had come then. All in one tick took 41-64 ms on
        the truck, and the scans of that moment were placed nowhere (docs/plans/2026-12-30-answer-in-two-ticks.md)."""
        if res.frozen.stage != "C" or not res.candidates:
            return False
        try:
            for c in res.candidates:
                self.c_why(c, res, view)
        except Exception:  # noqa: BLE001 -- nothing is judged here: the taking in asks the same and says what is wrong
            pass
        return True

    def _collect(self, view: View) -> None:
        kept: dict = {}

        def frames_in(t0, t1, n, min_n=None):
            # the deadline's one query (plan 2026-12-05 1) asks for the longest run; the rigs' rings take no min_n
            w = (self.s.ring.window(int(t0), int(t1), int(n)) if min_n is None
                 else self.s.ring.window(int(t0), int(t1), int(n), min_n=int(min_n)))
            kept["w"] = w
            return () if w is None else tuple(w.frames)

        got = self._collector.tick(now_ns=view.now_ns, covers=self.tracker.covers, frames_in=frames_in)
        if got is None:
            if self.s.read_ahead is not None:
                self._read_ahead(view)
            return
        self._collector = None
        if got[0] == "failed":
            self._end(got[1])
            return
        w, ctx = kept["w"], self._ctx
        if view.correction is None:
            self._end("relocalized")
            return
        rng, revision, b_observe_rear = ctx["range"]
        h = ctx.get("handoff")
        start_map = b_observe_rear
        if rng.picked:
            # a pallet picked by hand (plan 2026-12-17): the mission starts where the truck stood to see it, not at a
            # guide drawn from the rough pick (C's range: ``rw.c_range``)
            start_map = rw.compose(view.correction, view.odom_rear)
        # the deadline's run (plan 1): the frames got are the denominator, ``frames_short`` a warning; C as B since
        # Codex 10b-3a impl round 1 P2-1 (no frame at all ends ``frames_short`` at the collector)
        want = self.s.n_b if h is None else self.s.n_c
        short = len(got[1]) < want
        try:
            c_kw = {} if h is None else {
                "handoff": self._handed(h),
                # C's start reference is the handover: the truck where B left it (plan 10b-3a)
                "start_ref_odom": tuple(float(v) for v in h["end_odom_rear"])}
            fz = rw.Frozen(
                stage=ctx["stage"], pallet_id=ctx["pallet_id"], stop_id=ctx["stop_id"], frames=tuple(got[1]),
                t_first_ns=int(w.t_first_ns), t_last_ns=int(w.t_last_ns), token=tuple(w.token),
                odom_rear=tuple(view.odom_rear), rear_offset_m=float(self.s.rear_offset_m),
                correction=tuple(view.correction), reloc_key=tuple(view.reloc_key), mount_record=w.mount_record,
                spec=self.s.spec, spec_hash=self.s.spec_hash, config_hash=self.s.config_hash, range_map=rng,
                range_revision=int(revision), decision=self.s.decision, params=self.s.params,
                # plan 2.2: B's start reference is the observe tape carried into odom by the freeze's correction
                **({"start_ref_odom": rw.compose(rw.inverse(view.correction), start_map)} if h is None
                   else c_kw),
                frames_wanted=want if short else None,
                relook_window=self._window(ctx),
                openings_apart=h is not None and self.openings_apart)
        except (ValueError, TypeError) as exc:
            self._end("worker_failed", reason=f"error:{type(exc).__name__}")
            return
        self._job = fz
        ctx["given_ns"] = int(view.now_ns)
        self.observe.update(status="computing", have=len(got[1]))
        self.worker.submit(fz)

    @staticmethod
    def _handed(h: dict) -> rw.Handoff:
        return rw.Handoff(tuple(float(v) for v in h["b_face_base"]), bool(h["b_openings_through"]), int(h["b_register_serial"]),
                          # B's face frozen in odom at publication: every C's anchor (plan check P2)
                          b_face_odom=tuple(float(v) for v in h["b_face_odom"]))

    @staticmethod
    def _window(ctx: dict):
        h = ctx.get("handoff")
        return rw.MAP_WINDOW if h is not None and h.get("from_map") else rw.RELOOK_WINDOW if ctx.get("relook") else None

    def _read_ahead(self, view: View) -> None:
        """Once an observation: its frames read from the first on (docs/plans/2026-12-30-pallet-read-time.md). What cannot be is read at
        the end, as before."""
        ctx, h = self._ctx, self._ctx.get("handoff")
        if ctx["stage"] != "C" or h is None or ctx.get("ahead") or not getattr(self.s.params, "whole_frames", 0):
            return
        ctx["ahead"] = True
        try:
            known = SimpleNamespace(stage="C", handoff=self._handed(h), odom_rear=tuple(view.odom_rear), params=self.s.params,
                                    rear_offset_m=float(self.s.rear_offset_m), decision=self.s.decision, relook_window=self._window(ctx),
                                    deck_depth_m=self.s.spec.deck_depth_m)
            self.s.read_ahead.begin(self._collector.t_from, self.s.n_c, rw.look_params(known), known.handoff.b_openings_through)
        except Exception as exc:  # noqa: BLE001 -- the look goes on without
            self._frame_warnings["read_ahead"] = f"{type(exc).__name__}"

    def _apply(self, res: rw.Result, view: View) -> None:
        if self._ctx is not None:
            self._ctx["took_ns"] = res.took_ns  # kept of one that failed too, whose row has no result
        if res.status.startswith("error:"):
            self._end("worker_failed", reason=res.status)
            return
        fz = res.frozen  # a result without candidates is checked too before it is shown (Codex round 2 P2-4)
        self._frame_warnings = dict(getattr(res, "warnings", None) or {})
        out: dict = {}

        def commit():
            why = rw.commit_check(res, covers=self.tracker.covers(fz.stop_id, fz.t_first_ns, fz.t_last_ns),
                                  reloc_key=view.reloc_key, mount_record=self.s.mount_now(),
                                  correction=view.correction)
            if why is None and not self._range_current(fz):
                why = "range_revision_changed"  # Codex 10b-1 round 1 P2-4: the range moved while it computed
            if why is None and fz.stage == "C" and not self._handoff_still(fz, (self._ctx or {}).get("handoff_gen")):
                why = "parent_invalid"  # the handoff it was observed under is gone (Codex 10b-3a impl round 2 P2-1)
            out["why"] = why
            if why is None:
                warn = rw.drift_warnings(res, view.correction)  # C's as B's (Codex 10b-3a impl round 1 P2-2)
                warn += [w for w in rw.c_warnings(res, view.correction) if w not in warn]
                warn += [w for w in ("floor_refitted", "floor_not_found") if w in self._frame_warnings]
                out["warnings"] = warn
                for c in res.candidates:
                    self.table.add(c, now_ns=view.now_ns)
                    self._results[c.candidate_id] = res
                    self._result_warnings[c.candidate_id] = list(warn)
                    self._observe_of[c.candidate_id] = (self._ctx or {}).get("observe_id")
                    if c.stage == "C":
                        self._handoff_of[c.candidate_id] = (self._ctx or {}).get("handoff_gen")

        if view.correction is None:
            self._end("relocalized", res=res)
        elif not self.s.ring.commit_if_valid(fz.token, view.now_ns, commit):
            self._end("camera_changed", res=res)
        elif out.get("why") is not None:
            self._end(out["why"], res=res)
        else:
            self._end(res.status, res=res, view=view, result_warnings=out.get("warnings") or [])

    def _end(self, status: str, *, reason: str | None = None, res: rw.Result | None = None, view: View | None = None,
             result_warnings: list = ()) -> None:
        ctx, self._ctx = self._ctx, None
        if self.s.read_ahead is not None:
            self.s.read_ahead.drop()
        h = None if ctx is None else ctx.get("handoff")
        if h is not None and not h["b_openings_through"] and "b_openings_unverified" not in result_warnings:
            # every C end on an unverified B handoff records it, a result or not (Codex impl round 4 P2-1)
            result_warnings = [*result_warnings, "b_openings_unverified"]
        if self.observe is not None:
            self.observe.update(status=status, reason=reason)
            # the result's own warnings (plan 2): beside the status, apart from the feed's quality warnings below
            self.observe["result_warnings"] = list(result_warnings)
            if res is not None and res.frames and view is not None:
                self.observe["frames"] = list(res.frames)
            # the worker's relook verdict for an observation that ended on its own result (design 2.1): a candidate
            # only, the loop asks the registration's other checks before it moves
            self.observe["relook"] = bool(res is not None and view is not None and status == res.status
                                          and getattr(res, "relook", False))
            if res is not None:
                self.observed_low = (self.observe["observe_id"], res.low)
                self.observed_ahead = (self.observe["observe_id"], getattr(res, "ahead", ()))
            self.observe["two_seen"] = bool(self.observe["relook"] and getattr(res, "two_seen", False))
            if self.observe["relook"] and res.look_for is not None:
                self.observe["look_for"] = res.look_for
            if res is not None and getattr(res, "frozen", None) is not None:
                # the camera and mount this observation was made with: a relook move it causes is sent only while
                # they hold (Codex c-relook impl round 1 P1-3)
                self.observed_camera = (self.observe["observe_id"], tuple(res.frozen.token),
                                        res.frozen.mount_record)
            if self.s.warnings is not None:  # the feed's quality warnings as the observation ended (2026-12-05)
                self.observe["warnings"] = dict(self.s.warnings(self._frame_warnings))
            self._record_observed(status, ctx, res, view, list(result_warnings))

    def _took(self, ctx, res) -> dict:
        """Where the look's time went (ms): ``wait`` from the request to the first frame, ``frames`` the frames themselves, ``hand``
        until the worker was given them, ``answer`` from there until its result was applied -- of which ``compute`` the
        worker's own and ``read`` the frames' reads in it -- and ``all``. A stage it did not come to is not there.
        The loop's times are its ticks', a frame's first its receipt less the most it can be late."""
        ms = lambda a, b: round((b - a) / 1e6, 1)  # noqa: E731
        ctx = ctx or {}
        asked, given, now, fz = ctx.get("asked_ns"), ctx.get("given_ns"), self._now_ns, None if res is None else res.frozen
        out = {} if asked is None or now is None else {"all": ms(asked, now)}
        if fz is not None and asked is not None:
            out |= {"wait": ms(asked, fz.t_first_ns), "frames": ms(fz.t_first_ns, fz.t_last_ns)}
        if fz is not None and given is not None:
            out |= {"hand": ms(fz.t_last_ns, given), "answer": ms(given, now)}
        if ctx.get("took_ns") is not None:
            out |= {"compute": ms(0, ctx["took_ns"][0]), "read": ms(0, ctx["took_ns"][1])}
        return out

    def _record_observed(self, status, ctx, res, view, result_warnings) -> None:
        """Plan 2: one ``recognition_observed`` event per observation end."""
        if self._emit is None or self.observe is None:
            return
        o = self.observe
        clusters = []
        committed = res is not None and view is not None and view.correction is not None
        if res is not None:
            # a result lost at the apply is recorded with what it found, under the correction it was frozen with,
            # none of it registrable (Codex bundle-3 impl round 2 P2-3)
            corr = view.correction if committed else res.frozen.correction
            ranks = rw.b_ranked(res, corr) if res.frozen.stage == "B" else {}
            for c in res.candidates:
                gate = rw.b_gate(c, res, corr) if c.stage == "B" else rw.c_gate(c)
                if gate is None and committed and c.stage == "C":
                    gate = self.c_why(c, res, view)  # the registration's own C preflight (impl round 1 P2)
                rank, sug = ranks.get(c.candidate_id, (c.rank, False))
                clusters.append({"candidate_id": c.candidate_id if committed else None,
                                 "face_map": [float(v) for v in rw.compose(corr, c.face_odom)],
                                 "votes": int(c.votes), "confidence": c.confidence, "flags": list(c.flags),
                                 "rank": int(rank), "suggested": bool(sug and committed),
                                 "registrable": committed and gate is None,
                                 "why": gate if committed else status, "blocked": int(c.blocked), "range_votes": dict(c.range_votes),
                                 "reasons": dict(c.reasons), "members": int(c.members),
                                 "blockage": bd.blockage_record(c.blockage)})
        fz = None if res is None else res.frozen
        rng = None if ctx is None else ctx.get("range")
        oversize = []
        if res is not None:  # the oversize outlines the range check used, in the frame of the read (odom)
            for k, fr in enumerate(res.proposals_odom):
                for ov in fr.oversize:
                    oversize.append({"frame": k, "x": float(ov.x), "y": float(ov.y), "extent_m": float(ov.extent_m),
                                     "cells": [[float(a), float(b)] for a, b in ov.cells]})
        self._emit({"t": "recognition_observed", "ns": self._now_ns, "took_ms": self._took(ctx, res),
                    "observe_id": o.get("observe_id"), "pallet_id": o.get("pallet_id"), "stage": o.get("stage"),
                    "range_revision": int(fz.range_revision) if fz is not None
                    else (None if rng is None else int(rng[1])),
                    "frames": None if res is None or not res.frames else list(res.frames),
                    "oversize_odom": oversize,
                    "status": status, "reason": o.get("reason"), "clusters": clusters,
                    "counts": {} if res is None else dict(res.counts),
                    "dropped": {} if res is None else dict(res.dropped),
                    "warnings": list(result_warnings)})

    def _range_current(self, fz) -> bool:
        rng = self.s.ranges.recognition_range(fz.pallet_id)
        return rng is not None and int(rng[1]) == int(fz.range_revision)

    def discard(self, reason: str, pallet_id: str | None = None) -> None:
        """Codex 10b-1 round 1 P2-5: the candidates (of ``pallet_id``, or all) and, for all, an open observation go.
        Origins and the registration stay: a recognition pose already registered keeps blocking its submit."""
        for cid, (c, _) in list(self.table._rows.items()):  # noqa: SLF001
            if pallet_id is None or c.pallet_id == pallet_id:
                del self.table._rows[cid]  # noqa: SLF001
                self._results.pop(cid, None)
        if pallet_id is None and self.busy():
            self._drop_observation(reason)

    def _drop_observation(self, reason: str) -> None:
        self._collector, self._job = None, None  # a result handed over later is not this observation's
        self._end(reason)

    def placement_changed(self, pallet_id: str) -> None:
        """The pallet was placed again or taken away (``ranges.place`` / ``clear``, called right after it): whatever
        was seen of it under the old range goes -- the candidates, an open observation, a B handoff and a C retry.
        Its registration stays and is refused by ``range_revision_changed`` until the next one."""
        self.discard("placement_changed", pallet_id)
        if self.busy() and (self._ctx or {}).get("pallet_id") == pallet_id:
            self._drop_observation("placement_changed")
        self._forget_others(pallet_id)
        # without a handoff too: a B end about to publish that pallet's own (the registration's) is stale
        owner = self.handoff["pallet_id"] if self.handoff is not None else getattr(self.registration, "pallet_id", None)
        if owner == pallet_id:
            self.invalidate_handoff("placement_changed")
        if self.c_retry is not None and self.c_retry["pallet_id"] == pallet_id:
            self.invalidate_c_retry("placement_changed")

    def targets_moved(self, pallet_id: str, revision: int) -> None:
        """The targets' revision moved without that pallet moving (its drop-off was placed again): its registration
        and origin carry the new number, nothing seen is dropped. The caller ends the operator's confirmation."""
        reg, o = self.registration, self.origin.get(pallet_id)
        if reg is not None and reg.pallet_id == pallet_id:
            reg.targets_revision = int(revision)
        if o is not None:
            o.targets_revision = int(revision)

    def boundary(self, lease_id) -> None:
        """The console lease each tick: a new operator (another lease, or none) does not inherit the candidates."""
        if self._boundary is not _UNSEEN and lease_id != self._boundary:
            self.discard("lease_changed")
        self._boundary = lease_id

    # --- the requests --------------------------------------------------------------------------------------------
    def busy(self) -> bool:
        return self._collector is not None or self._job is not None

    def request(self, msg: dict, now_ns: int, *, view: View | None = None, odom_gen: int | None = None,
                relook: bool = False) -> tuple:
        """``recognize`` after the loop's own refusals (lease, mission, armed, relocalization, still, pallet). C
        (10b-3a) needs the B end's handoff, still valid: ``view`` and ``odom_gen`` are the loop's now."""
        stage = msg["stage"]
        if stage not in ("B", "C"):
            return "recognition_stage_not_ready", {}
        rng = self.s.ranges.recognition_range(msg["pallet_id"])
        if rng is None:
            return "no_recognition_range", {}
        if self.busy():
            return "recognition_busy", {}
        stop = self.tracker.current()
        if stop is None:
            return "not_still", {}
        handoff = None
        if stage == "C":
            why = self._c_request_why(msg["pallet_id"], view, odom_gen, stop)
            if why is not None:
                return why, {}
            handoff = dict(self.handoff)
        n = self.s.n_c if stage == "C" else self.s.n_b
        self.discard("observe_again", msg["pallet_id"])  # Codex 10b-1 round 1 P2-5: the last observation's go
        if self.registration is not None and self.registration.pallet_id == msg["pallet_id"]:
            self.registration.extra["observed_again"] = True  # round 2 P2-2: what it saw may have moved
        self._collector = rw.Collector(stage=stage, stop_id=stop, t_start_ns=self.tracker.t_start(stop),
                                       requested_ns=int(now_ns), n=n, timeout_ns=self.s.timeout_ns,
                                       grace_ns=self.s.copy_grace_ns)
        observe_id = next(self._ids)
        self._ctx = {"stage": stage, "pallet_id": msg["pallet_id"], "stop_id": stop, "range": tuple(rng),
                     "observe_id": observe_id, "handoff": handoff, "asked_ns": int(now_ns),
                     # the loop's own relook request (design 2026-12-22 c-relook 2.5): the widened centre window
                     # never from the console's message (Codex c-relook impl round 1 P1-1)
                     "relook": stage == "C" and bool(relook),
                     "handoff_gen": None if handoff is None else self.handoff_gen}
        self._now_ns = int(now_ns)
        self._frame_warnings = {}  # this observation's frames' warnings only (Codex feed round 4 P2-1)
        self.observe = {"observe_id": observe_id, "stage": stage, "pallet_id": msg["pallet_id"],
                        "stop_id": [stop.session, stop.serial], "n": n, "have": 0, "status": "observing",
                        "reason": None, "relook_asked": self._ctx["relook"], "relook": False}
        return None, {"observe_id": observe_id, "stage": stage, "stop_id": [stop.session, stop.serial], "n": n}

    def _c_request_why(self, pallet_id, view: View | None, odom_gen, stop) -> str | None:
        """C opens only on a valid handoff (plan 10b-3a): the same relocalization and odometry, the stand unbroken
        since B's end, the truck within D5_STILL of where B left it, and B's openings seen through. A move clears the
        handoff (``parent_moved``): the operator goes back to B."""
        h = self.handoff
        if h is None:
            return "no_handoff"
        if h["pallet_id"] != pallet_id:
            return "handoff_pallet_mismatch"
        # the MCU stand and the handoff's own span are the loop's guard (``_handoff_guard``, run before this): an
        # observation stop restarted by a SLAM freshness loss alone keeps the handoff (Codex 10b-3a impl round 1 P2-3)
        moved = view is None or odom_gen is None or int(odom_gen) != int(h["odom_gen"]) \
            or list(view.reloc_key) != list(h["reloc_key"])
        if not moved:
            ex, ey, eyaw = (float(v) for v in h["end_odom_rear"])
            x, y, yaw = view.odom_rear
            moved = (math.hypot(x - ex, y - ey) > rw.D5_STILL_M + 1e-12
                     or abs(math.remainder(yaw - eyaw, math.tau)) > rw.D5_STILL_RAD + 1e-12)
        if moved:
            self.invalidate_handoff("parent_moved")
            return "parent_moved"
        # an unverified B handoff (b_openings_through False) opens C too: C reads with b_openings_unverified, stays
        # low confidence and warns (rw.c_warnings) -- plan 2026-12-07, lead (i-b)
        return None

    def _handoff_still(self, fz, handoff_gen) -> bool:
        """The handoff a C observation was frozen under still published: its generation, pallet and B serial."""
        h = self.handoff
        return (h is not None and handoff_gen == self.handoff_gen and h["pallet_id"] == fz.pallet_id
                and fz.handoff is not None and int(h["b_register_serial"]) == int(fz.handoff.parent_serial))

    def _handoff_why(self, cand) -> str | None:
        """A C candidate's handoff still the one it was observed under, with B's serial as its parent (plan 10b-3a:
        checked again at register)."""
        h = self.handoff
        if h is None or self._handoff_of.get(cand.candidate_id) != self.handoff_gen \
                or int(h["b_register_serial"]) != cand.parent_serial or h["pallet_id"] != cand.pallet_id:
            return "parent_invalid"
        return None

    def register(self, msg: dict, view: View, register: Callable) -> tuple:
        """The B/C form of ``pallet_register`` (plan 3.2) after the loop's mission and pallet refusals. ``register(
        pallet_id, pose, stage, candidate_id)`` is the loop's own registration: it returns (refusal or None, fields)
        and, when the targets took the pose, the serial it issued in ``fields``."""
        if not self.approved:
            return "recognition_not_approved", {}
        cand = self.table.get(msg["candidate_id"], now_ns=view.now_ns)
        if isinstance(cand, str):
            return ("candidate_expired" if cand == "candidate_expired" else "candidate_unknown"), {}
        if cand.pallet_id != msg["pallet_id"]:
            return "candidate_pallet_mismatch", {}
        if cand.stage not in ("B", "C"):
            return "recognition_stage_not_ready", {}
        if cand.stage == "C" and self._handoff_why(cand) is not None:
            return "parent_invalid", {}
        res = self._results[cand.candidate_id]
        if res.status not in _REGISTRABLE[cand.stage]:
            return "candidate_not_registrable", {}
        if not self._range_current(res.frozen):
            return "range_revision_changed", {}
        if view.correction is None:
            return "relocalized", {}
        out: dict = {"why": "camera_changed", "fields": {}}

        def commit():
            out["why"], out["fields"] = self._register_locked(cand, res, view, register)

        self.s.ring.commit_if_valid(cand.token, view.now_ns, commit)
        return out["why"], {**out["fields"]}

    def register_from_map(self, pallet_id: str, pose, view: View, register: Callable, *, again: bool = False,
                          near: tuple | None = None) -> tuple:
        """docs/plans/2026-12-25-one-press-camera.md: the pallet a person put on the map, registered for the approach (a B)
        with nothing seen of it: the way there needs no more than where it was put, and C reads it from near before the
        forks go in. Valid as any B is: while the truck stands where it stood, the camera and its mount the same. ``again``:
        the pallets seen beside it stay known. ``near``: the outline (map) of a pallet read from near just now, its read's
        error in it (docs/plans/2026-12-27-too-close-read-first.md); it goes on with the same ``pose`` registered ``again``."""
        was = self.registration
        if (near is None and again and was is not None and was.pallet_id == pallet_id and was.extra.get("near") is not None
                and all(abs(float(a) - float(b)) < 1e-6 for a, b in zip(was.pose, pose, strict=True))):
            near = was.extra["near"]
        if not self.approved:
            return "recognition_not_approved", {}
        rng, stop = self.s.ranges.recognition_range(pallet_id), self.tracker.current()
        if rng is None:
            return "no_recognition_range", {}
        if stop is None:
            return "not_still", {}
        if view.correction is None:
            return "relocalized", {}
        t0 = max(int(self.tracker.t_start(stop)), int(view.now_ns) - 1_000_000_000)
        w = self.s.ring.window(t0, int(view.now_ns), 1)  # the camera is there: its token and mount
        if w is None or not self.s.ring.token_valid(tuple(w.token), view.now_ns):
            return "camera_changed", {}
        depth = float(self.s.spec.deck_depth_m)
        x, y, yaw = (float(v) for v in pose)
        back = rw.inverse(view.correction)
        face = rw.compose(back, (x - depth / 2 * math.cos(yaw), y - depth / 2 * math.sin(yaw), yaw))
        try:
            fz = rw.Frozen(stage="B", pallet_id=pallet_id, stop_id=stop, frames=(), t_first_ns=int(w.t_first_ns),
                           t_last_ns=int(w.t_last_ns), token=tuple(w.token), odom_rear=tuple(view.odom_rear),
                           rear_offset_m=float(self.s.rear_offset_m), correction=tuple(view.correction),
                           reloc_key=tuple(view.reloc_key), mount_record=w.mount_record, spec=self.s.spec,
                           spec_hash=self.s.spec_hash, config_hash=self.s.config_hash, range_map=rng[0],
                           range_revision=int(rng[1]), decision=self.s.decision, params=self.s.params,
                           start_ref_odom=tuple(view.odom_rear))
        except (TypeError, ValueError) as exc:
            return f"error:{type(exc).__name__}", {}
        cand = rw.Candidate(f"M{next(self._map_ids)}", "B", pallet_id, face, stop, fz.token, fz.reloc_key, fz.correction,
                            fz.mount_record, None, 0, flags=("from_map",))
        refused, fields = register(pallet_id, (x, y, yaw), "B", cand.candidate_id)
        if refused is not None:
            return refused, {}
        self.discard("registered_from_map", pallet_id)
        if not again:
            self._forget_others(pallet_id)
        self.registration = Registration(pallet_id, "B", cand, rw.Result(fz, "candidate", (cand,), ()),
                                         int(fields["register_serial"]), int(fields["targets_revision"]),
                                         tuple(view.correction), (x, y, yaw), int(rng[1]),
                                         {"from_map": True, **({} if near is None else {"near": tuple(near)})})
        if self._emit is not None:
            self._emit({"t": "recognition_registered", "from_map": True, "stage": "B", "pallet_id": pallet_id,
                        "candidate_id": cand.candidate_id, "register_serial": int(fields["register_serial"]),
                        "pose": [x, y, yaw]})
        return None, fields

    def from_map(self, pallet_id: str | None = None) -> bool:
        """The registration in force is a place on the map nothing has seen yet (``register_from_map``)."""
        reg = self.registration
        return (reg is not None and pallet_id in (None, reg.pallet_id) and reg.stage == "B"
                and bool(reg.extra.get("from_map")))

    def map_stand_kept(self, view: View) -> bool:
        """``from_map``, and the truck where it stood at the registration, by the wheels."""
        if not self.from_map():
            return False
        (x, y, w), (x0, y0, w0) = view.odom_rear, self.registration.result.frozen.start_ref_odom
        return (math.hypot(x - x0, y - y0) <= rw.D5_STILL_M
                and abs(math.remainder(w - w0, 2 * math.pi)) <= rw.D5_STILL_RAD)

    def _register_locked(self, cand, res, view: View, register) -> tuple:
        fz = res.frozen
        stale = self.candidate_why(cand, res, view)  # the status's own check, under the lock (round 1 P2-4, P2-6)
        if stale is not None:
            return stale, {}
        pose = bd.pallet_centre(rw.compose(view.correction, cand.face_odom), fz.deck_depth_m)
        if cand.stage == "C":
            c_why = self.c_register_why(view)
            if c_why is not None:
                return c_why, {}
            refused, fields = register(cand.pallet_id, pose, cand.stage, cand.candidate_id,
                                       c=self.c_register_inputs(cand, res, view))
        else:
            refused, fields = register(cand.pallet_id, pose, cand.stage, cand.candidate_id)
        if refused is not None:
            return refused, {}
        warnings = self.candidate_warnings(cand, res, view)
        extra: dict = {}
        if cand.stage == "C":
            # 10b-3a-ii: the region and the nominal budget frozen with this serial; their warnings ride the registration
            extra = {"handoff_gen": self.handoff_gen, "c_region": fields["c_region"],
                     "c_warnings": list(fields["c_warnings"])}
            warnings += [w for w in fields["c_warnings"] if w not in warnings]
        self.registration = Registration(cand.pallet_id, cand.stage, cand, res, int(fields["register_serial"]),
                                         int(fields["targets_revision"]), tuple(view.correction), tuple(pose),
                                         int(fz.range_revision), extra)
        if cand.stage == "B":
            self.others = self._beside(cand, res, view.correction)
        if self._emit is not None:
            ranks = rw.b_ranked(res, view.correction) if cand.stage == "B" else {}
            pos, yaw = rw.projection_drift([cand.face_odom], fz.correction, view.correction)
            self._emit({"t": "recognition_registered", "observe_id": self._observe_of.get(cand.candidate_id),
                        "register_serial": int(fields["register_serial"]),
                        "stage": cand.stage, "candidate_id": cand.candidate_id, "pallet_id": cand.pallet_id,
                        "pose": [float(v) for v in pose], "rank": int(ranks.get(cand.candidate_id, (cand.rank,))[0]),
                        "votes": int(cand.votes), "reasons": dict(cand.reasons), "counts": dict(res.counts),
                        "range_votes": dict(cand.range_votes),
                        "confidence": cand.confidence, "flags": list(cand.flags), "warnings": warnings,
                        "drift": {"pos_m": float(pos), "yaw_rad": float(yaw)},
                        "parent_serial": cand.parent_serial,
                        **({"c_region": fields["c_region"]} if cand.stage == "C" else {}),
                        **({"other_pallets": rows} if (rows := self.other_pallets(cand.pallet_id, view.correction))
                           else {})})
        more = {} if cand.stage != "C" else {"parent_serial": int(cand.parent_serial)}
        fields = {k: v for k, v in fields.items() if k != "c_warnings"}
        return None, {**fields, "stage": cand.stage, "scope": SCOPE[cand.stage], "candidate_id": cand.candidate_id,
                      "confidence": cand.confidence, "flags": list(cand.flags), "warnings": warnings, **more}

    def c_register_why(self, view: View) -> str | None:
        """10b-3a-ii: why a C registration cannot freeze its region and budget (None: it can). A fit whose blades miss
        the walls (``m_eff_negative``) refuses: a physical judgement (plan 7a)."""
        fit = self.s.fork_fit
        if fit is not None and not fit.ready:
            return "m_eff_negative" if "m_eff_negative" in fit.not_ready else "fork_fit_not_ready"
        if self.handoff is None or view.correction is None:
            return "parent_invalid"
        if getattr(self.s.spec, "deck_width_m", None) is None:
            return "c_region_unknown"  # the outline the region is drawn around
        return None

    def c_why(self, cand, res, view: View) -> str | None:
        """10b-3a-ii (Codex impl round 1 P2): the C registration's preflight as the row, the observation record and the
        registration all judge it -- ``c_register_why`` and the loop's region check on the same inputs. The
        registration runs the loop's check again before the targets move."""
        first = self.c_register_why(view)
        if first is not None or self.c_preflight is None:
            return first
        try:
            inputs = self.c_register_inputs(cand, res, view)
        except ValueError:
            return "c_region_unknown"
        return self.c_preflight(inputs)

    def c_register_inputs(self, cand, res, view: View) -> dict:
        """10b-3a-ii: what a C registration freezes besides its pose, from the recognition side (after
        ``c_register_why``) -- the face in the map, the recognition and drift terms in the face's axes, the pose error
        the region is drawn for (the drift floored at the design's allowance), the outline under it, the handoff's
        rear in the map and the fork fit."""
        from forklift_core.live import c_region as cr

        fz = res.frozen
        fit = self.s.fork_fit
        width = self.s.spec.deck_width_m
        face_map = rw.compose(view.correction, cand.face_odom)
        d = cand.face_odom[2] - rw.b_face_odom(fz)[2]
        recog = cr.recognition_term(cand.spread, fz.decision, axes_turn_rad=math.atan2(math.sin(d), math.cos(d)))
        drift = cr.drift_term(cand.face_odom, fz.correction, view.correction)
        err = cr.pose_error(recog, drift)
        rect = cr.pose_rect(face_map, fz.deck_depth_m, float(width), lateral_m=err[0],
                            along_m=err[1], yaw_rad=err[2])
        return {"face_map": tuple(face_map), "recognition": recog, "drift": drift, "pose_error": err,
                "allowance": (max(drift[0], cr.DRIFT_FLOOR_M), max(drift[1], cr.DRIFT_FLOOR_M),
                              max(drift[2], cr.DRIFT_FLOOR_RAD)),
                "pose_rect": rect, "correction": tuple(view.correction), "deck_depth_m": float(fz.deck_depth_m),
                "handoff_rear_map": tuple(rw.compose(view.correction, tuple(self.handoff["end_odom_rear"]))),
                "fit": fit, "blades": self.s.fork_blades,
                "stop_error_m": None if not self.s.b_bounds else self.s.b_bounds.get("stop_error_m")}

    def candidate_warnings(self, cand, res, view: View) -> list:
        """The row's and the registration's warnings (plan 1): its accuracy flags, the drift now, ``evidence_pending``
        -- never a refusal."""
        # C's rival warning is the projected verdict now, not the observation's flag (that stays in the record;
        # Codex 10b-3a impl round 3 P3)
        out = [f for f in cand.flags if f not in ACCURACY_GATES and f != "c_competitor_seen"]
        if view.correction is not None:
            out += [w for w in rw.drift_warnings(res, view.correction) if w not in out]
            out += [w for w in rw.c_warnings(res, view.correction) if w not in out]
        out += [w for w in rw.handoff_warnings(res) if w not in out]  # with or without a correction (round 4 P2-1)
        if cand.stage == "C" and "handoff_not_durable" not in out:
            out.append("handoff_not_durable")
        if self.evidence_pending:
            out.append("evidence_pending")
        return out

    def candidate_why(self, cand, res, view: View) -> str | None:
        """Why a stored candidate cannot be registered now (None: it can) -- the registration's checks after the
        table, shared with real_status so a row shown registrable is one the server registers (round 1 P2-6)."""
        if res.status not in _REGISTRABLE.get(cand.stage, ()):
            return "candidate_not_registrable"
        if cand.stage == "C":
            why = self._handoff_why(cand)
            if why is not None:
                return why
        if not self._range_current(res.frozen):
            return "range_revision_changed"
        if view.correction is None:
            return "relocalized"
        if not self.s.ring.token_valid(cand.token, view.now_ns):
            return "camera_changed"
        # C's stand is its handoff's, just judged: its span, every STATE of it (``registration_why``)
        stale = self.currency(cand, res, view, stop=cand.stage != "C")
        if stale is not None:
            return stale
        # the pick gates on the very pallet centre to be registered (the frozen face projected now) and the
        # registration blockage of its members (plan 2026-12-05 1); C: a blocked read of its face (10b-3a), then the
        # registration's own region and fit preflight (10b-3a-ii, Codex impl round 1 P2)
        if cand.stage == "B":
            return rw.b_gate(cand, res, view.correction)
        return rw.c_gate(cand) or self.c_why(cand, res, view)

    def currency(self, cand, res, view: View, *, stop: bool = True, reloc_key=None) -> str | None:
        """The stored candidate still current (plan 3.2 step 1; not ``commit_check``: a correction moved within the
        tolerance registers again under the current one): its window open, the same relocalization and mount, and
        the range conclusion unchanged under the current correction. ``reloc_key``: a C retry's bound key in place of
        the candidate's (10b-3b-3, R7)."""
        fz = res.frozen
        if stop and not self.tracker.covers(cand.stop_id, fz.t_first_ns, fz.t_last_ns):
            return "stop_changed"
        if tuple(view.reloc_key) != tuple(cand.reloc_key if reloc_key is None else reloc_key):
            return "relocalized"
        if self.s.mount_now() != cand.mount_record:
            return "mount_changed"
        return rw.recheck(cand, res, view.correction)

    def _forget_others(self, pallet_id: str) -> None:
        if self.others is not None and self.others["pallet_id"] == pallet_id:
            self.others = None

    def other_pallets(self, pallet_id: str | None, correction) -> list:
        """The pallets seen beside the registered ``pallet_id`` (any: None): their name and centre in the map under
        ``correction``."""
        got = self.others
        if got is None or correction is None or pallet_id not in (None, got["pallet_id"]):
            return []
        return [{"id": o.name, "pose": [float(v) for v in bd.pallet_centre(rw.compose(correction, o.face_odom),
                                                                          got["deck_depth_m"])]} for o in got["rows"]]

    @staticmethod
    def _beside(cand, res, correction) -> dict:
        """What B's read has beside ``cand``: their size is the recognised pallet's, whatever the run takes the target to be
        (Codex round 2 P1-3)."""
        fz = res.frozen
        return {"pallet_id": cand.pallet_id, "deck_depth_m": float(fz.deck_depth_m),
                "face_odom": tuple(float(v) for v in cand.face_odom),
                "deck_width_m": getattr(fz.spec, "deck_width_m", None),
                "correction": tuple(float(v) for v in correction),  # what puts them in the map
                "rows": tuple(o for o in res.seen if o.name != cand.candidate_id)}

    def read_again(self, cand, res, correction) -> None:
        """The same pallet read from another place, its registration kept (docs/plans/2026-12-27-too-close-read-first.md): what
        this read has beside it, and of what was seen before what it does not have, where the map says it is now."""
        was, now = self.others, self._beside(cand, res, correction)
        if was is not None and was["pallet_id"] == cand.pallet_id:
            back = rw.compose(rw.inverse(correction), was["correction"])
            near = min(now["deck_depth_m"], now["deck_width_m"] or math.inf) / 2
            has = [now["face_odom"], *(o.face_odom for o in now["rows"])]
            kept = [replace(o, face_odom=rw.compose(back, o.face_odom)) for o in was["rows"]]
            now["rows"] += tuple(o for o in kept if all(math.dist(o.face_odom[:2], f[:2]) > near for f in has))
        self.others = now

    def b_start_warnings(self) -> list:
        """10b-2 (lead 2026-12-06): what the existing start confirmation shows for a B -- no button, no step:
        ``slam_bound_unqualified`` while the localization bound is a planning value, ``mount_unmeasured`` while the
        camera mount is the model's nominal one."""
        out = []
        bb = self.s.b_bounds or {}
        if not bb.get("slam_pose_error_qualified"):
            out.append("slam_bound_unqualified")
        warn = getattr(self.s, "warnings", None)
        try:
            if callable(warn) and (warn() or {}).get("mount_unmeasured"):
                out.append("mount_unmeasured")
        except Exception:  # noqa: BLE001 -- a feed that cannot say: nothing added
            pass
        return out

    def invalidate_c_retry(self, why: str) -> None:
        rt = self.c_retry
        if rt is not None:
            if self._emit is not None:
                self._emit({"t": "c_retry_cleared", "why": str(why), "root_serial": rt["root_serial"],
                            "count": rt["count"]})
            self.c_retry_last = None if why == "mission_ended" else {"why": str(why), "root_serial":
                                                                      rt["root_serial"], "count": rt["count"]}
        elif str(why).startswith("registered:"):
            self.c_retry_last = None  # a new registration: the last retry's line goes
        self.c_retry = None

    def c_retry_live(self, reg) -> dict | None:
        """The bound retry record of registration ``reg`` (None: it is not a live retry)."""
        rt = self.c_retry
        if reg is None or "c_retry" not in reg.extra or rt is None or rt["bound_reloc_gen"] is None \
                or int(rt["register_serial"]) != int(reg.register_serial):
            return None
        return rt

    def invalidate_handoff(self, why: str) -> None:
        if self.handoff is not None and self._emit is not None:
            self._emit({"t": "handoff_cleared", "why": str(why), "handoff_gen": self.handoff_gen})
        self.handoff = None
        self.handoff_gen += 1

    def token_ok(self, token, now_ns: int, horizon_ns: int | None = None) -> bool:
        """The camera token at the transmit gate: the bounded read where the ring has one, judged at the write
        horizon (the latest instant the write may happen)."""
        bounded = getattr(self.s.ring, "token_valid_bounded", None)
        if bounded is not None:
            return bool(bounded(token, now_ns, horizon_ns))
        return bool(self.s.ring.token_valid(token, now_ns if horizon_ns is None else max(now_ns, horizon_ns)))

    def registration_why(self, view: View, *, token: bool = True, stop: bool = True) -> str | None:
        """Design 4.3's five conditions on the current recognition registration (None: valid). ``token=False``: the
        geometry only (the transmit gate reads the camera token itself, last)."""
        reg = self.registration
        if reg is None:
            return "pallet_not_registered"
        if view.correction is None:
            return "relocalized"
        fz = reg.result.frozen
        if reg.extra.get("observed_again"):
            return "observed_again"  # round 2 P2-2
        reloc_key = None
        if reg.stage == "C" and "c_retry" in reg.extra:
            # 10b-3b-3 (R7): a retry registration stands on its live, bound retry record, not the B handoff; the
            # observation's stop is gone with the truck that left it (the record's stand stands in for it)
            rt = self.c_retry_live(reg)
            if rt is None:
                return "parent_invalid"
            reloc_key, stop = tuple(rt["reloc_key"]), False
        elif reg.stage == "C" and (self.handoff is None or reg.extra.get("handoff_gen") != self.handoff_gen):
            return "parent_invalid"  # 10b-3a: C's start reference is the handoff
        if stop and (reg.stage == "C" or self.map_stand_kept(view)):
            # the stand's record may have ended (a slow computer lost half a second, UBAI 1174181, 1174251) with the truck
            # where it stood: C's is told by the handoff's span, every STATE through it; a place on the map was seen from none
            stop = False
        if not self._range_current(fz):
            return "range_revision_changed"  # round 1 P2-4
        why = self.currency(reg.candidate, reg.result, view, stop=stop, reloc_key=reloc_key)
        if why is not None:
            return why
        if token and not self.s.ring.token_valid(reg.candidate.token, view.now_ns):
            return "camera_changed"
        # round 2 P2-1: the registered centre itself (the candidate's face under the current correction) inside the
        # range, and its members' blockage (plan 2026-12-05 1). The drift is a warning (``registration_warnings``).
        if reg.stage == "C":
            return rw.c_gate(reg.candidate)
        return rw.b_gate(reg.candidate, reg.result, view.correction)

    def registration_warnings(self, view: View) -> list:
        reg = self.registration
        if reg is None:
            return []
        out = self.candidate_warnings(reg.candidate, reg.result, view)
        out += [w for w in reg.extra.get("c_warnings", ()) if w not in out]  # 10b-3a-ii: frozen at the register
        if "c_retry" in reg.extra and "c_hold_retry" not in out:
            out.append("c_hold_retry")  # 10b-3b-3: the same C again after a hold expiry
        if view.correction is not None:
            fz = reg.result.frozen
            points = [reg.candidate.face_odom, rw.compose(rw.inverse(reg.correction), reg.pose), fz.start_ref_odom]
            pos, yaw = rw.projection_drift(points, reg.correction, view.correction)
            if (pos > rw.D5_STILL_M + 1e-12 or yaw > rw.D5_STILL_RAD + 1e-12) and "correction_moved" not in out:
                out.append("correction_moved")
        return out

    # --- the origins ---------------------------------------------------------------------------------------------
    def note_origin(self, pallet_id: str, stage: str, register_serial: int, targets_revision: int,
                    candidate_id: str | None = None, *, retry: bool = False) -> None:
        self.origin[pallet_id] = Origin(stage, int(register_serial), int(targets_revision), candidate_id)
        if not retry:
            self.invalidate_c_retry(f"registered:{stage}")  # 10b-3b-3: any other registration ends a C retry
        if stage != "C":  # 10b-2: a new A or B registration ends the B handoff; a C keeps it (10b-3a: replaceable)
            self.invalidate_handoff(f"registered:{stage}")
        if stage == "A" and self.registration is not None and self.registration.pallet_id == pallet_id:
            self.registration = None  # an A pose replaces the recognition registration of that pallet
        if stage == "A":
            self._forget_others(pallet_id)

    def submit_refusal(self, sub) -> str | None:
        """Plan 3.4: classify first by the pallet's origin, whatever the revision; then the registration the console
        showed against it."""
        o = self.origin.get(getattr(sub, "pallet_id", None))
        serial = getattr(sub, "register_serial", None)
        if o is None:
            return None if serial is None else "registration_changed"
        if o.stage in ("B", "C"):
            if serial is None or serial != o.register_serial:
                return "registration_changed"
            # 10b-2 (plan 1.1): B opens as an approach-only mission with evidence_pending; C behind C_MISSION_OPEN
            # until 10b-3b-2 opens it
            return "c_mission_not_open" if o.stage == "C" and not C_MISSION_OPEN else None
        if serial is not None and serial != o.register_serial:
            return "registration_changed"
        return None

    def kind_of(self, sub) -> str:
        """10b-2: a submit's mission kind from its pallet's registration origin and the serial it names ("A" unless
        both are a recognition registration's)."""
        o = self.origin.get(getattr(sub, "pallet_id", None))
        serial = getattr(sub, "register_serial", None)
        if serial is not None and (o is None or serial != o.register_serial):
            return "stale"  # it names a registration no longer current: never read as another kind's submit
        if o is None or o.stage not in ("B", "C") or serial != o.register_serial:
            return "A"
        return o.stage

    def b_start_rear(self, pallet_id) -> tuple | None:
        return self._b_start(pallet_id)

    def _b_start(self, pallet_id) -> tuple | None:
        """B's start reference in the map: the range's ``b_observe_rear`` (plan 10b-2, START_TOL); for a pallet picked
        by hand, where the truck stood at the registered observation, under the registration's correction like the
        registered pose (None without one)."""
        got = self.s.ranges.recognition_range(pallet_id)
        if got is None:
            return None
        if not got[0].picked and not self.from_map(pallet_id):
            return tuple(float(v) for v in got[2])
        reg = self.registration
        if reg is None or reg.pallet_id != pallet_id or reg.stage != "B":
            return None
        return tuple(float(v) for v in rw.compose(reg.correction, reg.result.frozen.start_ref_odom))

    def b_plan_inputs(self, pallet_id, geometry, footprint, pose, start_tol_m: float,
                      stop_reach_m: float = 0.0, hull_reach_m: float = 0.0, fork_margin_m: float = 0.05,
                      clearance_m: float = 0.0, near: tuple | None = None) -> dict | str:
        """B's ``plan_approach`` inputs or the refusal (plan 10b-2): the lens's stop, the lens-to-fork-tip distance,
        the range rectangle (a pallet picked by hand: the registered ``pose`` +- the observation's error) grown along /
        across by the clearance (``footprint``: the pallet's (depth, width)), the
        confirmation's envelope from ``b_observe_rear`` to the stand of the registered ``pose``, the bounds and the
        warnings (``slam_bound_unqualified`` while the localization error is a planning value). The envelope is
        grown by ``stop_reach_m`` too, the transmit sweep's stopping reach, so the area the operator confirms is the
        one the sweep checks (Codex 10b-2 impl round 3 P2). The stand moves back along its heading until the fork
        clearance covers ``hull_reach_m`` (the sweep's reach at the standing speed bound), what the search with its
        own ``clearance_m`` takes (``stand_back``) and the stop error plus ``fork_margin_m`` -- warned ``b_stand_moved_back``, never refused (Codex round 4 P2; user 2026-12-05)."""
        from forklift_core.planning import b_approach as ba
        from forklift_core.planning.geometry import Pose2D, Rectangle

        s = self.s
        got = s.ranges.recognition_range(pallet_id)
        if got is None:
            return "b_range_unknown"
        if s.c_stop_distance_m is None or s.camera_xy is None:
            return "b_stop_unknown"
        try:
            along, lateral = ba.b_clearance(s.b_bounds, axle_to_fork_tip_m=geometry.axle_to_fork_tip_m)
        except ValueError:
            return "clearance_unknown"
        start_rear = self._b_start(pallet_id)
        if start_rear is None:
            return "b_range_unknown"
        lens_to_tip = float(geometry.axle_to_fork_tip_m) - float(s.camera_xy[0]) - float(s.rear_offset_m)
        if not lens_to_tip < float(s.c_stop_distance_m):
            return "b_stop_inside_forks"
        rng = got[0]
        at, half_m, half_deg = (rng.x, rng.y, rng.yaw), rng.half_m, rng.half_deg
        if rng.picked:
            # searched wide around a rough pick (plan 2026-12-17): the pallet as observed and the observation's own
            # error, so the search never pushes the stand away from C's reach. The taped range stays the hull of a
            # taped pallet: the tape bounds where it stands whatever B read (Codex round 1 P1-2)
            at = tuple(float(v) for v in pose)
            half_m, half_deg = (float(s.b_bounds[f"observed_pose_error_{k}"]) for k in ("m", "deg"))
        hull = ba.range_rectangle(at, half_m, half_deg, float(footprint[0]), float(footprint[1]), grow_m=along,
                                  grow_lateral_m=lateral)
        hull_from = "pick" if rng.picked else "tape"
        reg_ = self.registration
        if (not rng.picked and reg_ is not None and reg_.pallet_id == pallet_id and reg_.stage == "B"
                and getattr(reg_.candidate, "confidence", None) == "high"):
            # a confirmed read (plan 2026-12-21 3.1): the pallet stands within the observation's own error of it as
            # surely as within the tape -- the smaller of the two keeps the approach out of what is not there
            err_m, err_deg = (float(s.b_bounds[f"observed_pose_error_{k}"]) for k in ("m", "deg"))
            read = ba.range_rectangle(tuple(float(v) for v in pose), err_m, err_deg, float(footprint[0]),
                                      float(footprint[1]), grow_m=along, grow_lateral_m=lateral)
            if read.length_m * read.width_m < hull.length_m * hull.width_m:
                hull, hull_from = read, "read"
        if near is None and reg_ is not None and reg_.pallet_id == pallet_id and reg_.stage == "B":
            near = reg_.extra.get("near")
        if near is not None:
            # read from near just now: its outline with the read's error, which is wider than what the map moves meanwhile. What
            # the grown one keeps for the truck beside its way is asked of the truck's own place in every cycle (``_b_sweep_at``)
            hull, hull_from = Rectangle(*(float(v) for v in near)), "near"
        stand_off = (float(geometry.axle_to_fork_tip_m) + float(footprint[0]) / 2
                     + float(s.c_stop_distance_m) - lens_to_tip)
        px, py, pyaw = (float(v) for v in pose)
        stand = Pose2D(px - stand_off * math.cos(pyaw), py - stand_off * math.sin(pyaw), pyaw)
        warnings = [] if s.b_bounds.get("slam_pose_error_qualified") else ["slam_bound_unqualified"]
        need = max(float(s.b_bounds["stop_error_m"]) + float(fork_margin_m), float(hull_reach_m) + 0.005)
        stand, back = ba.stand_back(stand, geometry.unloaded_footprint, hull, need_m=need,
                                    reach_m=float(hull_reach_m), clearance_m=float(clearance_m))
        if back > 0.0:
            warnings.append("b_stand_moved_back")
        start = Pose2D(*start_rear)
        reach = max(0.0, float(stop_reach_m))
        area = ba.b_envelope(start, stand, geometry.unloaded_footprint, start_tol_m=float(start_tol_m),
                             grow_m=lateral + reach)
        hull_t = (hull.x_m, hull.y_m, hull.length_m, hull.width_m, hull.yaw_rad)
        area_t = (area.x_m, area.y_m, area.length_m, area.width_m, area.yaw_rad)
        stand_t = (stand.x_m, stand.y_m, stand.yaw_rad)
        # what else was seen, in odom: each request puts it in the map under its own correction (plan 2026-12-17)
        reg, others, kept = self.registration, [], self.others
        if reg is not None and reg.pallet_id == pallet_id and reg.stage == "B" and kept is not None:
            others = [{"name": o["id"], "odom": o["pose"], **self._other_size(float(footprint[1]))}
                      for o in self.other_pallets(pallet_id, (0.0, 0.0, 0.0))]
        # the planner's stop is the moved stand's (Codex 10b-2 impl round 5 P2): the lens that much farther out
        return {"c_stop_distance_m": float(s.c_stop_distance_m) + back, "c_stop_nominal_m": float(s.c_stop_distance_m),
                "lens_to_fork_tip_m": lens_to_tip,
                "hull": hull_t, "area": area_t, "stand": stand_t, "key": ba.geometry_key(hull_t, area_t, stand_t),
                "bounds": dict(s.b_bounds), "stop_reach_m": reach, "hull_reach_m": float(hull_reach_m),
                "stand_moved_back_m": back, "warnings": warnings, "hull_from": hull_from,
                **({} if not others else {"others": others, "others_correction": list(kept["correction"]),
                                          "truck_parts": self._truck_parts(geometry)})}

    def _truck_parts(self, geometry) -> list:
        return truck_parts(geometry, self.s.fork_blades)

    def _other_size(self, width_m: float) -> dict:
        """A seen pallet's size and its observation's error; ``width_m`` where the recognised kind names none."""
        kept = self.others
        return {"depth_m": kept["deck_depth_m"],
                "width_m": float(width_m if kept["deck_width_m"] is None else kept["deck_width_m"]),
                "error_m": float(self.s.b_bounds["observed_pose_error_m"]),
                "error_deg": float(self.s.b_bounds["observed_pose_error_deg"])}

    def settle_odom(self, correction) -> tuple:
        """B's registered face in the odometry of now: where the registration put it in the map, under ``correction``.
        The way there may be long, and the wheels' drift on it is in the correction, not in the pallet's place. What B
        saw beside it is moved the same way."""
        reg = self.registration
        shift = rw.compose(rw.inverse(correction), reg.correction)
        if self.others is not None:
            back = rw.compose(rw.inverse(correction), self.others["correction"])
            self.others = {**self.others, "correction": tuple(float(v) for v in correction),
                           "face_odom": rw.compose(back, self.others["face_odom"]),
                           "rows": tuple(replace(o, face_odom=rw.compose(back, o.face_odom))
                                         for o in self.others["rows"])}
        return rw.compose(shift, reg.candidate.face_odom)

    def others_for(self, pallet_id: str, correction, geometry) -> list:
        """The pallets B saw beside ``pallet_id``, for any plan of its mission (other_pallets.OtherPallet). A row less
        than half a pallet from the registered one is that pallet read twice: judged as both were seen, in odom, so no
        later correction makes a neighbour of it (Codex PR B round 1 P1-3)."""
        from forklift_core.planning.other_pallets import OtherPallet

        size = None if self.others is None else self._other_size(float(geometry.pallet_width_m))
        rows = self.other_pallets(pallet_id, correction)
        if not rows:
            return []
        own = self.others["face_odom"]
        apart = {o.name for o in self.others["rows"]
                 if math.hypot(o.face_odom[0] - own[0], o.face_odom[1] - own[1])
                 > min(size["depth_m"], size["width_m"]) / 2}
        return [OtherPallet(o["id"], *o["pose"], **size) for o in rows if o["id"] in apart]

    def recognition_current(self, pallet_id: str | None = None) -> bool:
        """Whether the newest registration (of ``pallet_id``, or any) is a recognition one."""
        reg = self.registration
        return reg is not None and (pallet_id is None or reg.pallet_id == pallet_id)

    # --- real_status ---------------------------------------------------------------------------------------------
    def status(self, view: View, *, observe_only: bool, reg_why: str | None | bool = False,
               register_block: str | None = None) -> dict:
        """``reg_why``: the registration's validity as the caller judged it for the same message (False: judge it)."""
        cands = []
        ranks: dict = {}
        for c in self.table:
            got = self.table.get(c.candidate_id, now_ns=view.now_ns)
            res = self._results.get(c.candidate_id)
            face_map = None if view.correction is None else [float(v) for v in rw.compose(view.correction,
                                                                                          c.face_odom)]
            why = None
            if isinstance(got, str):
                why = got
            elif res is not None:
                why = self.candidate_why(c, res, view)
            if res is not None and view.correction is not None and id(res) not in ranks and c.stage == "B":
                ranks[id(res)] = rw.b_ranked(res, view.correction)
            rank, suggested = ranks.get(id(res), {}).get(c.candidate_id, (c.rank, False))
            if why is None and register_block is not None:
                why = register_block  # the loop's own refusal of a register now (round 1 P3): no star it refuses
            registrable = why is None and self.approved
            expires = max(0.0, (self.table._rows[c.candidate_id][1] - view.now_ns) / 1e9)  # noqa: SLF001
            cands.append({"candidate_id": c.candidate_id, "stage": c.stage, "pallet_id": c.pallet_id,
                          "face_map": face_map, "face": 42,
                          # the candidate's real evidence (plan 3), not a fixed confirmed_shape
                          "identity": "confirmed_shape" if c.confidence == "high" else "low_confidence",
                          "confidence": c.confidence, "flags": list(c.flags), "votes": int(c.votes),
                          "warnings": [] if res is None else self.candidate_warnings(c, res, view),
                          "rank": int(rank), "suggested": bool(suggested and registrable),
                          "registrable": registrable, "why": why,
                          "expires_in_s": round(expires, 1), "stop_id": [c.stop_id.session, c.stop_id.serial],
                          **({} if c.stage != "B" or res is None or face_map is None
                             else self._pick_fields(c, res, face_map, view))})
        reg = self.registration
        registration = None
        if reg is not None:
            why = self.registration_why(view) if reg_why is False else reg_why
            registration = {"pallet_id": reg.pallet_id, "stage": reg.stage,
                            "candidate_id": reg.candidate.candidate_id, "register_serial": reg.register_serial,
                            "targets_revision": reg.targets_revision, "scope": SCOPE[reg.stage],
                            "valid": why is None, "why": why, "confidence": reg.candidate.confidence,
                            "flags": list(reg.candidate.flags), "warnings": self.registration_warnings(view),
                            **({"from_map": True} if reg.extra.get("from_map") else {})}
        return {"enabled": True, "approved": self.approved, "observe_only": bool(observe_only),
                "evidence_pending": self.evidence_pending,
                "warnings": {} if self.s.warnings is None else dict(self.s.warnings(self._frame_warnings)),
                "observe": None if self.observe is None else dict(self.observe), "candidates": cands,
                "registration": registration, "guide": self._guide(view),
                # plan 2026-12-17: named in a plan's blocked_by_pallet reason, drawn by their pose
                "other_pallets": self.other_pallets(None, view.correction)}

    def _rear_map(self, view: View) -> tuple:
        return rw.compose(view.correction, view.odom_rear)

    def _guide(self, view: View) -> dict | None:
        """Where to stand to see the placed pallet, from where the truck is now (``pick_guide``; plan 2026-12-17)."""
        guide, pid = getattr(self.s.ranges, "guide", None), getattr(self.s.ranges, "pallet_id", None)
        if guide is None or view.correction is None:
            return None
        got = guide(pid, self._rear_map(view))
        return None if got is None else {"pallet_id": pid, "source": self.s.ranges.source, **got}

    def _pick_fields(self, c, res, face_map, view: View) -> dict:
        """A B row's distance from the placement it was searched around, and, seen from outside B's distances, where to
        stand to see it again."""
        centre = bd.pallet_centre(face_map, res.frozen.deck_depth_m)
        rng, guide = res.frozen.range_map, getattr(self.s.ranges, "guide", None)
        out = {"placed_off_m": round(math.hypot(centre[0] - rng.x, centre[1] - rng.y), 3)}
        if guide is not None and "distance" in c.flags:
            out["guide"] = guide(c.pallet_id, self._rear_map(view), centre)
        return out

    def close(self) -> None:
        close = getattr(self.worker, "close", None)
        if close is not None:
            close()


def view_of(now_ns: int, correction, odom_rear, reloc_key) -> View:
    return View(int(now_ns), None if correction is None else tuple(float(v) for v in correction),
                tuple(float(v) for v in odom_rear), tuple(reloc_key))


__all__ = ["Origin", "Recognition", "Registration", "SCOPE", "Setup", "SyncWorker", "View", "Window", "view_of"]
