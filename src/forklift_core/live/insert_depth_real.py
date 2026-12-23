"""B3 (docs/plans/2026-12-11-real-insert-depth-observe.md): stage B's insert-depth check observed on the real truck.

The loop offers its layer scans, every STATE's odometry history entry with its lift, settled flag and generations, the
IMU's accel intervals and the core's insert transitions; this module picks ``P0`` (the newest standing scan whose stand
runs to the transition into ``insert``) and the end scan (the newest standing scan wholly before the transition into
``lift``), decided late by acquisition time, and runs the core's own ``observe_insertion`` on them in a worker process.
Nothing here changes the truck's motion: rows and warnings only.

- ``stand_through(entries, first_s, last_s, until_s)``: a scan window standing -- every STATE from the one ending at or
  before the first beam to the one starting at or after the last (and on to ``until_s``) settled (the loop's own still
  evidence: measured after every movable frame's MCU deadline, no movable command outstanding), continuous, included,
  the lift within ``LIFT_STILL_M`` and the pose within 1 mm / 1 mrad of the first, the generations unchanged.
- ``InsertDepthObserver``: the rings, the selection, one final row per insertion owned by its run / mission /
  generation / serial, warnings only for the mission still current.
- ``MatchWorker``: one spawn process, warmed before use, one job at a time, a wall-time bound, terminated at close.
- ``run_job`` (in the worker): the raw scans and inputs to an npz, then the match; ``rerun(npz)`` repeats it offline.
"""

from __future__ import annotations

import hashlib
import json
import math
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import NamedTuple

import numpy as np

from forklift_core import own_cores

LIFT_STILL_M = 0.002  # the STATE's lift resolution and its noise
STILL_M = 1e-3
STILL_RAD = 1e-3
COLLECT_S = 1.0  # two A2M12 scan periods, the STATE delay bound and margin
DIAG_S = 3.0  # the during-lift scan's own deadline
WALL_S = 30.0
IMU_MIN = 10
SCAN_KEEP = 80  # about 8 s of 10 Hz scans
STATE_KEEP = 1200  # about 12 s of 100 Hz STATEs
IMU_KEEP = 4000


class RealScan(NamedTuple):
    first_s: float  # the earliest first beam (stamp uncertainty included)
    last_s: float  # the latest last beam
    angles: np.ndarray
    ranges: np.ndarray
    valid: np.ndarray
    self_hit: np.ndarray
    limit_m: float
    range_min: float
    boundary: int  # the scan source's boundary counter
    scan_id: int


class StateEntry(NamedTuple):
    lo: float
    hi: float
    pose: tuple
    continuous: bool
    included: bool
    lift_m: float
    settled: bool
    gens: tuple  # (odometry generation, scan boundary counter, IMU generation)


class ImuSample(NamedTuple):
    gen: object
    lo_s: float
    hi_s: float
    accel: tuple


def scan_points(scan: RealScan) -> np.ndarray:
    """The simulator's rule: valid, finite, not self-hit beams within ``[range_min, limit)`` in the laser frame."""
    r = np.asarray(scan.ranges, float)
    a = np.asarray(scan.angles, float)
    ok = np.asarray(scan.valid, bool) & ~np.asarray(scan.self_hit, bool) & np.isfinite(r)
    lim = np.broadcast_to(np.asarray(scan.limit_m, float), r.shape)  # per beam on the truck (review 1 P2-1)
    ok &= (r >= float(scan.range_min)) & (r < lim)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


class StateView:
    """The history as arrays, built once per selection (Codex B3-1 impl review 2 P2-2: one check per scan over the
    list cost 30-48 ms on a full ring)."""

    def __init__(self, entries):
        h = list(entries)
        self.entries = h
        self.lo = np.array([e.lo for e in h], float)
        self.hi = np.array([e.hi for e in h], float)
        self.ok = np.array([bool(e.continuous and e.included) for e in h], bool)
        self.settled = np.array([bool(e.settled) for e in h], bool)
        self.lift = np.array([e.lift_m for e in h], float)
        self.pose = np.array([e.pose for e in h], float).reshape(-1, 3)
        self.gens = [tuple(e.gens) for e in h]


def stand_through(entries, first_s, last_s, until_s, *, settled=True, lift_tol=LIFT_STILL_M, ref_pose=None,
                  boundary=None):
    """The span's generations if the window ``[first_s, last_s]`` stands on the history through ``until_s``, else
    None (also when the STATE after the window has not arrived). ``entries``: a list or a :class:`StateView`."""
    v = entries if isinstance(entries, StateView) else StateView(entries)
    n = len(v.lo)
    if n == 0:
        return None
    before = np.flatnonzero(v.hi <= first_s)
    after = np.flatnonzero(v.lo >= last_s)
    if before.size == 0 or after.size == 0:
        return None
    k, m = int(before[-1]), int(after[0])
    through = np.flatnonzero(v.hi <= until_s)
    end = max(m, int(through[-1]) if through.size else m)
    sl = slice(k, end + 1)
    if not v.ok[sl].all() or (settled and not v.settled[sl].all()):
        return None
    base_gens = v.gens[k]
    if any(g != base_gens for g in v.gens[k:end + 1]):
        return None
    if lift_tol is not None:
        lifts = v.lift[sl]
        if not np.isfinite(lifts).all() or np.abs(lifts - lifts[0]).max() > lift_tol:
            return None
    ref = np.asarray(ref_pose, float) if ref_pose is not None else v.pose[k]
    p = v.pose[sl]
    if np.hypot(p[:, 0] - ref[0], p[:, 1] - ref[1]).max() > STILL_M:
        return None
    if np.abs(np.remainder(p[:, 2] - ref[2] + math.pi, math.tau) - math.pi).max() > STILL_RAD:
        return None
    if boundary is not None and base_gens[1] != boundary:
        return None
    return base_gens


def pose_at(entries, t):
    """The odometry pose at ``t`` interpolated between the entries' interval midpoints (``place_scan``'s way)."""
    h = list(entries)
    mids = [(e.lo + e.hi) / 2.0 for e in h]
    if t <= mids[0]:
        return tuple(h[0].pose)
    for i in range(1, len(h)):
        if mids[i] >= t:
            a, b = h[i - 1].pose, h[i].pose
            f = (t - mids[i - 1]) / (mids[i] - mids[i - 1]) if mids[i] > mids[i - 1] else 1.0
            return (a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]),
                    a[2] + f * math.remainder(b[2] - a[2], math.tau))
    return tuple(h[-1].pose)


def mean_accel(imu, first_s, last_s, gen):
    """The mean accel of the samples of generation ``gen`` acquired wholly inside the window (review 1 P2-3: a sample
    whose interval reaches past the window may be from after the lift); None below ten."""
    vs = [s.accel for s in imu if s.gen == gen and first_s <= s.lo_s and s.hi_s <= last_s]
    if len(vs) < IMU_MIN:
        return None
    v = np.mean(np.asarray(vs, float), axis=0)
    return tuple(float(x) for x in v) if np.all(np.isfinite(v)) and np.linalg.norm(v) > 0 else None


def tilt_between(a, b) -> float:
    a, b = np.asarray(a, float), np.asarray(b, float)
    c = float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))
    return math.acos(max(-1.0, min(1.0, c)))


def _compose(a, b):
    x, y, t = a
    return (x + b[0] * math.cos(t) - b[1] * math.sin(t), y + b[0] * math.sin(t) + b[1] * math.cos(t), t + b[2])


def _inverse(a):
    x, y, t = a
    return (-x * math.cos(t) - y * math.sin(t), x * math.sin(t) - y * math.cos(t), -t)


# --- the worker side -------------------------------------------------------------------------------------------------

def _scan_arrays(prefix: str, scan: RealScan) -> dict:
    n = len(np.asarray(scan.ranges))
    return {f"{prefix}_angles": np.asarray(scan.angles, float), f"{prefix}_ranges": np.asarray(scan.ranges, float),
            f"{prefix}_valid": np.asarray(scan.valid, bool), f"{prefix}_self_hit": np.asarray(scan.self_hit, bool),
            # the real converter's limit is per beam (Codex B3-1 impl review 1 P2-1)
            f"{prefix}_limit": np.broadcast_to(np.asarray(scan.limit_m, float), (n,)).copy(),
            f"{prefix}_scalars": np.array([scan.first_s, scan.last_s, scan.range_min, scan.boundary, scan.scan_id],
                                          float)}


def scan_from_npz(d, prefix: str) -> RealScan:
    """A scan read out of an open npz (arrays copied: valid after the file is closed)."""
    s = d[f"{prefix}_scalars"]
    return RealScan(first_s=float(s[0]), last_s=float(s[1]), angles=np.array(d[f"{prefix}_angles"]),
                    ranges=np.array(d[f"{prefix}_ranges"]), valid=np.array(d[f"{prefix}_valid"]),
                    self_hit=np.array(d[f"{prefix}_self_hit"]), limit_m=np.array(d[f"{prefix}_limit"]),
                    range_min=float(s[2]), boundary=int(s[3]), scan_id=int(s[4]))


def _match(p0: RealScan, end: RealScan, kw: dict, tilt_known: bool) -> dict:
    from forklift_core.localization.insert_depth import observe_insertion

    out = observe_insertion(scan_points(p0), scan_points(end), **kw)
    if not tilt_known:  # the matcher's own verdict and reason kept apart (Codex B3-1 impl review 1 P2-3)
        out = {**out, "verdict_if_level": out.get("verdict"), "match_reason": out.get("reason"),
               "verdict": "unmeasured", "reason": "tilt_unknown"}
    return out


def save_npz(job: dict) -> dict:
    """The raw scans and inputs to ``job['npz']``: ``{"npz", "npz_sha256"}`` or ``{"npz_error"}``, never raising."""
    try:
        arrays = {"meta": np.array(json.dumps(job["meta"]))}
        for name in ("p0", "end", "during_lift"):
            if job.get(name) is not None:
                arrays.update(_scan_arrays(name, job[name]))
        for name in ("states", "imu"):
            if job.get(name):
                arrays[name] = np.asarray(job[name], float)
        path = Path(job["npz"])
        path.parent.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(path, **arrays)
        return {"npz": f"{path.parent.name}/{path.name}", "npz_sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    except Exception as exc:  # noqa: BLE001 -- a failed file never changes a verdict (review 1 P2-5)
        return {"npz_error": f"{type(exc).__name__}: {exc}"[:200]}


def run_job(job: dict) -> dict:
    """In the worker: the match alone (the raw data go to the saver thread at the same time -- review 2 P2-1: a
    stalled write must not hold the match into its wall time); the summary back."""
    started = time.monotonic()
    out = _match(job["p0"], job["end"], _kw(job["meta"]["kw"]), bool(job["meta"]["tilt_known"]))
    out["wall_s"] = time.monotonic() - started
    return out


def _kw(kw: dict) -> dict:
    return {k: (tuple(v) if isinstance(v, list) else v) for k, v in kw.items()}


def rerun(npz) -> dict:
    """``observe_insertion`` again from one npz: an insertion's (``P0`` and the end scan) or a during-lift one
    (``P0`` and the scan taken during the lift, with its own pose and tilt)."""
    with np.load(npz, allow_pickle=False) as d:
        meta = json.loads(str(d["meta"]))
        p0 = scan_from_npz(d, "p0")
        end = scan_from_npz(d, "during_lift" if meta.get("kind") == "during_lift" else "end")
    return _match(p0, end, _kw(meta["kw"]), bool(meta["tilt_known"]))


def warm() -> dict:
    """The worker's warm-up: the check's imports and one small match -- scipy's tree where it is installed, else the
    compiled search (the Jetson has no scipy, and asking for it by name here left the check off for every run)."""
    import sys

    started = time.monotonic()
    from forklift_core.localization.insert_depth import measure_insertion, search_name

    room = np.concatenate([np.stack([np.full(60, 3.0), np.linspace(-1.5, 1.5, 60)], 1),
                           np.stack([np.linspace(-1, 3, 80), np.full(80, 1.5)], 1),
                           np.stack([np.linspace(-1, 3, 80), np.full(80, -1.5)], 1),
                           np.stack([np.full(20, 1.0), np.linspace(-1.5, -0.9, 20)], 1)])
    measure_insertion(room, room - np.array([0.1, 0.0]), 0.1)
    tree = sys.modules.get("scipy.spatial")
    return {"search": search_name(), "scipy": None if tree is None else str(Path(tree.__file__).parent),
            "s": time.monotonic() - started}


def _timed(fn, job):
    """In the worker: the job's result with its own duration, fixed when the result is made (Codex B3-1 impl review
    3: a completion time read by the caller, even from a done callback, can fall after the bound)."""
    started = time.monotonic()
    out = fn(job)
    return out, time.monotonic() - started


def _spawn_executor():
    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor

    return ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"))


class MatchWorker:
    """One worker, warmed at start; ``state``: starting / ready / failed / off. ``submit`` one job at a time;
    ``poll(now)``: None, ``("done", summary)``, ``("error", reason)``, ``("wall_time",)`` or ``("worker",)``. A job
    back is judged on the duration the worker measured (reviews 1 P2-6, 3), whenever it is looked at; a job not back
    is wall time once the caller's clock passes the bound since its submission."""

    def __init__(self, *, executor_factory=None, clock=time.monotonic, wall_s: float = WALL_S):
        self._factory = executor_factory or _spawn_executor
        self._clock, self.wall_s = clock, float(wall_s)
        self._ex = None
        self._warm = None
        self._job = None
        self._fn = run_job
        self.state = "off"
        self.warm_info: dict = {}

    def start(self) -> None:
        try:
            self._ex = self._factory()
            with own_cores.elsewhere():  # the first job starts the process: off the control loop's cores
                self._warm = self._ex.submit(warm)
            self.state = "starting"
        except Exception as exc:  # noqa: BLE001 -- the check's failure, never the run's
            self.state, self.warm_info = "failed", {"error": type(exc).__name__}

    def note_warm(self) -> None:
        if self.state == "starting" and self._warm is not None and self._warm.done():
            try:
                self.warm_info, self.state = self._warm.result(), "ready"
            except Exception as exc:  # noqa: BLE001
                self.state, self.warm_info = "failed", {"error": type(exc).__name__}

    def await_warm(self, timeout_s: float) -> str:
        """The run's start (before any ARM) and tests only: wait for the warm-up."""
        if self._warm is not None:
            try:
                self._warm.result(timeout=timeout_s)
            except Exception:  # noqa: BLE001 -- noted below
                pass
        self.note_warm()
        return self.state

    @property
    def busy(self) -> bool:
        return self._job is not None

    def submit(self, job: dict) -> bool:
        self.note_warm()
        if self.state != "ready" or self._job is not None:
            return False
        try:
            fut = self._ex.submit(_timed, self._fn, job)
        except Exception:  # noqa: BLE001 -- a broken pool
            self.state = "failed"
            return False
        self._job = (fut, self._clock())
        return True

    def poll(self, now=None):
        self.note_warm()
        if self._job is None:
            return None
        fut, since = self._job
        if not fut.done():
            if self._clock() - since > self.wall_s:
                self._job, self.state = None, "failed"
                return ("wall_time",)
            return None
        self._job = None
        try:
            out, took = fut.result()
            if took > self.wall_s:
                self.state = "failed"
                return ("wall_time",)
            return ("done", out)
        except Exception as exc:  # noqa: BLE001
            from concurrent.futures.process import BrokenProcessPool

            if isinstance(exc, BrokenProcessPool):
                self.state = "failed"
                return ("worker",)
            return ("error", f"error: {type(exc).__name__}")

    def close(self, bound_s: float = 2.0):
        """Shut the worker down within ``bound_s``: the job still running (or None) back to the caller."""
        running = self._job
        self._job = None
        ex, self._ex = self._ex, None
        self.state = "off"
        if ex is None:
            return running
        procs = list((getattr(ex, "_processes", None) or {}).values())
        try:
            ex.shutdown(wait=False, cancel_futures=True)
        except Exception:  # noqa: BLE001
            pass
        deadline = time.monotonic() + bound_s
        for p in procs:
            try:
                p.terminate()
                p.join(max(0.0, deadline - time.monotonic()))
                if p.is_alive():
                    p.kill()
            except Exception:  # noqa: BLE001
                pass
        return running


class Saver:
    """The save-only files (a pair while another match runs, the during-lift scan, a P0 without an end scan) on a
    thread of their own (review 1 P2-5: never the match worker, so a file never blocks or turns off a verdict).
    ``poll()``: the finished ``(tag, result)`` pairs."""

    def __init__(self):
        from concurrent.futures import ThreadPoolExecutor

        self._ex = ThreadPoolExecutor(max_workers=1, thread_name_prefix="insert-depth-save")
        self._futs: list = []
        self._failed: list = []

    def submit(self, tag, job: dict) -> None:
        try:
            self._futs.append((tag, self._ex.submit(save_npz, job)))
        except Exception as exc:  # noqa: BLE001 -- review 2 P2-4: a refused save is a field, never the verdict
            self._failed.append((tag, {"npz_error": f"not submitted: {type(exc).__name__}"}))

    def poll(self) -> list:
        done, self._failed = self._failed, []
        done += [(tag, f.result()) for tag, f in self._futs if f.done()]
        self._futs = [(tag, f) for tag, f in self._futs if not f.done()]
        return done

    def close(self, bound_s: float = 2.0) -> list:
        deadline = time.monotonic() + bound_s
        for _tag, f in self._futs:
            try:
                f.result(timeout=max(0.0, deadline - time.monotonic()))
            except Exception:  # noqa: BLE001 -- recorded as not finished below
                pass
        out = self.poll()
        out += [(tag, {"npz_error": "not finished at close"}) for tag, _f in self._futs]
        self._futs = []
        self._ex.shutdown(wait=False, cancel_futures=True)
        return out


# --- the observer ----------------------------------------------------------------------------------------------------

@dataclass
class _Insertion:
    serial: int
    mission_id: object
    mission_gen: object
    t_start: float
    odom_start: tuple
    rear_start: tuple
    goal: tuple
    off: str | None = None  # observe off from its start (the worker not ready then, or off for the run)
    p0: object = None  # (scan, pose, accel, gens) once decided, False when decided absent
    t_end: float | None = None
    lifted: bool | None = None
    arrival_odom: tuple | None = None
    end_reason: str | None = None
    candidate: bool = False
    end: object = None
    diag: object = None
    done: bool = False


class InsertDepthObserver:
    def __init__(self, *, mount, run_id: str, out_dir, worker, saver=None, clock=time.monotonic,
                 collect_s: float = COLLECT_S, diag_s: float = DIAG_S, settings: dict | None = None,
                 revision: str | None = None):
        self.mount = tuple(float(v) for v in mount)
        self.run_id, self.out_dir = str(run_id), Path(out_dir)
        self.worker = worker
        self.saver = saver if saver is not None else Saver()
        self.collect_s, self.diag_s = float(collect_s), float(diag_s)
        self.settings, self.revision = dict(settings or {}), revision
        self.scans: deque = deque(maxlen=SCAN_KEEP)
        self.states: deque = deque(maxlen=STATE_KEEP)
        self.imu: deque = deque(maxlen=IMU_KEEP)
        self.open: list[_Insertion] = []
        self.serial = 0
        self.off: str | None = None
        self._running: _Insertion | None = None
        self._out: list = []

    # inputs
    def offer_scan(self, scan: RealScan) -> None:
        self.scans.append(scan)

    def offer_state(self, entry: StateEntry) -> None:
        self.states.append(entry)

    def offer_imu(self, sample: ImuSample) -> None:
        self.imu.append(sample)

    def insert_started(self, t, *, odom, rear, goal, mission_id, mission_gen) -> None:
        self.serial += 1
        ins = _Insertion(self.serial, mission_id, mission_gen, float(t), tuple(odom), tuple(rear),
                         tuple(float(v) for v in goal))
        # the worker's readiness fixed at the insertion's start, warned for the mission it belongs to (review 1 P2-6)
        getattr(self.worker, "note_warm", lambda: None)()
        if self.off is None and self.worker.state != "ready":
            self.off = "worker_not_ready"
            self._out.append({"kind": "warning", "key": "insert_depth_worker_not_ready", "serial": ins.serial,
                              "mission_id": mission_id, "mission_gen": mission_gen})
        ins.off = self.off
        self.open.append(ins)

    def insert_ended(self, t, *, lifted: bool, odom, reason: str, candidate: bool) -> None:
        for ins in self.open:
            if ins.t_end is None:
                ins.t_end, ins.lifted, ins.arrival_odom = float(t), bool(lifted), tuple(odom)
                ins.end_reason, ins.candidate = str(reason), bool(candidate)
                return

    # rows
    def _row(self, ins: _Insertion, **fields) -> dict:
        return {"kind": "row", "t": "insert_depth_real", "run": self.run_id, "serial": ins.serial,
                "mission_id": ins.mission_id, "mission_gen": ins.mission_gen, "t_start": ins.t_start,
                "t_end": ins.t_end, "end_reason": ins.end_reason, "candidate": ins.candidate, **fields}

    def _final(self, ins: _Insertion, current, **fields) -> None:
        if ins.done:
            return
        ins.done = True
        scans = {}
        for name, sel in (("p0", ins.p0), ("end", ins.end)):
            if sel:
                scans.update({f"{name}_scan_id": sel[0].scan_id, f"{name}_first_s": sel[0].first_s,
                              f"{name}_last_s": sel[0].last_s})
        row = self._row(ins, final=True, during_lift_kept=bool(ins.diag), **scans, **fields)
        self._out.append(row)
        if current == (ins.mission_id, ins.mission_gen):
            v = row.get("verdict")
            if v == "would_redrive":
                self._out.append({"kind": "warning", "key": "insert_depth_would_redrive", "serial": ins.serial})
            elif v == "unmeasured" and row.get("reason") != "observe_off":
                self._out.append({"kind": "warning", "key": "insert_depth_unmeasured", "serial": ins.serial})

    # selection
    def _chosen(self, s, gens):
        return (s, pose_at(self.states, (s.first_s + s.last_s) / 2.0),
                mean_accel(self.imu, s.first_s, s.last_s, gens[2]), gens)

    def _newest_standing(self, until_s, *, after_s=None):
        """The qualifying scan with the latest ``last_s`` (acquisition time, never the arrival order: review 1 P2-4),
        tried newest first and stopped at the first that qualifies (review 2 P2-2)."""
        view = StateView(self.states)
        if not len(view.lo):
            return None
        cands = [s for s in self.scans if s.last_s <= until_s and (after_s is None or s.first_s >= after_s)
                 and s.first_s >= view.hi[0]]
        for s in sorted(cands, key=lambda c: c.last_s, reverse=True):
            gens = stand_through(view, s.first_s, s.last_s, until_s, boundary=s.boundary)
            if gens is not None:
                return self._chosen(s, gens)
        return None

    def _diag(self, ins: _Insertion):
        """The qualifying during-lift scan with the earliest ``first_s``."""
        cands = sorted((s for s in self.scans if s.first_s >= ins.t_end), key=lambda c: c.first_s)
        if not cands:
            return None
        view = StateView(self.states)
        for s in cands:
            gens = stand_through(view, s.first_s, s.last_s, s.last_s, settled=False, lift_tol=None,
                                 ref_pose=ins.arrival_odom, boundary=s.boundary)
            if gens is not None:
                return self._chosen(s, gens)
        return None

    def _path(self, ins: _Insertion, suffix: str = "") -> Path:
        return self.out_dir / "insert_depth" / f"{self.run_id}_{ins.serial}{suffix}.npz"

    def _states_used(self, first_s, last_s):
        return [(e.lo, e.hi, *e.pose, e.lift_m, e.settled, *e.gens) for e in self.states
                if e.hi >= first_s - 0.1 and e.lo <= last_s + 0.1 and all(isinstance(g, (int, float)) for g in e.gens)]

    def _imu_used(self, first_s, last_s):
        return [(s.lo_s, s.hi_s, *s.accel) for s in self.imu if first_s - 0.1 <= s.lo_s <= last_s + 0.1]

    def _kw(self, ins: _Insertion, end) -> tuple[dict, bool, float]:
        """``observe_insertion``'s arguments for ``P0`` against ``end`` ((scan, pose, accel, gens)); an IMU generation
        change between the two makes the tilt unknown (review 1 P2-2)."""
        p0s, p0pose, p0acc, p0gens = ins.p0
        _s, endpose, endacc, endgens = end
        tilt_known = p0acc is not None and endacc is not None and p0gens[2] == endgens[2]
        angle = tilt_between(p0acc, endacc) if tilt_known else 0.0
        back = _compose(_inverse(ins.odom_start), p0pose)
        arrival = ins.arrival_odom if end is ins.end else endpose
        kw = {"p0_odom": list(p0pose), "end_odom": list(endpose), "arrival_odom": list(arrival),
              "p0_map_rear": list(_compose(ins.rear_start, back)), "goal": list(ins.goal), "mount": list(self.mount),
              "p0_tilt": [0.0, 0.0], "end_tilt": [0.0, float(angle)], "candidate": bool(ins.candidate)}
        return kw, tilt_known, angle

    def _meta(self, ins: _Insertion, kind: str, **extra) -> dict:
        return {"kind": kind, "run": self.run_id, "serial": ins.serial, "mission_id": str(ins.mission_id),
                "mission_gen": str(ins.mission_gen), "t_start": ins.t_start, "t_end": ins.t_end,
                "end_reason": ins.end_reason, "settings": self.settings, "revision": self.revision, **extra}

    def _job(self, ins: _Insertion) -> dict:
        p0s, ends = ins.p0[0], ins.end[0]
        kw, tilt_known, angle = self._kw(ins, ins.end)
        return {"npz": str(self._path(ins)), "p0": p0s, "end": ends,
                "states": self._states_used(p0s.first_s, ends.last_s), "imu": self._imu_used(p0s.first_s, ends.last_s),
                "meta": self._meta(ins, "verdict", kw=kw, tilt_known=tilt_known, tilt_rad=angle)}

    def _save_p0_only(self, ins: _Insertion) -> None:
        p0s = ins.p0[0]
        self._save(ins.serial, {"npz": str(self._path(ins)), "p0": p0s,
                                       "states": self._states_used(p0s.first_s, p0s.last_s),
                                       "meta": self._meta(ins, "p0_only", p0_pose=list(ins.p0[1]))})

    def _save_diag(self, ins: _Insertion) -> None:
        """The during-lift file on its own: ``P0`` (if any), the scan, its pose, lift range and tilt (review 1 P3)."""
        s, pose = ins.diag[0], ins.diag[1]
        lifts = [e.lift_m for e in self.states if e.hi >= s.first_s and e.lo <= s.last_s]
        extra = {"pose": list(pose), "lift_range": [min(lifts), max(lifts)] if lifts else None}
        job = {"npz": str(self._path(ins, "_lift")), "during_lift": s,
               "states": self._states_used(s.first_s, s.last_s), "imu": self._imu_used(s.first_s, s.last_s)}
        if ins.p0:
            kw, tilt_known, angle = self._kw(ins, ins.diag)
            extra.update(kw=kw, tilt_known=tilt_known, tilt_rad=angle)
            job["p0"] = ins.p0[0]
        job["meta"] = self._meta(ins, "during_lift", **extra)
        self._save(ins.serial, job)

    def _step(self, ins: _Insertion, t, current) -> None:
        if ins.done:
            return
        if ins.p0 is None and t >= ins.t_start + self.collect_s:
            ins.p0 = self._newest_standing(ins.t_start) or False
        if ins.t_end is None:
            return
        if not ins.lifted:
            self._final(ins, current, verdict="unmeasured", reason=ins.end_reason)
            return
        if ins.diag is None and ins.p0 is not None and t >= ins.t_end:
            d = self._diag(ins)
            if d is not None and t >= d[0].last_s + self.collect_s / 2:  # an earlier scan may still arrive
                ins.diag = d
                self._save_diag(ins)
            elif t >= ins.t_end + self.diag_s:
                ins.diag = False
        if ins.p0 is None or ins.end is not None or t < ins.t_end + self.collect_s:
            return
        ins.end = self._newest_standing(ins.t_end, after_s=ins.t_start) or False  # fixed at the deadline
        if ins.off is not None:
            self._final(ins, current, verdict="unmeasured", reason="observe_off")
            return
        if ins.p0 is False or ins.end is False:
            self._final(ins, current, verdict="unmeasured",
                        reason="no_p0" if ins.p0 is False else "no_end_scan_before_lift")
            if ins.p0:
                self._save_p0_only(ins)
            return
        job = self._job(ins)
        npz = {"npz": f"insert_depth/{Path(job['npz']).name}"}
        if ins.p0[3][:2] != ins.end[3][:2]:  # odometry or scan source restarted between the two (review 1 P2-2)
            self._final(ins, current, verdict="unmeasured", reason="generation_change", **npz)
        elif self.off is not None:
            self._final(ins, current, verdict="unmeasured", reason="observe_off", **npz)
        elif self.worker.busy:  # another insertion's match
            self._final(ins, current, verdict="unmeasured", reason="busy", **npz)
        elif self.worker.submit(job):
            self._running = ins
            self._running_npz = npz
        else:  # a pool found dead at submission turns observe off for the run (review 2 P2-5)
            self.off = "worker"
            self._final(ins, current, verdict="unmeasured", reason="worker", **npz)
        self._save(ins.serial, job)  # the raw pair on the saver thread, whatever the verdict path

    def _take_result(self, res, current) -> None:
        ins, self._running = self._running, None
        npz = getattr(self, "_running_npz", {})
        if res[0] == "done":
            if ins is not None:
                self._final(ins, current, **npz, **res[1])
            return
        reason = res[1] if res[0] == "error" else res[0]
        if res[0] in ("wall_time", "worker"):
            self.off = res[0]
        if ins is not None:
            self._final(ins, current, verdict="unmeasured", reason=reason, **npz)

    def _save(self, tag, job) -> None:
        try:
            self.saver.submit(tag, job)
        except Exception as exc:  # noqa: BLE001 -- review 2 P2-4
            self._out.append({"kind": "file", "t": "insert_depth_real_file", "run": self.run_id, "serial": tag,
                              "npz_error": f"not submitted: {type(exc).__name__}"})

    def _files(self, done) -> None:
        for serial, res in done:
            self._out.append({"kind": "file", "t": "insert_depth_real_file", "run": self.run_id, "serial": serial,
                              **res})

    def poll(self, t, *, mission_id, mission_gen) -> list:
        current = (mission_id, mission_gen)
        if self.worker.busy:
            res = self.worker.poll(t)
            if res is not None:
                self._take_result(res, current)
        for ins in list(self.open):
            self._step(ins, float(t), current)
        self._files(self.saver.poll())
        self.open = [i for i in self.open if not i.done or i is self._running]
        out, self._out = self._out, []
        return out

    def close(self, t) -> list:
        if self.worker.busy:  # a result already back is taken, not overwritten (review 1 P2-6)
            res = self.worker.poll(t)
            if res is not None:
                self._take_result(res, None)
        self.worker.close(2.0)
        if self._running is not None:
            self._final(self._running, None, verdict="unmeasured", reason="pending_at_close",
                        **getattr(self, "_running_npz", {}))
            self._running = None
        for ins in self.open:
            self._final(ins, None, verdict="unmeasured", reason="run_end")
        self.open = []
        self._files(self.saver.close(2.0))
        out, self._out = self._out, []
        return out


__all__ = ["COLLECT_S", "DIAG_S", "ImuSample", "InsertDepthObserver", "LIFT_STILL_M", "MatchWorker", "RealScan",
           "Saver", "StateEntry", "WALL_S", "mean_accel", "pose_at", "rerun", "run_job", "save_npz", "scan_from_npz",
           "scan_points", "stand_through", "tilt_between", "warm"]
