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
    ok &= (r >= float(scan.range_min)) & (r < float(scan.limit_m))
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)


def _yaw_diff(a, b):
    return abs(math.remainder(float(a) - float(b), math.tau))


def stand_through(entries, first_s, last_s, until_s, *, settled=True, lift_tol=LIFT_STILL_M, ref_pose=None,
                  boundary=None):
    """The span's generations if the window ``[first_s, last_s]`` stands on the history through ``until_s``, else
    None (also when the STATE after the window has not arrived)."""
    h = list(entries)
    before = [k for k, e in enumerate(h) if e.hi <= first_s]
    after = [k for k, e in enumerate(h) if e.lo >= last_s]
    if not before or not after:
        return None
    k, m = before[-1], after[0]
    through = [j for j, e in enumerate(h) if e.hi <= until_s]
    end = max(m, through[-1] if through else m)
    span = h[k:end + 1]
    base = span[0]
    ref = tuple(ref_pose) if ref_pose is not None else base.pose
    for e in span:
        if not (e.continuous and e.included) or (settled and not e.settled) or e.gens != base.gens:
            return None
        if lift_tol is not None and not (math.isfinite(e.lift_m) and math.isfinite(base.lift_m)
                                         and abs(e.lift_m - base.lift_m) <= lift_tol):
            return None
        if math.hypot(e.pose[0] - ref[0], e.pose[1] - ref[1]) > STILL_M or _yaw_diff(e.pose[2], ref[2]) > STILL_RAD:
            return None
    if boundary is not None and base.gens[1] != boundary:
        return None
    return base.gens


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
    """The mean accel of the samples of generation ``gen`` whose interval middle is in the window; None below ten."""
    vs = [s.accel for s in imu if s.gen == gen and first_s <= (s.lo_s + s.hi_s) / 2.0 <= last_s]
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
    return {f"{prefix}_angles": np.asarray(scan.angles, float), f"{prefix}_ranges": np.asarray(scan.ranges, float),
            f"{prefix}_valid": np.asarray(scan.valid, bool), f"{prefix}_self_hit": np.asarray(scan.self_hit, bool),
            f"{prefix}_scalars": np.array([scan.first_s, scan.last_s, scan.limit_m, scan.range_min, scan.boundary,
                                           scan.scan_id], float)}


def scan_from_npz(d, prefix: str) -> RealScan:
    """A scan read out of an open npz (arrays copied: valid after the file is closed)."""
    s = d[f"{prefix}_scalars"]
    return RealScan(first_s=float(s[0]), last_s=float(s[1]), angles=np.array(d[f"{prefix}_angles"]),
                    ranges=np.array(d[f"{prefix}_ranges"]), valid=np.array(d[f"{prefix}_valid"]),
                    self_hit=np.array(d[f"{prefix}_self_hit"]),
                    limit_m=float(s[2]), range_min=float(s[3]), boundary=int(s[4]), scan_id=int(s[5]))


def _match(p0: RealScan, end: RealScan, kw: dict, tilt_known: bool) -> dict:
    from forklift_core.localization.insert_depth import observe_insertion

    out = observe_insertion(scan_points(p0), scan_points(end), **kw)
    if not tilt_known and out.get("verdict") != "unmeasured":
        out = {**out, "verdict_if_level": out["verdict"], "verdict": "unmeasured", "reason": "tilt_unknown"}
    return out


def run_job(job: dict) -> dict:
    """In the worker: the raw data to ``job['npz']`` first (any size, off the tick), then the match if asked; the
    summary back with the file's hash."""
    started = time.monotonic()
    arrays = {"meta": np.array(json.dumps(job["meta"]))}
    for name in ("p0", "end", "during_lift"):
        if job.get(name) is not None:
            arrays.update(_scan_arrays(name, job[name]))
    for name in ("states", "imu"):
        if job.get(name) is not None:
            arrays[name] = np.asarray(job[name], float)
    path = Path(job["npz"])
    path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(path, **arrays)
    out = {"npz": f"{path.parent.name}/{path.name}", "npz_sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    if job.get("match"):
        out.update(_match(job["p0"], job["end"], _kw(job["meta"]["kw"]), bool(job["meta"]["tilt_known"])))
    out["wall_s"] = time.monotonic() - started
    return out


def _kw(kw: dict) -> dict:
    return {k: (tuple(v) if isinstance(v, list) else v) for k, v in kw.items()}


def rerun(npz, *, during_lift=None) -> dict:
    """``observe_insertion`` again from an insertion's npz; ``during_lift``: a during-lift npz whose scan stands in for
    the end scan (its pose as end and arrival)."""
    with np.load(npz, allow_pickle=False) as d:
        meta = json.loads(str(d["meta"]))
        kw = _kw(meta["kw"])
        p0 = scan_from_npz(d, "p0")
        end = scan_from_npz(d, "end") if "end_scalars" in d.files else None
    if during_lift is not None:
        with np.load(during_lift, allow_pickle=False) as dl:
            dmeta = json.loads(str(dl["meta"]))
            end = scan_from_npz(dl, "during_lift")
        kw.update(end_odom=tuple(dmeta["pose"]), arrival_odom=tuple(dmeta["pose"]))
    return _match(p0, end, kw, bool(meta["tilt_known"]))


def warm() -> dict:
    """The worker's warm-up: the check's and scipy's imports and one small match."""
    started = time.monotonic()
    import scipy.spatial  # noqa: F401 -- the k-d tree the matcher uses

    from forklift_core.localization.insert_depth import measure_insertion

    room = np.concatenate([np.stack([np.full(60, 3.0), np.linspace(-1.5, 1.5, 60)], 1),
                           np.stack([np.linspace(-1, 3, 80), np.full(80, 1.5)], 1),
                           np.stack([np.linspace(-1, 3, 80), np.full(80, -1.5)], 1),
                           np.stack([np.full(20, 1.0), np.linspace(-1.5, -0.9, 20)], 1)])
    moved = room - np.array([0.1, 0.0])
    measure_insertion(room, moved, 0.1)
    import sys

    return {"scipy": str(Path(sys.modules["scipy.spatial"].__file__).parent), "s": time.monotonic() - started}


def _spawn_executor():
    import multiprocessing as mp
    from concurrent.futures import ProcessPoolExecutor

    return ProcessPoolExecutor(max_workers=1, mp_context=mp.get_context("spawn"))


class MatchWorker:
    """One worker, warmed at start; ``state``: starting / ready / failed. ``submit`` one job at a time; ``poll(now)``:
    None, ``("done", summary)``, ``("error", reason)``, ``("wall_time",)`` or ``("worker",)``."""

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
            self._warm = self._ex.submit(warm)
            self.state = "starting"
        except Exception as exc:  # noqa: BLE001 -- the check's failure, never the run's
            self.state, self.warm_info = "failed", {"error": type(exc).__name__}

    def _note_warm(self) -> None:
        if self.state == "starting" and self._warm is not None and self._warm.done():
            try:
                self.warm_info, self.state = self._warm.result(), "ready"
            except Exception as exc:  # noqa: BLE001
                self.state, self.warm_info = "failed", {"error": type(exc).__name__}

    def _await_warm(self, timeout_s: float) -> str:
        """Tests and the run's start (before any ARM) only: wait for the warm-up."""
        if self._warm is not None:
            try:
                self._warm.result(timeout=timeout_s)
            except Exception:  # noqa: BLE001 -- noted below
                pass
        self._note_warm()
        return self.state

    @property
    def busy(self) -> bool:
        return self._job is not None

    def submit(self, job: dict) -> bool:
        self._note_warm()
        if self.state != "ready" or self._job is not None:
            return False
        try:
            self._job = (self._ex.submit(self._fn, job), self._clock())
        except Exception:  # noqa: BLE001 -- a broken pool
            self.state = "failed"
            return False
        return True

    def poll(self, now=None):
        self._note_warm()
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
            return ("done", fut.result())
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
        procs = list(getattr(ex, "_processes", {}).values()) if hasattr(ex, "_processes") else []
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
    p0: object = None  # (scan, pose, accel) once decided, False when decided absent
    t_end: float | None = None
    lifted: bool | None = None
    arrival_odom: tuple | None = None
    end_reason: str | None = None
    candidate: bool = False
    end: object = None
    diag: object = None
    done: bool = False


class InsertDepthObserver:
    def __init__(self, *, mount, run_id: str, out_dir, worker, clock=time.monotonic, collect_s: float = COLLECT_S,
                 diag_s: float = DIAG_S, settings: dict | None = None, revision: str | None = None):
        self.mount = tuple(float(v) for v in mount)
        self.run_id, self.out_dir = str(run_id), Path(out_dir)
        self.worker = worker
        self.collect_s, self.diag_s = float(collect_s), float(diag_s)
        self.settings, self.revision = dict(settings or {}), revision
        self.scans: deque = deque(maxlen=SCAN_KEEP)
        self.states: deque = deque(maxlen=STATE_KEEP)
        self.imu: deque = deque(maxlen=IMU_KEEP)
        self.open: list[_Insertion] = []
        self.serial = 0
        self.off: str | None = None
        self._running: _Insertion | None = None
        self._queue: list = []  # save-only jobs waiting for the worker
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
        self.open.append(_Insertion(self.serial, mission_id, mission_gen, float(t), tuple(odom), tuple(rear),
                                    tuple(float(v) for v in goal)))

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
        row = self._row(ins, final=True, during_lift_kept=bool(ins.diag), **fields)
        self._out.append(row)
        if current == (ins.mission_id, ins.mission_gen):
            v = row.get("verdict")
            if v == "would_redrive":
                self._out.append({"kind": "warning", "key": "insert_depth_would_redrive", "serial": ins.serial})
            elif v == "unmeasured" and row.get("reason") != "observe_off":
                self._out.append({"kind": "warning", "key": "insert_depth_unmeasured", "serial": ins.serial})

    def _warn(self, key: str) -> None:
        self._out.append({"kind": "warning", "key": key})

    # selection
    def _newest_standing(self, until_s, *, after_s=None):
        for s in reversed(self.scans):
            if s.last_s > until_s or (after_s is not None and s.first_s < after_s):
                continue
            gens = stand_through(self.states, s.first_s, s.last_s, until_s, boundary=s.boundary)
            if gens is not None:
                mid = (s.first_s + s.last_s) / 2.0
                return s, pose_at(self.states, mid), mean_accel(self.imu, s.first_s, s.last_s, gens[2]), gens
        return None

    def _diag(self, ins: _Insertion):
        for s in self.scans:
            if s.first_s < ins.t_end:
                continue
            if stand_through(self.states, s.first_s, s.last_s, s.last_s, settled=False, lift_tol=None,
                             ref_pose=ins.arrival_odom, boundary=s.boundary) is not None:
                return s
        return None

    def _path(self, ins: _Insertion, suffix: str = "") -> Path:
        return self.out_dir / "insert_depth" / f"{self.run_id}_{ins.serial}{suffix}.npz"

    def _states_used(self, first_s, last_s):
        return [(e.lo, e.hi, *e.pose, e.lift_m, e.settled, *e.gens) for e in self.states
                if e.hi >= first_s - 0.1 and e.lo <= last_s + 0.1 and all(isinstance(g, (int, float)) for g in e.gens)]

    def _job(self, ins: _Insertion, *, match: bool) -> dict:
        p0s, p0pose, p0acc, _ = ins.p0
        ends, endpose, endacc, _ = ins.end
        tilt_known = p0acc is not None and endacc is not None
        angle = tilt_between(p0acc, endacc) if tilt_known else 0.0
        back = _compose(_inverse(ins.odom_start), p0pose)
        kw = {"p0_odom": list(p0pose), "end_odom": list(endpose), "arrival_odom": list(ins.arrival_odom),
              "p0_map_rear": list(_compose(ins.rear_start, back)), "goal": list(ins.goal), "mount": list(self.mount),
              "p0_tilt": [0.0, 0.0], "end_tilt": [0.0, float(angle)], "candidate": bool(ins.candidate)}
        meta = {"run": self.run_id, "serial": ins.serial, "mission_id": str(ins.mission_id),
                "mission_gen": str(ins.mission_gen), "t_start": ins.t_start, "t_end": ins.t_end,
                "end_reason": ins.end_reason, "kw": kw, "tilt_known": tilt_known, "tilt_rad": angle,
                "settings": self.settings, "revision": self.revision}
        return {"kind": "verdict", "match": match, "npz": str(self._path(ins)), "p0": p0s, "end": ends,
                "states": self._states_used(p0s.first_s, ends.last_s) or None, "meta": meta,
                "imu": [(s.lo_s, s.hi_s, *s.accel) for s in self.imu
                        if p0s.first_s - 0.1 <= s.lo_s <= ends.last_s + 0.1] or None}

    def _save_diag(self, ins: _Insertion) -> None:
        s = ins.diag
        lifts = [e.lift_m for e in self.states if e.hi >= s.first_s and e.lo <= s.last_s]
        meta = {"run": self.run_id, "serial": ins.serial, "pose": list(pose_at(self.states, (s.first_s + s.last_s) / 2)),
                "lift_range": [min(lifts), max(lifts)] if lifts else None}
        self._queue.append({"kind": "during_lift", "match": False, "npz": str(self._path(ins, "_lift")),
                            "during_lift": s, "meta": meta})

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
        if ins.diag is None and t >= ins.t_end:
            d = self._diag(ins)
            if d is not None:
                ins.diag = d
                self._save_diag(ins)
            elif t >= ins.t_end + self.diag_s:
                ins.diag = False
        if ins.p0 is None or ins.end is not None or t < ins.t_end + self.collect_s:
            return
        ins.end = self._newest_standing(ins.t_end, after_s=ins.t_start) or False
        if self.off is not None:
            self._final(ins, current, verdict="unmeasured", reason="observe_off")
            return
        getattr(self.worker, "_note_warm", lambda: None)()  # the warm-up's end, never a running job's result
        if self.worker.state != "ready":
            self.off = "worker_not_ready"
            self._warn("insert_depth_worker_not_ready")
            self._final(ins, current, verdict="unmeasured", reason="observe_off")
            return
        if ins.p0 is False or ins.end is False:
            self._final(ins, current, verdict="unmeasured",
                        reason="no_p0" if ins.p0 is False else "no_end_scan_before_lift")
            return
        if self.worker.busy and self._running is None:
            ins.end = None  # a save-only job (milliseconds) runs: decided again on the next tick
            return
        if self.worker.busy:  # another insertion's match
            self._queue.append(self._job(ins, match=False))
            self._final(ins, current, verdict="unmeasured", reason="busy")
            return
        if self.worker.submit(self._job(ins, match=True)):
            self._running = ins
        else:
            self._final(ins, current, verdict="unmeasured", reason="worker")

    def _take_result(self, res, current) -> None:
        ins, self._running = self._running, None
        if res[0] == "done":
            if ins is not None:
                self._final(ins, current, **res[1])
            return
        reason = res[1] if res[0] == "error" else res[0]
        if res[0] in ("wall_time", "worker"):
            self.off = res[0]
        if ins is not None:
            self._final(ins, current, verdict="unmeasured", reason=reason)

    def poll(self, t, *, mission_id, mission_gen) -> list:
        current = (mission_id, mission_gen)
        if self.worker.busy:
            res = self.worker.poll(t)
            if res is not None:
                self._take_result(res, current)
        for ins in list(self.open):
            self._step(ins, float(t), current)
        waiting = any(not i.done and i is not self._running for i in self.open)  # a verdict first, saves after
        if not self.worker.busy and self._queue and not waiting and self.off is None and self.worker.state == "ready":
            self.worker.submit(self._queue.pop(0))
        self.open = [i for i in self.open if not i.done or i is self._running]
        out, self._out = self._out, []
        return out

    def close(self, t) -> list:
        running = self.worker.close(2.0)
        if self._running is not None:
            self._final(self._running, None, verdict="unmeasured", reason="pending_at_close")
            self._running = None
        del running
        for ins in self.open:
            self._final(ins, None, verdict="unmeasured", reason="run_end")
        self.open = []
        out, self._out = self._out, []
        return out


__all__ = ["COLLECT_S", "DIAG_S", "ImuSample", "InsertDepthObserver", "LIFT_STILL_M", "MatchWorker", "RealScan",
           "StateEntry", "WALL_S", "mean_accel", "pose_at", "rerun", "run_job", "scan_from_npz", "scan_points",
           "stand_through", "tilt_between", "warm"]
