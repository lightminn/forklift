# src/forklift_core/live/real_recognition_feed.py
"""The recognition feed on the operating real run (docs/plans/2026-12-05-recognition-feed.md).

The D435i owner's ``FrameRing`` (5b-1) adapted to the 10b-1 still-observation path (``real_recognition.Setup``):

* ``RingAdapter``: the 10b-1 ring protocol -- ``window(t0, t1, n)`` with the tick's clock and the window's times,
  ``token_valid`` (the ring's ``still_valid``), ``commit_if_valid`` -- taking the ring's provisional frames (no approved
  delay bound; plan 7) and, for a camera riding the lift, stamping the tick's lift height on every frame. Inside a
  ``commit_if_valid`` a ``token_valid`` answers True without taking the ring's lock again: the outer call has just
  checked the same token under that lock (Codex feed round 1 P1-3 -- the registration path asks again inside).
* ``scene_from_frame`` / ``make_read``: ring frames -> perception scenes through ``depth.yaml``'s measured mount
  (base_link <- optical at the lift's lower stop, used as it is; z moved to the floor by the URDF's base height).
* ``PlacementRanges``: the B range from the S10-A approved placement, the observe pose as a guide, an int revision
  over every input of both.
* ``build_setup``: the ``Setup`` the loop takes, with the thread worker closed by the run's closers.

Warnings (quality shortfalls; the observation goes on, the user's 2026-12-05 rule) are kept in ``Feed.warnings()``:
``ring_bound_provisional`` (the bound used and the largest spread past it), ``lift_unknown``, ``lift_reference``,
``distortion_px`` / ``distortion_model``.
"""

from __future__ import annotations

import collections
import contextlib
import dataclasses

import hashlib
import json
import math
import threading
import time
from dataclasses import dataclass

import numpy as np

from forklift_core.live.pick_guide import OBLIQUE_DEG, PICK_OBSERVE_M, observe_guide, observe_stand
from forklift_core.perception import bundled_decision as bd
from forklift_core.perception.fork_height import OFF_FILE


class FeedRefused(Exception):
    """Recognition stays off for the run (the run itself goes on); ``reason`` goes to the run log."""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


# --- the mount -----------------------------------------------------------------------------------------------------
@dataclass(frozen=True)
class Mount:
    """``transform``: 4x4 base_link <- optical at the lift's lower stop (``depth.yaml mount.base_from_optical``);
    ``record``: the camera-mount record's sha12 (what the ring stamps and ``mount_now`` returns); ``base_z_m``: the
    URDF base_link's height over the floor; ``lift_ref_m``: the STATE lift reading the mount was measured at (None:
    not known -- taken as 0 with a warning); ``lift_ref``: where it was measured (``lower_stop`` or None)."""
    transform: np.ndarray
    record: str
    rides_lift: bool
    base_z_m: float
    serial: str | None = None
    lift_ref_m: float | None = None
    nominal: bool = False  # 10b-2 / plan 7a: the model's nominal mount (warning mount_unmeasured)
    lift_ref: str | None = None


LIFT_REFS = ("lower_stop",)


def lower_stop_reading_m(lift) -> float | None:
    """The STATE lift reading at the lift's lower stop: the homed origin is the settle after the homing backoff above
    the floor stop (plan 2026-12-03-lift-multiturn-homing 2.3, ``origin`` = the settled count), so the stop reads the
    backoff below 0. None while ``turns_per_m`` is not measured (its provisional figure would put it decimetres off)."""
    from forklift_core.plant.bench_home import HomeSettings

    if lift is None or not lift.measured("turns_per_m"):
        return None
    return -float(HomeSettings().backoff_counts) / float(lift.counts_per_m)


def nominal_base_from_optical(xyz, tilt_down_rad: float) -> np.ndarray:
    """base_link <- optical (x right, y down, z forward) of a camera at ``xyz`` looking along base x, pitched down
    by ``tilt_down_rad`` (the scene rig's convention)."""
    c, s = math.cos(float(tilt_down_rad)), math.sin(float(tilt_down_rad))
    m = np.eye(4)
    m[:3, 0] = (0.0, -1.0, 0.0)
    m[:3, 1] = (-s, 0.0, -c)
    m[:3, 2] = (c, 0.0, -s)
    m[:3, 3] = [float(v) for v in xyz]
    return m


def _taped(mount: dict) -> tuple[np.ndarray, str] | None:
    """(4x4 in base_link, its date) of ``mount.taped``: what sets a reading through the nominal mount onto the tape."""
    row = mount.get("taped")
    if row is None:
        return None
    x, y, yaw = (float(v) for v in row["move"])
    if not all(math.isfinite(v) for v in (x, y, yaw)):
        raise FeedRefused("mount_not_finite")
    m = np.eye(4)
    m[:2, :2] = ((math.cos(yaw), -math.sin(yaw)), (math.sin(yaw), math.cos(yaw)))
    m[:2, 3] = x, y
    return m, str(row["date"])


def _nominal_mount(mount: dict, base_z_m: float, taped: bool = False) -> Mount | None:
    nom = mount.get("nominal")
    if not isinstance(nom, dict) or nom.get("xyz_m") is None or nom.get("tilt_down_rad") is None:
        return None
    xyz = [float(v) for v in nom["xyz_m"]]
    if len(xyz) != 3 or not all(math.isfinite(v) for v in xyz) or not math.isfinite(float(nom["tilt_down_rad"])):
        raise FeedRefused("mount_not_finite")
    at, record = nominal_base_from_optical(xyz, nom["tilt_down_rad"]), f"nominal:{nom.get('source', 'model')}"
    if taped and (tape := _taped(mount)) is not None:
        at, record = tape[0] @ at, f"{record}+taped:{tape[1]}"
    return Mount(transform=at, record=record, rides_lift=bool(nom.get("rides_lift")),
                 base_z_m=float(base_z_m), serial=None, lift_ref_m=None, nominal=True)


def mount_from_depth(raw: dict, *, base_z_m: float, opened_serial: str | None = None,
                     lower_stop_m: float | None = None, taped: bool = False) -> Mount:
    """The measured mount from ``depth.yaml`` (parsed), checked against the camera actually opened (Codex feed round 2
    P2-2: a camera swapped under an unchanged file would be read through the old camera's mount). Unmeasured: the
    file's nominal mount (10b-2, plan 7a: recognition runs with mount_unmeasured), else refused. ``taped``: the nominal
    one set onto the tape (``mount.taped``) -- the operating run's; a tool with a correction of its own leaves it off."""
    mount = (raw or {}).get("mount") or {}
    rec = mount.get("record") or {}
    if mount.get("measured") is not True or mount.get("base_from_optical") is None or not rec.get("sha12"):
        nominal = _nominal_mount(mount, base_z_m, taped)
        if nominal is None:
            raise FeedRefused("mount_unmeasured")
        return nominal
    if opened_serial is not None and str(rec.get("serial")) != str(opened_serial):
        raise FeedRefused("mount_other_device")
    m = np.asarray(mount["base_from_optical"], float).reshape(4, 4)
    if not np.all(np.isfinite(m)):
        raise FeedRefused("mount_not_finite")
    r = m[:3, :3]
    # a rigid transform, its rotation off by the file's six-decimal rounding at most (Codex feed round 3 P2-5: an
    # all-zero matrix must not be projected onto a rotation and pass as a measured mount)
    if not np.allclose(m[3], [0.0, 0.0, 0.0, 1.0], atol=1e-6) or not np.allclose(r @ r.T, np.eye(3), atol=1e-5) \
            or not np.linalg.det(r) > 0:
        raise FeedRefused("mount_not_rigid")
    where = mount.get("lift_at_measure")
    if where is not None and where not in LIFT_REFS:
        raise FeedRefused("lift_reference_unknown")
    # ``lower_stop_m``: lower_stop_reading_m of the run's vehicle.yaml lift (None while unscaled)
    ref = lower_stop_m if where == "lower_stop" else None
    return Mount(transform=m, record=str(rec["sha12"]), rides_lift=bool(mount.get("rides_lift")),
                 base_z_m=float(base_z_m), serial=None if rec.get("serial") is None else str(rec["serial"]),
                 lift_ref_m=None if ref is None else float(ref), lift_ref=where)


def _orthonormal(r: np.ndarray) -> np.ndarray:
    """The nearest rotation (the file keeps six decimals; the transform type checks 1e-6)."""
    u, _s, vt = np.linalg.svd(r)
    out = u @ vt
    if np.linalg.det(out) < 0:
        u[:, -1] *= -1
        out = u @ vt
    return out


# --- frames -> scenes ----------------------------------------------------------------------------------------------
def _distortion(intr: dict) -> dict:
    coeffs = [float(c) for c in intr.get("coeffs") or ()]
    if not any(coeffs):
        return {}
    from forklift_core.live.real_depth import PocketRefused, distortion_shift_px

    try:
        return {"distortion_px": round(distortion_shift_px(intr), 3)}
    except PocketRefused:
        return {"distortion_model": str(intr.get("model", ""))}  # read as a pinhole; the shift cannot be computed
    except (KeyError, TypeError, ValueError):
        return {"distortion_model": str(intr.get("model", ""))}


def scene_from_frame(frame: dict, mount: Mount):
    """(SceneInput, warnings) for one ring frame: z16 x depth_scale (0 -> NaN), the frame's intrinsics as a pinhole,
    the mount as it is with z from the floor (+ base_z, + the frame's lift above the reference for a riding camera)."""
    from forklift_core.geometry import RigidTransform
    from forklift_core.perception.scene_dataset import SceneInput
    from forklift_core.sensors.rgbd import PinholeIntrinsics

    z = np.asarray(frame["z16"])
    depth = z.astype(float) * float(frame["depth_scale"])
    depth[z == 0] = np.nan
    h, w = depth.shape
    i = frame["intrinsics"]
    warn = _distortion(i)
    t = np.array(mount.transform[:3, 3], float)
    t[2] += mount.base_z_m
    if mount.rides_lift:
        # the lower stop's reading is in the homed origin's coordinates: a STATE not homed (v4 abs_axis, or before
        # L2's homing) is used as it is, warned (Codex lower-stop round 1 P2-1)
        homed = frame.get("lift_homed") is True
        ref = mount.lift_ref_m if mount.lift_ref == "lower_stop" and homed else None
        t[2] += float(frame.get("lift_m") or 0.0) - (ref or 0.0)
        if mount.lift_ref != "lower_stop":
            warn["lift_reference"] = "unrecorded"
        elif not homed:
            warn["lift_reference"] = "not_homed"
        elif ref is None:
            warn["lift_reference"] = "lower_stop_unscaled"
    k = PinholeIntrinsics(int(w), int(h), float(i["fx"]), float(i["fy"]), float(i["ppx"]), float(i["ppy"]),
                          "camera_optical_frame")
    tf = RigidTransform("camera_optical_frame", "base_link", _orthonormal(mount.transform[:3, :3]), t)
    scene = SceneInput(np.zeros((h, w, 3), np.uint8), depth, k, tf, int(frame.get("t1_ns") or 0), "host_monotonic",
                       "d435i_ring")
    return scene, warn


class Reads(list):
    """A read's frame reads with their quality warnings (``warnings``), carried on the worker's result."""
    warnings: dict = {}


class ParentReadRefused(RuntimeError):
    """The pool could not read the window and the gate was shut: the control loop's process does not read it
    (2026-12-07 Jetson: a read there stalled the loop's thread; Codex GIL rounds 1-2 P2)."""


class ParentReadGate:
    """When the control loop's process may read a frame itself (the pool's fallback), shared by the loop and the
    worker under one lock: the loop publishes each tick whether the outputs are closed (disarmed seen, no mission);
    the worker enters around each frame it reads; the ARM is held while a frame is read and, when none is, shuts the
    gate in the same step -- no read starts between the loop's check and its ARM (Codex GIL round 2 P2-1)."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.allowed = True  # no loop yet: nothing can arm
        self.reading = 0

    def publish(self, allowed: bool) -> None:
        with self.lock:
            self.allowed = bool(allowed)

    def enter(self) -> bool:
        with self.lock:
            if not self.allowed:
                return False
            self.reading += 1
            return True

    def leave(self) -> None:
        with self.lock:
            self.reading -= 1

    def hold_arm(self) -> bool:
        """True while a frame is being read here (the ARM waits); else the gate shuts and False."""
        with self.lock:
            if self.reading:
                return True
            self.allowed = False
            return False


FLOOR_TOLD_M, FLOOR_TOLD_DEG = 0.010, 1.0  # a floor further from the stated one than this is told


def floor_warnings(reads) -> dict:
    """``floor_refitted``: the largest height (cm, signed) and tilt the frames' own floor differs from the mount's by,
    once past ``FLOOR_TOLD_*``: the mount moved, or the floor here is not the floor it was measured on.
    ``floor_not_found``: the frames read by the stated floor instead."""
    floors = [r.floor for r in reads if getattr(r, "floor", None) is not None]
    found, out = [f for f in floors if f.found], {}
    if found:
        height, tilt = max((f.height_m for f in found), key=abs), max(f.tilt_deg for f in found)
        if abs(height) > FLOOR_TOLD_M or tilt > FLOOR_TOLD_DEG:
            out["floor_refitted"] = {"height_cm": round(100 * height, 1), "tilt_deg": round(tilt, 2), "frames": len(found)}
    if len(found) < len(floors):
        out["floor_not_found"] = len(floors) - len(found)
    return out


def _merge(warn: dict, w: dict) -> None:
    for key, val in w.items():
        warn[key] = max(warn.get(key, val), val) if isinstance(val, (int, float)) else val


class ReadAhead:
    """C's look read while it is taken: three frames are one read's, and the truck's fifteen take a second to come
    (docs/plans/2026-12-30-pallet-read-time.md). ``begin`` once the look is asked for, ``reading`` with its frames once they are all in: the reads,
    the same as those of the frames together, or None where they were read about another place, or other frames than those came to be
    the look's -- read as before then. On a thread of its own; ``drop``: the look is over.

    A job is taken once. A look given up may still wait at the recognition worker, which reads one after another: whatever it
    reads that is not the job's ends the job (``reading``), or that read would wait for the readers the job holds and the job for
    its own ``take`` behind it."""

    POLL_S, WAIT_S = 0.02, 10.0  # a look is over long before (``Setup.timeout_ns``)

    def __init__(self, adapter, mount: Mount, pool, spec) -> None:
        self._adapter, self._mount, self._pool, self._spec, self._job = adapter, mount, pool, spec, None
        self._lock, self._reads = threading.Lock(), 0

    def begin(self, t_from_ns: int, n: int, params, through) -> None:
        self.drop()
        if self._pool.state != "ready":
            return
        with self._lock:
            if self._reads:  # an earlier look's: this one is read at its end
                return
            self._job = self._begun(t_from_ns, n, params, through)

    def _begun(self, t_from_ns, n, params, through) -> dict:
        job = {"from": int(t_from_ns), "n": int(n), "params": params, "through": through, "all": None, "given": [], "warn": {},
               "out": None, "turn": threading.Event(), "over": False}
        job["thread"] = threading.Thread(target=self._run, args=(job,), name="read-ahead", daemon=True)
        job["thread"].start()
        return job

    def drop(self) -> None:
        with self._lock:
            job, self._job = self._job, None
        self._over(job)

    @staticmethod
    def _over(job) -> None:
        if job is not None:
            job["over"] = True
            job["turn"].set()

    @contextlib.contextmanager
    def reading(self, groups, spec, params, through):
        """The worker's one read, whatever it is of (``groups`` None: not a look read so): gives ``take``'s, and until its end
        nothing is begun."""
        with self._lock:
            self._reads += 1
            job, self._job = self._job, None
        try:
            yield self._take(job, groups, spec, params, through)
        finally:
            with self._lock:
                self._reads -= 1

    def _take(self, job, groups, spec, params, through):
        """(the reads of ``groups``, their warnings) or None."""
        if (job is None or groups is None or job["over"] or spec is not self._spec
                or (job["params"], job["through"]) != (params, through)):
            self._over(job)
            return None
        job["all"] = groups
        job["turn"].set()
        job["thread"].join()
        return None if job["out"] is None else (job["out"], job["warn"])

    @staticmethod
    def _same(a, b) -> bool:
        key = lambda g: [(f["frame_number"], f["t0_ns"], f.get("lift_m"), f.get("lift_homed")) for f in g]  # noqa: E731
        return key(a) == key(b)

    def _groups(self, job):
        """The look's frames in their threes as they come, the rest once ``reading`` gave them all."""
        from forklift_core.perception import whole_pallet

        size, given, until = job["params"].whole_frames, job["given"], time.monotonic() + self.WAIT_S
        while job["all"] is None:
            if job["over"] or time.monotonic() > until or self._pool.state != "ready":
                job["over"] = True
                return
            w = self._adapter.window(job["from"], self._adapter.now_ns(), job["n"], min_n=1)
            frames = () if w is None else w.frames
            k = len(given)
            if len(frames) >= (k + 1) * size and k < job["n"] // size - 1:  # the last one takes what is over: read from ``reading``'s
                given.append(list(frames[k * size:(k + 1) * size]))
                yield given[-1]
                continue
            job["turn"].wait(self.POLL_S)
        if len(given) > len(job["all"]) or not all(map(self._same, given, job["all"])):
            job["over"] = True  # a frame was lost on the way, and the look is of later ones
            return
        for g in job["all"][len(given):]:
            yield g

    def _run(self, job) -> None:
        def scenes():
            for g in self._groups(job):
                row = []
                for f in g:
                    scene, w = scene_from_frame(f, self._mount)
                    _merge(job["warn"], w)
                    row.append(scene)
                yield tuple(row)

        try:
            out = self._pool.read(scenes(), self._spec, "C", job["params"], job["through"], dropped=lambda: job["over"])
            job["out"] = None if job["over"] else out
        except Exception:  # noqa: BLE001 -- read again as without it, and what fails then is told there
            pass


def make_read(mount: Mount, pool=None, gate: ParentReadGate | None = None, ahead: ReadAhead | None = None):
    """The worker's ``read(frames, spec, stage, params, through)`` on ring frames: a ``Reads`` whose ``warnings`` are
    these frames' (the worker puts them on this observation's result alone; Codex feed round 4 P2-1).

    With ``pool`` (``read_pool.ReadPool``) the frame reads run on its children once every frame's scene is made;
    when a scene cannot be made, the pool is not ready or has given up, or a child's read raised, the window is read
    here frame by frame exactly as without it (scene, read, scene, read, ...: the same reads, the same first
    exception -- Codex impl round 1 P2-1) and ``warnings["read_pool"]`` says why. A pool closing ends the read
    (``ReadPoolClosed``). With ``gate`` that fallback reads each frame inside ``gate.enter()`` / ``leave()``: a
    shut gate ends the window with ``ParentReadRefused`` -- the loop's own thread is not slowed by a read while a
    mission may drive. Without a pool (``read_workers=0``) the thread reads as before.

    C with ``params.whole_frames``: so many frames' scenes go to one call, which puts them together itself -- in the pool's
    child (lead 2026-12-29: nothing more in the loop's process) -- and gives a read for each. ``ahead`` (``ReadAhead``): those of
    them it has begun with while the frames came."""
    from forklift_core.live import read_pool as rp
    from forklift_core.perception import whole_pallet

    def scene_of(f, warn):
        """The scene of a frame, or those of a run of them (a list)."""
        if isinstance(f, list):
            return tuple(scene_of(x, warn) for x in f)
        scene, w = scene_from_frame(f, mount)
        _merge(warn, w)
        return scene

    def closed():
        if pool is not None and pool.state == "closed":
            raise rp.ReadPoolClosed()  # between frames too: a closing session reads nothing more (impl r3 P2-1)

    def entered(why):
        if gate is not None and not gate.enter():
            raise ParentReadRefused(f"outputs_open:{why}")

    def left():
        if gate is not None:
            gate.leave()

    def unavailable_why():
        state = pool.state
        if state == "closed":
            raise rp.ReadPoolClosed()
        return "not_ready" if state == "starting" else f"broken:{getattr(pool, 'reason', None) or state}"

    def read(frames, spec, stage, params, through):
        runs = bool(stage == "C" and getattr(params, "whole_frames", 0) and params.look_at is not None)
        if runs:
            frames = whole_pallet.grouped(frames, params.whole_frames)
        if ahead is None:
            return read_now(frames, spec, stage, params, through, runs, None)
        with ahead.reading(frames if runs else None, spec, params, through) as early:
            return read_now(frames, spec, stage, params, through, runs, early)

    def read_now(frames, spec, stage, params, through, runs, early):
        kw = {} if params is None else {"params": params}
        if getattr(params, "ransac_count_gpu", False):
            # the parent reads on the CPU (the same reads, plan 2026-12-09 GPU RANSAC count 3): no CUDA context in the
            # loop's process, and a window the pool gave back is not met by a first CUDA start (Codex plan r1 P2-2)
            kw = {"params": dataclasses.replace(params, ransac_count_gpu=False)}
        warn = {}
        if early is not None:
            out, why = early[0], None
            _merge(warn, early[1])
        elif pool is None or pool.state != "ready":
            # frame by frame, exactly as without a pool (scene, read, scene, read, ...); frames iterated once
            why = None if pool is None else unavailable_why()
            out = []
            for f in frames:
                closed()
                if pool is None:
                    scene = scene_of(f, warn)
                    out.append(bd.read_frame(scene, spec, stage=stage, b_openings_through=through, **kw))
                    continue
                entered(why)
                try:
                    scene = scene_of(f, warn)
                    out.append(bd.read_frame(scene, spec, stage=stage, b_openings_through=through, **kw))
                finally:
                    left()
        else:
            scenes, pending, why, out = [], None, None, None
            for f in frames:  # iterated once; the fallback below reads these scenes, never the frames again
                try:
                    scene = scene_of(f, warn)
                except Exception as exc:  # noqa: BLE001 -- raised below after the frames before it are read
                    pending, why = exc, f"scene_failed:{type(exc).__name__}"
                    break
                scenes.append(scene)
            if pending is None:
                try:
                    out = pool.read(scenes, spec, stage, params, through)
                except rp.PoolUnavailable as exc:
                    if (exc.args and exc.args[0] == "closed") or pool.state == "closed":
                        raise rp.ReadPoolClosed() from exc
                    why = unavailable_why()
                except rp.ChildFailed as exc:
                    why = f"child_failed:{exc}"
            if out is None:
                # the original order: every frame before a failed scene is read first, so a read's exception
                # comes out before the scene's (impl round 1 P2-1); then the scene's
                out = []
                for scene in scenes:
                    closed()
                    entered(why)
                    try:
                        out.append(bd.read_frame(scene, spec, stage=stage, b_openings_through=through, **kw))
                    finally:
                        left()
                if pending is not None:
                    raise pending
        if why is not None:
            warn["read_pool"] = why
        if runs:
            out = [r for some in out for r in some]
        got = Reads(out)
        got.warnings = {**warn, **floor_warnings(out)}
        return got

    return read


class WayLook:
    """The look at the blades' way from the stand before the insert (plan 2026-12-21 2.2): ``start`` asks for ``n`` new
    frames from ``t0_ns``, ``poll`` gives None while they are gathered and read, then (the frames' returns at the
    blades' height in base_link, the last frame's end) or the reason there is none. Read on the pool's children and
    turned into scenes on a thread of its own: the loop's tick only polls. Without a ready pool there is no look --
    this process does not read while a mission may drive (``ParentReadGate``)."""

    def __init__(self, adapter, mount: Mount, pool, spec, params) -> None:
        self._adapter, self._mount, self._pool, self._spec, self._params = adapter, mount, pool, spec, params
        self._ask = self._box = None

    def start(self, t0_ns: int, n: int) -> None:
        self._ask, self._box = (int(t0_ns), int(n)), None

    def poll(self, now_ns: int):
        if self._box is not None:
            return self._box.get("out")
        if self._ask is None:
            return "not_asked"
        if self._pool.state != "ready":
            return "no_reader"
        w = self._adapter.window(self._ask[0], int(now_ns), self._ask[1])
        if w is None:
            return None
        self._box = box = {}
        threading.Thread(target=self._read, args=(w, box), name="blade-way-look", daemon=True).start()
        return None

    def _read(self, w, box) -> None:
        try:
            scenes = [scene_from_frame(f, self._mount)[0] for f in w.frames]
            reads = self._pool.read(scenes, self._spec, "W", self._params, None)
            # every frame's points are judged; a frame without its own floor does not count as one that saw the way
            box["out"] = ([r.low for r in reads], [r.floor is None or bool(r.floor.found) for r in reads],
                          int(w.t_last_ns))
        except Exception as exc:  # noqa: BLE001 -- shown as a warning; the insert goes on with the first look
            box["out"] = f"failed:{type(exc).__name__}"


class DeckLook:
    """The pallet's deck read a few times a second while the forks go in (``perception.deck_tracking``, plan
    2026-12-26-insert-deck-tracking): the loop's tick says where the pallet is by its own reckoning and takes what the last frame
    said. Taking the frame, the read (on a pool of its own) and the frame kept under ``record_dir`` are a thread's of its own.
    A read that fails is one missing. ``seen``: the rear axle's side of the way in (m, left positive) by the middle of the deck in
    the last seven reads and its heading off it by the map (``pallet_align.DeckSide``: the camera's own turn is up to a degree
    off), for the insert to be steered by -- only with the file ``steer_file`` there as the way in begins (looked for on the
    thread); None: nothing is driven by the camera."""

    STALL_S = 5.0            # a read this long is none any more, and there are no more
    EVERY_NS = 200_000_000   # a read each 2 cm at 0.10 m/s, to steer by
    # for the record alone: at five a second half the truck's cycles were over 20 ms while a frame was read, 17-23 % between (2026-12-28)
    RECORD_NS = 1_000_000_000
    FRESH_NS = 250_000_000   # the newest frame, no older

    def __init__(self, adapter, mount: Mount, pool, spec, record_dir=None, steer_file=None) -> None:
        from forklift_core.perception.deck_tracking import Deck
        from forklift_core.survey import pallet_align

        self._pa, self._steer_file, self._steers, self._sight = pallet_align, steer_file, False, pallet_align.Sight(0.0)
        self._side, self._off = pallet_align.DeckSide(float(spec.deck_depth_m)), 0.0  # the heading: the map's, of the last step
        self.seen_n = 0  # the reads ``seen`` has had: what is judged by it is judged again on a new one alone
        self._odoms = collections.deque(maxlen=400)  # (ns, the wheels' pose): a read is of a frame taken before

        self._adapter, self._mount, self._pool, self._deck, self._dir = adapter, mount, pool, Deck.of(spec), record_dir
        self._spec = spec
        self._begun, self._box, self.follow, self._pose, self._seen, self._n = 0, None, None, None, 0, 0
        self._took_ns = 0  # when the newest frame the deck was read in was taken

    @property
    def seen(self) -> tuple[float, float] | None:
        side = self._side.side(self._off, self._odoms[-1][1]) if self._steers and self._odoms else None
        return None if side is None else (side, self._off)

    @property
    def newest(self) -> tuple[float, float, int, float] | None:
        """The rear axle's side of the way in and heading off it by the last three reads, steered by or not, when the newest
        was taken, and how far the axle is before the pallet's face along the way in. Three: the older of seven, brought on by the
        wheels, have not what the truck turned since."""
        near = self._pa.Sight(self._sight.tip_m)
        near.reads = self._sight.reads[-3:]
        if near.pose is None:
            return None
        x, side, yaw = near.pose
        return side, yaw, int(self._took_ns), min(self.follow.ahead or 0.0, 0.0) - x

    def step(self, now_ns: int, face, tip_x_m: float, odom, rear_x_m: float, odom_ns: int | None = None) -> dict | None:
        """``face``: the pallet's face (x, y, way in) in base_link by the loop; ``odom``: the wheels' pose, of the state that came
        at ``odom_ns``; ``rear_x_m``: the rear axle in base_link. A new read's row, else None."""
        from forklift_core.perception.deck_tracking import DeckFollow

        if self.follow is None:
            self.follow, self._pose, self._seen = DeckFollow(tip_x_m, deck=self._deck), None, 0
            self._n += 1
            self._steers, self._sight, self._side = False, self._pa.Sight(tip_x_m - rear_x_m), self._pa.DeckSide(self._deck.depth_m)
            self._odoms.clear()
        if self._odoms:
            self._sight.rolled(self._odoms[-1][1], odom)
        self._odoms.append((now_ns if odom_ns is None else odom_ns, odom))
        self._off = -math.remainder(float(face[2]), math.tau)
        row, box = None, self._box
        if box is not None and "out" in box:
            self._box = None
            if box["n"] == self._n and box["out"] is not None:
                read, pose, at_ns = box["out"]
                if read.face is not None:
                    self._pose = pose
                self._seen, self._steers = at_ns, box["steers"]
                if read.face is not None:
                    self._took_ns = at_ns
                    then = next((o for t, o in reversed(self._odoms) if t <= at_ns), self._odoms[0][1])
                    self.seen_n += 1
                    self._side.took(read.face, rear_x_m, then)
                    self._sight.took(self._pa.since(self._pa.from_face(read.face, rear_x_m), then, odom))
                row = {**self.follow.took(at_ns / 1e9, read), "t1_ns": at_ns, "took_ms": round((now_ns - at_ns) / 1e6)}
            elif box["n"] == self._n and box.get("why"):
                row = {"why": box["why"]}
        if self._box is None and now_ns - self._begun >= (self.EVERY_NS if self._steers else self.RECORD_NS) and self._pool.state == "ready":
            self._begun, self._box = now_ns, {"n": self._n}
            threading.Thread(target=self._read, args=(self._box, now_ns, tuple(face), self.follow, self._pose, self._seen), name="deck-look",
                             daemon=True).start()
        return row

    def end(self) -> dict | None:
        """The way in is over: what was read of it (None: nothing was going on)."""
        if self.follow is None:
            return None
        out, self.follow = {**self.follow.summary(), "steered": self.seen is not None}, None
        self._steers = False
        return out

    def _read(self, box, now_ns, face, follow, pose, seen) -> None:
        import dataclasses

        try:
            box["steers"] = self._steer_file is not None and self._steer_file.exists()
            w = self._adapter.window(max(seen + 1, now_ns - self.FRESH_NS), now_ns, 1)
            if w is None:
                box["out"] = None
                return
            scene, at = scene_from_frame(w.frames[-1], self._mount)[0], int(w.t_last_ns)
            if pose is not None:
                scene = dataclasses.replace(scene, base_from_optical=pose)
            # how deep, by the whole pallet's shape: 0.1-0.3 s more on the laptop, which the insert's steering would have to wait for
            whole = None if box["steers"] else self._spec
            try:
                (read, pose), = self._pool.read([scene], self._deck, "deck", None, (follow.expected(at / 1e9, face), pose is None, whole))
            finally:
                self._keep(w.frames[-1], at, box["n"])
            box["out"] = read, pose, at
        except Exception as exc:  # noqa: BLE001 -- a read missing
            box.update(why=f"failed:{type(exc).__name__}", out=None)

    def _keep(self, frame, at_ns: int, n: int) -> None:
        if self._dir is None:
            return
        try:
            self._dir.mkdir(parents=True, exist_ok=True)
            i = frame["intrinsics"]
            np.savez(self._dir / f"{n:03d}_{at_ns}.npz", z16=np.asarray(frame["z16"], np.uint16), t1_ns=at_ns,
                                scale=float(frame["depth_scale"]), k=[float(i[x]) for x in ("fx", "fy", "ppx", "ppy")])
        except OSError:
            self._dir = None  # a full disk: the reads go on


# --- the ring ------------------------------------------------------------------------------------------------------
class RingAdapter:
    def __init__(self, ring, *, clock, rides_lift: bool = False, lift_now=None, lift_homed_now=None,
                 nominal_record: str | None = None) -> None:
        self.ring, self._clock = ring, clock
        # while the mount is the model's, the camera's owner has no measured record to stamp (None): the windows carry
        # the nominal mount's own name, or every result would end ``mount_changed`` (plan 2026-12-21 stage 2)
        self._nominal_record = nominal_record
        self.rides_lift, self._lift_now = bool(rides_lift), lift_now
        self._lift_homed_now = lift_homed_now  # whether that reading is in the homed origin's coordinates
        self._local = threading.local()
        self._lift_missing = False

    def window(self, t0_ns: int, t1_ns: int, n: int, min_n: int | None = None):
        lift, homed = 0.0, None
        if self.rides_lift:
            got = None if self._lift_now is None else self._lift_now()
            if got is None or not math.isfinite(float(got)):
                self._lift_missing = True
                return None
            self._lift_missing, lift = False, float(got)
            homed = None if self._lift_homed_now is None else self._lift_homed_now()
        w = self.ring.window(int(t0_ns), int(t1_ns), int(n), int(self._clock()), provisional_ok=True, min_n=min_n)
        if w is None or not w.frames:
            return None
        from forklift_core.live.real_recognition import Window

        frames = tuple(dict(f, lift_m=lift, lift_homed=homed) for f in w.frames)
        return Window(frames, tuple(w.token), int(frames[0]["t0_ns"]), int(frames[-1]["t1_ns"]),
                      w.mount_record if self._nominal_record is None else self._nominal_record)

    def now_ns(self) -> int:
        return int(self._clock())

    def token_valid(self, token, now_ns: int) -> bool:
        inside = getattr(self._local, "inside", None)
        if inside is not None:
            # inside a commit on this thread: the ring's lock is held and its token was just checked -- another token
            # is not current (asking the ring would wait on the lock this thread holds; Codex feed round 3 P2-1)
            return inside == tuple(token)
        return bool(self.ring.still_valid(token, int(now_ns)))

    def token_valid_bounded(self, token, now_ns: int, horizon_ns: int | None = None) -> bool:
        """The transmit gate's token read (plan 2026-12-06 decision 2): the ring's locks waited for briefly only, the
        stream judged at the write horizon."""
        if getattr(self._local, "inside", None) is not None:
            return self.token_valid(token, now_ns)
        bounded = getattr(self.ring, "still_valid_bounded", None)
        if bounded is None:
            return bool(self.ring.still_valid(token, int(now_ns)))
        return bool(bounded(token, int(now_ns), None if horizon_ns is None else int(horizon_ns)))

    def commit_if_valid(self, token, now_ns: int, commit) -> bool:
        def inner():
            self._local.inside = tuple(token)
            try:
                commit()
            finally:
                self._local.inside = None

        return bool(self.ring.commit_if_valid(token, int(now_ns), inner))

    def warnings(self) -> dict:
        out: dict = {}
        bound = getattr(self.ring, "depth_provisional_bound_ns", None)
        if bound is not None:
            row = {"depth_bound_s": round(bound / 1e9, 6)}
            excess = int(getattr(self.ring, "provisional_excess_ns", 0) or 0)
            if excess > 0:
                row["excess_s"] = round(excess / 1e9, 6)
            out["ring_bound_provisional"] = row
        if self._lift_missing:
            out["lift_unknown"] = True
        return out


# --- the range -----------------------------------------------------------------------------------------------------
class PlacementRanges:
    """The B range of one pallet's placement (the pallet centre, its insertion yaw): the S10-A approved one at the
    assembly, or placed again while the run goes on (``place`` / ``clear``, plan 2026-12-17 pallet pick range).
    ``source`` "site": the taped S10-A pose, ``half_m`` / ``half_deg`` around it. "map": picked by hand on the map,
    searched over ``pick_half_m`` / ``pick_half_deg`` (``bd.Range.picked``). ``b_observe_rear`` is a guide (the worker
    checks the measured lens to face distance): the centre moved back along the yaw by half the deck, the lens
    distance, the lens's base_link x and the rear -> base_link offset, and sideways by the lens's base_link y. The
    revision is an int over every input of both, C's stop distance included (Codex feed round 2 P3), and over the
    count of placements, so the same pose placed again is a new revision."""

    SOURCES = ("site", "map")

    def __init__(self, *, pallet_id: str, centre, half_m: float, half_deg: float, deck_depth_m: float,
                 b_observe_distance_m: float, camera_xy, rear_offset_m: float, map_id, c_stop_distance_m=None,
                 pick_half_m: float | None = None, pick_half_deg: float | None = None,
                 deck_width_m: float | None = None, distances_m: tuple | None = None):
        self.pallet_id = str(pallet_id)
        self._half = {"site": (float(half_m), float(half_deg)),
                      "map": (float(half_m if pick_half_m is None else pick_half_m),
                              float(half_deg if pick_half_deg is None else pick_half_deg))}
        self._in = (float(deck_depth_m), float(b_observe_distance_m), tuple(float(v) for v in camera_xy),
                    float(rear_offset_m), map_id, c_stop_distance_m)
        self._view = None if deck_width_m is None or distances_m is None else {
            "deck_width_m": float(deck_width_m), "near_m": float(distances_m[0]), "far_m": float(distances_m[1]),
            "oblique_deg": OBLIQUE_DEG}
        self._count = 0
        self.range = self.revision = self.b_observe_rear = self.source = None
        if centre is not None:
            self._set(centre, "site")

    def _set(self, centre, source: str) -> int:
        cx, cy, yaw = (float(v) for v in centre)
        if not all(math.isfinite(v) for v in (cx, cy, yaw)):
            raise ValueError("a placement is a finite x, y, yaw")
        half_m, half_deg = self._half[source]
        depth, _, cam, rear, map_id, c_stop = self._in
        self.source = source
        observe = self._observe_m()
        self.range = bd.Range(cx, cy, yaw, half_m, half_deg, picked=source == "map")
        self.b_observe_rear = observe_stand((cx, cy, yaw), deck_depth_m=depth, observe_m=observe, camera_xy=cam,
                                            rear_offset_m=rear)
        doc = {"map": map_id, "pallet": self.pallet_id, "range": [cx, cy, yaw, half_m, half_deg],
               "rear": list(self.b_observe_rear), "c_stop": c_stop, "inputs": [depth, observe, list(cam), rear]}
        if self._count:
            doc["placed"] = [self._count, source]
        self.revision = int(hashlib.sha256(json.dumps(doc, sort_keys=True).encode()).hexdigest()[:12], 16)
        return self.revision

    def _observe_m(self) -> float:
        """The lens to face distance the stand is drawn at: the configured one, nearer for a pallet picked by hand."""
        return PICK_OBSERVE_M if self.source == "map" else self._in[1]

    def place(self, pallet_id, centre, *, source: str) -> int:
        """The pallet placed again: a new range, observe pose and revision. Raises ValueError (nothing changed) on
        another pallet, an unknown source or a pose that is not finite."""
        if str(pallet_id) != self.pallet_id or source not in self.SOURCES:
            raise ValueError(f"place: {pallet_id!r} / {source!r}")
        if len(tuple(centre)) != 3 or not all(math.isfinite(float(v)) for v in centre):
            raise ValueError("a placement is a finite x, y, yaw")
        self._count += 1
        return self._set(centre, source)

    def clear(self, pallet_id) -> None:
        """The placement taken away: no range until the next ``place``."""
        if str(pallet_id) == self.pallet_id:
            self._count += 1
            self.range = self.revision = self.b_observe_rear = self.source = None

    def recognition_range(self, pallet_id):
        if str(pallet_id) != self.pallet_id or self.range is None:
            return None
        return self.range, self.revision, self.b_observe_rear

    def guide(self, pallet_id, rear, centre=None) -> dict | None:
        """``pick_guide.observe_guide`` of the truck at ``rear`` for the placement, or for the same pallet seen at
        ``centre``; None without a placement or the view's values."""
        if self._view is None or self.recognition_range(pallet_id) is None:
            return None
        depth, _, cam, rear_off, _, _ = self._in
        at = (self.range.x, self.range.y, self.range.yaw) if centre is None else centre
        return observe_guide(rear, at, deck_depth_m=depth, observe_m=self._observe_m(), camera_xy=cam, rear_offset_m=rear_off,
                             **self._view)


# --- the setup -----------------------------------------------------------------------------------------------------
def check_counts(decision: dict, *, capacity: int) -> tuple:
    n_b, n_c = int(decision["n_b_frames"]), int(decision["n_c_frames"])
    if max(n_b, n_c) > int(capacity):
        raise FeedRefused("ring_capacity")
    return n_b, n_c


def camera_xy(mount: Mount) -> tuple:
    """The lens's base_link (x, y)."""
    return float(mount.transform[0, 3]), float(mount.transform[1, 3])


class Feed:
    """What the assembly made: the ``Setup`` and the adapter. ``warnings(frames)``: the adapter's and the given
    observation's frame warnings; ``events`` (the run log's sink, set by the assembly) gets one
    ``recognition_warnings`` row whenever the set changes (Codex feed round 3 P2-6)."""

    def __init__(self, setup, adapter: RingAdapter) -> None:
        self.setup, self.adapter = setup, adapter
        self.mount_nominal = False
        self.read_pool = self.parent_gate = None
        self.recorder = None  # recognition_record.ObservationRecorder when --record-recognition asked for one
        self.record_error = None  # why it did not start (the recognition stays on)
        self.events = None
        self._last: dict | None = None
        self._lock = threading.Lock()

    def warnings(self, frames: dict | None = None) -> dict:
        now = {**self.adapter.warnings(), **(frames or {})}
        if self.mount_nominal:
            now["mount_unmeasured"] = True  # 10b-2 / plan 7a: recognised through the model's nominal mount
        with self._lock:
            changed = now != self._last
            self._last = now
        if changed and self.events is not None:
            self.events({"t": "recognition_warnings", "warnings": now})
        return now


def nominal_fork_fit(spec):
    """10b-3a-ii (plan 7a, lead 2026-12-06): the C insertion's lateral fit while no fork trial is taken -- the
    blades ``fork_trial.NOMINAL_REAL_FORK`` against the 42 face's pocket walls estimated from the spec's legs
    (``estimated_walls_m``: centres ``column_spacing_m`` apart, the widest leg width, centred on the deck), provenance
    ``estimate`` until item 11 (a) is taped (9-2). Its reach is the deck depth, a stand-in: the budget draws the fit
    at its own reach. (FitResult, blades); (None, None) when the spec gives no fit it can judge."""
    from forklift_core.live import fork_trial as ft

    blades = tuple(tuple(b) for b in ft.NOMINAL_REAL_FORK["blades"])
    try:
        leg = max(float(spec.column_width_top_m), float(spec.column_width_bottom_m))
        walls = ft.estimated_walls_m(float(spec.deck_width_m), float(spec.column_spacing_m), leg)
        fit = ft.nominal_result(walls, deck_width_m=float(spec.deck_width_m), blades=blades,
                                reach_m=float(spec.deck_depth_m), walls_provenance="estimate",
                                fork_provenance="nominal", row_grid=(float(spec.column_spacing_m), leg))
    except (AttributeError, TypeError, ValueError):
        return None, None
    return fit, blades


def build_setup(*, ring, mount: Mount, spec, spec_hash: str, recognition: dict, config_hash: str, pallet_id: str,
                check_pallet_pose, map_id, rear_offset_m: float, clock, lift_now=None, lift_homed_now=None,
                worker=None, closers: list | None = None, read_workers: int | None = None,
                record_dir=None, insert_dir=None, steer_file=None) -> Feed:
    """``recognition``: ``bundled_recognition.load_recognition_config``'s dict. The thread worker (unless one is
    given) is put on ``closers`` at once, ahead of whatever the caller adds after (the camera's). Its frame reads
    run on ``read_workers`` child processes (``read_pool``; default ``read_pool.WORKERS``, 0 = in the worker's own
    thread), started now in the background and closed ahead of the worker. With a pool, ``Feed.parent_gate``
    (``ParentReadGate``) decides when this process may read a window the pool could not: the run hands it to the
    loop, which publishes it and holds the ARM on it. ``record_dir``: the run's ``recognition/`` folder when
    ``real_autonomy --record-recognition`` asked for it -- every observation's input and result kept there
    (``recognition_record``; ``Feed.recorder``), closed after the worker. ``insert_dir``: where the depth read on the way in
    is kept, ``steer_file``: the switch of the insert steered by it (``DeckLook``)."""
    from forklift_core.live import recognition_worker as rw
    from forklift_core.live.real_recognition import Setup

    decision = dict(recognition["decision"])
    n_b, n_c = check_counts(decision, capacity=int(getattr(ring, "capacity", max(decision["n_b_frames"],
                                                                                 decision["n_c_frames"]))))
    adapter = RingAdapter(ring, clock=clock, rides_lift=mount.rides_lift, lift_now=lift_now,
                          lift_homed_now=lift_homed_now, nominal_record=mount.record if mount.nominal else None)
    pool = deck_pool = gate = recorder = ahead = None
    record_error = None
    if worker is None and record_dir is not None:
        try:  # optional: a recorder that does not start leaves the recognition on (Codex review round 1 P2-1)
            from forklift_core.live.recognition_record import ObservationRecorder

            recorder = ObservationRecorder(record_dir, mount=mount)
        except Exception as err:  # noqa: BLE001
            recorder, record_error = None, f"record_failed:{type(err).__name__}"
    if worker is None:
        from forklift_core.live import read_pool as rp

        n_workers = rp.WORKERS if read_workers is None else int(read_workers)
        pool = rp.ReadPool(workers=n_workers).start() if n_workers > 0 else None  # start() never raises
        # the way in's deck reads on a child of their own: one that hangs holds up no look and gives up no other's pool
        deck_pool = rp.ReadPool(workers=1, stall_s=DeckLook.STALL_S, warm_first=True).start() if pool is not None else None
        try:
            gate = ParentReadGate() if pool is not None else None
            ahead = ReadAhead(adapter, mount, pool, spec) if pool is not None else None
            worker = rw.Worker(read=make_read(mount, pool, gate, ahead), record=recorder)
        except BaseException:
            if pool is not None:
                pool.close()
                deck_pool.close()
            if recorder is not None:
                recorder.close()
            raise
        if recorder is not None:
            close_before_record = worker.close

            def close_then_record(*a, **kw):
                try:
                    return close_before_record(*a, **kw)
                finally:
                    recorder.close()  # the worker's last observation queued first

            worker.close = close_then_record
        if pool is not None:
            worker_close = worker.close

            def close_with_pool(*a, **kw):
                pool.close()  # an in-flight read ends (ReadPoolClosed) and every child is reaped first
                deck_pool.close()
                return worker_close(*a, **kw)

            worker.close = close_with_pool  # every path that closes the worker (closers or not) closes the pool
        if closers is not None:
            def close_worker(w=worker):
                w.close()
                th = getattr(w, "_thread", None)
                if th is not None and th.is_alive():
                    raise RuntimeError("recognition_worker")  # -> the run's workers_late (Codex feed round 1 P2-4)

            closers.append(close_worker)
    try:
        ranges = PlacementRanges(pallet_id=pallet_id, centre=check_pallet_pose, half_m=decision["range_half_m"],
                                 half_deg=decision["range_half_deg"], deck_depth_m=spec.deck_depth_m,
                                 b_observe_distance_m=recognition["b_observe_distance_m"], camera_xy=camera_xy(mount),
                                 rear_offset_m=rear_offset_m, map_id=map_id,
                                 c_stop_distance_m=recognition["c_stop_distance_m"],
                                 pick_half_m=decision["pick_half_m"], pick_half_deg=decision["pick_half_deg"],
                                 deck_width_m=getattr(spec, "deck_width_m", None),
                                 distances_m=(decision["b_distance_min_m"], decision["b_distance_max_m"]))
        feed: Feed | None = None
        setup = Setup(ring=adapter, ranges=ranges, spec=spec, spec_hash=spec_hash, config_hash=config_hash,
                      decision=decision, rear_offset_m=float(rear_offset_m), mount_now=lambda: mount.record,
                      params=recognition["params"], worker=worker, n_b=n_b, n_c=n_c,
                      copy_grace_ns=int(ring.gap_ns),  # a copy in flight expires within one receive gap
                      warnings=lambda frames=None: feed.warnings(frames),
                      # 10b-2: B's approach-only plan inputs
                      c_stop_distance_m=float(recognition["c_stop_distance_m"]), camera_xy=camera_xy(mount),
                      b_bounds=dict(recognition.get("b_bounds") or {}) or None)
        setup.fork_fit, setup.fork_blades = nominal_fork_fit(spec)  # 10b-3a-ii: the C insertion's nominal fit
        if pool is not None and getattr(recognition["params"], "blade_way", False):
            setup.way_look = WayLook(adapter, mount, pool, spec, recognition["params"])
        setup.read_ahead = ahead
        if pool is not None:
            setup.deck_look = DeckLook(adapter, mount, deck_pool, spec, record_dir=insert_dir, steer_file=steer_file)
        from forklift_core.live.fork_look import ForkLook

        setup.fork_look = ForkLook(adapter, mount, deck_pool, off_file=None if steer_file is None else steer_file.with_name(OFF_FILE))
        setup.straight_step = None if steer_file is None else steer_file.with_name("straight_step")
        setup.goes_in_aside = None if steer_file is None else steer_file.with_name("goes_in_aside")
        feed = Feed(setup, adapter)
        feed.mount_nominal = bool(getattr(mount, "nominal", False))
        feed.read_pool = pool
        feed.recorder, feed.record_error = recorder, record_error
        feed.parent_gate = gate  # the run gives it to the loop (publish each tick, hold the ARM on it)
        return feed
    except BaseException:
        if pool is not None and closers is None:
            worker.close()  # nobody else holds the worker or its children (impl r2 P2-4)
        raise


__all__ = ["DeckLook", "Feed", "FeedRefused", "Mount", "PlacementRanges", "RingAdapter", "build_setup", "camera_xy",
           "check_counts", "lower_stop_reading_m", "make_read", "mount_from_depth", "nominal_fork_fit", "scene_from_frame"]
