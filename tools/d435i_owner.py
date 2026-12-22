"""The D435i's one owner (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1; 5a part).

``D435iOwner`` opens the motion module and the depth stream on one device object (``depth_device
.RealSenseDepthSource``) under the per-serial device lock -- its own, or one the caller already holds (``lock``:
``tools/real_calibrate.py`` keeps it over the take and the configuration write, then releases it). Making it writes
nothing; ``start()`` takes the lock before any option. The device is not reopened in a run and its loss is final.

The stationary calibration faces ``stationary_samples(stream, n, timeout_s)`` and ``stationary_window(stream,
span_s, min_share, timeout_s)``: with the truck and the lift standing still the result does not depend on when a
sample was taken, so no delay bound is needed -- but the take must be unbroken: a receive gap, a device time going
back, repeating or changing domain, or the device lost throws it away (``StationaryRefused``; ``sensors/stationary``).
A sample is handed to a take, a loss is decided and a take's result is read under one lock, so a take never succeeds
after the loss was decided; closing ends every running take (``owner_closed``). The colour stream, the frame ring and
the operating faces come in 5b-2. 5b-1: given camera_owner.yaml's config (``camera``), the owner opens the
colour stream beside depth (``colour``), stamps t1 on each callback's entry, fingerprints what it opened
(``profile_sha256``) and feeds the frame ring (``ring``) -- diagnostic only unless that capture is approved.
"""

from __future__ import annotations

import math
import os
import threading
import time

import numpy as np
from depth_device import RealSenseDepthSource, add_note

from forklift_core.sensors.camera_owner_cfg import (
    color_bound_ns,
    depth_bound_ns,
    profile_sha256,
)
from forklift_core.sensors.depth_cfg import mount_record as depth_mount_record
from forklift_core.sensors.device_lock import (
    CameraLockRefused,
    DeviceLock,
    in_container,
)
from forklift_core.sensors.frame_ring import FrameRing
from forklift_core.sensors.stationary import StationaryCollector, StationaryRefused

STREAMS = ("accel", "depth")
ACCEL_HEAD = 64  # the first accel samples kept (0.3 s at 200 Hz)


class D435iOwner:
    def __init__(self, *, depth_cfg, accel_gap_s: float, depth_gap_s: float, gyro_hz: int = 200,
                 accel_hz: int = 200, rs=None, lock=None, now_ns=time.monotonic_ns, camera=None,
                 colour: bool = False, host_id: str | None = None, image_id: str | None = None,
                 mount_record: str | None = None, device=None, provisional_ring: bool = False) -> None:
        # 5b-1: ``camera`` (camera_owner.yaml's config) builds the frame ring after the start; ``colour`` opens its
        # colour profile beside depth. Without ``camera`` the owner is the 5a one (no ring, no colour)
        if colour and camera is None:
            raise ValueError("the colour stream needs camera_owner.yaml's config")
        self.camera, self.depth_cfg = camera, depth_cfg
        # the operating run's recognition only (feed plan 7; Codex feed round 3 P2-2): other owners keep the 5b-1 ring
        self.provisional_ring = bool(provisional_ring)
        self.src = RealSenseDepthSource(depth=depth_cfg, motion=True, gyro_hz=gyro_hz, accel_hz=accel_hz, rs=rs,
                                        lock=lock, color=camera.color if colour else None,
                                        entry_clock=self._entry if camera is not None else None,
                                        entry_abort=self._entry_abort if camera is not None else None,
                                        device=device)
        if mount_record is None:  # the window's mount record: depth.yaml mount.record (Codex 5b-1 round 1 P3)
            rec = depth_mount_record({"mount": getattr(depth_cfg, "mount", None) or {}})
            mount_record = None if rec is None else rec[1]
        self.host_id, self.image_id, self.mount_record = host_id, image_id, mount_record
        self.ring: FrameRing | None = None
        self.ring_start_ns: int | None = None
        self.profile_sha256: str | None = None
        self.approvable = False  # the fingerprint names a known SDK, host and image (else never approved)
        self.before_ring = 0  # ring frames whose callback entered before the ring existed
        self._started = False
        self.gap_s = {"accel": float(accel_gap_s), "depth": float(depth_gap_s)}
        self._now = now_ns
        self._guard = threading.Lock()
        self._active: dict = {}
        self._lost: str | None = None
        # 5b-2a: the lock-free loss probe (one attribute store / read) the ring's and the IMU source's judgements read
        # before anything else, and the one attached IMU consumer (on_sample, on_lost) the holder's face set
        self._lost_flag: str | None = None
        self._consumer: tuple | None = None
        self.facts: dict | None = None  # the capture facts the fingerprint was computed from (5b-2a)
        self._received = {s: {"frames": 0, "last_t1_ns": None} for s in ("depth", "color")}
        # #27: each stream's first arrival (one dict store per stream, from its SDK thread), for the start's wait
        self._first: dict = {}
        # the first accel samples as received, (host_ns, dev_us, ts_ms, domain, xyz), and when the motion module was
        # opened (``motion_open_ns``): how old a sample can be at most (imu-stand)
        self.accel_head: list = []
        self.src.now_ns = now_ns
        self._running = False
        self.depth_scale: float | None = None
        # teleop console (b): a display's colour tap, set before the start -- called last in the colour callback with
        # (t1_ns, pixels); it only replaces a slot, and its failure never reaches the owner or the ring
        self.color_tap = None
        # teleop console (d): the depth picture's tap, same rules -- (t1_ns, z16, n, ts_ms, depth scale) after the
        # ring; the z16 array is the ring's, read only by the display
        self.depth_tap = None

    @property
    def serial(self) -> str:
        return str(self.src.dev.get_info(self.src.rs.camera_info.serial_number))

    @property
    def motion_open_ns(self) -> int | None:
        """The host time the motion module's open was called at (None before the start)."""
        return self.src.open_call_ns

    @property
    def depth_intrinsics(self) -> dict | None:
        return self.src.depth_intr

    @property
    def accel_hz(self) -> int:
        """The accel profile's rate as opened (the nearest offered one when the requested rate is not)."""
        return int(self.src.chosen[1].fps())

    # --- SDK callbacks (its threads): never raise, never wait ---------------------------------------------------------
    def _route(self, stream: str, device_time_s: float, payload, domain) -> None:
        with self._guard:  # handed over under the lock the loss and the close take: none after either
            c = self._active.get(stream) if self._running and self._lost is None else None
            if c is not None:
                c.add(float(device_time_s), self._now(), payload, domain)

    def _on_sample(self, stream, dev_us, ts_ms, dom, xyz) -> None:
        if stream not in self._first:
            self._first[stream] = self._now_or_none()
        if stream == "a":
            if len(self.accel_head) < ACCEL_HEAD:
                self.accel_head.append((self._now_or_none(), dev_us, ts_ms, dom, tuple(float(v) for v in xyz)))
            self._route("accel", ts_ms / 1000.0, tuple(float(v) for v in xyz), str(dom))
        if self._lost_flag is not None:
            return
        with self._guard:  # handed over under the guard the attach, the detach and the close take
            c = self._consumer if self._running and self._lost is None and self._lost_flag is None else None
            if c is not None:
                c[0](stream, dev_us, ts_ms, dom, xyz)  # the consumer's callback: short, never re-enters the owner

    def _on_depth(self, n, ts_ms, dom, meta, units, intr, pixels, t1_ns=None) -> None:
        if "depth" not in self._first:
            self._first["depth"] = self._now_or_none()
        self.depth_scale = float(units)
        self._route("depth", ts_ms / 1000.0, pixels, str(dom))
        # counted with or without a ring (no camera_owner.yaml: no entry time, the owner's clock instead)
        self._count("depth", t1_ns if t1_ns is not None else self._now_or_none())
        if t1_ns is not None:
            self._to_ring("depth", t1_ns, n, ts_ms, dom, {"z16": pixels, "depth_scale": float(units),
                                                          "intrinsics": intr, "meta": meta})
            tap = self.depth_tap  # teleop console (d): the frame as the ring has it, read only by the display
            if tap is not None and self._lost_flag is None:
                try:
                    tap(t1_ns, pixels, n, ts_ms, float(units))
                except Exception:  # noqa: BLE001 -- a display's failure is the display's
                    pass

    def _on_color(self, n, ts_ms, dom, intr, extr, pixels, t1_ns=None) -> None:
        if "color" not in self._first:
            self._first["color"] = self._now_or_none()
        if t1_ns is not None:
            self._count("color", t1_ns)
            self._to_ring("color", t1_ns, n, ts_ms, dom, {"pixels": pixels, "intrinsics": intr, "extrinsics": extr})
            tap = self.color_tap
            if tap is not None and self._lost_flag is None:
                try:
                    tap(t1_ns, pixels, n, ts_ms, dom)
                except Exception:  # noqa: BLE001 -- a display's failure is the display's (teleop console (b))
                    pass

    def _entry(self, stream: str) -> int:
        """A ring callback's entry time; with the ring up it is read and registered in one ring step (Codex 5b-1
        round 4 P2-1), before that it is the owner's clock (the frame is left out as before_ring)."""
        ring = self.ring
        if ring is not None:
            return ring.enter(stream)
        return int(self._now())

    def _entry_abort(self, stream: str, t1_ns: int) -> None:
        """The callback entered at ``t1_ns`` failed before it reached the ring (Codex 5b-1 round 2 P2-1)."""
        ring = self.ring
        if ring is not None:
            ring.abort(stream, t1_ns)

    def _to_ring(self, stream, t1_ns, n, ts_ms, dom, payload) -> None:
        ring, start = self.ring, self.ring_start_ns
        if ring is None or start is None or t1_ns < start:  # entered before the ring existed: judged by entry
            self.before_ring += 1
            if ring is not None:
                ring.abort(stream, t1_ns)
            return
        ring.push(stream, t1_ns, n, ts_ms, str(dom), payload)  # the copy's end: read by the ring as it queues

    def _count(self, stream: str, t1_ns: int) -> None:
        r = self._received[stream]  # one SDK thread per stream writes its own entry
        r["frames"] += 1
        r["last_t1_ns"] = None if t1_ns is None else int(t1_ns)

    def expected_first(self) -> tuple:
        """The streams a started owner should deliver: gyro, accel, depth, and colour when it was opened."""
        return ("g", "a", "depth") + (("color",) if self.src.rgb is not None else ())

    def missing_first(self) -> list:
        """The expected streams that have not delivered a first sample or frame yet (#27)."""
        return [s for s in self.expected_first() if s not in self._first]

    def wait_first(self, timeout_s: float, *, clock=time.monotonic, sleep=time.sleep, poll_s: float = 0.05) -> list:
        """Wait up to ``timeout_s`` for every expected stream's first arrival; the ones still missing ([] = all
        came). A loss reported meanwhile ends the wait (the loss path owns it; what is missing is returned)."""
        end = clock() + float(timeout_s)
        while True:
            missing = self.missing_first()
            if not missing or self._lost_flag is not None or clock() >= end:
                return missing
            sleep(poll_s)

    def stream_counts(self) -> dict:
        """Per ring stream: frames received and the newest entry time (the ring's own counts merge the streams)."""
        return {s: dict(r) for s, r in self._received.items()}

    def loss_probe(self) -> str | None:
        """The loss's reason once one was reported, else None: one attribute read, never waits."""
        return self._lost_flag

    def _on_lost(self, reason: str) -> None:
        """The device's loss (Codex 5b-2 plan rounds 3-9). The probe is set first: the ring's and the IMU source's
        judgements read it themselves, so nothing below has to win a race for safety. Then the attached consumer is
        told (it takes only its own lock), the ring killed (its queue lock only), the take collectors failed under the
        guard and the ring drained -- each step reached whatever the one before raised."""
        self._lost_flag = self._lost_flag or reason
        at = self._loss_time()
        c = self._consumer
        try:
            if c is not None and c[1] is not None:
                c[1](reason)
        except Exception:  # noqa: BLE001 -- the consumer's failure never keeps the ring alive
            pass
        finally:
            ring = self.ring
            try:
                if ring is not None:
                    ring.kill(reason, at)
            finally:
                with self._guard:
                    self._lost = self._lost or reason
                    for col in self._active.values():
                        col.lost(reason)
                ring = self.ring
                if ring is not None:
                    ring.lost(reason, at)

    def imu_face(self) -> OwnerImuFace:
        """The face the IMU source takes (``start(on_sample, on_lost)``, ``stop()``, ``profile_info()``): it attaches a
        consumer to the owner its holder started and detaches it; it never starts or closes the owner."""
        return OwnerImuFace(self)

    def _attach(self, on_sample, on_lost) -> None:
        with self._guard:
            if not self._running:
                raise RuntimeError("the owner is not started (its holder starts it)")
            if self._consumer is not None:
                raise RuntimeError("an IMU consumer is already attached")
            self._consumer = (on_sample, on_lost)
            lost = self._lost_flag or self._lost
        if lost is not None and on_lost is not None:
            on_lost(lost)  # attached to a lost owner: final from the start

    def _detach(self) -> None:
        """The consumer removed. A loss whose probe is already set is told to the consumer removed here: the loss
        reads the consumer after it sets the probe, so a detach in between would otherwise drop the notice (Codex
        5b-2a round 2 P2). The notice is at least once -- ``ImuSource.lost`` counts a repeat as the same loss."""
        with self._guard:
            c, self._consumer = self._consumer, None
            lost = self._lost_flag
        if lost is not None and c is not None and c[1] is not None:
            try:
                c[1](lost)
            except Exception:  # noqa: BLE001 -- as in the loss itself: the consumer's failure stops nothing
                pass

    # --- life -----------------------------------------------------------------------------------------------------------
    def start(self) -> None:
        if self._started:
            raise RuntimeError("the owner is started once per run")
        self._started = self._running = True
        try:
            self.src.start(self._on_sample, on_depth=self._on_depth, on_lost=self._on_lost,
                           on_color=self._on_color if self.src.rgb is not None else None)
        except BaseException:
            self._running = False
            raise
        if self.camera is not None:
            try:  # the fingerprint is part of the start: its failure stops every stream (Codex 5b-1 round 1 P2)
                self._build_ring()
            except BaseException as exc:
                self._running, self.ring, self.ring_start_ns = False, None, None
                try:
                    self.src.stop()
                except Exception as e:  # noqa: BLE001 -- the start error stays the one raised; the lock stays
                    add_note(exc, f"camera_close_failed: {e}")
                raise
        if self.depth_scale is None:
            try:
                self.depth_scale = float(self.src.stereo.as_depth_sensor().get_depth_scale())
            except (RuntimeError, AttributeError):
                pass

    # --- 5b-1: the capture's fingerprint and the ring ------------------------------------------------------------------
    def capture_facts(self) -> dict:
        """What was actually opened (design 2.1): every stream's profile, the device, every option read back (and the
        manual exposure and gain of a module with auto exposure off), librealsense, the host and the image. Read once
        at the start: an approved run assumes no tool outside the device lock changes a sensor option while it runs
        (the project writes options only in the locked start path)."""
        src, rs = self.src, self.src.rs
        info = src.depth_profile_info()
        a = info["actual"]
        streams = {"depth": {"width": a["width"], "height": a["height"], "fps": a["fps"], "format": "z16"}}
        for sp in src.chosen or ():
            streams[str(sp.stream_type()).rsplit(".", 1)[-1]] = {"fps": int(sp.fps()),
                                                                 "format": str(sp.format()).rsplit(".", 1)[-1]}
        options = {"stereo": {n: o["read_back"] for n, o in info["options"].items()},
                   "stereo_manual": src.manual_exposure(src.stereo),
                   "motion": {n: o["read_back"] for n, o in src._options().items()}}
        if src.color_profile is not None:
            v = src.color_profile.as_video_stream_profile()
            streams["color"] = {"width": int(v.width()), "height": int(v.height()),
                                "fps": int(src.color_profile.fps()),
                                "format": str(src.color_profile.format()).rsplit(".", 1)[-1]}
            options["rgb"] = {n: o["read_back"] for n, o in src._color_options().items()}
            options["rgb_manual"] = src.manual_exposure(src.rgb)
        cap = info["capture"]
        return {"streams": streams, "device": {k: cap[k] for k in ("serial", "firmware", "usb", "backend")},
                "options": options, "librealsense": getattr(rs, "__version__", None),
                "host": self.host_id if self.host_id is not None else _host_id(),
                "image": self.image_id if self.image_id is not None else _image_id()}

    def depth_capture(self) -> dict:
        """The six facts depth.yaml timing.applies_to names, as opened."""
        info = self.src.depth_profile_info()
        a, cap = info["actual"], info["capture"]
        return {"serial": cap["serial"], "firmware": cap["firmware"], "usb": cap["usb"], "backend": cap["backend"],
                "profile": f"{a['width']}x{a['height']}@{a['fps']}", "settings_sha256": info["settings_sha256"]}

    def _build_ring(self) -> None:
        cam = self.camera
        facts = self.capture_facts()
        self.facts = facts
        self.profile_sha256 = profile_sha256(facts)
        # an unknown SDK, host, image or device fact is a capture nobody can have approved: the ring stays diagnostic
        # (a fingerprint over an unknown USB or backend matches whatever was plugged in; Codex 5b-2 plan round 2 P1)
        self.approvable = all(facts[k] is not None for k in ("librealsense", "host", "image")) \
            and all(_known(str(facts["device"].get(k) or "")) is not None
                    for k in ("serial", "firmware", "usb", "backend"))
        ok = self.approvable
        ring = FrameRing(
            depth_bound_ns=depth_bound_ns(self.depth_cfg, cam, self.depth_capture(), self.profile_sha256)
            if ok else None,
            color_bound_ns=color_bound_ns(cam, self.profile_sha256) if ok and self.src.rgb is not None else None,
            receive_gap_ns=int(round(self.depth_cfg.receive_gap_s * 1e9)), capacity=cam.ring_capacity,
            queue_max=cam.queue_max, color_pair_max_ns=int(round(cam.color_pair_max_s * 1e9)),
            camera_generation=1, profile_sha256=self.profile_sha256, mount_record=self.mount_record,
            clock=lambda: int(self._now()), loss_probe=self.loss_probe,
            # no approved depth bound: the frames kept as provisional under depth.yaml's provisional bound, for the
            # operating recognition's still observation only (feed plan 7); the IMU timing approval is not read here
            provisional_depth_bound_ns=int(round(float(self.depth_cfg.provisional_delay_bound_s) * 1e9))
            if self.provisional_ring else None)
        self.ring = ring
        # read after the ring is published: a callback entered before this cannot reach it (Codex 5b-1 round 2 P3)
        self.ring_start_ns = int(self._now())
        lost = self._lost_flag or self._lost  # read after publication: a loss meanwhile is seen by one side or both
        if lost is not None:
            self.ring.lost(lost, self._loss_time())

    def close(self) -> None:
        """Stop and close both streams; a failure is raised and the lock stays (something may still stream).
        The ring ends first: no token of a closed owner commits."""
        with self._guard:
            self._running = False
            for c in self._active.values():
                c.fail("owner_closed", "the owner was closed during the take")
            self._active.clear()
        ring = self.ring
        ring_error = None
        try:
            if ring is not None:
                try:
                    ring.lost("owner_closed", self._loss_time())
                except Exception as e:  # noqa: BLE001 -- the sensors are stopped all the same (round 5 P2)
                    ring_error = e
        finally:  # an interrupt while ending the ring still kills its token and stops the sensors (rounds 6-7)
            try:
                if ring is not None:
                    ring.kill("owner_closed")
            finally:
                try:
                    self.src.stop()
                except Exception as e:
                    if ring_error is not None:
                        add_note(e, f"ring_end_failed: {ring_error}")
                    raise
        if ring_error is not None:
            raise ring_error

    def _now_or_none(self):
        return self._loss_time()

    def _loss_time(self):
        """The loss's time, or None if the clock fails: the ring ends either way (Codex 5b-1 round 6 P2)."""
        try:
            return int(self._now())
        except Exception:  # noqa: BLE001
            return None

    def stationary_samples(self, stream: str, n: int, *, timeout_s: float):
        """The first ``n`` samples from now of ``stream``: accel as an (n, 3) array in m/s^2, depth as a list of Z16
        arrays. Refused (``StationaryRefused``) on a gap, a clock anomaly, the device lost or too few in time."""
        if stream not in STREAMS:
            raise ValueError(f"stream {stream!r} not in {STREAMS}")
        items, _span = self._take(stream, StationaryCollector(n=n, gap_s=self.gap_s[stream]), timeout_s)
        return np.asarray(items, float) if stream == "accel" else items

    def stationary_window(self, stream: str, *, span_s: float, min_share: float, timeout_s: float):
        """Every sample until the device time has run ``span_s`` from the first, at least ``min_share`` of what the
        opened rate gives in that span (accel only). Returns (the (k, 3) array, the span in seconds)."""
        if stream != "accel":
            raise ValueError("a window take is defined for accel (the opened rate)")
        min_n = math.ceil(min_share * span_s * self.accel_hz)
        c = StationaryCollector(span_s=span_s, min_n=min_n, gap_s=self.gap_s[stream])
        items, span = self._take(stream, c, timeout_s)
        return np.asarray(items, float), span

    def _take(self, stream: str, c: StationaryCollector, timeout_s: float):
        with self._guard:
            if not self._running:
                raise RuntimeError("the owner is not started")
            if stream in self._active:
                raise RuntimeError(f"a {stream} take is already running")
            if self._lost is not None:
                raise StationaryRefused("device_lost", self._lost)
            self._active[stream] = c
        try:
            c.wait(timeout_s)
        finally:
            with self._guard:
                self._active.pop(stream, None)
                lost = self._lost
        if lost is not None:  # decided before the result is read: refused even if the take had filled
            c.lost(lost)
        return c.result(), c.span


class OwnerImuFace:
    """The IMU device face of a started ``D435iOwner`` (5b-2a): ``start_real_imu`` and ``real_observe`` take it as
    they take ``imu_record.RealSenseSource``. Attaching is all it does: the owner's holder starts and closes it."""

    def __init__(self, owner: D435iOwner) -> None:
        self.owner = owner

    def start(self, on_sample, on_lost=None) -> None:
        self.owner._attach(on_sample, on_lost)  # noqa: SLF001

    def stop(self) -> None:
        self.owner._detach()  # noqa: SLF001

    def loss_probe(self) -> str | None:
        """The owner's lock-free loss probe (5b-2b: the operating ``ImuSource`` reads it)."""
        return self.owner.loss_probe()

    def profile_info(self) -> dict:
        o = self.owner
        return {**o.src.profile_info(),
                "owner": {"serial": o.serial, "profile_sha256": o.profile_sha256, "approvable": o.approvable}}


class OwnerHold:
    """The holder's side of one owner (5b-2a, design 2.1): the per-serial lock taken before the owner was built, the
    owner, and the one rule for letting go -- the lock is released exactly when nothing can be streaming: never
    started, or after a ``close()`` that returned. A close that raised keeps it (the process end frees it)."""

    def __init__(self, owner: D435iOwner, lock) -> None:
        self.owner, self.lock = owner, lock
        self.started = False

    def start(self) -> None:
        self.started = True  # set first: a start interrupted inside the SDK is closed too
        self.owner.start()

    def close(self) -> None:
        if self.started:
            self.owner.close()  # raises on a failed stop / close: the lock stays
        if self.lock is not None:  # None: handed on across a #27 reset (reset_and_rehold)
            self.lock.release()


def hold_d435i(depth_cfg, camera, *, accel_hz: int, gyro_hz: int, accel_gap_s: float, rs=None,
               now_ns=time.monotonic_ns, host_id: str | None = None, image_id: str | None = None,
               provisional_ring: bool = False, colour: bool | None = None, keep=None) -> OwnerHold:
    """Lock the first device's serial, then build its owner with that lock (nothing written to the device until
    ``start``). ``camera``: ``camera_owner.yaml``'s config, or None (no file: no ring, no colour -- diagnostic only);
    colour opens when its ``color.enabled`` says so, the motion rates are ``imu.yaml``'s -- the same at every entry
    point, so an observed capture and an operating one differ only where the device does. ``colour`` overrides that
    for the teleop console's picture only (teleop console (b): display, never an approved capture; the fingerprint
    then differs from any observed one). A busy serial raises ``CameraBusy``; an owner that cannot be built releases
    the lock and raises. ``keep``: ``(serial, lock)`` after a #27 reset -- the device of that serial (not the first
    listed), under the lock already held across the reset."""
    if rs is None:
        import pyrealsense2 as rs
    try:
        devices = rs.context().query_devices()
        if len(devices) == 0:
            raise RuntimeError("camera_open_failed: no RealSense device found")
    except BaseException:
        if keep is not None and keep[1] is not None:
            keep[1].release()  # the lock held across a #27 reset goes with the failure (Codex #27 r2 P2-3)
        raise
    if keep is None:
        dev = devices[0]  # this device object is locked and opened: the list is not read again (Codex review 1 P2)
        lock = DeviceLock(str(dev.get_info(rs.camera_info.serial_number))).acquire()
    else:
        serial, lock = keep
        same = [d for d in devices if str(d.get_info(rs.camera_info.serial_number)) == str(serial)]
        if not same:
            if lock is not None:
                lock.release()
            raise RuntimeError(f"camera_open_failed: {serial} not listed after the reset")
        dev = same[0]
    try:
        owner = D435iOwner(depth_cfg=depth_cfg, accel_gap_s=accel_gap_s, depth_gap_s=depth_cfg.receive_gap_s,
                           gyro_hz=gyro_hz, accel_hz=accel_hz, rs=rs, lock=lock, now_ns=now_ns, camera=camera,
                           colour=bool(camera is not None and (camera.color_enabled if colour is None
                                                               else colour)), host_id=host_id,
                           image_id=image_id, device=dev, provisional_ring=provisional_ring)
    except BaseException:
        if lock is not None:
            lock.release()
        raise
    return OwnerHold(owner, lock)


# --- #27: one hardware reset when a stream never starts (session start only) ------------------------------------------
FIRST_SAMPLE_S = 3.0   # a started owner's every stream delivers its first sample / frame within this (normally < 1 s)
RESET_GONE_S = 5.0     # after hardware_reset the device leaves the bus within this (not seen leaving: waited out)
RESET_BACK_S = 15.0    # ... and is listed again within this
RESET_POLL_S = 0.25


class CameraResetFailed(RuntimeError):
    """The hardware reset could not be made or the device did not come back (``camera_reset_failed:<why>``)."""


class ResetSkipped(RuntimeError):
    """The owner was closed for a reset that did not go ahead (``go`` gave a reason): its lock released."""


def _sdk(what: str, fn):
    """An SDK call during the reset: any error is the reset's (``CameraResetFailed``), never a generic exception."""
    try:
        return fn()
    except CameraResetFailed:
        raise
    except Exception as exc:  # noqa: BLE001
        raise CameraResetFailed(f"camera_reset_failed: {what} {type(exc).__name__}: {exc}") from exc


def reset_device(serial: str, *, rs=None, gone_s: float = RESET_GONE_S, back_s: float = RESET_BACK_S,
                 clock=time.monotonic, sleep=time.sleep, poll_s: float = RESET_POLL_S, issue_ok=None) -> dict:
    """``hardware_reset`` the device of ``serial`` -- its owner closed, its lock still held by the caller -- then wait
    for evidence that it left the bus (the context's devices-changed callback naming it removed, or a poll of that
    same context not listing it) and for it to be listed again. Returns the timings; raises ``CameraResetFailed`` when
    it is not listed, an SDK call fails, it is never seen leaving within ``gone_s`` (Codex #27 r1 P2-4: the same
    device still listed is not a reset), or it does not come back within ``back_s``. ``issue_ok()``: asked right
    before the reset command is sent (Codex #27 r3 P2-1: a caller that gave up meanwhile sends nothing) -- False raises
    ``ResetSkipped``."""
    if rs is None:
        import pyrealsense2 as rs
    ctx = _sdk("context", rs.context)
    removed = threading.Event()

    def sn(d):
        return str(d.get_info(rs.camera_info.serial_number))

    devs = _sdk("query_devices", lambda: [d for d in ctx.query_devices() if sn(d) == serial])
    if not devs:
        raise CameraResetFailed(f"camera_reset_failed: {serial} not listed")
    dev = devs[0]

    def changed(info):  # the SDK's thread: one flag, never raises
        try:
            if info.was_removed(dev):
                removed.set()
        except Exception:  # noqa: BLE001
            pass

    _sdk("set_devices_changed_callback", lambda: ctx.set_devices_changed_callback(changed))
    if issue_ok is not None and not issue_ok():
        raise ResetSkipped("past_deadline")
    t0 = clock()
    _sdk("hardware_reset", dev.hardware_reset)

    def listed() -> bool:
        return _sdk("query_devices", lambda: any(sn(d) == serial for d in ctx.query_devices()))

    gone = None
    while clock() - t0 < gone_s:
        if removed.is_set() or not listed():
            gone = clock() - t0
            break
        sleep(poll_s)
    if gone is None:
        raise CameraResetFailed(f"camera_reset_failed: {serial} never seen leaving within {gone_s:g} s")
    t1 = clock()
    while clock() - t1 < back_s:
        if listed():
            return {"gone_s": gone, "back_s": clock() - t0}
        sleep(poll_s)
    raise CameraResetFailed(f"camera_reset_failed: {serial} not back within {back_s:g} s")


def reset_and_rehold(hold: OwnerHold, rehold, *, reset=reset_device, go=None, reset_done=None,
                     issue_ok=None) -> tuple[OwnerHold, dict]:
    """#27 (lead 2026-12-07): the started ``hold`` whose streams did not all start has its owner closed -- the serial's
    lock kept across the reset, so no other camera tool takes the device in between (Codex #27 r1 P2-5); a close that
    raises is raised, nothing reset, the lock left on ``hold`` -- then ``go(owner)`` is asked, after the close (a loss
    reported during it, a deadline passed meanwhile: Codex #27 r2 P2-2/P2-4): None resets, a reason raises
    ``ResetSkipped`` with the lock released. The device is then hardware-reset and waited for (``reset_done()`` once
    that call returned, whatever it did) and a fresh hold built by ``rehold(serial, lock)`` on that same serial (a new
    owner; not started). Any failure after the close releases the lock (idempotent: a rebuild that released it already
    is fine) and raises. Session start only: never on a running session's loss (that path's, final)."""
    serial, lock = str(hold.owner.serial), hold.lock  # read before the close
    if hold.started:
        hold.owner.close()
    hold.started = False
    hold.lock = None  # the lock goes on with the new hold; the old one releases nothing more
    try:
        why = None if go is None else go(hold.owner)
        if why is not None:
            raise ResetSkipped(str(why))
        try:
            info = reset(serial) if issue_ok is None else reset(serial, issue_ok=issue_ok)
        finally:
            if reset_done is not None:
                reset_done()
        return rehold(serial, lock), info
    except BaseException:
        if lock is not None:
            lock.release()
        raise


def _machine_id() -> str | None:
    try:
        with open("/etc/machine-id", encoding="ascii") as f:
            return f.read().strip() or None
    except OSError:
        return None


def _host_id() -> str | None:
    """The host: in a container the launcher's verified ``FORKLIFT_HOST_ID`` (machine part; the container's own
    machine-id names the image, not the computer), else /etc/machine-id."""
    if in_container():
        return _known(os.environ.get("FORKLIFT_HOST_ID", "").split("/")[0])
    return _machine_id()


def _image_id() -> str | None:
    """The image, one source per run kind (Codex 5b-1 round 2 P3): in a container the launcher's
    ``FORKLIFT_IMAGE_ID`` (set by the operating launcher, 5b-2; absent or ``unknown`` -- unapprovable); outside one
    the host install itself (``host``), whatever an inherited environment says."""
    if in_container():
        return _known(os.environ.get("FORKLIFT_IMAGE_ID", ""))
    return "host"


def _known(value: str) -> str | None:
    v = value.strip()
    return None if not v or v.startswith("unknown") else v


__all__ = ["CameraLockRefused", "CameraResetFailed", "D435iOwner", "FIRST_SAMPLE_S", "STREAMS", "StationaryRefused",
           "ResetSkipped", "reset_and_rehold", "reset_device"]
