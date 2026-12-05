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

from forklift_core.sensors.camera_owner_cfg import color_bound_ns, depth_bound_ns, profile_sha256
from forklift_core.sensors.depth_cfg import mount_record as depth_mount_record
from forklift_core.sensors.device_lock import CameraLockRefused, in_container
from forklift_core.sensors.frame_ring import FrameRing
from forklift_core.sensors.stationary import StationaryCollector, StationaryRefused

STREAMS = ("accel", "depth")


class D435iOwner:
    def __init__(self, *, depth_cfg, accel_gap_s: float, depth_gap_s: float, gyro_hz: int = 200,
                 accel_hz: int = 200, rs=None, lock=None, now_ns=time.monotonic_ns, camera=None,
                 colour: bool = False, host_id: str | None = None, image_id: str | None = None,
                 mount_record: str | None = None) -> None:
        # 5b-1: ``camera`` (camera_owner.yaml's config) builds the frame ring after the start; ``colour`` opens its
        # colour profile beside depth. Without ``camera`` the owner is the 5a one (no ring, no colour)
        if colour and camera is None:
            raise ValueError("the colour stream needs camera_owner.yaml's config")
        self.camera, self.depth_cfg = camera, depth_cfg
        self.src = RealSenseDepthSource(depth=depth_cfg, motion=True, gyro_hz=gyro_hz, accel_hz=accel_hz, rs=rs,
                                        lock=lock, color=camera.color if colour else None,
                                        entry_clock=self._entry if camera is not None else None,
                                        entry_abort=self._entry_abort if camera is not None else None)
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
        self._running = False
        self.depth_scale: float | None = None

    @property
    def serial(self) -> str:
        return str(self.src.dev.get_info(self.src.rs.camera_info.serial_number))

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
        if stream == "a":
            self._route("accel", ts_ms / 1000.0, tuple(float(v) for v in xyz), str(dom))

    def _on_depth(self, n, ts_ms, dom, meta, units, intr, pixels, t1_ns=None) -> None:
        self.depth_scale = float(units)
        self._route("depth", ts_ms / 1000.0, pixels, str(dom))
        if t1_ns is not None:
            self._to_ring("depth", t1_ns, n, ts_ms, dom, {"z16": pixels, "depth_scale": float(units),
                                                          "intrinsics": intr, "meta": meta})

    def _on_color(self, n, ts_ms, dom, intr, extr, pixels, t1_ns=None) -> None:
        if t1_ns is not None:
            self._to_ring("color", t1_ns, n, ts_ms, dom, {"pixels": pixels, "intrinsics": intr, "extrinsics": extr})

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

    def _on_lost(self, reason: str) -> None:
        with self._guard:
            self._lost = self._lost or reason
            for c in self._active.values():
                c.lost(reason)
        ring = self.ring
        if ring is not None:
            ring.lost(reason, self._loss_time())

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
        self.profile_sha256 = profile_sha256(facts)
        # an unknown SDK, host or image is a capture nobody can have approved: the ring stays diagnostic
        self.approvable = all(facts[k] is not None for k in ("librealsense", "host", "image"))
        ok = self.approvable
        ring = FrameRing(
            depth_bound_ns=depth_bound_ns(self.depth_cfg, cam, self.depth_capture(), self.profile_sha256)
            if ok else None,
            color_bound_ns=color_bound_ns(cam, self.profile_sha256) if ok and self.src.rgb is not None else None,
            receive_gap_ns=int(round(self.depth_cfg.receive_gap_s * 1e9)), capacity=cam.ring_capacity,
            queue_max=cam.queue_max, color_pair_max_ns=int(round(cam.color_pair_max_s * 1e9)),
            camera_generation=1, profile_sha256=self.profile_sha256, mount_record=self.mount_record,
            clock=lambda: int(self._now()))
        self.ring = ring
        # read after the ring is published: a callback entered before this cannot reach it (Codex 5b-1 round 2 P3)
        self.ring_start_ns = int(self._now())
        if self._lost is not None:
            self.ring.lost(self._lost, self._loss_time())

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


__all__ = ["CameraLockRefused", "D435iOwner", "STREAMS", "StationaryRefused"]
