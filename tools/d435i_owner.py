"""The D435i's one owner (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1; 5a part).

``D435iOwner`` opens the motion module and the depth stream on one device object (``depth_device
.RealSenseDepthSource``) under the per-serial device lock -- its own, or one the caller already holds (``lock``:
``tools/real_calibrate.py`` keeps it over the take and the configuration write, then releases it). Making it writes
nothing; ``start()`` takes the lock before any option. The device is not reopened in a run and its loss is final.

The stationary calibration face ``stationary_samples(stream, n, timeout_s)``: with the truck and the lift standing
still the result does not depend on when a sample was taken, so no delay bound is needed -- but the take must be
unbroken: a receive gap, a device time going back or repeating, or the device lost throws it away
(``StationaryRefused``; ``sensors/stationary``). The colour stream, the frame ring and the operating faces come in 5b.
"""

from __future__ import annotations

import threading
import time

import numpy as np
from depth_device import RealSenseDepthSource

from forklift_core.sensors.device_lock import CameraLockRefused
from forklift_core.sensors.stationary import StationaryCollector, StationaryRefused

STREAMS = ("accel", "depth")


class D435iOwner:
    def __init__(self, *, depth_cfg, accel_gap_s: float, depth_gap_s: float, gyro_hz: int = 200,
                 accel_hz: int = 200, rs=None, lock=None, now_ns=time.monotonic_ns) -> None:
        self.src = RealSenseDepthSource(depth=depth_cfg, motion=True, gyro_hz=gyro_hz, accel_hz=accel_hz, rs=rs,
                                        lock=lock)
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

    # --- SDK callbacks (its threads): never raise, never wait ---------------------------------------------------------
    def _route(self, stream: str, device_time: float, payload) -> None:
        with self._guard:
            c = self._active.get(stream) if self._running else None  # after close: dropped
        if c is not None:
            c.add(float(device_time), self._now(), payload)

    def _on_sample(self, stream, dev_us, ts_ms, dom, xyz) -> None:
        if stream == "a":
            self._route("accel", ts_ms, tuple(float(v) for v in xyz))

    def _on_depth(self, n, ts_ms, dom, meta, units, intr, pixels) -> None:
        self.depth_scale = float(units)
        self._route("depth", ts_ms, pixels)

    def _on_lost(self, reason: str) -> None:
        with self._guard:
            self._lost = self._lost or reason
            active = list(self._active.values())
        for c in active:
            c.lost(reason)

    # --- life -----------------------------------------------------------------------------------------------------------
    def start(self) -> None:
        if self._running:
            raise RuntimeError("the owner is started once per run")
        self._running = True
        try:
            self.src.start(self._on_sample, on_depth=self._on_depth, on_lost=self._on_lost)
        except BaseException:
            self._running = False
            raise
        if self.depth_scale is None:
            try:
                self.depth_scale = float(self.src.stereo.as_depth_sensor().get_depth_scale())
            except (RuntimeError, AttributeError):
                pass

    def close(self) -> None:
        """Stop and close both streams; a failure is raised and the lock stays (something may still stream)."""
        with self._guard:
            self._running = False
            self._active.clear()
        self.src.stop()

    def stationary_samples(self, stream: str, n: int, *, timeout_s: float):
        """The first ``n`` samples from now of ``stream``: accel as an (n, 3) array in m/s^2, depth as a list of Z16
        arrays. Refused (``StationaryRefused``) on a gap, a clock anomaly, the device lost or too few in time."""
        if stream not in STREAMS:
            raise ValueError(f"stream {stream!r} not in {STREAMS}")
        c = StationaryCollector(n=n, gap_s=self.gap_s[stream])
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
        items = c.result()
        return np.asarray(items, float) if stream == "accel" else items


__all__ = ["CameraLockRefused", "D435iOwner", "STREAMS", "StationaryRefused"]
