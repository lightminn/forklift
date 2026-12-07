"""The teleop console's scan points and local grid (teleop console (a), plan 2026-12-07-teleop-console-scan-grid).

The bridge's control cycle hands one ``Offer`` per cycle -- references the scan permit already holds (the last scan
placed into its layer, the layer's snapshot, the layer generation) -- by replacing a single slot: no lock, no wait, no
copy on the control thread. A daemon worker reads the slot on its own period, packs the scan (the laser pose = the
rear-axle pose the scan was placed at composed with the mount) and the grid (at most 1 Hz, rows of y) and puts them in
the console's ``MediaStore``.

Display only: a failure in packing turns this display off for the session -- the grid withdrawn, the scan dropped, one
``display_off`` event for the bridge's note and record -- and the drive never sees it. A layer restart (odometry break)
withdraws the old grid and drops the old scan; a scan older than 1 s is dropped and a grid with no scan placed for 3 s
is withdrawn, so nothing stale stays on the page."""

from __future__ import annotations

import math
import queue
import threading
import time
from dataclasses import dataclass

import numpy as np

from console.live.server import grid_item, scan_item

FRAME = "odom"  # the scan permit's odometry frame: state.pose, the scan and the grid all in it (profile.frameAgreement)
SCAN_STALE_S = 1.0
GRID_STALE_S = 3.0
GRID_PERIOD_S = 1.0
UNIFORM_TOL_RAD = 1e-6


@dataclass(frozen=True)
class Offer:
    scan: tuple | None  # (t_scan_s, rear pose (x, y, yaw), angles, ranges, generation) -- ScanPermit.shown_scan
    snapshot: object | None  # the layer's snapshot (.state x by y, .resolution_m, .origin_x_m, .origin_y_m)
    generation: int
    now_ns: int


class ConsoleMedia:
    def __init__(self, store, *, epoch: int, mount, range_max_m: float) -> None:
        self.store, self.epoch = store, int(epoch)
        self.mount = tuple(float(v) for v in mount)
        self.range_max_m = float(range_max_m)
        self._slot: Offer | None = None
        self.off: str | None = None
        self.counts = {"scan": 0, "grid": 0, "scan_nonuniform": 0, "withdrawn": 0}
        self._events: queue.SimpleQueue = queue.SimpleQueue()
        self._gen: int | None = None
        self._scan_t: float | None = None
        self._scan_shown = False
        self._grid_ns: int | None = None
        self._grid_withdrawn = False
        self._seq = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ---------------------------------------------------------------- the control thread
    def offer(self, offer: Offer) -> None:
        """The cycle's one call: replaces the slot (the latest wins), nothing else."""
        self._slot = offer

    def take_events(self) -> list:
        out = []
        while True:
            try:
                out.append(self._events.get_nowait())
            except queue.Empty:
                return out

    # ---------------------------------------------------------------- the worker
    def start(self, period_s: float = 0.05) -> None:
        def loop() -> None:
            while not self._stop.wait(period_s):
                self.step(time.monotonic_ns())

        self._thread = threading.Thread(target=loop, name="teleop-console-media", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)

    def step(self, now_ns: int) -> None:
        if self.off is not None:
            return
        o = self._slot
        if o is None:
            return
        try:
            self._process(o, int(now_ns))
        except Exception as exc:  # noqa: BLE001 -- display only: any failure turns this display off, never the drive
            self._turn_off(f"{type(exc).__name__}: {exc}")

    def _next(self) -> int:
        self._seq += 1
        return self._seq

    def _process(self, o: Offer, now_ns: int) -> None:
        if self._gen is not None and o.generation != self._gen:
            self._clear("layer_restart")
            self._scan_t, self._grid_ns = None, None
        self._gen = o.generation
        sc = o.scan if o.scan is not None and o.scan[4] == o.generation else None
        if sc is not None and sc[0] != self._scan_t:
            self._scan_t = sc[0]
            self._put_scan(sc, now_ns)
        placed_ns = None if sc is None else int(round(float(sc[0]) * 1e9))
        if self._scan_shown and (placed_ns is None or now_ns - placed_ns > SCAN_STALE_S * 1e9):
            self.store.drop("scan")
            self._scan_shown = False
        if placed_ns is None or now_ns - placed_ns > GRID_STALE_S * 1e9:
            self._withdraw("no_recent_scan")
        elif o.snapshot is not None and (self._grid_ns is None or now_ns - self._grid_ns >= GRID_PERIOD_S * 1e9):
            self._put_grid(o.snapshot, o.generation, now_ns)

    def _put_scan(self, sc: tuple, now_ns: int) -> None:
        t, pose, angles, ranges, _gen = sc
        a = np.asarray(angles, dtype=float)
        if a.ndim != 1 or len(a) < 2:
            self.counts["scan_nonuniform"] += 1
            return
        d = np.diff(a)
        inc = float(np.median(d))
        if not np.allclose(d, inc, rtol=0.0, atol=UNIFORM_TOL_RAD):
            self.counts["scan_nonuniform"] += 1  # the console's scan frame is angle_min + i * increment
            return
        x, y, yaw = (float(v) for v in pose)
        mx, my, _mz, myaw = self.mount
        c, s = math.cos(yaw), math.sin(yaw)
        laser = {"x_m": x + c * mx - s * my, "y_m": y + s * mx + c * my, "yaw_rad": yaw + myaw}
        stamp = int(round(float(t) * 1e9))
        item = scan_item(np.asarray(ranges, dtype=float).tolist(), float(a[0]), inc, self.range_max_m, laser,
                         session_epoch=self.epoch, frame=FRAME, age_s=max(0.0, (now_ns - stamp) / 1e9))
        item["stamp_ns"] = stamp  # the server sends the age as of each send (media_head)
        self.store.put("scan", self._next(), item)
        self._scan_shown = True
        self.counts["scan"] += 1

    def _put_grid(self, snap, generation: int, now_ns: int) -> None:
        state = snap.state
        cells = np.ascontiguousarray(state.T).astype(np.uint8)  # rows of y, as the console reads
        item = grid_item(cells.tobytes(), int(state.shape[0]), int(state.shape[1]), float(snap.resolution_m),
                         (float(snap.origin_x_m), float(snap.origin_y_m)), session_epoch=self.epoch, frame=FRAME,
                         correction_version=int(generation))
        self.store.put("grid", self._next(), item)
        self._grid_ns = now_ns
        self._grid_withdrawn = False
        self.counts["grid"] += 1

    def _withdraw(self, reason: str) -> None:
        if self._grid_withdrawn:
            return
        head = {"t": "grid", "session_epoch": self.epoch, "frame": FRAME, "withdrawn": True, "reason": reason}
        self.store.put("grid", self._next(), {"head": head, "body": b""})
        self._grid_withdrawn = True
        self._grid_ns = None
        self.counts["withdrawn"] += 1

    def _clear(self, reason: str) -> None:
        self.store.drop("scan")
        self._scan_shown = False
        self._withdraw(reason)

    def _turn_off(self, why: str) -> None:
        self.off = why
        try:
            self._clear("display_off")
        except Exception:  # noqa: BLE001 -- the store itself failed: nothing more to clear
            pass
        self._events.put({"t": "display_off", "what": "scan_grid", "why": why})
