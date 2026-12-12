"""The teleop console's scan points and local grid (teleop console (a), plan 2026-12-07-teleop-console-scan-grid).

The bridge's control cycle hands one ``Offer`` per cycle -- references the scan permit already holds (the last scan
placed into its layer, the layer's snapshot, the layer generation) -- by replacing a single slot: no lock, no wait, no
copy on the control thread. A daemon worker reads the slot on its own period, packs the scan (the laser pose = the
rear-axle pose the scan was placed at composed with the mount) and the grid (at most 1 Hz, rows of y) and puts them in
the console's ``MediaStore``.

Display only: a failure in packing turns this display off for the session -- the grid withdrawn, the scan dropped, one
``display_off`` event for the bridge's note and record -- and the drive never sees it. A layer restart (odometry break)
withdraws the old grid and drops the old scan; a scan older than 1 s is dropped and a grid with no scan placed for 3 s
is withdrawn, so nothing stale stays on the page.

Teleop console (c) (plan 2026-12-07-teleop-console-site-map): with a survey map attached (``attach_site``, from the
loader thread) the worker places the truck on it by start-referenced odometry -- ``map_from_odom = rear_from_base(start,
rear offset) o inverse(anchor)``, the anchor being the permit's first history pose -- for as long as the permit's
history never restarts and no hold starts. One view at a time: ``view = (frame, source, gen, map_from_odom)``,
published whole by the worker; in the map view the scan is placed in ``"map"`` and the local grid (``odom``, rotated
against the map) is withdrawn ``map_view``; every scan and grid head carries the ``view_gen`` it was placed under, and
the page draws only those of the state's ``view.gen``. A failure of the map placement turns only the site map off."""

from __future__ import annotations

import math
import queue
import threading
import time
from dataclasses import dataclass

import numpy as np

from console.live.server import grid_item, scan_item
from forklift_core.localization.slam_pose import compose, invert
from forklift_core.localization.start_reloc import rear_from_base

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
    # teleop console (c): the permit's placement inputs (ScanPermit.anchor / anchor_restarts / restarts / hold)
    anchor: tuple | None = None
    anchor_restarts: int | None = None
    restarts: int = 0
    hold: bool = False
    anchor_frozen: bool = False  # the truck has been armed: the anchor no longer follows a restart


ODOM_VIEW = ("odom", "odom", 0, None, None)
SLAM_FRESH_S = 1.0  # teleop console f-2: a SLAM place older than this is not taken (teleop_slam.FRESH_S)


class ConsoleMedia:
    def __init__(self, store, *, epoch: int, mount, range_max_m: float) -> None:
        self.store, self.epoch = store, int(epoch)
        self.rear_offset_m: float | None = None  # set with the site, in the loader thread
        self._site = None  # the session's SiteMap (tools/teleop_site_map), set once by the loader thread
        self.site_off: str | None = None
        # (frame, source, gen, map_from_odom, the permit's restarts it holds for): replaced whole by the worker only
        self.view: tuple = ODOM_VIEW
        self._place: tuple | None = None
        self._place_restarts: int | None = None
        self._place_ended: str | None = None
        # f-2: the live SLAM thread (tools/teleop_slam.LiveSlam) or None; read here only through ``.published`` --
        # ``(map <- permit odometry, handed-over host ns, the permit's restarts)`` or None, replaced whole there
        self.slam = None
        self._slam_on = False
        self._dead_gen: int | None = None  # the control thread's own latch: that map view's placement is over
        self.mount = tuple(float(v) for v in mount)
        self.range_max_m = float(range_max_m)
        self._slot: Offer | None = None
        self.off: str | None = None
        self.counts = {"scan": 0, "grid": 0, "scan_nonuniform": 0, "withdrawn": 0}
        self._scan_seq, self._scan_seq_t = 0, None  # the scan media's own numbering (head scan_id) and its scan's time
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

    def placed_pose(self, pose: dict | None, restarts: int = 0, hold: bool = False) -> tuple:
        """``(pose, view)`` for the state message, both from one read of the published view: the permit's ``odom``
        pose as it is, or composed into ``"map"`` in the map view (three multiplications, no lock). The permit's own
        ``restarts`` / ``hold`` of this cycle are checked here too, so a pose after a history restart is never sent on
        the old placement while the worker has not seen it yet -- or never will, once its display is off (Codex impl
        r1 P2-2): that view is over for good (latched), and the state says the odom view the worker switches to."""
        frame, source, gen, place, place_restarts = self.view
        slam = self.slam
        if source == "slam" and (self.off is not None or slam is None or slam.published is None
                                 or getattr(getattr(slam, "inputs", None), "broken", False)):
            # f-2: a SLAM place is kept fresh only by the worker -- with the worker off it is not used any longer, nor
            # once SLAM ended or a break came in on this cycle (impl review r3 P2-1), before the worker has seen it;
            # (c)'s start placement, when still valid, before the odom view (plan f-2 6's order)
            c_place, c_restarts = self._place, self._place_restarts
            gen += 1
            if c_place is not None and self._place_ended is None and gen != self._dead_gen:
                frame, source, place, place_restarts = "map", "start_odometry", c_place, c_restarts
            else:
                self._dead_gen = gen  # over for good, as a placement ended below (the same gen it gives then)
                return (None if pose is None else dict(pose, source="odom")), {"frame": "odom", "source": "odom",
                                                                                "gen": gen + 1}
        if place is not None and (gen == self._dead_gen or restarts != place_restarts or hold):
            self._dead_gen = gen
            return (None if pose is None else dict(pose, source="odom")), {"frame": "odom", "source": "odom",
                                                                            "gen": gen + 1}
        view = {"frame": frame, "source": source, "gen": gen}
        if pose is None or place is None:
            return (None if pose is None else dict(pose, source=source)), view
        x, y, yaw = compose(place, (pose["x_m"], pose["y_m"], pose["yaw_rad"]))
        return dict(pose, x_m=x, y_m=y, yaw_rad=yaw, frame="map", source=source), view

    @property
    def site(self):
        """The session's SiteMap once the loader attached it (the SLAM thread launches on it), else None."""
        return self._site

    def site_declaration(self) -> dict | None:
        site = self._site
        return None if site is None or self.site_off is not None else site.declaration()

    # ---------------------------------------------------------------- the loader thread
    def attach_site(self, site, rear_offset_m: float) -> None:
        """The loader thread's one call: the rear offset (read there from the chassis, never on the start path; Codex
        impl r1 P2-1), then the map."""
        offset = float(rear_offset_m)
        if not math.isfinite(offset):
            raise ValueError("the site map placement needs a finite rear offset")
        self.rear_offset_m = offset
        self._site = site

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
        if self._site is not None and self.site_off is None:
            try:
                self._update_view(o, now_ns)
            except Exception as exc:  # noqa: BLE001 -- only the site map goes off; the scan and grid stay
                self._site_turn_off(f"{type(exc).__name__}: {exc}")
        sc = o.scan if o.scan is not None and o.scan[4] == o.generation else None
        if sc is not None and sc[0] != self._scan_t:
            self._scan_t = sc[0]
            self._put_scan(sc, now_ns)
        placed_ns = None if sc is None else int(round(float(sc[0]) * 1e9))
        if self._scan_shown and (placed_ns is None or now_ns - placed_ns > SCAN_STALE_S * 1e9):
            self.store.drop("scan")
            self._scan_shown = False
        if self.view[0] == "map":
            self._withdraw("map_view")  # the local grid is odom, rotated against the map: not drawn in the map view
        elif placed_ns is None or now_ns - placed_ns > GRID_STALE_S * 1e9:
            self._withdraw("no_recent_scan")
        elif o.snapshot is not None and (self._grid_ns is None or now_ns - self._grid_ns >= GRID_PERIOD_S * 1e9):
            self._put_grid(o.snapshot, o.generation, now_ns)

    # ---------------------------------------------------------------- the survey map placement (c)
    def _update_view(self, o: Offer, now_ns: int | None = None) -> None:
        site = self._site
        if self._place_ended is None:
            if self._place is None:
                current = o.anchor is not None and o.anchor_restarts == o.restarts
                if current and not o.hold:
                    start_rear = rear_from_base(site.start_pose, self.rear_offset_m)
                    self._place = compose(start_rear, invert(tuple(float(v) for v in o.anchor)))
                    self._place_restarts = o.anchor_restarts
                elif not current and o.anchor_frozen:
                    # a restart after the truck was armed, before the map was placed: where it stands is not known
                    self._end_place("odometry_restart_before_map")
                # else: not armed yet -- the permit takes its anchor again at the next history pose, the truck still
                # stands at the start (the Jetson check 2026-12-07: a restart at the second STATE ended it here)
            elif o.restarts != self._place_restarts or o.hold:
                self._end_place("hold" if o.hold else "odometry_restart")
        slam = self._slam_place(o, now_ns)
        if slam is not None:
            place, restarts = slam
            if self.view[:2] != ("map", "slam"):
                self._switch("map", "slam", place, restarts)
            elif (place, restarts) != (self.view[3], self.view[4]):
                # f-2 plan 6: a new place replaces the old whole, the gen stays (same source) and the last scan is
                # placed again under it, so no scan stays drawn under the previous correction
                self.view = ("map", "slam", self.view[2], place, restarts)
                self._scan_t = None
            return
        want = ("map", "start_odometry") if self._place is not None else ("odom", "odom")
        if want != self.view[:2]:
            self._switch(*want)

    def _slam_place(self, o: Offer, now_ns: int | None):
        """``(place, restarts)`` of the SLAM thread's newest place when it may be taken now -- fresh (``SLAM_FRESH_S``),
        of this permit history, not under a hold -- else None, with one warning when it stops being taken."""
        pub = None if self.slam is None else self.slam.published
        why = None
        if pub is None:
            why = "ended"
        elif now_ns is None or int(now_ns) - int(pub[1]) > SLAM_FRESH_S * 1e9:
            why = "stale"
        elif o.hold:
            why = "hold"
        elif int(pub[2]) != int(o.restarts):
            why = "odometry_restart"
        if why is None:
            self._slam_on = True
            return tuple(float(v) for v in pub[0]), int(pub[2])
        if self._slam_on:
            self._slam_on = False
            self._events.put({"t": "site_map_placement", "slam_fallback": why})
        return None

    def _switch(self, frame: str, source: str, place=None, restarts=None) -> None:
        if place is None:
            place, restarts = (self._place, self._place_restarts) if frame == "map" else (None, None)
        self.view = (frame, source, self.view[2] + 1, place, restarts if place is not None else None)
        self._scan_t = None  # the last scan goes again, placed under the new view
        if frame == "odom":
            self._grid_ns = None  # the local grid comes back at once

    def _end_place(self, why: str) -> None:
        self._place, self._place_ended = None, why
        self._events.put({"t": "site_map_placement", "ended": why})

    def _site_turn_off(self, why: str) -> None:
        self.site_off = why
        self._place = None
        if self.view[0] != "odom":
            self._switch("odom", "odom")
        self._events.put({"t": "display_off", "what": "site_map", "why": why})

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
        frame, _source, view_gen, place, _restarts = self.view
        mx, my, _mz, myaw = self.mount

        def laser_at(x, y, yaw):
            c, s = math.cos(yaw), math.sin(yaw)
            return {"x_m": x + c * mx - s * my, "y_m": y + s * mx + c * my, "yaw_rad": yaw + myaw}

        odom = tuple(float(v) for v in pose)
        laser = laser_at(*(odom if place is None else compose(place, odom)))
        stamp = int(round(float(t) * 1e9))
        # the scan's own number, acquisition time (the state's ``pose.odom.stamp_s`` clock) and origin in odometry
        # whatever the view: the autonomous survey's explorer tells scans apart and keeps only those taken at its
        # stand (plan 2026-10-27 A-v6 PR-4a, as the Isaac runner's scan media since PR-2a)
        if float(t) != self._scan_seq_t:  # a scan posted again (a view change) keeps its number (Codex PR-4a r1 P3)
            self._scan_seq, self._scan_seq_t = self._scan_seq + 1, float(t)
        item = scan_item(np.asarray(ranges, dtype=float).tolist(), float(a[0]), inc, self.range_max_m, laser,
                         session_epoch=self.epoch, frame=frame, age_s=max(0.0, (now_ns - stamp) / 1e9),
                         scan_id=self._scan_seq, stamp_s=float(t), odom_pose=laser_at(*odom))
        item["head"]["view_gen"] = view_gen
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
        item["head"]["view_gen"] = self.view[2]
        self.store.put("grid", self._next(), item)
        self._grid_ns = now_ns
        self._grid_withdrawn = False
        self.counts["grid"] += 1

    def _withdraw(self, reason: str) -> None:
        # once per (reason, view): entering the map view after a "no_recent_scan" withdrawal still says "map_view"
        # under the new view (Codex impl r1 P2-6)
        key = (reason, self.view[2])
        if self._grid_withdrawn == key:
            return
        head = {"t": "grid", "session_epoch": self.epoch, "frame": FRAME, "withdrawn": True, "reason": reason,
                "view_gen": self.view[2]}
        self.store.put("grid", self._next(), {"head": head, "body": b""})
        self._grid_withdrawn = key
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
