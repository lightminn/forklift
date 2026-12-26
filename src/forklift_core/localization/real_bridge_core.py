"""The real-mode SLAM bridge's state machine without ROS (docs/design/2026-11-25-real-sources-pr7.md 6.1, 2-3).

The ROS node (``forklift_ros.real_slam_bridge``) owns the socket, the slam_toolbox child processes and the ROS
publishers; it hands this core every frame from the executor and every ``/pose`` and ``/map`` from the current
instance, and the core answers through an ``io`` object:

- ``send(frame)``: a frame to the executor;
- ``start_instance(k, start_pose)``: start slam_toolbox instance ``k`` on its own topics with ``map_start_pose`` =
  ``start_pose`` (asynchronous: the node later calls ``on_instance_ready(k)`` -- lifecycle active, scan topic
  subscribed, static TF out -- or ``on_instance_failed(k, why)``);
- ``stop_instance(k)``: stop it (process group SIGTERM then SIGKILL, reaped, gone from the graph, its subscription
  queues drained); False when that did not complete;
- ``publish(k, scan, stamp_ns)``: the ``odom -> base_link`` TF and the scan, stamped ``stamp_ns``;
- ``now_ns()``: the host monotonic clock.

Rules (design 6.1, 2):
- one session per bridge: one ``hello``; its ``map_id`` must be the bundle's; a ``base_from_laser`` on it must match
  this bridge's ``laser_xyz_yaw`` (``slam_real_link.laser_matches``, else ``fault``), and then every ``ready`` of the
  session carries ``laser_checked`` (plan 2.3, unlock U2b);
- every start (``hello``) and ``seed`` starts a new instance ``k``; ``state(id, seeding)`` then, once the instance is
  ready and has shown the graph it read, ``state(id, ready_for_scans)``; the start check is the existing L4 -- seven
  start scans, a ``/pose`` expected for 1, 5, 6 and 7 (slam_toolbox drops 2-4 in a new process), scans 5-7 on the walls
  near the start pose -- ending in ``ready``, ``not_localized`` (only an L4 match failure) or ``fault`` (no map loaded,
  a lifecycle failure, a protocol violation); no end state is sent past the frame's ``deadline_ns`` (the executor
  judges it);
- the graph is loaded when a ``/map`` with walls comes before any scan: slam_toolbox goes on with an empty graph when it
  could not read the file, and then shows no map at all until a scan is in (ws1 31873: 9 of 9 each way). The share of
  the survey's walls on it decides nothing (a map drawn from nothing holds 67-78 % after a dozen scans on the move; a
  loaded one with the first scans in it once 93.8 %): under ``MAP_LOADED_MIN`` it goes on the ``ready`` as its reason,
  a warning. No such map within ``LOAD_S``: the instance is started once more, then ``fault``;
- one scan in flight; a ``/pose`` for the scan in flight answers it (``processed``); a start scan that expects none is
  answered ``skipped`` after ``WARMUP_S``; a ``/pose`` of the current instance for any other stamp is a protocol
  violation (``fault``); messages of an earlier instance change nothing;
- slam_toolbox's message filter drops a scan whose transform it did not find within ``transform_timeout`` (0.2 s) and
  says nothing on a topic (1 of 5243, ws1 29871): a scan of a localized instance with no ``/pose`` after ``RESEND_S`` is
  published once more, the same stamp; when both are answered the second ``/pose`` changes nothing;
- ``cancel`` stops the seed's instance whatever its phase and answers ``state(seed_id, void, reason)``; the scan in
  flight is dropped with it.
"""

from __future__ import annotations

import math

import numpy as np

from forklift_core.localization import slam_link, slam_map
from forklift_core.localization import slam_real_link as rl
from forklift_core.localization.slam_pose import compose, invert

STARTUP_SCANS = 7
EXPECT = (1, 5, 6, 7)
CHECK = (5, 6, 7)  # the bootstrap scans the localization check reads (L4)
MAP_DIFFERS = "slam_map_differs"  # a ready's reason: a warning, nothing is refused
LOADS = 2  # the instances one start or seed may use to load the graph
LOAD_S = 3.0  # how long an active instance may take to show the graph it read (a /map before any scan; one a second)
WARMUP_S = 0.5  # how long a start scan that expects no /pose waits before it is answered skipped
RESEND_S = 0.5  # a scan of a localized instance still without its /pose is sent once more after this


EDGE_MIN_NORMAL_EIG = 0.1  # the matched walls' normals' weakest direction for the edge band to be left out
EDGE_NORMAL_CELLS = 2  # a hit's wall normal: the occupied cells within this many cells of it
EDGE_NORMAL_LINEAR = 0.25  # ... only where they are linear: smaller / larger eigenvalue at most this
EDGE_SURFACE_DEG = 30.0  # ... and within this of the surface the scan saw there
EDGE_SURFACE_HALF_M = 0.15  # the scan's surface: the consecutive endpoints within this of the hit ...
EDGE_SURFACE_SPAN_M = 0.1  # ... spanning at least this (far longer than the range error), along a line


def scan_surface_normal(points: np.ndarray, i: int) -> np.ndarray | None:
    """The normal of the surface the scan saw at endpoint ``i`` (``points`` in beam order): the least-spread direction
    of the consecutive endpoints within ``EDGE_SURFACE_HALF_M`` of it, or None where they span less than
    ``EDGE_SURFACE_SPAN_M`` or do not lie along a line (a corner, an edge)."""
    lo = hi = i
    while lo > 0 and math.dist(points[lo - 1], points[i]) <= EDGE_SURFACE_HALF_M:
        lo -= 1
    while hi + 1 < len(points) and math.dist(points[hi + 1], points[i]) <= EDGE_SURFACE_HALF_M:
        hi += 1
    if math.dist(points[lo], points[hi]) < EDGE_SURFACE_SPAN_M:
        return None
    q = points[lo:hi + 1] - points[lo:hi + 1].mean(0)
    values, vectors = np.linalg.eigh(q.T @ q)
    if values[0] > EDGE_NORMAL_LINEAR * values[1]:
        return None
    return vectors[:, 0]


def matched_wall_normal_eig(grid: slam_map.Grid, points, on_wall) -> float:
    """How well the map walls the scan's hits matched face both directions: the smaller eigenvalue of the mean n n^T
    over the hits' wall normals, over every hit (0: all one way -- one wall, or a corridor's parallel walls, blind
    along them; 0.5: evenly two ways). ``points``: the scan's endpoints in beam order; ``on_wall``: which are hits.
    A hit's normal is the least-spread direction of the occupied cell centres within ``EDGE_NORMAL_CELLS`` of its
    cell, only where they lie along a line (smaller / larger eigenvalue at most ``EDGE_NORMAL_LINEAR``: a window full
    of a thick wall's cells has no such direction) and only within ``EDGE_SURFACE_DEG`` of the surface the scan saw
    there (the cut end of a wall is linear across the face the beams hit). The scan's surface is the line fitted to the
    consecutive endpoints within ``EDGE_SURFACE_HALF_M`` of the hit, only where they span ``EDGE_SURFACE_SPAN_M`` and
    lie along a line (smaller / larger eigenvalue at most ``EDGE_NORMAL_LINEAR``): a dense scan close to a wall puts
    neighbouring endpoints millimetres apart, where the range error turns a chord through them any way. A hit with no
    normal adds nothing but still counts, so a few normals do not speak for every hit. A hit only through the dilation
    (its own cell free, as ``karto_cells`` finds it) gives none: the map shows no wall where it ended. Codex edge
    rounds 2-9."""
    points = np.asarray(points, float).reshape(-1, 2)
    on_wall = np.asarray(on_wall, bool)
    if not on_wall.any():
        return 0.0
    occupied = grid.occupied()
    h, w = occupied.shape
    rows, cols, inside = karto_cells(grid, points)
    evidence = on_wall & inside
    evidence[inside] &= occupied[rows[inside], cols[inside]]
    c0s, s0s = math.cos(grid.origin[2]), math.sin(grid.origin[2])
    agree = math.cos(math.radians(EDGE_SURFACE_DEG))
    k = EDGE_NORMAL_CELLS
    m = np.zeros((2, 2))
    for i in np.nonzero(evidence)[0]:
        seen = scan_surface_normal(points, i)
        if seen is None:
            continue  # no surface seen around it
        r, c = rows[i], cols[i]
        r0, c0 = max(r - k, 0), max(c - k, 0)
        rr, cc = np.nonzero(occupied[r0:min(r + k + 1, h), c0:min(c + k + 1, w)])
        if len(rr) < 3:
            continue
        q = np.column_stack((cc + c0, rr + r0)).astype(float)
        q -= q.mean(0)
        values, vectors = np.linalg.eigh(q.T @ q)
        if values[0] > EDGE_NORMAL_LINEAR * values[1]:
            continue
        local = vectors[:, 0]  # grid-local; into the world frame for the comparison with the scan
        n = np.array([c0s * local[0] - s0s * local[1], s0s * local[0] + c0s * local[1]])
        if abs(float(n @ seen)) < agree:
            continue
        m += np.outer(n, n)
    return float(np.linalg.eigvalsh(m / int(on_wall.sum()))[0])


def _grid_local(grid: slam_map.Grid, points) -> tuple[np.ndarray, np.ndarray]:
    """World ``points`` in grid-local cell units (as ``Grid.cells_of``, before rounding)."""
    points = np.asarray(points, float).reshape(-1, 2)
    dx, dy = points[:, 0] - grid.origin[0], points[:, 1] - grid.origin[1]
    c, s = math.cos(grid.origin[2]), math.sin(grid.origin[2])
    return (c * dx + s * dy) / grid.resolution_m, (-s * dx + c * dy) / grid.resolution_m


def karto_cells(grid: slam_map.Grid, points) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(rows, cols, inside) of world ``points`` as Karto files a hit: cell round((x - origin) / resolution), the cells
    centred on origin + i * resolution (Karto.h WorldToGrid) -- a wall 3 cm in from the origin is in cell 1 of a 5 cm
    grid, where ``Grid.cells_of`` (floor) reads cell 0 (Codex edge round 9 P2)."""
    gx, gy = _grid_local(grid, points)
    with np.errstate(invalid="ignore"):
        cols, rows = np.floor(gx + 0.5), np.floor(gy + 0.5)
    h, w = grid.data.shape
    inside = np.isfinite(cols) & np.isfinite(rows) & (rows >= 0) & (rows < h) & (cols >= 0) & (cols < w)
    return np.where(inside, rows, 0).astype(int), np.where(inside, cols, 0).astype(int), inside


def karto_edge_band(grid: slam_map.Grid, points) -> np.ndarray:
    """Which world ``points`` lie in the bucket slam_toolbox 2.8.5's Karto drops at the grid's +x / +y edges. Karto
    sizes its grid as round(extent / resolution) cells from the nearest hit and puts a hit into cell
    round((x - min) / resolution), so the hits whose grid x lies in [w - 0.5, w + 0.5) cells (the same in y) -- the
    survey's farthest walls -- are in neither the bundle's grid nor /map (upstream Jazzy adds a cell; the image does
    not; plan 2026-12-03-real-survey-map 5, lead decision (a) 2026-12-04). The band stays on the inner side of the
    other axis's far edge and short of its -x / -y edge, which Karto keeps."""
    gx, gy = _grid_local(grid, points)
    h, w = grid.data.shape
    return (((gx >= w - 0.5) & (gx < w + 0.5) & (gy >= 0) & (gy < h + 0.5))
            | ((gy >= h - 0.5) & (gy < h + 0.5) & (gx >= 0) & (gx < w + 0.5)))


HIDDEN_MIN = 0.93  # the share on the walls with the points cut short left out, for it to say more than the plain share
# (docs/plans/2026-12-27-start-check-hidden.md: of 2340 wrong places on the truck's maps the best reached 0.90)


def ended_short(grid: slam_map.Grid, laser_xy, points) -> np.ndarray:
    """Which endpoints lie before the map's first wall along their own beam, by more than two cells: something stands there
    that the map does not know, and says nothing of whether the place is right. With no wall farther on the beam: not."""
    laser, points = np.asarray(laser_xy, float), np.asarray(points, float).reshape(-1, 2)
    if not len(points):
        return np.zeros(0, bool)
    way = points - laser
    length = np.hypot(way[:, 0], way[:, 1])
    way = way / np.maximum(length, 1e-9)[:, None]
    res = grid.resolution_m
    far = np.arange(res / 2, res * math.hypot(*grid.data.shape), res / 2)
    rows, cols, inside = grid.cells_of((laser + far[None, :, None] * way[:, None, :]).reshape(-1, 2))
    wall = (inside & grid.occupied()[rows, cols]).reshape(len(points), len(far))
    first = np.where(wall.any(1), far[wall.argmax(1)], -np.inf)
    return length + 2 * res < first


def clear_fraction(grid: slam_map.Grid, laser_pose, ranges, angle_min_rad: float, angle_increment_rad: float,
                   range_min_m: float, range_max_m: float) -> float:
    """The share of the endpoints on a wall with those that ended before one left out, never more than half of the scan."""
    points = endpoints(laser_pose, ranges, angle_min_rad, angle_increment_rad, range_min_m, range_max_m)
    if not len(points):
        return math.nan
    rows, cols, inside = grid.cells_of(points)
    on_wall = inside & slam_map.dilated(grid.occupied(), 1)[rows, cols]
    judged = on_wall | ~ended_short(grid, laser_pose[:2], points)
    return float(on_wall.sum()) / max(float(judged.sum()), len(points) / 2)


def endpoints(laser_pose, ranges, angle_min_rad: float, angle_increment_rad: float, range_min_m: float, range_max_m: float):
    r = np.asarray(ranges, float)
    angles = laser_pose[2] + angle_min_rad + angle_increment_rad * np.arange(len(r))
    measured = np.isfinite(r) & (r >= range_min_m) & (r <= range_max_m)
    return np.column_stack((laser_pose[0] + r[measured] * np.cos(angles[measured]),
                            laser_pose[1] + r[measured] * np.sin(angles[measured])))


def start_check_fraction(grid: slam_map.Grid, laser_pose, ranges, angle_min_rad: float, angle_increment_rad: float,
                         range_min_m: float, range_max_m: float) -> float:
    """The start check's endpoint fraction: ``slam_map.endpoint_fraction`` (endpoints on the survey's occupied cells
    dilated by one) with the endpoints in ``karto_edge_band`` left out of the denominator unless they are on a wall
    anyway. The band is no evidence of a match (Codex edge rounds 1-3): it never takes more than half of the scan out of
    the denominator, and it is left out only when the map walls the hits matched face both directions
    (``matched_wall_normal_eig`` at least ``EDGE_MIN_NORMAL_EIG``, a hit only through the dilation giving no
    direction) -- one wall, or two parallel ones, cannot tell a slide along them; otherwise the score is the
    shared one. An endpoint further out (an open door, an object outside the map) or past the -x / -y edges is a miss.
    The shared score (sim L4) is unchanged."""
    points = endpoints(laser_pose, ranges, angle_min_rad, angle_increment_rad, range_min_m, range_max_m)
    if not len(points):
        return math.nan
    rows, cols, inside = grid.cells_of(points)
    on_wall = inside & slam_map.dilated(grid.occupied(), 1)[rows, cols]
    shared = float(on_wall.sum()) / len(points)
    band = karto_edge_band(grid, points)
    if on_wall.sum() < 3 or matched_wall_normal_eig(grid, points, on_wall) < EDGE_MIN_NORMAL_EIG:
        return shared
    judged = on_wall | ~band
    return float(on_wall.sum()) / max(float(judged.sum()), len(points) / 2)


class BridgeCore:
    def __init__(self, io, bundle: slam_map.MapBundle, laser) -> None:
        self.io, self.bundle = io, bundle
        self.laser = tuple(float(v) for v in laser)  # base_link <- laser: x, y, z, yaw
        self.session: rl.Hello | None = None
        self.k = 0  # the current instance
        self.cur: dict | None = None  # the current start or seed
        self.awaited: dict | None = None  # the scan in flight
        self.last_stamp_ns: int | None = None
        self.correction = (0.0, 0.0, 0.0)  # the last processed reply's map <- odom
        self.laser_checked: str | None = None  # the hello's base_from_laser digest, once compared (U2b)
        self.closed = False
        self.counts = {"processed": 0, "skipped": 0, "stale_instance": 0, "late_maps": 0, "resent": 0,
                       "repeated_poses": 0}
        self.resent: set[int] = set()  # the stamps of the scans sent twice
        self.failures: list = []  # bring-up failures (no end state: see on_instance_failed)

    # --- outputs ---------------------------------------------------------------------------------------------------
    def _state(self, ident: int, kind: str, reason: str | None = None) -> None:
        checked = self.laser_checked if kind == "ready" else None
        self.io.send(rl.encode_state(rl.State(int(ident), kind, reason, checked)))

    def fault(self, reason: str) -> None:
        if self.closed:
            return
        ident = 0 if self.cur is None else self.cur["id"]
        self._state(ident, "fault", reason)
        self.closed = True

    def _reply(self, scan: slam_link.Scan, status: str) -> None:
        ready = self.cur is not None and self.cur["phase"] == "ready"
        self.io.send(slam_link.encode_reply(slam_link.Reply(
            scan.scan_id, scan.stamp_s, status, self.correction, self.k, 0.0,
            map_id=self.bundle.map_id if ready else None)))
        self.counts[status] += 1

    # --- executor frames -------------------------------------------------------------------------------------------
    def on_frame(self, obj) -> None:
        if self.closed:
            return
        if isinstance(obj, rl.Hello):
            if self.session is not None:
                return self.fault("protocol: a second hello")
            if obj.map_id != self.bundle.map_id:
                return self.fault(f"{slam_map.MISMATCH}: hello names map {obj.map_id}, the bundle is "
                                  f"{self.bundle.map_id}")
            if obj.base_from_laser is not None:
                if not rl.laser_matches(obj.base_from_laser, self.laser):
                    return self.fault(f"laser_mismatch: hello base_from_laser {list(obj.base_from_laser)}, this bridge "
                                      f"{list(self.laser)}")
                self.laser_checked = rl.laser_digest(obj.base_from_laser)
            self.session = obj
            return self._begin(obj.start_id, "start", obj.start_pose, obj.deadline_ns, obj.known)
        if self.session is None:
            return self.fault("protocol: a frame before hello")
        if isinstance(obj, rl.Seed):
            if self.cur is not None and self.cur["phase"] in ("starting", "loading", "stopped", "bootstrap",
                                                                "expired", "failed"):
                # a start check still running or past its deadline with no end state: the executor ends it first
                # (a cancel to void, or its own deadline fault)
                return self.fault("protocol: a seed while another start has no end state")
            if self.awaited is not None:
                return self.fault("protocol: a seed with a scan in flight")
            if not self._stop():
                return
            return self._begin(obj.seed_id, "seed", obj.start_pose, obj.deadline_ns, True)  # a declaration's: a person's word
        if isinstance(obj, rl.Cancel):
            if self.cur is None or self.cur["kind"] != "seed" or self.cur["id"] != obj.seed_id:
                return self.fault(f"protocol: cancel of seed {obj.seed_id}, which is not the current seed")
            if not self._stop():
                return
            self.awaited = None  # the scan in flight goes with its instance
            self.cur = None
            return self._state(obj.seed_id, "void", obj.reason)
        if isinstance(obj, rl.RealScan):
            return self._scan(obj)
        return self.fault(f"protocol: unexpected frame {type(obj).__name__}")

    def _begin(self, ident: int, kind: str, pose, deadline_ns: int, known: bool) -> None:
        self.k += 1
        self.cur = {"id": int(ident), "kind": kind, "phase": "starting", "pose": tuple(pose),
                    "deadline_ns": int(deadline_ns), "sent": 0, "loads": 1, "active_ns": None,
                    "stopped_k": None, "map": None,
                    # a place known otherwise too (a person's word, or where the truck was left): the walls it sees will do
                    "known": known, "fractions": [], "clear": [], "poses": []}
        self._state(ident, "seeding")
        self.io.start_instance(self.k, tuple(pose))

    def _loading(self) -> None:
        """The instance is active: scans once the graph it read was seen; not within ``LOAD_S``: once more, then a
        fault."""
        cur = self.cur
        if cur["map"] is not None:
            cur["phase"] = "bootstrap"
            return self._state(cur["id"], "ready_for_scans")
        if int(self.io.now_ns()) - cur["active_ns"] < LOAD_S * 1e9 or self._expired(cur):
            return
        why = (f"{slam_map.NOT_LOADED}: no /map before the first scan within {LOAD_S:g} s "
               f"(0.000 of the survey's occupied cells), load {cur['loads']} of {LOADS}")
        if cur["loads"] >= LOADS:
            return self.fault(why)
        self.failures.append({"id": cur["id"], "k": self.k, "why": why})
        if self._stop():
            cur["phase"] = "stopped"  # the next one on the next tick: a cancel that came meanwhile is read first

    def _load_again(self) -> None:
        cur = self.cur
        if self._expired(cur):
            return
        self.k += 1
        cur.update(phase="starting", loads=cur["loads"] + 1, map=None)
        self.io.start_instance(self.k, cur["pose"])

    def _stop(self) -> bool:
        """Stop the current instance (if any still runs); a stop that did not complete is a fault."""
        if self.k and self.cur is not None and self.cur["stopped_k"] != self.k:
            if not self.io.stop_instance(self.k):
                self.fault(f"instance {self.k} could not be stopped and reaped")
                return False
            self.cur["stopped_k"] = self.k
        return True

    def _scan(self, rs: rl.RealScan) -> None:
        cur = self.cur
        if cur is None or cur["phase"] not in ("bootstrap", "ready"):
            return self.fault("protocol: a scan with no instance ready for scans")
        if self.awaited is not None:
            return self.fault("protocol: a scan while another is in flight")
        if self.last_stamp_ns is not None and rs.stamp_ns <= self.last_stamp_ns:
            return self.fault("protocol: scan stamps must strictly increase")
        self.last_stamp_ns = rs.stamp_ns
        index = None
        expect = True
        if cur["phase"] == "bootstrap":
            if cur["sent"] >= STARTUP_SCANS:
                return self.fault("protocol: a scan after the start check's seven")
            cur["sent"] += 1
            index = cur["sent"]
            expect = index in EXPECT
        self.awaited = {"scan": rs.scan, "stamp_ns": rs.stamp_ns, "index": index, "expect": expect,
                        "sent_ns": int(self.io.now_ns())}
        self.io.publish(self.k, rs.scan, rs.stamp_ns)

    # --- instance events -------------------------------------------------------------------------------------------
    def on_instance_ready(self, k: int) -> None:
        if self.closed or k != self.k or self.cur is None or self.cur["phase"] != "starting":
            return
        self.cur.update(phase="loading", active_ns=int(self.io.now_ns()))
        self._loading()

    def on_instance_failed(self, k: int, why: str) -> None:
        """A bring-up failure is no end state of its own: the start waits in ``failed`` (its reason kept in
        ``failures``) for a cancel, which voids it, or for the executor's own deadline fault -- the bridge never ends a
        start on a deadline, since a cancel decided in time may land after it (design 6.1, 2; Codex 7c-1a rounds 2-3
        P2)."""
        if self.closed or k != self.k or self.cur is None:
            return
        self.cur["phase"] = "failed"
        self.cur["failure"] = f"instance {k}: {why}"
        self.failures.append({"id": self.cur["id"], "k": k, "why": why})

    def on_pose(self, k: int, stamp_ns: int, pose) -> None:
        if self.closed:
            return
        if k != self.k or self.cur is None:
            self.counts["stale_instance"] += 1
            return
        aw = self.awaited
        if int(stamp_ns) in self.resent and (aw is None or int(stamp_ns) != aw["stamp_ns"]):
            self.counts["repeated_poses"] += 1  # both sendings were answered: the first answer stands
            return
        if aw is None or int(stamp_ns) != aw["stamp_ns"]:
            return self.fault(f"protocol: a /pose for stamp {stamp_ns}, not the scan in flight")
        pose = tuple(float(v) for v in pose)
        scan = aw["scan"]
        self.correction = tuple(float(v) for v in compose(pose, invert(tuple(scan.odom_from_base))))
        cur = self.cur
        self.awaited = None
        if cur["phase"] == "bootstrap":
            if aw["index"] in CHECK:
                x, y, _z, yaw = self.laser
                laser_pose = compose(pose, (x, y, yaw))
                seen = (self.bundle.grid, laser_pose, scan.ranges_m, scan.angle_min_rad, scan.angle_increment_rad,
                        scan.range_min_m, scan.range_max_m)
                f = start_check_fraction(*seen)
                cur["fractions"].append(f)
                cur["clear"].append(None if f >= slam_map.READY_MIN else clear_fraction(*seen))
                cur["poses"].append(pose)
        self._reply(scan, "processed")
        if cur["phase"] == "bootstrap" and aw["index"] == STARTUP_SCANS:
            self._start_check()

    def wants_map(self, k: int) -> bool:
        """Instance ``k``'s map is still to be adopted (the node drops its map subscription once it is not)."""
        return (not self.closed and k == self.k and self.cur is not None and self.cur["map"] is None
                and self.cur["phase"] in ("starting", "loading"))  # not a stopped instance's: ``k`` is still its number

    def on_map(self, k: int, grid: slam_map.Grid) -> None:
        if not self.wants_map(k):
            self.counts["late_maps"] += 1
            return
        if grid.occupied().any():
            self.cur["map"] = grid  # no scan is in before it (``_loading``)
            if self.cur["phase"] == "loading":
                self._loading()

    def tick(self) -> None:
        """A start scan that expects no /pose is answered skipped after WARMUP_S; a localized instance's scan with no
        /pose after RESEND_S is published once more; a loading instance is looked at."""
        if self.closed:
            return
        cur = self.cur
        if cur is not None and cur["phase"] == "loading":
            return self._loading()
        if cur is not None and cur["phase"] == "stopped":
            return self._load_again()
        aw = self.awaited
        if aw is None:
            return
        if aw["expect"]:
            if (cur is not None and cur["phase"] == "ready" and aw["stamp_ns"] not in self.resent
                    and int(self.io.now_ns()) - aw["sent_ns"] >= RESEND_S * 1e9):
                self.resent.add(aw["stamp_ns"])
                self.counts["resent"] += 1
                self.io.publish(self.k, aw["scan"], aw["stamp_ns"])
            return
        if int(self.io.now_ns()) - aw["sent_ns"] >= WARMUP_S * 1e9:
            self.awaited = None
            self._reply(aw["scan"], "skipped")

    def _expired(self, cur) -> bool:
        """Past the deadline: no end state (the executor judges it), the start check stays without one."""
        if int(self.io.now_ns()) > cur["deadline_ns"]:
            cur["phase"] = "expired"
            return True
        return False

    def _start_check(self) -> None:
        cur = self.cur
        if self._expired(cur):
            return
        coverage = slam_map.map_coverage(self.bundle.grid, cur["map"])
        localized = slam_map.localized(cur["fractions"], cur["poses"], cur["pose"])
        hidden = not localized and slam_map.localized(  # the walls it sees fit, something new stands before the others
            [f if c is None else 1.0 if c >= HIDDEN_MIN else 0.0 for f, c in zip(cur["fractions"], cur["clear"], strict=True)],
            cur["poses"], cur["pose"])
        localized = localized or hidden and cur["known"]
        if self._expired(cur):  # read again after the computation, right before an end state goes out
            return
        if not localized:
            cur["phase"] = "not_localized"
            return self._state(cur["id"], "not_localized",
                               f"{slam_map.NOT_LOCALIZED}: endpoint fractions "
                               f"{[round(f, 3) for f in cur['fractions']]}" + (f", {rl.WALLS_HIDDEN}" if hidden else ""))
        cur["phase"] = "ready"
        self._state(cur["id"], "ready", None if coverage >= slam_map.MAP_LOADED_MIN else
                    f"{MAP_DIFFERS}: the loaded map shows {coverage:.3f} of the survey's occupied cells")


__all__ = ["BridgeCore", "CHECK", "EDGE_MIN_NORMAL_EIG", "EDGE_NORMAL_CELLS", "EDGE_NORMAL_LINEAR", "EDGE_SURFACE_DEG",
           "EDGE_SURFACE_HALF_M", "EDGE_SURFACE_SPAN_M", "EXPECT", "HIDDEN_MIN", "LOADS", "LOAD_S", "MAP_DIFFERS",
           "RESEND_S", "STARTUP_SCANS", "WARMUP_S", "clear_fraction", "ended_short", "endpoints", "karto_cells", "karto_edge_band",
           "matched_wall_normal_eig", "scan_surface_normal",
           "start_check_fraction"]
