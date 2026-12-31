"""The real truck's obstacle layer (docs/design/2026-11-19-real-safety-wiring.md 1-3, stage 5a).

The Isaac layer (``sim/isaac/obstacle_layer.py``) carries ray casting, synthetic noise and the sim clock; the real
truck does not import it. This layer puts the S10-A part of it on the shared ``ObstacleGrid`` and ``DrivePermission``:

- **scans** (``add_scan``) are placed on the raw odometry by the loop's ``placer`` (the teleop scan bridge's way: a
  continuous history over the whole scan, a motion bound checked, the timing error in the age table) or dropped;
- **refresh** is a request only: a worker computes the snapshot, the exemption and the path check on a copy; the
  control thread installs a result only when its request key -- correction generation, exemption serial, mission
  generation, path id (tracker serial and gear leg), loaded -- equals the current one;
- **limit** answers on the installed result: another key is ``snapshot_installing``, the newest scan too old is
  ``scan_stale``, the watchdog's stop comes next, else ``DrivePermission.allowed_speed``;
- **watchdog**: a received scan's deadline (last beam + B) passed without a result holding it or a newer one, the
  expected next scan (last beam + period + B) not arrived, a result first used later than B after its newest scan, or
  an installed result's newest scan older than ``scan_max_age_s`` -- ``layer_overdue``; held over ``overdue_end_s`` -- ``layer_latency_exceeded``; a dead worker at once;
- **planning grid**: the worker also builds the planning snapshot with the frozen pallet's returns suppressed
  (``ObstacleGrid.snapshot(suppress=)``); the driving snapshot keeps them (the D5 exemption covers the pocket).
- **no-return beams** (bundle 5b): when the copy holds a scan with promoted no-return beams, the worker first computes
  a baseline snapshot with those beams off (as before 5b); the driving snapshot keeps the baseline's final OCCUPIED
  (``snapshot(keep_occupied=)``), so a promoted beam frees only cells the baseline did not hold, and the planning
  snapshot is the baseline's alone.

Times are core seconds (the loop converts host ns before handing them in).
"""

from __future__ import annotations

import copy
import math
import threading
import time
from collections import deque
from dataclasses import dataclass, replace

import numpy as np

from forklift_core.control.drive_permission import (
    DrivePermission,
    PermissionConfig,
    StoppingModel,
    resample_path,
    shape_cells,
)
from forklift_core.control.start_release import released
from forklift_core.live.inside_free_gate import (
    BINDING_KEYS,
    Approval,
    CleanScanGate,
    InsideFreeGate,
    span_margin,
)
from forklift_core.live.scan_valid_stats import ScanValidStats
from forklift_core.localization.slam_pose import invert
from forklift_core.perception.obstacle_grid import (
    FREE,
    OCCUPIED,
    UNKNOWN,
    AgeErrorTable,
    GridConfig,
    ObstacleGrid,
    ObstacleScan,
    compose,
    snapshot_to_occupancy,
)
from forklift_core.perception.point_marks import looked_past, on_points, scan_points, snapshot_on_points
from forklift_core.planning.geometry import Footprint

__all__ = ["VALID_FRACTION_MIN", "LayerKey", "ManualWorker", "RealLayer", "RealScan", "ThreadWorker",
           "beam_evidence", "evidence_config", "real_layer_configs", "exempt_region", "intake_refusal", "slam_eligible",
           "slam_fraction", "valid_fraction", "finite_count"]

# below this valid fraction a scan is sparse: the layer takes it and warns once per episode (bundle 5a, user
# 2026-12-06); SLAM is not offered it (real_run.deliver_scans, the offline L4 alike), so the start check and the
# localization keep their input as before
VALID_FRACTION_MIN = 0.5
# a beam the map opened (``map_view``) is asked again once the truck is known to have been this far from where it was asked
FAR_MOVED_M, FAR_TURNED_RAD = 0.10, math.radians(2.0)
# a SLAM correction smaller than this keeps the map in use until the next scan's (``RealLayer.carried``)
CARRY_M, CARRY_RAD = FAR_MOVED_M, FAR_TURNED_RAD
# ... with a box exempted: this at the truck and at the box. The corrections of a mock round came to 5 mm (p90) and 17 mm at
# most there; the box's edge is no better known than that, on the next map as on this one
CARRY_BOX_M = 0.02


@dataclass(frozen=True)
class LayerKey:
    correction_gen: int
    exempt_serial: int
    mission_gen: int | None
    path_id: tuple
    loaded: bool


@dataclass
class RealScan:
    """One LiDAR revolution: core-second times of its first and last beam, REP-117 ranges, a per-beam validity mask
    (a zero, NaN or bad-quality reading neither marks nor clears) and the truck's own returns."""

    sensor: str
    first_s: float
    last_s: float
    angles_rad: np.ndarray
    ranges_m: np.ndarray
    valid: np.ndarray
    self_hit: np.ndarray
    limit_m: np.ndarray | None = None
    # PR 7 design 4 (7a-1): the last beam's earliest possible time when it is known only as a range -- the layer's
    # deadline counts from it (``+ B``), while ``last_s`` (the range's latest) is what the odometry must reach.
    # None: ``last_s`` for both (synthetic and HIL scans, one instant).
    deadline_last_s: float | None = None
    origin: str | None = None  # "real", "replayed" or "synthetic" (PR 7 design 4: never mixed up); None: not said
    # bundle 5b: the real no-return beams this conversion promoted to valid +inf (cleared to their limit, never in
    # SLAM's count -- ``slam_fraction``), and the guard's closed sectors that held one; None / (): none
    no_return: np.ndarray | None = None
    no_return_closed: tuple = ()
    # B3-2 (Codex impl round 1 P2-4): the producer generation the replay's source told SLAM when this scan was made
    # (None: the source has none -- the operating run's boundaries are the loop's own count)
    source_gen: object = None
    # with a policy, the frame's range format ("nr1", "nan0" or "none": lidar_cfg._ranges_mode); None: no policy
    no_return_mode: str | None = None
    # the adapter's receipt of the frame, core seconds (plan 2026-12-07 D2a: a receipt gap ends a sparse stretch --
    # the loop's tick time hides it, Codex impl r2 P2-1); None: not known (synthetic, HIL), the add_scan time is used
    recv_s: float | None = None
    # the map's word on beams without a value (plan 2026-12-24-far-empty-front): the vehicle bearing (rad) of every beam
    # that has none and may be cleared (NaN: any other beam), how far, and the sectors no return of this scan opens;
    # None / (): no policy
    silent_rad: np.ndarray | None = None
    no_return_limit_m: float | None = None
    shut_sectors: tuple = ()


def exempt_region(snapshot, region):
    """Cells wholly inside the rectangle ``(cx, cy, length, width, yaw)`` become FREE at the snapshot time: the depth
    pocket check, not the grid, answers for them. The Isaac layer's rule (``sim/isaac/obstacle_layer.py``), copied
    expression for expression: the real truck does not import the simulation."""
    if region is None:
        return snapshot
    cx, cy, length, width, yaw = region
    res = snapshot.resolution_m
    nx, ny = snapshot.state.shape
    c, s = math.cos(yaw), math.sin(yaw)
    xs = snapshot.origin_x_m + np.arange(nx + 1) * res - cx
    ys = snapshot.origin_y_m + np.arange(ny + 1) * res - cy
    u = xs[:, None] * c + ys[None, :] * s
    v = -xs[:, None] * s + ys[None, :] * c
    corner_in = (np.abs(u) <= length / 2 + 1e-9) & (np.abs(v) <= width / 2 + 1e-9)
    inside = corner_in[:-1, :-1] & corner_in[1:, :-1] & corner_in[:-1, 1:] & corner_in[1:, 1:]
    if not inside.any():
        return snapshot
    state = snapshot.state.copy()
    stamp = snapshot.free_stamp.copy()
    state[inside] = FREE
    stamp[inside] = snapshot.stamp_s
    return replace(snapshot, state=state, free_stamp=stamp)


def _strict_bool(section: dict, key: str, default: bool) -> bool:
    """A YAML key that must be a real boolean: a quoted "false" is a str and would read True through bool()."""
    value = section.get(key, default)
    if not isinstance(value, bool):
        raise ValueError(f"grid.{key} must be true or false, not {value!r}")
    return value


CLEAN_SCAN = "clean_scan"  # grid.inside_free_observed: no approval, the scan's own beams (inside_free_gate.CleanScanGate)


def _inside_free_flag(section: dict) -> bool:
    """``grid.inside_free_observed``: a real boolean (the synthetic HIL's run-wide form), or the 4b mapping (PR-c1 C5) or
    ``clean_scan``, whose run-wide grid flag is off -- the per-scan gate decides."""
    if isinstance(section.get("inside_free_observed"), dict) or section.get("inside_free_observed") == CLEAN_SCAN:
        return False
    return _strict_bool(section, "inside_free_observed", False)


def _opt_real(m: dict, key: str) -> float | None:
    v = m.get(key, "missing")
    if v is None:
        return None  # stated as unmeasured: every verdict is off
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) or float(v) < 0.0:
        raise ValueError(f"grid.inside_free_observed.{key} must be a non-negative number or null, not {v!r}")
    return float(v)


def inside_free_gate_from(layer: dict, *, counts_per_m: float | None, lidar_sha256: str | None):
    """The per-scan inside-body gate from the layer file's 4b mapping (transport plan PR-c1 C5) or ``clean_scan``, or
    None (a boolean: no gate). The mapping: ``lift_speed_bound_mps`` (row 3b's measured two-way axis speed bound, null when not
    measured), ``reading_error_m``, and per cargo state (``unloaded`` / ``loaded``) ``lift_m: [lo, hi]`` (row 4b's
    checked physical range in the count-based height) with ``binding`` (the calibration id, boot, count origin, epoch
    and LiDAR settings hash it was checked under). ``counts_per_m``: None when ``turns_per_m`` is not measured."""
    m = (layer.get("grid") or {}).get("inside_free_observed")
    if m == CLEAN_SCAN:
        return CleanScanGate()
    if not isinstance(m, dict):
        return None
    known = {"lift_speed_bound_mps", "reading_error_m", "unloaded", "loaded"}
    extra = set(m) - known
    if extra or "lift_speed_bound_mps" not in m or "reading_error_m" not in m:
        raise ValueError(f"grid.inside_free_observed: keys {sorted(m)} (expected {sorted(known)})")
    approvals = {}
    for state in ("unloaded", "loaded"):
        if state not in m:
            continue
        a = m[state]
        lift = a.get("lift_m") if isinstance(a, dict) else None
        binding = a.get("binding") if isinstance(a, dict) else None
        if (not isinstance(lift, list) or len(lift) != 2 or not all(isinstance(x, (int, float)) for x in lift)
                or not float(lift[0]) < float(lift[1])):
            raise ValueError(f"grid.inside_free_observed.{state}.lift_m must be [lo, hi] with lo < hi")
        if not isinstance(binding, dict) or set(binding) != set(BINDING_KEYS):
            raise ValueError(f"grid.inside_free_observed.{state}.binding must name exactly {list(BINDING_KEYS)}")
        approvals[state] = Approval((float(lift[0]), float(lift[1])), dict(binding))
    return InsideFreeGate(approvals=approvals, counts_per_m=counts_per_m,
                          reading_error_m=_opt_real(m, "reading_error_m"),
                          speed_bound_mps=_opt_real(m, "lift_speed_bound_mps"), lidar_sha256=lidar_sha256)


def free_reach_m(grid: GridConfig) -> float:
    """How far from the rear axle the grid can hold FREE at all: the last band edge whose shrink is within the cap."""
    bound, reach = grid.error.at(grid.use_age_s), 0.0
    if bound is None:
        return 0.0  # past the error table: the grid gives no FREE at all
    e, psi = bound
    for edge in grid.rho_bands_m:
        if e + 2.0 * edge * math.sin(psi / 2.0) > grid.free_r_cap_m:
            break
        reach = float(edge)
    return reach


# the motion a scan's placement is held to and the map's error is worked out for, over the run's speed cap: what the
# encoders read of the truck at the cap on its sharpest curve, their error with it (measured in test_link_play_permit:
# 1.56 of the cap's own yaw rate at 0.20 m/s with the steering table's 0.528 1/m, 1.80 with AUTO's plain 0.362)
V_SCAN_SHARE = 1.7
V_SCAN_SHARE_PLAIN = 1.85  # a run without the steering table


def scan_motion_s(scan_period_s: float, state_delay_s: float) -> float:
    """How long the truck may have moved between a beam and the pose its scan is placed with: from the first beam's
    earliest time to the last one's latest -- ``scan_period_s`` holds both ends' error, and a scan longer than it never
    comes here (``lidar_cfg`` ``scan_too_long``) -- and a STATE's delay. (The teleop scan bridge has a second period: its
    driver stamp may be a whole turn off.)"""
    return float(scan_period_s) + float(state_delay_s)


# with the measured play table the yaw bound is the strong truck's, and one band from 1.5 to 2.5 m, shrunk for 2.5 m, went
# over free_r_cap_m whole (0.222 m at the operating timing): nothing past 1.5 m was FREE and a loaded truck (front 1.56 m)
# never moved (mock day 31888, 2026-12-23). Split, each part is shrunk for its own outer edge under the same cap: 0.196 m
# at 2.0 m. 1.88 m for the operating run's scans of up to 0.13 s (lidar.yaml): 2.0 m is over the cap there, and the loaded
# truck's corner cells at the next leg's entry lie at 1.867 m (1.85 m did for 0.12 s, 2026-12-28). The runs without
# that table take them too: under the budget of 0.20 s the one band left a loaded truck's front corners unknown where it
# stood (the operating HIL's extract, 2026-12-25)
RHO_BANDS_M = (1.5, 1.88, 2.0, 2.25, 2.5, 3.25, 4.0)


def real_layer_configs(layer: dict, *, error_table: AgeErrorTable, budget_s: float, scan_period_s: float,
                       state_delay_s: float, v_scan_mps: float, kappa_max_inv_m: float, hall) -> tuple:
    """(GridConfig, PermissionConfig) for the real layer (design 1.1-1.2): the age table takes the scan timing
    error (``v_scan * dt``, ``v_scan * kappa_max * dt``, ``dt`` = ``scan_motion_s``), the grid's FREE use age is ``free_max_age_s + B`` and the permission takes that same value as its
    evidence age, and the stopping latency takes a revolution plus B (the first beam's obstacle waits one revolution
    and then the processing)."""
    g, p = layer["grid"], layer["permission"]
    dt = scan_motion_s(scan_period_s, state_delay_s)
    d_e, d_psi = float(v_scan_mps) * dt, float(v_scan_mps) * float(kappa_max_inv_m) * dt
    table = AgeErrorTable(error_table.ages_s, tuple(v + d_e for v in error_table.position_m),
                          tuple(v + d_psi for v in error_table.yaw_rad))
    use_age = round(float(g["free_max_age_s"]) + float(budget_s), 9)
    grid = GridConfig(
        hall.x_min_m, hall.x_max_m, hall.y_min_m, hall.y_max_m, table,
        resolution_m=float(g["resolution_m"]), max_mark_m=float(g["max_mark_m"]),
        max_clear_m=float(g["max_clear_m"]), range_min_m=float(layer["range_min_m"]),
        free_max_age_s=float(g["free_max_age_s"]), occupied_max_age_s=float(g["occupied_max_age_s"]),
        free_use_age_s=use_age, sensor_bound_m=float(layer["noise_cut_m"]), free_r_cap_m=float(g["free_r_cap_m"]),
        free_rho_m=float(g["free_rho_m"]), close_gap_m=float(g.get("close_gap_m", 0.0)),
        free_min_width_m=float(g.get("free_min_width_m", 0.0)), taper_m=float(g.get("taper_m", 0.0)),
        inside_free_observed=_inside_free_flag(g),
        rho_bands_m=RHO_BANDS_M,
        # the configured range error model (Codex 5a impl round 5 P2-2: a2_spec widens the far returns' bound)
        range_bound_model=str((layer.get("range_noise") or {}).get("model", "const")),
    )
    permission = PermissionConfig(
        StoppingModel(round(float(p["latency_s"]) + float(scan_period_s) + float(budget_s), 9),
                      float(p["decel_mps2"]), float(p["margin_m"])),
        envelope_offset_m=float(p["envelope_m"]), evidence_max_age_s=grid.use_age_s,
        envelope_ramp_m=float(p["envelope_ramp_m"]), sensor_timeout_s=float(p["sensor_timeout_s"]),
        lookahead_m=float(p["lookahead_m"]),
    )
    return grid, permission


# the operating start (mock day 2026-12-17): how long after its first scan the first map may take, then the run ends
# with this reason of its own; a stopped truck waits, so it is far over a cold first computation (seconds)
PALLET_AROUND_M = 0.10  # a return so near the pallet planned for is its own (``on_points``)
FIRST_MAP_MAX_S = 10.0
# a wait for an old map ends on one this much inside the limit: the latest write of a tick (real_loop.WRITE_MARGIN_S)
# -- one over the limit again at its own write would restart the overdue end for ever
AGE_RELEASE_S = 0.045


WAY_IN_KEPT_M = 1.2  # how much of the way driven last is kept: an extract or a withdraw is under a metre
WAY_IN_EVERY_M = 0.10
WAY_OUT_MPS = 0.06  # the fastest the forks go in or come out


def on_way_in(snapshot, job):
    """The snapshot for backing the forks out (docs/plans/2026-12-29-unseen-way-out.md): cells nobody has seen, where the
    truck's outline stood as it came in or stands now, pass -- read as free, never as evidence of it. A carried pallet
    hides the ground at its own far edge from the LiDAR, and one such cell held a truck that was leaving it for as long
    as the run lasted. What was seen there (OCCUPIED) still stops the truck. ``open_ahead_m``: so far along the way ahead
    too, for the one short look and after a person's word."""
    way, ahead = job.get("way_in") or (), float(job.get("open_ahead_m") or 0.0)
    if not way:
        return snapshot
    cfg, (loaded, unloaded) = job["permission_config"], job["outlines"]
    grow = cfg.envelope_offset_m + cfg.step_m
    now, shape, back = job["current_pose"], job["footprint"], -1 if job["direction"] < 0 else 1
    spots = [(compose(job["correction"], pose), loaded if full else unloaded) for pose, full in way]
    # the wheels' measured motion may be the other way, by its own width: its stop is asked there too
    stop = cfg.stopping.distance_m(WAY_OUT_MPS) + cfg.step_m
    spots += [((now[0] - back * d * math.cos(now[2]), now[1] - back * d * math.sin(now[2]), now[2]), shape)
              for d in (0.0, stop / 2, stop)]
    if ahead > 0.0 and job["path_ahead"] is not None:
        poses, arc, _ = resample_path(np.asarray(job["path_ahead"], dtype=float), WAY_IN_EVERY_M / 2, ahead + stop)
        x, y, yaw = poses[-1]  # and straight on past the way's end: the stop is asked there too
        past = np.arange(0.0, ahead + stop - float(arc[-1]) + WAY_IN_EVERY_M / 2, WAY_IN_EVERY_M / 2)
        spots += [(tuple(p), shape) for p in poses]
        spots += [((x + back * d * math.cos(yaw), y + back * d * math.sin(yaw), yaw), shape) for d in past]
    nx, ny = snapshot.state.shape
    cells = np.concatenate([shape_cells(snapshot, p, fp, grow)[0] for p, fp in spots])
    cells = cells[(cells[:, 0] >= 0) & (cells[:, 0] < nx) & (cells[:, 1] >= 0) & (cells[:, 1] < ny)]
    return released(snapshot, cells[snapshot.state[cells[:, 0], cells[:, 1]] == UNKNOWN])


class ManualWorker:
    """Tests: the computation runs when ``step()`` is called (asynchrony made explicit)."""

    def __init__(self) -> None:
        self.pending = None
        self.done: list = []
        self.alive = True

    def submit(self, job, fn) -> None:
        self.pending = (job, fn)  # the newest request only

    def drop_pending(self) -> None:
        self.pending = None

    def step(self) -> None:
        if self.pending is not None:
            job, fn = self.pending
            self.pending = None
            self.done.append((job, fn(job)))

    def take(self) -> list:
        out, self.done = self.done, []
        return out


class ThreadWorker:
    """One daemon thread computing the newest request; results are taken by the control thread."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._wake = threading.Condition(self._lock)
        self.pending = None
        self.done: list = []
        self._thread = threading.Thread(target=self._run, name="real-layer", daemon=True)
        self._stop = False
        self._thread.start()

    @property
    def alive(self) -> bool:
        return self._thread.is_alive()

    def submit(self, job, fn) -> None:
        with self._wake:
            self.pending = (job, fn)
            self._wake.notify()

    def _run(self) -> None:
        while True:
            with self._wake:
                while self.pending is None and not self._stop:
                    self._wake.wait()
                if self._stop:
                    return
                job, fn = self.pending
                self.pending = None
            started = time.perf_counter()
            result = fn(job)  # an exception ends the thread: alive goes False, the watchdog stops the truck
            if isinstance(job, dict):
                job["compute_s"] = time.perf_counter() - started
            with self._lock:
                self.done.append((job, result))

    def take(self) -> list:
        with self._lock:
            out, self.done = self.done, []
        return out

    def drop_pending(self) -> None:
        """A request not started yet goes (U3a: an evidence boundary); one already running ends stale by its key."""
        with self._lock:
            self.pending = None

    def close(self) -> None:
        with self._wake:
            self._stop = True
            self._wake.notify()


class RealLayer:
    known_enabled = False  # the known-pallet layer stays off on the real truck (4a refuses it on)
    memory = None
    AGE_HELD_S = 2.0  # the stop holds the largest map age of this long (``limit``)

    def __init__(self, grid_config: GridConfig, permission_config: PermissionConfig, *, sensors: dict,
                 unloaded: Footprint, loaded: Footprint, body: Footprint, placer, budget_s: float,
                 overdue_end_s: float, scan_period_s: float, scan_max_age_s: float, worker=None, late_maps: bool = False,
                 valid_fraction_min: float = VALID_FRACTION_MIN, odom_now=None, place_wait_s: float = 0.10) -> None:
        self.grid_config = grid_config
        self.grid = ObstacleGrid(grid_config)
        if getattr(permission_config, "start_band_m", 0.0) > 0.0:
            raise ValueError("start_band_release_unsupported")  # the worker's check keeps no start-band anchor
        self.permission = DrivePermission(permission_config)
        # the measured steering play (docs/plans/2026-12-22-operating-link-play.md 2b): the curvatures the wheels may
        # hold now, ``() -> (low, high)``; the stop arc is widened by how far they reach from the one asked. None: not
        self.wheel_band = None
        self.new_things = None  # ``new_things.NewThings`` (real_run): what is on no map is stood before from farther off
        self.on_points = False  # a narrow aisle's (real_run: --narrow-aisle): what is seen is marked where its points are
        self.sensors = _checked_sensors(sensors)  # name -> (laser_in_rear (x, y, yaw), may_clear, provenance)
        self.unloaded, self.loaded, self.body = unloaded, loaded, body
        # (first_s, last_s) -> how much less than the table's a scan's own error is (``ObstacleScan.less_error``): the
        # loop's, from the speed the truck had while the scan was taken; None: the table's for every scan
        self.scan_less = None
        self.placer = placer  # (first_s, last_s) -> odometry rear pose (x, y, yaw) at the first beam, or None
        self.odom_now = odom_now  # () -> the raw odometry's path length now (the install's travel since the request)
        self.budget_s, self.overdue_end_s = float(budget_s), float(overdue_end_s)
        self.scan_period_s, self.scan_max_age_s = float(scan_period_s), float(scan_max_age_s)
        # ``late_maps`` (the operating run; lead 2026-12-24): what came since the newest scan's first beam is unseen, and
        # the stop counts a revolution and the budget of that; an older map's stop is longer by the rest, so one past its
        # deadline is driven on from, up to ``scan_max_age_s``. Else a late one stands the truck
        self.late_maps = bool(late_maps)
        self._older = []  # (time, age past the stop's own share), falling: the first is the largest of AGE_HELD_S
        self.scan_age_in_stop_s = self.scan_period_s + self.budget_s if late_maps else self.scan_max_age_s
        self.valid_fraction_min = float(valid_fraction_min)
        self.worker = worker if worker is not None else ThreadWorker()
        self.snapshot = None
        self._compute_rows: list = []
        self.depth_support = None  # stored only (no shadow memory on the real truck: the strict rule)
        self._exempt = None
        self.exempt_serial = 0
        self.context = (None, ())  # (mission generation, path id) -- the loop sets it each tick
        self.looked_past = False  # the operating run's (real_run): what the beams went past beside a mark is free (point_marks)
        self.planning_pallet = None  # (pallet rectangle, key) the planning grid suppresses
        # 10b-3b: a C mission's jobs also return the raw snapshot (before the exemption) and the rear pose in the map
        # and age of every scan placed in it -- the C grids and the c_region check's scan bound (the loop sets it)
        self.c_raw = False
        self.last_scan_s: dict = {}  # sensor -> the placed scan's first beam (the FREE age)
        self.last_beam_s: dict = {}  # sensor -> the placed scan's last beam (the first-use deadline)
        self.defer_submit = False  # the loop: placements only mark, ``flush`` submits after this tick's track()
        self.disconnected: set = set()  # sources that said they are disconnected and not yet back
        # the operator's session bypass of the layer's timing (real safety wiring design 5, 5c-1): the deadlines and
        # the scan age are not judged; a dead worker, a lost source and the permission's speed limit still are
        self._timing_bypassed = False
        self.correction_bypassed = False  # the operator's snapshot bypass (5c-1): installing()'s default
        self._dirty = False
        self._submitted = None  # the key of the last computation asked for
        self._settled = False  # the loop read the truck's pose since the last request (``track``)
        # bundle 5b: (first beam, sensor) of a placed scan -> its promoted no-return beams, kept while the grid keeps it
        self._promoted: dict = {}  # id(placed ObstacleScan) -> (that scan, its promoted mask)
        # bundle 5b: sensor -> the newest taken scan's range format and closed guard sectors (the console's row); the
        # assembly sets ``no_return_static`` to the run's policy view (``real_run.no_return_static``) or leaves None
        self.no_return_state: dict = {}
        self.no_return_static = None
        # what the registered map has around the truck (``map_view.MapView``, the run assembly's; plan
        # 2026-12-24-far-empty-front); None: a beam without a value stays as the scan alone says
        self.map_view = None
        self._shut_at = frozenset()  # the sectors shut though the map has something there, of the last scan placed
        self._far: dict = {}  # id(placed ObstacleScan) -> (that scan, the beams the map opened, the rear they were asked at)
        self.counts = {"scans": 0, "scans_dropped": 0, "stale_results": 0, "installs": 0, "scans_sparse": 0,
                       "scans_empty": 0}
        # bundle 5a: sensor -> the open sparse episode (since_s, reason, fraction, usable_fraction, min_fraction, scans,
        # episode); its start and its end are told once each (``take_sparse_events``) and the loop warns on them
        self.sparse: dict = {}
        self._sparse_episodes: dict = {}
        # the field distribution of the accepted scans' valid share (plan 2026-12-07 D2a): two numbers per scan here,
        # summarised once after the run's closing (``valid_summary``)
        self.valid_stats = ScanValidStats(scan_period_s=self.scan_period_s, valid_fraction_min=self.valid_fraction_min)
        self._sparse_events: list = []
        # PR-c1 C5: the per-scan inside-body gate ``(first_s, last_s, margin_s) -> "on" | "off:<reason>"`` (None: the
        # run-wide grid flag) and its verdicts for the record
        self.inside_free_gate = None
        self.inside_free_decided = None  # ``(end_s) -> bool``: the gate can judge beams up to there; until then a scan waits
        self.inside_free_clean_only = False  # ``clean_scan``: a scan with a return from inside the outline frees nothing
        self._inside_free_events: list = []
        self._request = None  # the newest refresh request (dict)
        self._way_in: list = []  # ((odometry pose), loaded) every WAY_IN_EVERY_M of the way driven last
        self.backs_out = False  # the loop: the forks are being backed out (``on_way_in``)
        self.open_ahead_m = 0.0  # the core: how much of the way ahead passes unseen too
        self._installed = None  # {"key", "newest_scan_s", "scan_id", "first_used_s", "planning"}
        self._scan_id = 0
        self._unplaced: list = []  # (scan id, scan, received at): waiting for a STATE measured after the last beam
        self.place_wait_s = float(place_wait_s)  # how long a scan may wait for that (then dropped)
        self._initial = ((0.0, 0.0, 0.0), 0)
        self._deadlines: dict = {}  # scan id -> (deadline_s, dropped)
        self._expected_s = None  # the next scan's expected deadline
        self._missed_expected = None  # a passed expected deadline: held until a result past it is installed
        self._first_use_late = False
        self._first_used_id = 0  # the newest scan id a result was first used for (a re-install is not its first use)
        self._overdue_since = None
        self._taken_s: dict = {}  # sensor -> the newest scan taken in (first beam), placed in the map or not
        self.quiet_from_s = None  # the last scan before a silence past ``scan_max_age_s`` (the loop clears it)
        self._first_map = False  # a result holding a scan was installed: the overdue end counts from there (``watchdog``)
        self._first_scan_at = None  # when the first scan was received, until then
        self._exceeded = None  # a watchdog end is sticky: an install after it does not undo it (round 2 P1-2)
        self._watch_cache = None

    @property
    def timing_bypassed(self) -> bool:
        return self._timing_bypassed

    @timing_bypassed.setter
    def timing_bypassed(self, value: bool) -> None:
        self._timing_bypassed = bool(value)
        self._watch_cache = None  # the next read judges under the new setting

    # --- the exemption -----------------------------------------------------------------------------------------
    @property
    def exempt(self):
        return self._exempt

    @exempt.setter
    def exempt(self, value) -> None:
        if value != self._exempt:
            self.exempt_serial += 1
            self._exempt = value  # the key changes: an installed result of the old exemption no longer answers

    # --- keys and requests -------------------------------------------------------------------------------------
    def _key(self, correction_gen: int, loaded: bool) -> LayerKey:
        mission_gen, path_id = self.context
        return LayerKey(int(correction_gen), self.exempt_serial, mission_gen, tuple(path_id), bool(loaded))

    def current_key(self) -> LayerKey | None:
        r = self._request
        return None if r is None else self._key(r["version"], r["loaded"])

    def refresh(self, now_s: float, correction, version: int, *, current_pose, path_ahead, loaded: bool,
                direction: int = 0):
        """A request only (design 1.2): recorded and handed to the worker; returns None (nothing to read back)."""
        self._request = {"now_s": float(now_s), "correction": tuple(float(v) for v in correction),
                         "version": int(version), "current_pose": tuple(float(v) for v in current_pose),
                         "path_ahead": None if path_ahead is None else np.asarray(path_ahead, dtype=float).copy(),
                         "loaded": bool(loaded), "direction": int(direction), "odom_pose": None}
        self._settled = False
        if self._carries():
            self.counts["corrections_carried"] = self.counts.get("corrections_carried", 0) + 1
            return None  # the map in use still answers: the next scan's computation takes the new correction in
        self._submit(now_s)
        return None

    def _near(self, key, correction) -> bool:
        """Whether a result of ``key`` made with ``correction`` answers for the current key: the same one, or one that
        differs in the SLAM correction alone, by less than ``CARRY_M`` and ``CARRY_RAD`` where the truck is (lead
        2026-12-24). The scans it was made of keep their age limits; ``_as_installed`` takes the poses into its map. With
        a box exempted (it stands in the map, what the scans saw moves) by less than ``CARRY_BOX_M`` at the truck and at
        the box; not once the truck is off the place a beam was opened at (``_moved``): Codex 2026-12-24 P1-2, P1-3."""
        cur = self.current_key()
        if cur is None or key == cur:
            return cur is not None
        if replace(key, correction_gen=0) != replace(cur, correction_gen=0) \
                or self._moved(self._request["correction"]) is not None:
            return False
        now = self._request["current_pose"]
        back = invert(self._request["correction"])

        def off(p):
            was = compose(correction, compose(back, p))
            return math.hypot(was[0] - p[0], was[1] - p[1]), abs(math.remainder(was[2] - p[2], 2 * math.pi))

        (moved, turned), most = off(now), CARRY_M
        if self._exempt is not None:
            most = CARRY_BOX_M
            moved = max(moved, off((float(self._exempt[0]), float(self._exempt[1]), 0.0))[0])
        return moved < most and turned < CARRY_RAD

    def carried(self, applied=None) -> bool:
        """The installed result is of an earlier SLAM correction, and near enough to go on with. ``applied``: only
        while the correction the layer was last asked with is that one. Not before the loop read the truck's pose under
        it (``track``): one let in amid a tick stands the rest of that tick, whose pose is the one before it."""
        if applied is not None and (self._request is None or self._request["correction"] != tuple(applied)):
            return False
        return self._settled and self._carries()

    def _carries(self) -> bool:
        inst = self._installed
        return inst is not None and inst["key"] != self.current_key() and self._near(inst["key"], inst["correction"])

    def _as_installed(self, pose) -> tuple:
        """``pose`` of the current correction's map in the installed result's: the truck and what its scans saw keep
        their places to each other, whatever the correction moved both by."""
        inst, pose = self._installed, tuple(float(v) for v in pose)
        if inst is None or inst["key"] == self.current_key() or inst["correction"] == self._request["correction"]:
            return pose
        return compose(inst["correction"], compose(invert(self._request["correction"]), pose))

    as_installed = _as_installed  # for the loop's own look at the installed cells

    def track(self, current_pose, path_ahead, direction: int = 0) -> None:
        """Each control tick (the loop): the pose, the path still ahead and its gear leg's direction the next
        scan-driven computation checks from -- the Isaac runner refreshes with them at every scan; the key does not
        change (the leg is in it, so the direction within it is fixed)."""
        self._settled = True
        if self._request is not None:
            self._request["direction"] = int(direction)
            self._request["current_pose"] = tuple(float(v) for v in current_pose)
            self._request["path_ahead"] = None if path_ahead is None else np.asarray(path_ahead, dtype=float).copy()

    def note_way(self, pose, correction, loaded: bool) -> None:
        """The truck is at ``pose`` (the map's, under ``correction``) with this outline: the way it drives, kept in the
        odometry's frame, so a later correction moves it as it moves the scans."""
        at = compose(invert(tuple(float(v) for v in correction)), tuple(float(v) for v in pose))
        if self._way_in:
            (x, y, _), full = self._way_in[-1]
            if full == bool(loaded) and math.hypot(at[0] - x, at[1] - y) < WAY_IN_EVERY_M:
                return
        self._way_in = [*self._way_in, (at, bool(loaded))][-(int(WAY_IN_KEPT_M / WAY_IN_EVERY_M) + 2):]

    def flush(self, now_s: float) -> None:
        """Submit the computation the placements since the last submit asked for (``defer_submit``): after the
        loop's ``track()``, so the check runs from this tick's pose along this tick's path (Codex 5a impl P2-1)."""
        if self._dirty:
            self._submit(now_s)

    def _submit(self, now_s: float) -> None:
        r = self._request
        if r is None:
            return
        self._dirty = False
        job = dict(r)
        job["now_s"] = max(float(now_s), r["now_s"])
        job["key"] = self._submitted = self._key(r["version"], r["loaded"])
        job["exempt"] = copy.deepcopy(self._exempt)
        job["scan_id"] = getattr(self, "_placed_id", 0)  # the newest scan the copy holds
        job["newest_scan_s"] = max(self.last_scan_s.values(), default=None)
        job["newest_scan_last_s"] = max(self.last_beam_s.values(), default=None)
        job["grid"] = copy.deepcopy(self.grid)  # the worker owns its copy: the control thread never shares state
        # one entry per scan the copy holds, in its order (Codex 5b impl r1 P1: a mask belongs to its own placed scan,
        # not to its first beam time); the masks are never changed after placement
        masks = [self._promoted.get(id(s), (None, None))[1] for s in self.grid.scans] if self._promoted else []
        job["promoted"] = masks if any(m is not None for m in masks) else None
        job["moved"] = self._moved(r["correction"])
        job["shut"] = self._shut_at
        job["planning_pallet"] = self.planning_pallet
        job["looked_past"] = self.looked_past
        job["c_raw"] = bool(self.c_raw)
        job["on_points"] = self.on_points
        footprint, own = self.footprints(r["loaded"], r["direction"])
        job["footprint"], job["own"] = footprint, own
        if self.backs_out:
            job["way_in"], job["open_ahead_m"] = tuple(self._way_in), float(self.open_ahead_m)
            job["outlines"] = (self.loaded, self.unloaded)
        job["permission_config"] = self.permission.config
        job["odom_travel"] = None if self.odom_now is None else float(self.odom_now())
        self.worker.submit(job, _compute)

    def footprints(self, loaded: bool, direction: int = 0) -> tuple:
        return (self.loaded, self.loaded) if loaded else (self.unloaded, self.body)

    def next_leg_blocked(self, way, *, current_pose, direction: int, loaded: bool, speed_mps: float) -> str | None:
        """Why a leg may not be begun along ``way`` from a stand, on the snapshot the permission uses and leaving the
        permission as it is; None: it may. Occupied anywhere on the checked length (walking past unknown cells), or
        unknown nearer than the stop needs at ``speed_mps`` -- the Isaac cusp stall's two sensor checks; what lies
        farther the permission judges on the way, as on every leg."""
        if self.snapshot is None or (self._carries() and not self._settled):
            return "no_snapshot"
        footprint, own = self.footprints(loaded, direction)
        current_pose = self._as_installed(current_pose)
        way = np.asarray([self._as_installed(p) for p in way], dtype=float)
        cfg = self.permission.config
        near, past = (self.permission.check_path(self.snapshot, way, footprint, own, current_pose=current_pose,
                                                 direction=direction, unknown_passes=passes)
                      for passes in (False, True))
        if past.blocked == "occupied":
            return "occupied"
        if near.blocked in ("unknown", "edge") and near.verified_m < cfg.stopping.distance_m(speed_mps) + cfg.step_m:
            return "unknown"
        return None

    # --- scans -------------------------------------------------------------------------------------------------
    def add_scan(self, scan: RealScan, now_s: float, *, initial_correction=(0.0, 0.0, 0.0), initial_version: int = 0):
        """One scan received: checked, its deadlines registered (from its receipt), and queued for placement -- the
        raw odometry must reach past its last beam, so it is placed at a later tick head (``place_pending``) or
        dropped after ``place_wait_s``. Returns why it was dropped at once, or None."""
        self.counts["scans"] += 1
        if self._first_scan_at is None:
            self._first_scan_at = float(now_s)
        if self._expected_s is not None and now_s > self._expected_s and self._missed_expected is None:
            # the expectation this receipt comes too late for is recorded before it is replaced (Codex 5a impl
            # P1-2): held until a result holding this or a later scan is installed
            self._missed_expected = (float(now_s), self._expected_s, self._scan_id)
        self._scan_id += 1
        sid = self._scan_id
        last_lo = float(scan.last_s if scan.deadline_last_s is None else scan.deadline_last_s)
        self._deadlines[sid] = (last_lo + self.budget_s, False)
        self._expected_s = last_lo + self.scan_period_s + self.budget_s
        self._initial = (tuple(float(v) for v in initial_correction), int(initial_version))
        why = intake_refusal(scan, self.sensors)
        if why is not None:
            self.valid_stats.refused(scan.sensor, why)
            self._drop(sid)
            return why
        if self.map_view is None:
            self._note_no_return(scan, float(now_s))
        evidence = beam_evidence(scan, self.grid_config, self.sensors[scan.sensor][1])
        fraction = slam_fraction(scan)  # 5b: the sparse warning is about SLAM's count (the promoted beams left out)
        self._note_sparse(scan.sensor, float(now_s), fraction, float(np.mean(evidence)), not evidence.any())
        if not evidence.any():
            # no beam marks or clears anything (Codex 5a r2 P1): never placed, so neither the drive evidence nor the
            # installed result moves on -- its deadline stays unmet and the last good scan's still stops the truck
            self.counts["scans_empty"] += 1
            self.valid_stats.refused(scan.sensor, "empty_scan")
            self._drop(sid)
            return "empty_scan"
        recv_s = getattr(scan, "recv_s", None)
        self.valid_stats.accepted(scan.sensor, scan.first_s, float(now_s if recv_s is None else recv_s), fraction,
                                  finite_count(scan), fraction < self.valid_fraction_min)
        if fraction < self.valid_fraction_min:
            self.counts["scans_sparse"] += 1
        before = self._taken_s.get(scan.sensor)
        self._taken_s[scan.sensor] = float(scan.first_s)
        if before is not None and now_s - before > self.scan_max_age_s:  # it stood the truck by its age
            self.quiet_from_s = before  # the first scan after a silence: a pose of an earlier one is not new
        self._unplaced.append((sid, scan, float(now_s)))
        self.place_pending(now_s)
        return None

    def _note_sparse(self, sensor: str, now_s: float, fraction: float, usable: float, empty: bool) -> None:
        """A sparse (valid fraction below the minimum) or empty scan opens its sensor's episode, told once; the next
        scan that is neither ends it, told once with the lowest fraction seen (bundle 5a)."""
        open_ = self.sparse.get(sensor)
        if empty or fraction < self.valid_fraction_min:
            reason = "empty_scan" if empty else "sparse"
            if open_ is None:
                n = self._sparse_episodes.get(sensor, 0) + 1
                self._sparse_episodes[sensor] = n
                open_ = self.sparse[sensor] = {"since_s": now_s, "reason": reason, "fraction": fraction,
                                               "usable_fraction": usable, "min_fraction": fraction, "scans": 0,
                                               "episode": n}
                self._sparse_events.append(("scan_sparse", sensor, n, {  # at_s: when it happened (impl r1 P3)
                    "reason": reason, "fraction": fraction, "usable_fraction": usable, "at_s": float(now_s)}))
            open_.update(reason=reason, fraction=fraction, usable_fraction=usable,
                         min_fraction=min(open_["min_fraction"], fraction))
            open_["scans"] += 1
        elif open_ is not None:
            self._end_sparse(sensor, now_s)

    def _note_no_return(self, scan: RealScan, now_s: float) -> None:
        """Bundle 5b: a frame the driver could not mark (``no_return_unsupported``: no clearing) and closed guard
        sectors (``no_return_sector_closed``: their no-return beams stay unknown) are told when they change; the loop
        warns once per mission and the status keeps the newest."""
        mode = getattr(scan, "no_return_mode", None)
        if mode is None:
            return
        closed = tuple(sorted(int(v) for v in (scan.no_return_closed or ())))
        prev = self.no_return_state.get(scan.sensor)
        self.no_return_state[scan.sensor] = {"mode": mode, "closed": closed, "at_s": now_s}
        if mode != "nr1" and (prev is None or prev["mode"] != mode):
            self._sparse_events.append(("no_return_unsupported", scan.sensor, 0, {"ranges": mode, "at_s": now_s}))
        if closed and (prev is None or prev["closed"] != closed):
            static = self.no_return_static or {}
            self._sparse_events.append(("no_return_sector_closed", scan.sensor, 0, {
                "sectors": list(closed), "sector_deg": static.get("sector_deg"),
                "sector_base_deg": static.get("sector_base_deg"), "at_s": now_s}))

    def _end_sparse(self, sensor: str, now_s: float) -> None:
        ep = self.sparse.pop(sensor)
        self._sparse_events.append(("scan_sparse_end", sensor, ep["episode"], {
            "min_fraction": ep["min_fraction"], "scans": ep["scans"], "duration_s": float(now_s) - ep["since_s"],
            "at_s": float(now_s)}))

    def slam_eligible(self, scan: RealScan) -> bool:
        """Whether a scan this layer took also goes to SLAM: not a sparse one (bundle 5a -- SLAM's input as before; 5b:
        the promoted no-return beams never count)."""
        return slam_fraction(scan) >= self.valid_fraction_min

    def valid_summary(self) -> dict:
        """Per sensor, the accepted scans' valid share and finite returns (min, p1, p5, p50), the sparse share and the
        longest sparse stretch (plan 2026-12-07 D2a): called once after the run's closing, never while it drives."""
        return self.valid_stats.summary()

    def close_sparse(self, now_s: float) -> None:
        """The run's end: every open sparse episode is ended once."""
        for sensor in list(self.sparse):
            self._end_sparse(sensor, now_s)

    def take_sparse_events(self) -> list:
        """(kind, sensor, episode, values) in order since the last call: ``scan_sparse`` / ``scan_sparse_end``."""
        out, self._sparse_events = self._sparse_events, []
        return out

    def take_inside_free_events(self) -> list:
        """PR-c1 C5: the placed scans' inside-body verdicts since the last call (``inside_free`` rows)."""
        out, self._inside_free_events = self._inside_free_events, []
        return out

    def _drop(self, sid: int) -> None:
        self.counts["scans_dropped"] += 1
        if sid in self._deadlines:  # a newer installed result may have held its deadline already (round 5 P2-1)
            self._deadlines[sid] = (self._deadlines[sid][0], True)

    def place_pending(self, now_s: float) -> None:
        """Place every waiting scan the odometry now reaches past and the inside-body gate can judge (in order); drop
        one waiting too long."""
        keep = []
        placed = False
        for sid, scan, received in self._unplaced:
            if now_s - received > self.place_wait_s:
                self._drop(sid)  # waited too long, whether or not it could be placed now (Codex 5a impl P3)
                continue
            decided = self.inside_free_decided is None or self.inside_free_decided(float(scan.last_s) + span_margin(scan))
            pose = self.placer(float(scan.first_s), float(scan.last_s)) if decided else None
            if pose is None:
                keep.append((sid, scan, received))
                continue
            far = None
            if self.map_view is not None:
                scan, *far = self._open_far(scan, pose)
                self._note_no_return(scan, float(now_s))
            self._place(sid, scan, pose, far)
            placed = True
        self._unplaced = keep
        if placed:
            if self._request is None:
                correction, version = self._initial
                self._request = {"now_s": float(now_s), "correction": correction, "version": version,
                                 "current_pose": (0.0, 0.0, 0.0), "path_ahead": None, "loaded": False,
                                 "direction": 0, "odom_pose": None}
            if self.defer_submit:
                self._dirty = True
            else:
                self._submit(now_s)

    def _returns_inside(self, ranges, scan, laser_in_rear) -> bool:
        """Whether a beam came back from inside the truck's outline (one too close to read counts)."""
        x0, y0, yaw = (float(v) for v in laser_in_rear)
        near, hit = ranges == -np.inf, np.isfinite(ranges)
        at, r = yaw + np.asarray(scan.angles_rad, dtype=float), np.where(hit, ranges, 0.0)
        x, y = x0 + r * np.cos(at), y0 + r * np.sin(at)
        inside = (x >= -self.body.rear_m) & (x <= self.body.front_m) & (np.abs(y) <= self.body.half_width_m)
        return bool(np.any(near | (hit & inside)))

    def _moved(self, correction) -> list | None:
        """Per scan of the grid, the beams the map opened at a place the truck is now known not to have been at (the
        correction moved it ``FAR_MOVED_M`` or ``FAR_TURNED_RAD`` since): not cleared any more, until a scan placed
        there says so. None: none."""
        if not self._far:
            return None
        out = []
        for s in self.grid.scans:
            _, mask, was = self._far.get(id(s), (None, None, None))
            if mask is not None:
                now = compose(correction, s.odom_rear)
                turned = abs(math.remainder(now[2] - was[2], 2 * math.pi))
                if math.hypot(now[0] - was[0], now[1] - was[1]) < FAR_MOVED_M and turned < FAR_TURNED_RAD:
                    mask = None
            out.append(mask)
        return out if any(m is not None for m in out) else None

    def _open_far(self, scan: RealScan, pose) -> tuple:
        """``(scan, beams, rear)``: the scan with the beams without a value cleared as a no-return is -- unless the
        registered map has something that near, or the LiDAR is covered that way (``MapView.covered``, kept for
        ``shut_hold``) -- those beams, and the pose the map was asked at (they go once the truck was not there). What was
        seen there before stays (the baseline of the promoted beams). ``no_return_closed`` keeps naming
        every sector without a return the map has something in: warned and recorded as before."""
        shut = tuple(scan.shut_sectors or ())
        correction = self._initial[0] if self._request is None else self._request["correction"]
        rear = compose(correction, tuple(float(v) for v in pose))
        expected = self.map_view.expected(rear, shut) if shut else frozenset()
        self._shut_at = covered = self.map_view.covered(expected)
        silent = None if scan.silent_rad is None else np.asarray(scan.silent_rad, dtype=float)
        if silent is None or not np.isfinite(silent).any():
            return scan, None, rear
        take = np.isfinite(silent) & (np.asarray(scan.ranges_m, dtype=float) != -np.inf)  # -inf: too near to read
        ways = silent[take]
        limit_m = float(scan.no_return_limit_m)
        reach = np.where(self.map_view.clear(rear, ways, limit_m), limit_m, 0.0)
        back = np.asarray(scan.valid, dtype=bool) & np.isfinite(scan.ranges_m) & ~np.asarray(scan.self_hit, dtype=bool)
        if back.any() and not reach.all():  # past the end of a thing this scan sees
            at = np.asarray(scan.angles_rad, dtype=float)[back] + float(self.sensors[scan.sensor][0][2])
            shut_ = reach == 0.0
            reach[shut_] = self.map_view.beside_seen(rear, ways[shut_], (at, np.asarray(scan.ranges_m)[back]), limit_m)
        reach_all = np.full(np.shape(silent), limit_m)
        reach_all[take] = reach
        take[take] = self.map_view.empty(rear, ways) | ((reach > 0.0) & ~self.map_view.of(ways, covered))
        take &= ~np.asarray(scan.no_return, dtype=bool)
        if not take.any():
            return scan, None, rear
        limit = scan.limit_m
        if limit is not None:
            limit = np.where(take, reach_all, np.asarray(limit, dtype=float))
        return replace(scan, valid=np.asarray(scan.valid, dtype=bool) | take, limit_m=limit,
                       ranges_m=np.where(take, np.inf, np.asarray(scan.ranges_m, dtype=float)),
                       no_return=np.asarray(scan.no_return, dtype=bool) | take,
                       no_return_closed=tuple(v for v in scan.no_return_closed if v in expected)), take, rear

    def shut_hold(self, direction: int = 1) -> tuple:
        """The closed sectors on the way ``direction`` (1 ahead, -1 back) in the snapshot the permission uses: its newest
        scan has no return from them where the map has something. (): none."""
        shut = None if self._installed is None else self._installed.get("shut")
        return self.map_view.toward(shut, direction) if shut else ()

    def _place(self, sid: int, scan: RealScan, pose, far=None) -> None:
        valid = _beam_valid(scan)
        laser_in_rear, may_clear, _provenance = self.sensors[scan.sensor]
        ranges = np.where(valid, np.asarray(scan.ranges_m, dtype=float), np.nan)
        inside_free = None
        if self.inside_free_gate is not None:
            # PR-c1 C5: the scan's whole beam span -- the last beam's range (deadline_last_s .. last_s) widens the
            # first beam's start by the same width -- judged by the gate; anything but "on" keeps the inside unfreed
            margin = span_margin(scan)
            try:
                verdict = str(self.inside_free_gate(float(scan.first_s), float(scan.last_s), margin))
            except Exception as exc:  # noqa: BLE001 -- a failing gate is an off verdict, never a FREE
                verdict = f"off:gate_error:{type(exc).__name__}"
            if verdict == "on" and self.inside_free_clean_only and self._returns_inside(ranges, scan, laser_in_rear):
                verdict = CleanScanGate.RETURNS_OFF
            inside_free = verdict == "on"
            self._inside_free_events.append({"t": "inside_free", "sensor": scan.sensor, "first_s": float(scan.first_s),
                                             "last_s": float(scan.last_s), "verdict": verdict})
            del self._inside_free_events[:-256]
        placed = ObstacleScan(
            float(scan.first_s), scan.sensor, tuple(float(v) for v in pose), tuple(float(v) for v in laser_in_rear),
            np.asarray(scan.angles_rad, dtype=float), ranges,
            np.asarray(scan.self_hit, dtype=bool) | ~valid, bool(may_clear),
            (self.body.front_m, self.body.rear_m, self.body.half_width_m),
            None if scan.limit_m is None else np.asarray(scan.limit_m, dtype=float), inside_free=inside_free,
            less_error=(0.0, 0.0) if self.scan_less is None else self.scan_less(float(scan.first_s), float(scan.last_s)))
        self.grid.add_scan(placed)
        self.last_scan_s[scan.sensor] = float(scan.first_s)  # FREE age from the first beam (conservative)
        self.last_beam_s[scan.sensor] = float(scan.last_s if scan.deadline_last_s is None else scan.deadline_last_s)
        self._placed_id = sid
        self.grid.prune(float(scan.first_s))  # the original keeps what a snapshot may still use (Codex 5a impl P2-5)
        nr = getattr(scan, "no_return", None)
        if nr is not None and np.shape(nr) == valid.shape and np.any(nr):
            # keyed by the placed scan itself (held here, so its id stays its own while the grid holds it)
            self._promoted[id(placed)] = (placed, np.asarray(nr, dtype=bool).copy())
        if far is not None and far[0] is not None:
            self._far[id(placed)] = (placed, *far)
        if self._promoted:
            held = {id(s) for s in self.grid.scans}
            self._promoted = {k: v for k, v in self._promoted.items() if k in held}
            self._far = {k: v for k, v in self._far.items() if k in held}

    # --- install (control thread, tick head) ---------------------------------------------------------------------
    def install_ready(self, now_s: float, odom_travel=None) -> int:
        """Place the waiting scans, then install the finished results whose key is the current one; others are
        counted and dropped. ``odom_travel``: the raw odometry's path length now (the travel since the request
        is taken off the result's verified distance)."""
        self.place_pending(now_s)
        # the deadlines as they stand before anything is installed: an overdue held past its end at this instant is
        # the end even when a timely result arrives now (Codex 5a impl round 2 P1-2)
        self._watch_cache = None
        self.watchdog(now_s)
        installed = 0
        for job, result in self.worker.take():
            if job.get("compute_s") is not None:
                last_ = job.get("newest_scan_last_s")
                self._compute_rows.append({
                    "t": "layer_compute", "ms": round(1e3 * job["compute_s"], 2),
                    "planning": job.get("planning_pallet") is not None, "scan_id": job["scan_id"],
                    # its newest scan's first use, as the budget judges it: once for each scan
                    "first_use_ms": None if last_ is None or not self._near(job["key"], job["correction"])
                    or job["scan_id"] <= self._first_used_id else round(1e3 * (now_s - last_), 2)})
                del self._compute_rows[:-256]
            if not self._near(job["key"], job["correction"]):
                self.counts["stale_results"] += 1
                continue
            self.snapshot = result["snapshot"]
            # the path check ran in the worker (Codex 5a impl P2-5): installed as DrivePermission.update would
            perm = self.permission
            perm.snapshot, perm.path_check, perm._driven_since_m = self.snapshot, result["check"], 0.0  # noqa: SLF001
            # the direction the check was walked in: a possible motion the other way is held to its stop arc only
            perm.path_direction = 1 if int(job["direction"]) > 0 else (-1 if int(job["direction"]) < 0 else 0)
            start = job.get("odom_travel")
            if start is not None and odom_travel is not None:
                perm.advance(float(odom_travel) - start)  # the path driven, not the straight line (P2-3)
            # first used at this tick (installed at the tick head, read by this tick's control)
            self._installed = {"key": job["key"], "newest_scan_s": job["newest_scan_s"], "scan_id": job["scan_id"],
                               "first_used_s": float(now_s), "planning": result.get("planning"),
                               "correction": job["correction"], "c_raw": result.get("c_raw"),
                               "shut": job.get("shut") or frozenset()}
            # first use within B of the newest scan's last beam (design 9, Codex 5a impl P1-2) -- judged once per
            # scan: a re-projection of a scan first used in time is not late (round 2 P2-2)
            if job["scan_id"] > self._first_used_id:
                self._first_used_id = job["scan_id"]
                last = job.get("newest_scan_last_s")
                self._first_use_late = last is not None and now_s - last > self.budget_s + 1e-6
            for sid in [s for s in self._deadlines if s <= job["scan_id"]]:
                del self._deadlines[sid]  # held by this result (a dropped one: by this newer result)
            if self._missed_expected is not None and job["scan_id"] > self._missed_expected[2]:
                self._missed_expected = None  # a result holding a scan received after the missed expectation
            self.counts["installs"] += 1
            installed += 1
            if not self._first_map and self.snapshot.scans_used > 0:  # a grid without a scan is none
                self._first_map = True
                if self._first_scan_at is not None:  # for the record: how long this computer's start took
                    self.counts["first_map_s"] = round(float(now_s) - self._first_scan_at, 3)
        self._watch_cache = None  # the next read sees what was just installed
        return installed

    def advance(self, distance_m: float) -> None:
        self.permission.advance(distance_m)

    # --- answers -----------------------------------------------------------------------------------------------
    def installed_key(self):
        return None if self._installed is None else self._installed["key"]

    def installed_c_raw(self):
        """10b-3b: the installed result's (raw ``GridSnapshot``, ((x, y, yaw, age), ...) of the scans placed in it)
        when its job asked for them (``c_raw``), else None."""
        return None if self._installed is None else self._installed.get("c_raw")

    def installed_correction(self):
        """The correction the installed result was computed with (None: nothing installed)."""
        return None if self._installed is None else tuple(float(v) for v in self._installed["correction"])

    def installed_newest_s(self):
        """The installed result's newest scan (first beam), not the newest placed one (Codex 5a impl P2-7)."""
        return None if self._installed is None else self._installed["newest_scan_s"]

    def installing(self, ignore_correction: bool | None = None) -> bool:
        """No result yet, or the installed one is not the current key's. ``ignore_correction``: only a different
        correction generation does not count (the operator's snapshot bypass, 5c-1 r2 P2-3) -- a different mission,
        path, exemption or load still does. False: the current correction's own result only; None: one ``carried``
        answers too."""
        if ignore_correction is None:
            if self.carried():
                return False
            ignore_correction = self.correction_bypassed
        if self._installed is None:
            return True
        cur = self.current_key()
        if cur is None:
            return True
        if ignore_correction:
            # the generation's number only: the result was made with the same correction values (5c-1 r3 P1: an
            # older correction's grid with the newer correction's pose would mix two frames)
            same = self._installed.get("correction") == self._request["correction"]
            return not same or replace(self._installed["key"], correction_gen=0) != replace(cur, correction_gen=0)
        if self._installed["key"] != cur:
            self._draw_exact()
            return True
        return False

    def _draw_exact(self) -> None:
        """Somebody waits for the current correction's own map: asked for with the next ``flush``, not at the next scan
        (with a correction for every scan it would be one behind for ever)."""
        if self._carries() and self._submitted != self.current_key():
            self._dirty = True

    def limit(self, now_s: float, *, current_pose, curvature_inv_m: float, direction: int, loaded: bool,
              cap_mps: float, ignore_correction: bool | None = None, evidence_s: float | None = None,
              path_end_slack_m: float = 0.0, path_end_ahead_m: float | None = None,
              against_path_arc_only: bool = False, stop_arc_only: bool = False, path_end_over_m: float = 0.0):
        """``evidence_s`` (5d, design 7.1 6): the instant the evidence must still hold at -- the scans' and the FREE
        evidence's ages are judged there (the latest write of this tick's DRIVE); the installs and the watchdog's
        deadlines, which change state, at ``now_s``. None: ``now_s`` (as before). ``path_end_slack_m``,
        ``path_end_ahead_m``, ``against_path_arc_only``, ``stop_arc_only``, ``path_end_over_m``: ``DrivePermission.allowed_speed``'s
        (U3e-1b; the possible motion against the path's direction and the stop arc alone, HIL 2026-12-06), after every
        check here."""
        ev = float(now_s) if evidence_s is None else float(evidence_s)
        early = None
        if self.installing(ignore_correction):
            early = "snapshot_installing"
        else:
            newest = self._installed["newest_scan_s"]
            if not self.timing_bypassed and (newest is None or ev - newest > self.scan_max_age_s):
                early = "scan_stale"
            else:
                early = self.watchdog(now_s)
        if early is not None:
            # 8.1 follow-up 2 (Codex plan r1 P2-1): an early return has no arc -- it names itself as the last answer
            self.permission.last_answer = {"branch": early, "value": 0.0}
            return 0.0, early
        footprint, own = self.footprints(loaded, direction)
        current_pose = self._as_installed(current_pose)
        kw = {}
        if path_end_slack_m > 0.0:
            kw["path_end_slack_m"] = float(path_end_slack_m)
            if path_end_ahead_m is not None:
                kw["path_end_ahead_m"] = float(path_end_ahead_m)
        if against_path_arc_only:
            kw["against_path_arc_only"] = True
        if stop_arc_only:
            kw["stop_arc_only"] = True
        if path_end_over_m > 0.0:
            kw["path_end_over_m"] = float(path_end_over_m)
        if self.wheel_band is not None:
            low, high = self.wheel_band()
            kw["curvature_slack_inv_m"] = max(high - float(curvature_inv_m), float(curvature_inv_m) - low, 0.0)
        perm, cfg = self.permission, self.permission.config
        newest = self._installed["newest_scan_s"]
        older = 0.0 if self.timing_bypassed or newest is None else ev - newest - self.scan_age_in_stop_s
        if self.late_maps:  # the next map comes as late as the last ones did: what this one does not show stops it then
            self._older = [(t_, o_) for t_, o_ in self._older if 0.0 <= ev - t_ < self.AGE_HELD_S and o_ > older]
            self._older.append((ev, older))
            older = self._older[0][1]
        if older > 0.0:  # what came since is unseen for longer: a longer stop, not a stand (lead 2026-12-24)
            perm.config = replace(cfg, sensor_timeout_s=cfg.sensor_timeout_s + older,
                                  evidence_max_age_s=cfg.evidence_max_age_s + older, end_stopping=cfg.stopping,
                                  stopping=replace(cfg.stopping, latency_s=cfg.stopping.latency_s + older))
        try:
            got = perm.allowed_speed(ev, self.last_scan_s, current_pose=current_pose,
                                     curvature_inv_m=curvature_inv_m, direction=direction,
                                     footprint=footprint, own_footprint=own, speed_cap_mps=cap_mps, **kw)
            # not of a stop alone: whether what is there can be stopped before at all is the permission's own to say
            return got if self.new_things is None or stop_arc_only else self.new_things.speed(ev, perm, *got, current_pose)
        finally:
            perm.config = cfg

    def watchdog(self, now_s: float) -> str | None:
        if self._watch_cache is not None and self._watch_cache[0] == now_s:
            return self._watch_cache[1]
        if not self.worker.alive:
            self._watch_cache = (now_s, "layer_worker_dead")
            return "layer_worker_dead"
        if self._exceeded is not None and not (self.timing_bypassed and self._exceeded == "layer_latency_exceeded"):
            self._watch_cache = (now_s, self._exceeded)
            return self._exceeded
        if self.timing_bypassed:
            self._watch_cache = (now_s, None)  # the deadlines are bypassed; the worker and the source were judged
            return None
        if not self._first_map and self._first_scan_at is not None and now_s - self._first_scan_at > FIRST_MAP_MAX_S:
            self._exceeded = "layer_first_map_missing"
            self._watch_cache = (now_s, self._exceeded)
            return self._exceeded
        passed = any(d < now_s for d, _ in self._deadlines.values())
        if self._expected_s is not None and now_s > self._expected_s and self._missed_expected is None:
            # held until a result holding a later-received scan is installed (a late receipt alone does not release)
            self._missed_expected = (now_s, self._expected_s, self._scan_id)
        # one lost scan ages the map in use past the limit while the next one is still inside its own deadline: that is
        # late too -- the truck stands and drives on from the next map (two runs latched there, 2026-12-17). 1 us short
        # of the limit, so the readiness's check of the same instant never comes first; once waiting, AGE_RELEASE_S
        newest = None if self._installed is None else self._installed["newest_scan_s"]
        old = newest is not None and now_s - newest > self.scan_max_age_s - (
            1e-6 if self._overdue_since is None else AGE_RELEASE_S)
        late = passed or self._missed_expected is not None or self._first_use_late
        overdue = old or (late and not (self.late_maps and self._first_map))
        reason = None
        if overdue and not self._first_map:
            # the operating start: the scans queued before the first tick are past their deadlines as they come in and
            # the first computation is a cold one -- nothing is driven before a map (``ok``), so the wait has its own
            # bound above and the overdue end counts from the first map on
            reason = "layer_overdue"
        elif overdue:
            if self._overdue_since is None:
                self._overdue_since = float(now_s)
            reason = "layer_latency_exceeded" if now_s - self._overdue_since > self.overdue_end_s else "layer_overdue"
            if reason == "layer_latency_exceeded":
                self._exceeded = reason
        else:
            self._overdue_since = None
        self._watch_cache = (now_s, reason)
        return reason

    def take_compute_rows(self) -> list:
        """Each finished computation's time and its newest scan's delay to this tick (the budget judges that one); and
        each stand before something new."""
        out, self._compute_rows = self._compute_rows, []
        if self.new_things is not None:
            out, self.new_things.rows = out + self.new_things.rows, []
        return out

    @property
    def overdue_since(self) -> float | None:
        """Since when the map has been late in a row, or None."""
        return self._overdue_since

    @property
    def source_ended(self) -> bool:
        """The scan source's own end (lost, or its evidence boundary) waits for this tick's latch."""
        return self._exceeded in ("scan_source_lost", "scan_generation_changed")

    def source_lost(self, sensor: str) -> None:
        """The scan source said it is disconnected (design 3: an explicit loss is the end at once, not the
        watchdog's wait for a late scan -- Codex 5a impl round 3 P2-3); the end is sticky until the loop latches on
        it, and the layer is not ok until the source says it is back (round 4 P2-3)."""
        self._exceeded = "scan_source_lost"
        self._first_scan_at = None
        self._watch_cache = None
        self.counts["sources_lost"] = self.counts.get("sources_lost", 0) + 1
        self.disconnected.add(str(sensor))
        self.valid_stats.boundary(sensor)

    def source_connected(self, sensor: str) -> None:
        """The scan source says it is connected again (its scans still have to come and be installed)."""
        self.disconnected.discard(str(sensor))

    def evidence_boundary(self) -> None:
        """The operating run's scan evidence boundary (unlock U3a, plan 2.5: a producer change or a lost
        qualification): a sticky end the loop latches on (``scan_generation_changed``); the loop resets the grid."""
        self._exceeded = "scan_generation_changed"
        self._first_scan_at = None
        self.valid_stats.boundary()
        self._watch_cache = None
        self.counts["evidence_boundaries"] = self.counts.get("evidence_boundaries", 0) + 1

    def end_taken(self) -> None:
        """The loop latched on the watchdog's end: the deadlines start again from the next result (a rearm follows)."""
        if self._exceeded == "layer_first_map_missing":
            self._first_scan_at = None  # the next scan's clock (a new generation's or source's scan keeps its own)
        self._exceeded = None
        self._overdue_since = None
        self._watch_cache = None

    def ok(self, now_s: float) -> bool:
        """Alive, the first map in, a result installed (an invalidated one is a wait, not a fault) and scans arriving -- a
        scan late within the watchdog's end is its wait, not this fault (Codex 5a impl round 2 P2-1): a source gone
        for good is the watchdog's ``layer_latency_exceeded`` at its end."""
        if not self.worker.alive or self._installed is None or not self._first_map or self.disconnected:
            return False
        if self.timing_bypassed:
            return True  # the scan age is bypassed (5c-1); the worker and the source were judged above
        newest = max(self.last_scan_s.values(), default=None)
        if newest is not None and now_s - newest <= self.scan_max_age_s + self.scan_period_s:
            return True
        return self.watchdog(now_s) == "layer_overdue"

    def planning_grid(self, pallet_key):
        """The installed planning occupancy for ``pallet_key`` (the frozen pallet and the correction generation), or
        None when not ready (design 1.2: the hook refuses ``planning_grid_not_ready``)."""
        inst = self._installed
        if inst is None or inst["planning"] is None or inst["planning"][0] != pallet_key:
            self._draw_exact()
            return None
        return inst["planning"][1]


def _baseline_grid(grid: ObstacleGrid, promoted: list) -> ObstacleGrid:
    """The grid copy with every promoted no-return beam off: no range and the truck's own, so it neither marks nor
    clears -- each such scan as the layer placed it before bundle 5b. ``promoted``: one mask (or None) per scan of
    the copy, in its order."""
    if len(promoted) != len(grid.scans):
        raise ValueError("one promoted mask entry per scan of the grid copy")
    base = ObstacleGrid(grid.config)
    base.version = grid.version
    scans = deque()
    for s, m in zip(grid.scans, promoted):
        if m is not None and m.shape == np.shape(s.ranges_m):
            s = replace(s, ranges_m=np.where(m, np.nan, np.asarray(s.ranges_m, dtype=float)),
                        self_hit=np.asarray(s.self_hit, dtype=bool) | m)
        scans.append(s)
    base.scans = scans
    return base


def _compute(job: dict) -> dict:
    """The worker's part: the driving snapshot (with the exemption) and the planning snapshot (the frozen pallet's
    returns suppressed) on the job's own grid copy. With promoted no-return beams in the copy (bundle 5b) the baseline
    without them is computed first: its final OCCUPIED is kept in the driving snapshot, and the planning snapshot is
    built from it alone."""
    grid, now_s = job["grid"], job["now_s"]
    if job.get("moved"):
        grid = _baseline_grid(grid, job["moved"])
    promoted = job.get("promoted")
    plan_grid = grid
    grid.clears = {}  # the job's own copy: its snapshots differ by the hits only, so the clearing is worked out once
    if promoted:
        plan_grid = _baseline_grid(grid, promoted)
        plan_grid.clears = {}
        base = plan_grid.snapshot(now_s, job["correction"], job["version"])
        raw = grid.snapshot(now_s, job["correction"], job["version"], keep_occupied=base.state == OCCUPIED)
    else:
        raw = grid.snapshot(now_s, job["correction"], job["version"])
    points = None
    if job.get("looked_past") or job.get("on_points"):
        cfg = grid.config
        points, looks = scan_points(grid.scans, now_s, job["correction"], cfg.occupied_max_age_s, cfg.range_min_m, cfg.max_mark_m)
        raw = snapshot_on_points(raw, points, looks) if job.get("on_points") else looked_past(raw, points, looks)
    snapshot = exempt_region(raw, job["exempt"]) if job["exempt"] is not None else raw
    planning = None
    pallet = job.get("planning_pallet")
    if pallet is not None:
        rect, pallet_key = pallet
        suppress = [(*rect, True)]
        occ = snapshot_to_occupancy(plan_grid.snapshot(now_s, job["correction"], job["version"], suppress=suppress,
                                                       table_marks=True))
        # plan 2026-12-17-far-growth-replan: the plan worker's second try, with a far wall as it looks from near
        near = plan_grid.near_occupied(now_s, job["correction"], occ.occupied, suppress=suppress)
        if job.get("on_points"):  # the pallet's own returns off, as they are from ``occ``
            (cx, cy, yaw, half_l, half_w), c, s = rect, math.cos(rect[2]), math.sin(rect[2])
            u, v = (points[:, 0] - cx) * c + (points[:, 1] - cy) * s, (points[:, 1] - cy) * c - (points[:, 0] - cx) * s
            others = points[(np.abs(u) > half_l + PALLET_AROUND_M) | (np.abs(v) > half_w + PALLET_AROUND_M)]
            occ = replace(occ, occupied=on_points(occ.occupied, (occ.origin_x_m, occ.origin_y_m), occ.resolution_m, others))
            near = occ.occupied
        # the beams of this instant, the no-return ones the map answers for among them (#1181), say what is seen empty
        planning = (pallet_key, occ.with_near(near, grid.unseen(now_s, job["correction"], near)))
        # each hit's own range bound grows the pallet for that hit alone (Codex 5a impl round 7 P2): a far scan's
        # wide bound does not clear what only a near scan saw beside the pallet
    if job.get("way_in"):
        snapshot = on_way_in(snapshot, job)
    path = job["path_ahead"]
    if path is None:
        path = np.asarray([job["current_pose"]], dtype=float)
    check = DrivePermission(job["permission_config"]).check_path(
        snapshot, path, job["footprint"], job["own"], current_pose=job["current_pose"], direction=job["direction"])
    c_raw = None
    if job.get("c_raw"):
        planned = raw  # C's own planning grids: as raw, with the marks a truck in motion will meet (``table_marks``)
        if any(max(s.less_error) > 0.0 for s in grid.scans):
            kept = None if not promoted else plan_grid.snapshot(now_s, job["correction"], job["version"],
                                                                table_marks=True).state == OCCUPIED
            planned = grid.snapshot(now_s, job["correction"], job["version"], keep_occupied=kept, table_marks=True)
        c_raw = (raw, placed_scans(grid, now_s, job["correction"]), planned)
    return {"snapshot": snapshot, "path_ahead": path, "planning": planning, "check": check, "c_raw": c_raw}


def placed_scans(grid, now_s: float, correction) -> tuple:
    """((x, y, yaw, age), ...): the rear pose in the map (``correction`` o the scan's odometry pose, as the grid
    projects it) and the age of every scan ``grid.snapshot(now_s, correction)`` places -- the same selection (kept
    after the prune, not measured after the instant)."""
    out = []
    for scan in grid.scans:
        age = float(now_s) - float(scan.stamp_s)
        if age < -1e-9 or age > grid.config.occupied_max_age_s:
            continue
        x, y, yaw = compose(correction, scan.odom_rear)
        out.append((float(x), float(y), float(yaw), age))
    return tuple(out)


def intake_refusal(scan: RealScan, sensors: dict) -> str | None:
    """Why the layer refuses a scan's structure at once (``RealLayer.add_scan``), or None. ``sensors``: the layer's
    checked sensors (name -> (mount, may_clear, provenance)). Shared with the offline L4 start check (real survey plan
    2.7-4): a scan the layer refuses goes to neither the layer nor SLAM (``real_run.deliver_scans``). A sparse scan is
    no refusal (bundle 5a: ``valid_fraction``); an empty one is the layer's own (``beam_evidence``)."""
    if scan.sensor not in sensors:
        return "unknown_sensor"
    shape = np.shape(scan.angles_rad)
    arrays = [scan.ranges_m, scan.valid, scan.self_hit] + ([] if scan.limit_m is None else [scan.limit_m])
    if len(shape) != 1 or shape[0] == 0 or any(np.shape(a) != shape for a in arrays):
        return "beam_shape"  # one 1-D array per beam, all alike (Codex 5a r2 P3): never folded into a fraction
    if sensors[scan.sensor][1] and scan.limit_m is None:
        return "no_beam_limit"  # a sensor that may clear needs its per-beam height limit (design 1.1)
    return None


def valid_fraction(scan: RealScan) -> float:
    """The share of the scan's beams that are valid readings (``_beam_valid``); below ``VALID_FRACTION_MIN`` the scan
    is sparse."""
    valid = _beam_valid(scan)
    return float(np.mean(valid)) if valid.size else 0.0


def finite_count(scan: RealScan) -> int:
    """The scan's finite returns SLAM could match: valid, finite, positive and not the truck's own (the self mask),
    the promoted no-return beams (+inf) never among them (plan 2026-12-07 D2a)."""
    r = np.asarray(scan.ranges_m, dtype=float)
    valid = _beam_valid(scan) & np.isfinite(r)
    own = np.asarray(scan.self_hit, dtype=bool)
    if own.shape == valid.shape:
        valid = valid & ~own
    return int(valid.sum())


def slam_fraction(scan: RealScan) -> float:
    """``valid_fraction`` without the promoted no-return beams (bundle 5b plan 3): SLAM's and the sparse warning's
    count, as before 5b. A synthetic scan's own +inf beams are not promoted and still count."""
    valid = _beam_valid(scan)
    nr = getattr(scan, "no_return", None)
    if nr is not None and np.shape(nr) == valid.shape:
        valid = valid & ~np.asarray(nr, dtype=bool)
    return float(np.mean(valid)) if valid.size else 0.0


def slam_eligible(scan: RealScan, minimum: float = VALID_FRACTION_MIN) -> bool:
    """Whether SLAM may take the scan (the operating layer's and the survey L4's one rule)."""
    return slam_fraction(scan) >= float(minimum)


def evidence_config(layer: dict) -> GridConfig:
    """A grid config carrying what ``beam_evidence`` reads (range_min_m, max_mark_m, max_clear_m, resolution_m and the
    range error bound) from the layer file, the hall, ages and error table neutral and unread by it: the survey's L4
    judges an empty scan by the operating layer's own rule (Codex 5a impl r1 P2-3)."""
    from types import SimpleNamespace

    zero = AgeErrorTable((0.0,), (0.0,), (0.0,))
    return real_layer_configs(layer, error_table=zero, budget_s=0.0, scan_period_s=0.1, state_delay_s=0.0,
                              v_scan_mps=0.0, kappa_max_inv_m=0.0,
                              hall=SimpleNamespace(x_min_m=0.0, x_max_m=1.0, y_min_m=0.0, y_max_m=1.0))[0]


def beam_evidence(scan: RealScan, grid_config: GridConfig, may_clear: bool) -> np.ndarray:
    """Per beam: whether the shared grid takes any evidence from it (Codex 5a r4-r7) -- a valid beam, not the truck's
    own, that is a near return (-inf, or finite below ``range_min_m``: the grid marks it whatever its limit), a hit the
    grid may mark (``_marks``), or a ray the grid clears along (``_clear_group``'s length before the body and the
    erosion, positive). The grid's own expressions, read here without changing the grid."""
    ok, near, mark, clear_to = beam_use(scan, grid_config, may_clear)
    return ok & (near | mark | (clear_to > 0.0))


def beam_use(scan: RealScan, grid_config: GridConfig, may_clear: bool) -> tuple:
    """``(ok, near, mark, clear_to)`` per beam, ``beam_evidence``'s parts: valid and not the truck's own, a near
    return, a hit the grid may mark, and the length the grid clears along it (0 where it clears nothing) -- what row
    4b's picture draws (Codex PR-c2 impl round 8 P2)."""
    cfg = grid_config
    r = np.asarray(scan.ranges_m, dtype=float)
    ok = _beam_valid(scan) & ~np.asarray(scan.self_hit, dtype=bool)
    limit = np.full(r.shape, np.inf) if scan.limit_m is None else np.asarray(scan.limit_m, dtype=float)
    finite = np.isfinite(r)
    with np.errstate(invalid="ignore"):
        near = (r == -np.inf) | (finite & (r < cfg.range_min_m))
        mark = finite & (r >= cfg.range_min_m) & (r <= cfg.max_mark_m) & (r <= limit)
        if may_clear:
            base = np.where(r == np.inf, cfg.max_clear_m, np.where(finite, np.minimum(r, cfg.max_mark_m), 0.0))
            clear_to = np.minimum(np.minimum(base, cfg.max_clear_m), limit)
            bound = cfg.sensor_bound_at(np.where(finite, r, 0.0))
            clear_to = np.where(finite & (r <= cfg.max_mark_m), clear_to - bound - cfg.resolution_m, clear_to)
            clear_to = np.where(clear_to > 0.0, clear_to, 0.0)
        else:
            clear_to = np.zeros(r.shape)
    return ok, near, mark, clear_to


def _beam_valid(scan: RealScan) -> np.ndarray:
    """A beam counts when the source says so and its range is a REP-117 reading: positive, +inf (no return in range)
    or -inf (too close -- the shared grid marks it, Codex 5a impl round 2 P1-1); NaN, zero (a no-return code, not an
    obstacle at the sensor) and a negative finite value do not (Codex 5a impl P2-6)."""
    r = np.asarray(scan.ranges_m, dtype=float)
    valid = np.asarray(scan.valid, dtype=bool)
    if valid.shape != r.shape:
        return np.zeros(r.shape, bool)
    return valid & ((r > 0.0) | (r == -np.inf))


def _checked_sensors(sensors: dict) -> dict:
    """Design 1.1: each sensor's mount, ``may_clear`` and provenance (``measured`` stated) or the assembly refuses."""
    if not sensors:
        raise ValueError("sensor_config_missing")
    out = {}
    for name, entry in sensors.items():
        if not isinstance(entry, tuple) or len(entry) != 3:
            raise ValueError(f"sensor_config_missing:{name}")
        mount, may_clear, provenance = entry
        mount = tuple(float(v) for v in mount)
        if len(mount) != 3 or not all(math.isfinite(v) for v in mount) or type(may_clear) is not bool:
            raise ValueError(f"sensor_config_invalid:{name}")
        if not isinstance(provenance, dict) or type(provenance.get("measured")) is not bool:
            raise ValueError(f"sensor_provenance_missing:{name}")
        out[name] = (mount, may_clear, dict(provenance))
    return out
