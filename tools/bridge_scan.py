"""7b: the teleop bridge's floor permission from the real scan (docs/design/2026-11-16-bridge-scan-permit.md).

Real scans (``ScanFeed``, scan/1) and the MCU's wheel odometry go into the existing obstacle layer
(``sim/isaac/obstacle_layer.py``, no Isaac import) exactly as the Isaac live console's teleop does: each scan into the
grid, ``refresh()`` with the truck's pose as the path ahead, and ``BundlePermit.limit()`` on the layer's snapshot.
The timing uncertainty of a scan (its revolution, its start before the driver's stamp, the STATE's measurement time)
is added to the age error table's position and yaw columns, so the grid grows both OCCUPIED and the FREE band by it.
Valid only under the memo's operating conditions; every value in ``config/real/obstacle_layer_real.yaml`` is
provisional until the A2M12, S5 and S7 measure them.
"""

from __future__ import annotations

import importlib.util
import json
import math
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from forklift_core.hostclock import mono_budget_s
from forklift_core.live.teleop_parts import PartsConfig
from forklift_core.mcu_link.messages import FaultFlag, Mode, wheel_count_delta
from forklift_core.perception.obstacle_grid import FREE, OCCUPIED, AgeErrorTable, ObstacleScan
from forklift_core.perception.point_marks import GROWN_M, SeenPoints, point_marks
from forklift_core.perception.seen_obstacles import SeenObstacles
from forklift_core.planning.geometry import Footprint
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD, RealOdometry
from forklift_core.plant.steer_link import GAIN_UNCERTAINTY, OFFSET_UNCERTAINTY_RAD
from forklift_core.safety.teleop_drive import BundlePermit
from forklift_core.sensors.lidar_cfg import load_lidar_config, self_hit_mask
from forklift_core.survey.goto import WheelCountPose

REPO = Path(__file__).resolve().parents[1]
SENSOR = "lidar"
POINTS_FOR_NS = 300_000_000_000  # after a narrow goal was last set: lowering, lifting and looking lie between two
STUCK_S = 10.0
NARROW_STEP_M, NARROW_WALK_MPS = 0.005, 0.3
POINT_CELL_M = 0.025  # half a cell of config/real/obstacle_layer_real.yaml (point_marks.FINER)
# The permit's odometry (fw-minimal-stops): the shared gap bit breaks it; a wheel's own report -- a jump, a stuck or a
# wrong-way count, held for the arming on the newer image while the wheel runs open loop -- takes that wheel out, the
# odometry running on the other wheel and the steering (both out: a break), so a held report does not break the
# odometry and start a new layer at every STATE. An older image latches FAULT on them: every STATE of that FAULT breaks
# it, and the layer of the faulted stand is never judged after its CLEAR (Codex #914 r1 P2). The odometry's own
# ENCODER_CUT (odom_history) is the wider set.
ENCODER_CUT = FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_JUMP_R  # kept for importers
_WHEEL_JUMP = (FaultFlag.ENCODER_JUMP_L, FaultFlag.ENCODER_JUMP_R)  # each wheel's own count-jump bit
_WHEEL_LATE = (FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_POLARITY_L | FaultFlag.ENCODER_STUCK_R
               | FaultFlag.ENCODER_POLARITY_R)  # judged over a window: the counts before the report were wrong already
_WHEEL_OUT = tuple(FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_POLARITY_L if w == 0 else
                   FaultFlag.ENCODER_JUMP_R | FaultFlag.ENCODER_STUCK_R | FaultFlag.ENCODER_POLARITY_R for w in (0, 1))
HISTORY_S = 2.0
# The speed the timing table is drawn at when the permit judges (lead 2026-12-09, A'): at the 0.5 m/s teleop limit
# the table's v dt (0.115 m) left an empty floor unknown around the body (0.3 opens it, 0.35 does not, the
# integration scan run); the table is drawn at 0.3, a judging permit's commands stay under it (command_cap_mps) and a
# scan whose speed bound passes it is dropped (moving_fast). An advisory-only permit (DEGRADE, the person's judgement
# first) keeps the vehicle's limit and places every covered scan: its grid is the display and the advisory
V_TABLE_MPS = 0.3
# the gate's speed bound over a steady command (Codex #869 r6 P2-1): the acceleration over the largest gap and the
# tail (MOTION_GAP_S + state_delay_s) plus one count over a STATE interval -- COUNT_MARGIN_MPS, measured with the
# synthetic World at a 20 ms STATE
COUNT_MARGIN_MPS = 0.03
MOTION_GAP_S = 0.05
# (a) counts lost at speed: above the 0.019 m/s the truck's records reach before a stand under duty (2026-12-21). At
# this speed a stand of the longest age that keeps the fix (0.55 s) hides 16 mm
STAND_SPEED_MPS = 0.03
# one wheel short of what the steering lets it roll. On the truck one wheel starts before the other (the loose steering
# link, the friction): 22 mm at most in the first real goto (2026-12-22). Up to this it widens the margins by its heading
# (3.2 deg at 30 mm), past it the fix waits for the next look
SHORT_ROLL_M = 0.030
ANY_CURVATURE_INV_M = 1.0  # past the tightest turn (0.65 1/m), for a steering that is not read
STAND_WATCH_S = 0.1  # how long after a stand the coming-back speed is still read (counts may come back in steps)
REFUSALS = ("motion_uncovered", "moving_fast", "turning_fast")  # placement refusals: a stop, advisory in DEGRADE  # the yaw-rate gate narrows only over STATEs this close (20 ms nominal; Codex #869 r4 P2)
T_COAST_S = PartsConfig().t_coast_s  # DEGRADE: both duties zero this long ends a scan hold (plan 2.6)
MAX_GAP_S = 0.1  # an MCU-clock gap past this breaks the odometry (the bridge's STATEs come every 20 ms)


def _layer_module():
    mod = sys.modules.get("obstacle_layer")
    if mod is None:
        spec = importlib.util.spec_from_file_location("obstacle_layer", REPO / "sim" / "isaac" / "obstacle_layer.py")
        mod = importlib.util.module_from_spec(spec)
        sys.modules["obstacle_layer"] = mod
        spec.loader.exec_module(mod)
    return mod


def parse_mount(text: str) -> tuple[float, float, float, float]:
    """``x,y,z,yaw_deg`` of the LiDAR in the rear-axle frame (x forward, y left, z up from the floor) -> radians."""
    parts = [float(v) for v in str(text).split(",")]
    if len(parts) != 4 or not all(math.isfinite(v) for v in parts):
        raise ValueError("--lidar-mount takes four finite numbers: x,y,z,yaw_deg (rear-axle frame)")
    return parts[0], parts[1], parts[2], math.radians(parts[3])


@dataclass(frozen=True)
class LayerJob:
    """The scans the cycle accepted in one poll, for the layer that was current then (docs/plans/
    2026-12-07-teleop-scan-worker.md 2)."""

    layer: object
    generation: int
    scans: tuple  # ObstacleScan, in order
    input_ns: int  # the cycle time they were handed over
    now_s: float  # the refresh's time (the cycle's, at the handover)
    pose: tuple  # the truck's pose then (the refresh's path ahead)
    # drive to a spot (a): the cells seen OCCUPIED in a drive-map session (permit_fallback.SeenMemory), added here with
    # every snapshot the worker makes (not only the ones the cycle reads); None in any other session
    memory: object = None
    memory_clears: bool = False  # this layer's scans are placed strictly: a cell it sees FREE again is forgotten
    driven_m: float = 0.0  # the path the truck has driven by then
    # a survey's: the odometry's run the poses are in, for the worker's memory of seen obstacles; None: none is kept
    odom_run: int | None = None
    points: bool = False  # the scans' points are remembered with them: a narrow goal's
    forget: tuple | None = None  # (x, y, s): the points remembered there that nothing came back from since then go


@dataclass(frozen=True)
class LayerResult:
    """What the worker publishes: the snapshot of one generation's layer with every scan up to ``input_ns``."""

    generation: int
    snapshot: object
    last_scan_s: dict  # a copy of the layer's: the snapshot's own newest scan per sensor
    input_ns: int
    refresh_ms: float
    scans: int
    kept: object = None  # a survey's: the cells of ``snapshot`` kept occupied (perception.seen_obstacles)
    points: object = None  # with it: where the scans' points are, (n, 2) m (perception.point_marks)


def run_jobs(jobs, seen=None, points=None) -> LayerResult | None:
    """The newest generation's scans into its layer, in order, then one refresh (the synchronous path's own calls).
    ``seen``: the worker's memory of a survey's obstacles. It takes every scan, whatever the generation, before the
    layer forgets it: the ones an older layer still had (a hand-over's), and the first ones of a backlog longer than
    the layer's memory, which the last refresh alone would drop unread. ``points``: its memory of the points themselves."""
    gen, run = jobs[-1].generation, jobs[-1].odom_run
    seen = None if run is None else seen
    t0 = time.perf_counter()
    n = 0
    first, before = None, None  # the oldest scan no refresh has read yet; the last job put in

    def refresh(job, now_s):
        job.layer.refresh(now_s, (0.0, 0.0, 0.0), 0, current_pose=job.pose, path_ahead=np.array([job.pose]),
                          loaded=False, direction=0)
        return None if seen is None else seen.take(run, job.layer.snapshot)

    def read_before(job):
        """Refresh what is put in, at a time its layer still has it, when ``job``'s own refresh would come too late."""
        nonlocal first
        if seen is None or first is None:
            return
        last_s = first + job.layer.grid.config.occupied_max_age_s - 1e-6
        if job.generation != before.generation or job.now_s > last_s:
            refresh(before, min(before.now_s, last_s))
            first = None

    for j in jobs:
        if j.generation != gen and (seen is None or j.odom_run != run):
            continue
        for sc in j.scans:
            read_before(j)
            j.layer.grid.add_scan(sc)
            j.layer.last_scan_s[SENSOR] = float(sc.stamp_s)
            first, before = sc.stamp_s if first is None else first, j
            if seen is not None:
                seen.look(run, sc)
                if points is not None and j.points:
                    cfg = j.layer.grid.config
                    points.look(run, sc, cfg.range_min_m, cfg.max_mark_m)
            n += j.generation == gen
        if j.forget is not None and points is not None:
            points.forget(j.forget[:2], j.forget[2])
    last = jobs[-1]
    if points is not None and not last.points:
        points.__init__(points.res)
    read_before(last)
    kept = refresh(last, last.now_s)
    if last.memory is not None:
        last.memory.add(last.layer.snapshot, last.driven_m, clears=last.memory_clears)  # before the result is published
    return LayerResult(gen, last.layer.snapshot, dict(last.layer.last_scan_s), last.input_ns,
                       (time.perf_counter() - t0) * 1e3, n, kept,
                       None if seen is None or points is None or not last.points else points.points())


class InlineLayer:
    """Tests and offline tools: the job runs in the caller, as the permit did before the worker."""

    alive = True
    error = None

    def __init__(self) -> None:
        self._result = None
        self._seen, self._points = SeenObstacles(), SeenPoints(POINT_CELL_M)

    def submit(self, job: LayerJob) -> None:
        self._result = run_jobs([job], self._seen, self._points)

    def latest(self):
        return self._result

    def close(self) -> None:
        pass


class LayerThread:
    """The bridge's layer worker: one daemon thread takes every job handed over since its last refresh, runs them as
    one (``run_jobs``) and publishes the result; the 50 Hz cycle never waits on a refresh (the Jetson 2026-12-07: a
    refresh took 50-76 ms there). An exception ends the thread: ``alive`` goes False and the permit closes."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._wake = threading.Condition(self._lock)
        self._jobs: list = []
        self._result = None
        self._stop = False
        self.error: str | None = None
        self._thread = threading.Thread(target=self._run, name="teleop-scan-layer", daemon=True)
        self._thread.start()

    @property
    def alive(self) -> bool:
        return self._thread.is_alive()

    def submit(self, job: LayerJob) -> None:
        with self._wake:
            if self._stop:
                return  # ended (closed, or an exception): nothing more is held (Codex r2 P2-3)
            self._jobs.append(job)
            self._wake.notify()

    def _run(self) -> None:
        seen, points = SeenObstacles(), SeenPoints(POINT_CELL_M)
        while True:
            with self._wake:
                while not self._jobs and not self._stop:
                    self._wake.wait()
                if self._stop:
                    return
                jobs, self._jobs = self._jobs, []
            try:
                result = run_jobs(jobs, seen, points)
            except Exception as exc:  # noqa: BLE001 -- the permit reads alive and closes (layer_worker_dead)
                with self._wake:
                    self.error = f"{type(exc).__name__}: {exc}"
                    self._stop = True  # later jobs are refused and the queue is dropped, never held for the session
                    self._jobs.clear()
                return
            with self._lock:
                self._result = result

    def latest(self):
        with self._lock:
            return self._result

    def close(self) -> None:
        with self._wake:
            self._stop = True
            self._wake.notify()


def _interp_pose(hist, t: float):
    """The pose at ``t`` between the two history entries around it (yaw unwrapped); None outside the history (a
    scan newer than the newest STATE is never pinned to it)."""
    if t > hist[-1][0]:
        return None
    if t == hist[-1][0]:
        return hist[-1][1]
    items = list(hist)
    for (ta, pa), (tb, pb) in zip(items, items[1:], strict=False):
        if ta <= t <= tb:
            f = 0.0 if tb == ta else (t - ta) / (tb - ta)
            dyaw = math.atan2(math.sin(pb[2] - pa[2]), math.cos(pb[2] - pa[2]))
            return (pa[0] + f * (pb[0] - pa[0]), pa[1] + f * (pb[1] - pa[1]), pa[2] + f * dyaw)
    return None


class ScanPermit:
    """The bridge's ``floor_permit(curvatures, direction, check_speed) -> (limit, reason)`` on the real scan.

    ``on_state(sample, delay_s)`` with each STATE, ``poll(now_ns)`` once per cycle, then the call. ``mount``:
    (x, y, z, yaw_rad) in the rear-axle frame. ``v_max_mps``: the bridge's overspeed limit (the fastest the truck can
    go before the bridge stops it). ``mask_deg``: sensor-frame angle intervals (degrees) the truck's own body hides;
    their beams are self hits -- never marked or cleared, so what they cover stays unknown."""

    def __init__(self, feed, *, mount, config_path, vehicle, v_max_mps: float, mask_deg=None,
                 allow_synthetic: bool = False, degrade: bool = False, t_coast_s: float = T_COAST_S,
                 worker=None, accel_mps2: float = 0.8, advisory_only: bool = False,
                 by_hand: bool = False,
                 raw_link: bool = False) -> None:
        """``raw_link``: the delay bounds come converted from the RAW clock (the teleop CLI's PairClock), so the
        file's STATE delay budget is used as ``hostclock.mono_budget_s`` -- it still judges the RAW bound, and the
        timing width covers every bound the gate passes; False for bounds taken as they are."""
        import yaml

        self.mount = tuple(float(v) for v in mount)
        if len(self.mount) != 4 or not all(math.isfinite(v) for v in self.mount):
            raise ValueError("mount must be four finite numbers (x, y, z, yaw_rad)")
        if not (math.isfinite(v_max_mps) and v_max_mps > 0):
            raise ValueError("v_max_mps must be positive")
        self.feed, self.vehicle, self.v_max = feed, vehicle, float(v_max_mps)
        self.allow_synthetic = bool(allow_synthetic)
        self.delay_over = False  # the STATE delay bound passed the budget dt was computed with
        self.mask = [(math.radians(a), math.radians(b)) for a, b in (mask_deg or [])]
        lm = _layer_module()
        raw = yaml.safe_load(Path(config_path).read_text())
        b = raw["bridge"]
        self.bcfg = b
        # the layer runs on a worker (docs/plans/2026-12-07-teleop-scan-worker.md 2): the permit judges on a snapshot
        # up to layer_budget_s behind its newest scan -- the stopping model's latency and the FREE evidence's use age
        # take it (as a live layer worker's, obstacle_layer.worker_config). The age table's dt below is where a scan
        # is placed (its pose at its own time, interpolated in the cycle as before): the worker does not change it
        self.layer_budget_s = float(b["layer_budget_s"])
        if not (math.isfinite(self.layer_budget_s) and self.layer_budget_s > 0.0):
            raise ValueError("bridge.layer_budget_s must be a positive number")
        cfg = lm.worker_config(lm.load_layer_config(config_path), 0, added_s=self.layer_budget_s)
        # the snapshot's age limit takes the budget too (Jetson 2026-12-07: a published scan is 290-330 ms old at
        # use, up to 420 ms; with the file's 0.35 s the permit closed between results): what was the sensor timeout
        # in the cycle is sensor_timeout_s + layer_budget_s at the worker's snapshot
        cfg["permission"] = dict(cfg["permission"])
        cfg["permission"]["sensor_timeout_s"] = float(cfg["permission"]["sensor_timeout_s"]) + self.layer_budget_s
        table_path = Path(cfg["odometry_age"])
        table_path = table_path if table_path.is_absolute() else REPO / table_path
        t = json.loads(table_path.read_text())
        g = cfg["grid"]
        need = max(float(g.get("free_use_age_s") or g["free_max_age_s"]), float(g["occupied_max_age_s"]))
        if float(t["ages_s"][-1]) < need:
            raise ValueError(f"the odometry age table ends at {t['ages_s'][-1]} s, before the {need} s the grid uses")
        self.base_table = AgeErrorTable(tuple(t["ages_s"]), tuple(t["cumulative_position_m"]),
                                        tuple(t["cumulative_yaw_rad"]))
        # the timing uncertainty (memo): a revolution, the start before the stamp, the STATE measurement time
        period = float(b["scan_period_s"])
        self.state_delay_s = mono_budget_s(b["state_delay_s"]) if raw_link else float(b["state_delay_s"])
        dt = 2 * period + self.state_delay_s
        # the yaw part (lead 2026-12-09): the table assumes a yaw rate of v_max x AUTO's curvature range (the map
        # the layer had before the truck night took it to +-45 deg for the teleop); each scan is placed only when its
        # own bound -- the measured speed x the measured steering widened by the steering rate over dt, the map's
        # largest when the steering cannot be read -- is within it (``_yaw_rate_bound``, dropped "turning_fast")
        kappa = max(abs(k) for k in vehicle.auto_command_curvature_range)
        self.kappa_map = max(abs(k) for k in vehicle.steering.curvatures_inv_m)
        self.steer_rate = float(vehicle.steering_control["steering_rate_rad_s"])
        self.accel = float(accel_mps2)  # the axle's acceleration bound (teleop_bridge.yaml, premise A1)
        # (receipt s, reason) of the newest scan received and refused placement (REFUSALS),
        # None once one is placed: DEGRADE reads a live lidar refused as a stop, never as a stale one (Codex #869 r5)
        self.refused: tuple[float, str] | None = None
        # the speed the table is drawn at: V_TABLE_MPS (lead 2026-12-09, A'). ``advisory_only`` (DEGRADE with the
        # obstacle advisory: nothing the grid says is obeyed, the person judges): the commands keep the vehicle's
        # limit and a scan is placed however fast the truck moves or turns -- the grid is the display and the
        # advisory, drawn at the table's speed (at 0.5 m/s the table's v dt left no FREE cell within 3 m)
        self.advisory_only = bool(advisory_only) and bool(degrade)
        # a survey driven by hand: the grid is shown only there too, so a scan is placed at any speed or turn (else a
        # full-lock turn's refused scans end in sensor_silent and a stop); the command cap stays the table's
        self.place_any_motion = self.advisory_only or bool(by_hand)
        # the autonomous survey's explorer drives (``set_explorer``): the permit is asked on what the LiDAR saw alone
        self.explorer = False
        self._hand_any_motion = self.place_any_motion
        self._explorer_view: tuple = (None, None)  # (snapshot, its seen-only copy)
        # the cells seen occupied, kept by the worker from the hand-driven part on (perception.seen_obstacles)
        self._keep_seen = bool(by_hand)
        self._kept = None  # its mask on the snapshot
        self._odom_run = 0  # one up at every odometry break: another frame
        v_tab = min(self.v_max, V_TABLE_MPS)
        self.timing = {"dt_s": dt, "d_e_m": v_tab * dt, "d_psi_rad": v_tab * kappa * dt,
                       "v_max_mps": self.v_max, "v_table_mps": v_tab, "kappa_max_inv_m": kappa,
                       "kappa_map_inv_m": self.kappa_map, "yaw_rate_max_rad_s": v_tab * kappa}
        # (measurement s, steering rads (nan: unreadable), speed bound m/s, timed) per proven STATE, with the
        # untimed ones before it folded in
        self._motion: deque = deque(maxlen=128)
        self._mprev: tuple | None = None  # (boot, mcu_time_us, counts) of the previous STATE
        self._untimed: list = []  # (steering, speed bound) of the untimed STATEs since the last proven one
        self.table = AgeErrorTable(self.base_table.ages_s,
                                   tuple(p + self.timing["d_e_m"] for p in self.base_table.position_m),
                                   tuple(y + self.timing["d_psi_rad"] for y in self.base_table.yaw_rad))
        fp = b["footprint"]
        self.footprint = Footprint(float(fp["front_m"]), float(fp["rear_m"]), float(fp["half_width_m"]))
        self.outline: Footprint | None = None  # drive to a spot with a load: set_outline
        self.narrow = 0.0  # a goal between walls: set_narrow
        self._lines: list = [None, None]  # its spot and where the truck last stood for a look, on the map: ``_along``
        self._near = False
        self._points_until = 0  # ns: the points are remembered until then (want_points)
        self._forget, self._stuck = None, None  # a place whose points are to be forgotten; [x, y, s held by it, the last ns]
        self._gone: list = []  # the places forgotten for this goal
        self.body_front_m = float(b["body_front_m"])
        h = float(b["hall_half_m"])
        self.hall = SimpleNamespace(x_min_m=-h, x_max_m=h, y_min_m=-h, y_max_m=h)
        self.cfg = cfg
        self.period_nominal = period
        self.max_lag_ns = int(float(b["max_stamp_to_recv_s"]) * 1e9)
        # the height band's one source is config/real/lidar.yaml, read as the observe run's conversion reads it
        # (PR 7 design 4, Codex 7a-1 P3)
        self.limit_m = load_lidar_config().limit_m
        self.odo = RealOdometry(vehicle, max_gap_s=MAX_GAP_S)
        # one wheel's own bound in the tightest turn (premise A1)
        self.wheel_accel = self.accel * (1.0 + float(self.timing["kappa_max_inv_m"]) * float(vehicle.track_m) / 2.0)
        self.wheel_pose = WheelCountPose(float(vehicle.track_m), tuple(vehicle.wheel_radius_m),
                                         tuple(vehicle.counts_per_wheel_rev))
        self.steer_link = None  # drive to a spot (plan D3/D6): the loose link's table, set_link
        self._link_wheel: float | None = None
        self._turn_link = None  # the same table for the pose alone (hand driving without a map), set_turn
        self._turn_mix = None  # (``steer_link.TurnMix``) with it
        self.pose = (0.0, 0.0, 0.0)
        self.hist: deque = deque()
        self.stamps: deque = deque(maxlen=11)
        self.now_ns = 0
        self.scans_used = 0
        self.dropped: dict = {}
        self.breaks = 0
        self.driven_m = 0.0
        self.generation = 0
        # teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md 2.6): False keeps everything as it was
        self.degrade = bool(degrade)
        self.t_coast_s = float(t_coast_s)
        self.hold = False  # a driven wheel's counts stood: no scan goes into the layer (the session long)
        self.held_s = 0.0  # how long the hold in progress, or the one just ended, has stood (from the STATE before it)
        self._hold_from_us = 0
        self.holds = 0
        self._hold_wheels: set[int] = set()  # the wheels whose counts stood under duty in this hold
        self._hold_counted: set[int] = set()  # of those, the ones that counted again since they last stood
        self.last_used_s: float | None = None  # the newest scan taken into any layer (kept across layer restarts)
        self.odo_reason: str | None = None  # the odometry's last invalid step (DEGRADE: the unjudgeable reason)
        # DEGRADE: what the last valid step rested on -- "both", "single_wheel_L" / "_R" (one MT missing: that wheel
        # and the steering, lead 2026-12-09), None while invalid
        self.odo_mode: str | None = "both"
        self.used_wheels: tuple[int, ...] = (0, 1)
        self._ok_prev: tuple[int, set] | None = None  # (boot, the wheels trusted at the previous STATE)
        self._late_prev = 0  # the _WHEEL_LATE bits of the previous STATE
        self.scans_seen = 0  # every scan polled, used or not
        self._prev: tuple | None = None  # (boot, mcu_time_us, counts, duty) of the previous STATE
        self._zero_since_us: int | None = None
        # the console's survey map placement (teleop console (c)): every history clear raises ``restarts`` (a break, a
        # coast, a DEGRADE ``moved`` release, an invalid step); ``anchor`` is the first pose of the newest history and
        # ``anchor_restarts`` the counter then. Until ``anchor_frozen`` (the bridge sets it once the truck is first
        # armed) a restart takes the anchor again: the truck still stands at the start, so a restart in the first
        # moments (the Jetson check 2026-12-07: one at the second STATE) is not a lost placement. Once frozen it never
        # moves, so a break after the truck could move is still seen
        self.restarts = 0
        self.anchor: tuple | None = None
        self.anchor_restarts: int | None = None
        self.anchor_frozen = False
        # what blocked the permit (autonomous survey v6 PR-4a, the #918 follow-up): each direction's latest answer
        # (now_ns, limit, the bundle's block record or None) and the key of the block last written to the record
        self.answers: dict[int, tuple] = {}
        self._held: tuple | None = None  # (direction, since ns, last seen ns, blocked): what keeps the truck standing
        self._block_key = None
        self.worker = worker if worker is not None else LayerThread()
        self.snapshot = None  # the newest published snapshot of the current layer (the permit's and the display's)
        self.snap_last_s: dict = {}  # that snapshot's own newest scan per sensor
        self.snap_input_ns: int | None = None
        self.refresh_ms: deque = deque(maxlen=200)  # the worker's refresh times (the Jetson check reads them)
        self.lag_events = 0  # polls that found the worker behind by more than layer_budget_s (recorded, not closed on)
        self._pending: deque = deque()  # handover times not yet in a published snapshot (current layer)
        self._seen = None
        self._lagging = False
        self._late = False  # the newest result was first read past layer_budget_s after its input (counted only)
        # the cycle's own time since poll() began: a read later in the cycle is that much past now_ns (Codex r2 P2-2)
        self._clock = time.perf_counter_ns
        self._poll_t0 = None
        # drive to a spot (a) (docs/plans/2026-12-22-goto-permit-survey-fallback.md): the survey fallback of the strict
        # permit -- the settings and the map (set_fallback, drive-map sessions only), the goto client's fixes, the
        # cells seen OCCUPIED since the goto took the truck, and this cycle's substituted snapshot
        self.fb_cfg = None
        self.fb_map = None
        self.fb_on = False  # strict for the goto client (set_strict)
        self.fb_lease_ok = lambda: True  # the bridge's: the goto client holds the lease right now
        self.fb_fix: dict | None = None  # the newest fix (accepted or refused)
        self.fb_corr: dict | None = None  # the newest accepted fix (its corr frames the map, FREE or not)
        # a hold / coast / lost counts since the newest accepted fix: no FREE until the next one
        self.fb_void: str | None = None
        self._fb_void_s = -math.inf  # ... and its STATE's time: a look taken before it is no proof after it
        self._speed = [0.0, 0.0]  # each wheel's speed in the last interval it counted, or rested, in
        self._stand: list = [None, None]  # a wheel that stands or stood under duty: (s stood, s since it counts again)
        self._short = [0.0, 0.0]  # m each wheel rolled less than the other and the steering explain
        self._count_prev: tuple | None = None  # (boot, mcu_time_us, counts, duty) of the STATE before, _count_step's
        self._fast_us: list = [None, None]  # ... each wheel's last start or stop too fast for the axle
        # (STATE time, what it added to _short; None: begun anew): what a fix matched on the way had not seen
        self._short_log: deque = deque(maxlen=400)
        self._short_add: list | None = None
        self._short_top = 0.0  # the most one wheel rolled past the other since the fix (its heading is that uncertain)
        self._counts_lost = False  # this STATE's: a wheel's counts stood, or came back, at speed
        self.fb_broken = False  # a real continuity break in this goto: no FREE for the rest of it
        self.fb_seen = None
        self.fb_aged: list = []  # rows for the record: marks past the memory's path where a cell was freed
        self._fb_aged_told: set = set()
        self.fb_snap = None
        self._fb_prev = None  # (source snapshot, cells, substituted snapshot): kept while unchanged
        self._fb_ver = 0  # one number per substituted snapshot: the bundle's cache key (an id is used again)
        self._fb_restarts = 0  # the wheel pose's restarts when the goto took the truck
        self.fb_counts = {"free": 0, "occupied": 0, "refused": 0, "off": None}
        # a measurement's list (the HIL sets one; None in operation): each question a substitution let go, as (cycle
        # ns, direction, source snapshot, its scan times, the question) -- judged on the source after the run, never
        # inside a cycle
        self.fb_asked: list | None = None
        self.fb_ms: deque = deque(maxlen=8192)  # the fallback's own time per cycle
        self._new_layer()

    # ------------------------------------------------------------------ parts
    def _bundle(self) -> BundlePermit:
        """The arcs' permission by the layer's own configuration; between walls its arcs are sampled finer: of 2 cm steps up to 4 cm of free way before a wall were
        not counted, and a stroke of 8 cm that had 10 was held where it began (ws1 34240, 2026-12-27). Its margins stay. No
        farther than a goto's speeds can use, or four times the samples took 90 ms (Codex 2026-12-27)."""
        cfg = self.layer.permission.config
        if not getattr(self, "narrow", 0.0):
            return BundlePermit(cfg)
        return BundlePermit(replace(cfg, step_m=NARROW_STEP_M), walk_mps=NARROW_WALK_MPS)

    def _new_layer(self) -> None:
        lm = _layer_module()
        self.layer = lm.ObstacleLayer(self.cfg, hall=self.hall, error_table=self.table, unloaded=self.footprint,
                                      loaded=self.footprint, body_front_m=self.body_front_m,
                                      rear_axle_x_in_base_m=0.0, noise_seed=0, blades_rear_m=())
        self.bundle = self._bundle()
        self.generation += 1
        self._points = None  # where the scans' points are, with it (a narrow goal's)
        self._fb_walls = None  # what the survey map's walls are laid on fb_snap's cells by (a narrow goal's)
        self._points_view: tuple = (None, None)  # (snapshot, its copy with the points marked)
        # a result of the old layer is never read (its generation); nothing handed over to it is pending any more
        self.snapshot, self.snap_last_s, self.snap_input_ns = None, {}, None
        self._kept = None
        if hasattr(self, "_pending"):
            self._pending.clear()
            self._late = False
        # the console display (teleop console (a)): the last scan placed into *this* layer -- a new layer drops it so
        # a scan of the old one is never shown on the new one
        self.shown_scan = None

    def _clear_hist(self) -> None:
        self.hist.clear()
        # the yaw-rate gate's history goes with it: a cut, a restart or a hold leaves no motion to bound a scan by
        # (Codex #869 r4 P2)
        self._motion.clear()
        self._mprev = None
        self._untimed.clear()
        self.restarts += 1
        if not self.anchor_frozen:
            self.anchor = None  # taken again at the next history pose (the truck has not been armed yet)

    def _drop(self, why: str) -> None:
        self.dropped[why] = self.dropped.get(why, 0) + 1

    def period_s(self) -> float | None:
        if len(self.stamps) < 3:
            return None
        return float(np.median(np.diff(np.asarray(self.stamps, dtype=np.int64)))) / 1e9

    # ------------------------------------------------------------------ inputs
    def on_state(self, sample, delay_s: float, parts: dict | None = None) -> None:
        """One STATE: the odometry, its pose at the STATE's measurement time (receipt minus the delay bound), the
        distance driven for the bundle; a continuity break starts a new layer and permission (memo 3').

        DEGRADE (plan 2.6): ``parts`` is the bridge's reading of this STATE (``steering_unknown``, ``mt_missing``
        per wheel), decided before this call: an unknown steering or a missing MT makes the step invalid (no
        position from counts that cannot be trusted); a driven wheel whose counts stand starts the scan hold."""
        s = sample.state
        cut = False
        # a steering cut for its arming may report a finite angle again while its bit is set: none (as odometry_step)
        steer = math.nan if int(s.fault_flags) & int(FaultFlag.STEER_SENSOR_INVALID) else s.steering_rad
        use = None  # both wheels
        ref_only = False
        wheels = (0, 1)  # the wheels trusted at both ends of this interval: the scan hold reads only these
        if self.degrade and parts is not None and parts.get("steering_unknown"):
            steer = math.nan
        # one MT missing (DEGRADE) or its own report: the odometry runs on the other wheel and the steering (lead
        # 2026-12-09, teleop only -- display and the local map); both out, the shared gap bit, or a FAULT with a
        # wheel report (an older image's latch): invalid
        flags = int(s.fault_flags)
        missing = tuple(parts.get("mt_missing") or (False, False)) if self.degrade and parts is not None \
            else (False, False)
        bad = [bool(missing[w]) or bool(flags & int(_WHEEL_OUT[w])) for w in (0, 1)]
        gap = bool(flags & int(FaultFlag.ENCODER_GAP))
        faulted = int(s.mode) == int(Mode.FAULT) and bool(flags & int(_WHEEL_OUT[0] | _WHEEL_OUT[1]))
        ok = set() if gap or faulted else {w for w in (0, 1) if not bad[w]}
        # an interval rests on the wheels trusted at both its ends: a wheel coming back counts from the next
        # interval on, not with the increment it gathered while missing (Codex odo r1 P2-1)
        prev_ok = self._ok_prev
        same_boot = prev_ok is not None and prev_ok[0] == s.boot_id
        both_ends = ok & prev_ok[1] if same_boot else ok
        wheels = tuple(sorted(both_ends))
        if not both_ends and ok and same_boot and not prev_ok[1]:
            # a wheel back after none was trusted: the previous STATE already broke the odometry; this one is the
            # reference the next interval integrates from (Codex odo r2 P2-2)
            cut, ref_only, use = False, True, min(ok)
        elif not both_ends:
            cut = True
        elif len(both_ends) == 1:
            cut, use = False, next(iter(both_ends))
        late = flags & int(_WHEEL_LATE)
        if late & ~self._late_prev:
            # a stuck or wrong-way report rises after a window the wheel's counts were already wrong over: the layer
            # placed on them goes, once; the odometry goes on with the other wheel from here (Codex fw r3 P2-1)
            cut, ref_only, use = True, False, None
        steer, link_wheel = self._through_link(steer)
        step = self.odo.update(s.mcu_time_us, s.boot_id, s.wheel_count_left, s.wheel_count_right, steer,
                               encoder_cut=cut, use_wheel=use, reference_only=ref_only)
        if step.reason == "time_not_increasing":
            return  # an old STATE (a reconnect's) changes nothing the next interval rests on (Codex fw r3 P2-2)
        self._link_wheel = link_wheel  # the link's history moves only with a STATE the odometry took (Codex BC r1)
        self._ok_prev, self._late_prev = (s.boot_id, ok), late
        self.used_wheels = () if ref_only or cut else wheels if use is None else (use,)
        self._counts_lost = self._count_step(s)
        if self.degrade:
            self.odo_reason = step.reason if step.continuity_broken or step.reason in (
                "steering_invalid", "encoder_continuity") else None
            self.odo_mode = None if self.odo_reason is not None else (
                "both" if use is None else f"single_wheel_{'LR'[use]}")
            restart = self._hold_step(s)
        else:
            restart = False
        # the STATE's measurement time is known within the delay bound only while it stays inside the budget the
        # timing uncertainty dt assumed (or there is no bound at all): otherwise the permit closes until it is back
        self.delay_over = delay_s is None or float(delay_s) > self.state_delay_s
        timed = not self.delay_over  # its measurement time is proven within the budget (Codex #869 r5 P1)
        if delay_s is None:
            delay_s = self.state_delay_s
        t = (int(sample.host_ns) - int(float(delay_s) * 1e9)) / 1e9
        if step.continuity_broken or (self.degrade and self.odo_reason is not None):
            self.fb_broken = True  # (a): the odometry frame the memory and the fix rest on did not carry over
        elif restart == "coast":
            self.fb_void = "coast"  # a hold ended without the motion confirmed: the fix waits for the next look
            self._fb_void_s = t
        elif (self.hold or restart == "moved") and self.held_s > self.layer.permission.config.evidence_max_age_s:
            # (a): the stand before a start (the duty on, the wheels not turning yet) keeps the frame, as the layer
            # does; past the permit's own evidence age no scan backs it, and the fix waits for the next look
            self.fb_void = "hold"
            self._fb_void_s = t
        elif self._counts_lost:
            self.fb_void = "counts_lost"
            self._fb_void_s = t
        self._short_log.append((t, self._short_add))
        if step.continuity_broken or restart == "coast":
            self.breaks += 1
            self._clear_hist()
            # a coast keeps the odometry's frame: what was seen in it stays (Codex truck r1 P1-1)
            self._odom_run += bool(step.continuity_broken)
            if step.continuity_broken:  # another frame
                self._forget, self._stuck, self._gone = None, None, []
            self._new_layer()
        was = self._wheels_yaw()
        # drive-to-spot plan D2: the rear encoders' own pose (heading from their difference, not the steering), on
        # both wheels trusted at both ends only -- the steering's validity does not enter it
        self.wheel_pose.update(boot_id=int(s.boot_id), mcu_time_us=int(s.mcu_time_us),
                               count_left=int(s.wheel_count_left), count_right=int(s.wheel_count_right),
                               both_ok=len(both_ends) == 2 and not late,
                               stamp_s=t)
        if self.fb_on and self.wheel_pose.restarts != self._fb_restarts:
            self.fb_broken = True  # (a): one wheel's dropout breaks the fix's frame for this goto (Codex impl r1 P1-2)
        self._motion_step(s, t, steer, timed)
        if self._turn_link is not None:
            self._mix_turn(was if step.integrated and use is None else None, self._wheels_yaw())
        new = tuple(float(v) for v in self.odo.pose)
        if self.hist and not step.continuity_broken:
            d = math.hypot(new[0] - self.pose[0], new[1] - self.pose[1])
            if d > 0.0:
                self.bundle.advance(d)
                self.driven_m += d
        self.pose = new
        if restart == "moved":
            self._clear_hist()  # the history starts again at the pose the counts came back at (plan 2.6 (i))
        if self.degrade and self.odo_reason is not None:
            # plan 2.6: an invalid step's position never goes into the history, so no scan is placed on it (Codex
            # impl review P2-2)
            self._clear_hist()
            return
        if self.degrade and self.hold:
            return  # plan 2.6: held, no new position goes into the history either (Codex impl review round 13 P2-4)
        if not timed:
            # its measurement time is not proven within the budget dt assumed: its pose never goes into the history a
            # scan is placed by; the scans either side interpolate between proven ones (Codex #869 r5 P1)
            return
        self.hist.append((t, new))
        if self.anchor is None and not self.anchor_frozen:
            self.anchor, self.anchor_restarts = new, self.restarts
        while self.hist and self.hist[0][0] < t - HISTORY_S:
            self.hist.popleft()

    def _motion_step(self, s, t: float, steer: float, timed: bool = True) -> None:
        """This STATE's axle speed bound over the interval since the previous STATE of the boot (the mean of the two
        wheels' count speeds, one count each, plus the acceleration over the interval -- a mean of the interval is not
        its largest; v_max without one) and its steering (nan when it cannot be read) at its measurement time."""
        counts = (int(s.wheel_count_left), int(s.wheel_count_right))
        prev, self._mprev = self._mprev, (s.boot_id, int(s.mcu_time_us), counts)
        v = self.v_max
        if prev is not None and prev[0] == s.boot_id and int(s.mcu_time_us) > prev[1]:
            dt = (int(s.mcu_time_us) - prev[1]) / 1e6
            veh = self.vehicle
            wheel = [(abs(wheel_count_delta(counts[w], prev[2][w])) + 1) * 2 * math.pi * veh.wheel_radius_m[w]
                     / (veh.counts_per_wheel_rev[w] * dt) for w in (0, 1)]
            if len(self.used_wheels) == 2:
                v = sum(wheel) / 2.0 + self.accel * dt
            elif not self.used_wheels:
                pass  # no wheel trusted over this interval (a break, or the reference after one): v_max
            else:
                # one wheel (the other MT missing or jumped): a standing count is no speed, and the wheel in use rolls
                # (1 -+ kappa track/2) of the axle -- bounded as the inner wheel at the curvature the measured steering
                # allows over the backlash and the interval (the gate's own width); an unread steering takes the map's
                # largest (merge with #869: the mean with a frozen count read half the speed)
                k = veh.steering.curvature_bound([float(steer)], self._play_margin([steer]) + self.steer_rate * dt) \
                    if math.isfinite(float(steer)) else None
                if k is None:
                    k = max(abs(c) for c in veh.steering.curvature_range)
                v = wheel[self.used_wheels[0]] / max(1.0 - k * veh.track_m / 2.0, 1e-3) + self.accel * dt
        q = float(steer)
        if not math.isfinite(q) or self.vehicle.steering.curvature(q) is None:
            q = math.nan
        if not timed:
            # its time is not proven, so it never enters the gate's history (Codex #869 r5 P1), but its speed and its
            # steering do: the next proven STATE carries them (Codex #869 r6 P1-2)
            self._untimed.append((q, v))
            return
        qs = (q, *(u[0] for u in self._untimed))
        v = max([v, *(u[1] for u in self._untimed)])
        self._untimed.clear()
        self._motion.append((t, qs, v, True))

    def _yaw_rate_bound(self, t_scan: float, t_recv: float | None = None) -> tuple[float, float] | None:
        """(axle speed bound, yaw rate bound) of the truck within the timing uncertainty dt of a scan at ``t_scan`` (``t_recv``:
        its receipt -- no beam is later, so the window ends there when it comes first): the largest axle speed bound
        of the STATEs there times the curvature bound of the steering they measured, widened by the backlash and the
        steering rate over the largest gap between them or the tail after the newest (the speed plus the
        acceleration over the tail). None -- the rate unbounded below v_max x the map's largest, past the table's --
        with no STATE at or before the window's start, a gap over MOTION_GAP_S or a steering that cannot be read (Codex #869 r4 P2:
        narrowed only over continuous valid STATEs; the history goes with a cut, a restart or a hold)."""
        dt = float(self.timing["dt_s"])
        lo, hi = t_scan - dt, t_scan + dt if t_recv is None else min(t_scan + dt, float(t_recv))
        ms = list(self._motion)
        i0 = max((i for i, m in enumerate(ms) if m[0] <= lo), default=None)
        if i0 is None:
            return None  # the history starts inside the window (its first scans, after a cut, a restart or a hold)
        i1 = next((i for i in range(i0, len(ms)) if ms[i][0] >= hi), len(ms) - 1)
        win = ms[i0:i1 + 1]
        gap = max((b[0] - a[0] for a, b in zip(win, win[1:])), default=0.0)
        if gap > MOTION_GAP_S or any(any(math.isnan(q) for q in m[1]) or not m[3] for m in win):
            return None  # a gap, a steering that cannot be read or a STATE whose time is not proven
        edge = max(0.0, hi - win[-1][0])  # the tail after the newest STATE
        qs = [q for m in win for q in m[1]]
        k = self.vehicle.steering.curvature_bound(qs, self._play_margin(qs) + self.steer_rate * max(gap, edge))
        k = self.kappa_map if k is None else min(float(k), self.kappa_map)
        # never cut at v_max: a bound (Codex #869 r5 P1)
        return max(m[2] for m in win) + self.accel * edge, (max(m[2] for m in win) + self.accel * edge) * k

    def _play_margin(self, qs) -> float:
        """How far the wheels may be off the steering angles ``qs`` the gate reads. On the table (``set_link``) they are
        the wheels' own, the play in them: what is left is the table's uncertainty, not the backlash a second time."""
        if self.steer_link is None:
            return STEERING_BACKLASH_RAD
        return GAIN_UNCERTAINTY * max(abs(float(q)) for q in qs) + OFFSET_UNCERTAINTY_RAD

    def set_link(self, link, wheelbase_m: float) -> None:
        """Drive to a spot (plan D3/D6): the odometry turns on the wheel the steering table says the measured motor
        angle holds -- its play operator, the same estimate the goto client steers by -- not on the motor angle as
        if the link were rigid (pre-repair, 12-21: the two differ by up to the band, and the layer placed on the
        rigid reading slid beside the body in the HIL). The odometry gets the steering-map angle of that wheel's
        curvature; an unreadable steering stays unreadable."""
        self.steer_link, self._link_base, self._link_wheel = link, float(wheelbase_m), None
        self._turn_link = None

    def set_turn(self, link, wheelbase_m: float) -> None:
        """Hand driving without a map: the pose the console's scans are placed on turns by the mean of what the table
        and the rear wheels' difference say -- by the motor's angle alone it was up to 43 deg off in 14-61 m on the truck
        (against the gyro, 2026-12-21/22), so 4 to 9. The permit's margins stay the rigid reading's: ``steer_link`` stays unset."""
        from forklift_core.plant.steer_link import TurnMix

        self._turn_link, self._link_base, self._link_wheel = link, float(wheelbase_m), None
        self._turn_mix = TurnMix()

    def _wheels_yaw(self) -> tuple[int, float] | None:
        """(which run, the heading by the rear wheels' difference), None without one."""
        o = self.wheel_pose._odo
        return None if o is None else (self.wheel_pose.restarts, float(o.pose[2]))

    def _mix_turn(self, was, now) -> None:
        """The interval the odometry has just turned by the table: half of it by the wheels instead (``TurnMix``)."""
        if was is None or now is None or was[0] != now[0]:
            self._turn_mix.clear()
            return
        (x, y, yaw), prev = self.odo.pose, self.pose
        turn = lambda a: math.atan2(math.sin(a), math.cos(a))  # noqa: E731
        apart = turn(now[1] - was[1]) - turn(yaw - prev[2])
        self.odo.pose = (x, y, yaw + self._turn_mix.more(math.hypot(x - prev[0], y - prev[1]), apart))

    def _through_link(self, steer: float) -> tuple[float, float | None]:
        """(the odometry's steering, the link's wheel after this STATE): the wheel is committed by the caller only once
        the odometry took the STATE; unknown history starts at the middle of the band (Codex BC r1 P2-14)."""
        wheel = getattr(self, "_link_wheel", None)
        link = self.steer_link if self.steer_link is not None else getattr(self, "_turn_link", None)
        if link is None or not math.isfinite(steer):
            return steer, wheel
        from forklift_core.plant.steer_link import middle

        wheel = middle(link, steer) if wheel is None else link.step(wheel, steer)
        q = self.odo.cfg.steering.angle(math.tan(wheel) / self._link_base)
        return (math.nan if q is None else q), wheel

    def turn_view(self) -> dict | None:
        """What a placed scan allows while turning (Codex BC r1 P2-11): a scan is placed while (v + lag) x k stays under
        the table's yaw rate, k the steering's bound with ``margin_rad`` and ``gain`` of the angle (``_play_margin``) -- the
        goto client slows its turns by it. None: scans are placed at any turn (``poll``), no turn is slowed for them."""
        if self.place_any_motion:
            return None
        linked = self.steer_link is not None
        return {"yaw_rate_max_rad_s": float(self.timing["yaw_rate_max_rad_s"]),
                "lag_mps": self.accel * (MOTION_GAP_S + self.state_delay_s),
                "margin_rad": (OFFSET_UNCERTAINTY_RAD if linked else STEERING_BACKLASH_RAD) + self.steer_rate * MOTION_GAP_S,
                "gain": GAIN_UNCERTAINTY if linked else 0.0,
                "kappa_map_inv_m": float(self.kappa_map)}

    def set_strict(self, on: bool) -> None:
        """Drive to a spot (plan D6): while the goto client drives, the grid is obeyed -- a scan placed only within the
        table's speed and turn, and the evidence the advisory session placed at any motion is dropped (a new layer:
        nothing is free until fresh scans say so); off gives the session's own policy back."""
        if on:
            if getattr(self, "_policy_saved", None) is None:
                self._policy_saved = (self.advisory_only, self.place_any_motion)
            # a goto that unseen cells do not hold places its scans at any speed and turn: a mark a few cm aside holds
            # better than none, and five scans dropped in one turn stopped the truck (goto_run5, 2026-12-22)
            self.advisory_only = False
            self.place_any_motion = self.fb_cfg is not None and not self.fb_cfg.unseen_blocks
            self._new_layer()
        elif getattr(self, "_policy_saved", None) is not None:
            self.advisory_only, self.place_any_motion = self._policy_saved
            self._policy_saved = None
            # the arcs installed under the other policy go, with the fallback or without it: the first answer after
            # is asked at the truck's own pose either way (Codex impl r1 P2-8)
            self.bundle.forget()
        # (a): a goto starts with no fix; what the session saw OCCUPIED before it stays known (Codex impl r2 P1-2)
        self.fb_on = bool(on) and self.fb_cfg is not None
        self.fb_fix = self.fb_corr = self.fb_void = None
        self.fb_broken, self.fb_snap, self._fb_prev = False, None, None
        if self.fb_on:
            self._fb_restarts = self.wheel_pose.restarts
            self.fb_ms.clear()
        self.fb_counts = {"free": 0, "occupied": 0, "refused": 0, "off": None}

    def set_outline(self, outline) -> None:
        """[front, rear, half width] (m, rear-axle frame) of the truck with what it carries, or None (empty): what the
        permit checks from here on, never less than the empty truck's. Set with a policy change, whose new layer or
        forgotten arcs leave no answer kept from another outline. The body's own cells stay the truck's: a pallet on
        the forks lies under the LiDAR's plane and returns nothing."""
        from forklift_core.survey.goto import grown

        self.outline = None if outline is None else grown(self.footprint, outline)

    def set_narrow(self, clear_m: float, spot=None) -> None:
        """A goal between walls (``Goal.narrow``): what the LiDAR sees is marked where its points are instead of grown by
        the layer's bounds (``perception.point_marks``). ``spot``: where the truck will stand, on the map. Set with a policy
        change, as the outline."""
        self.narrow = float(clear_m)
        self.bundle = self._bundle()
        self._lines = [None if spot is None else tuple(float(v) for v in spot), None]
        self._stuck, self._gone = None, []

    def want_points(self) -> None:
        """A narrow goal is set, driven yet or not: where the scans' points are is remembered from now on, and through what
        comes between two such goals. An ordinary drive does without it."""
        self._points_until = self.now_ns + POINTS_FOR_NS

    def _hidden(self, now_ns: int, cells) -> None:
        """A narrow goal held by ``cells`` for STUCK_S in all with nothing coming back from there meanwhile: something was there
        and the truck, or a thing before it, hides the place now. Forgotten for this goal alone; what stands there is seen again
        or a wall of the survey's map (lead 2026-12-27)."""
        x, y = cells[0]
        k = self._stuck
        if k is None or math.hypot(x - k[0], y - k[1]) > GROWN_M:
            k = self._stuck = [x, y, 0.0, now_ns]
        k[2] += min(now_ns - k[3], 100_000_000) / 1e9
        k[3] = now_ns
        if k[2] >= STUCK_S:  # and again after as long: somebody may have stood there in sight until now
            k[2], self._forget = 0.0, (x, y, now_ns / 1e9 - STUCK_S)
            if (x, y) not in self._gone:
                self._gone.append((x, y))

    def _at_points(self, snap):
        """``snap`` as a narrow goal is held by it. Made once a snapshot; without the points of one, ``snap`` itself."""
        if self._points is None or snap is None:
            return snap
        if self._points_view[0] is not snap:
            walls = None
            if snap is self.fb_snap and self._fb_walls is not None:  # one under another thing's mark too: the points may take that mark away
                from forklift_core.survey import permit_fallback as pf

                walls = pf.map_walls(*self._fb_walls, marked=True)
            self._points_view = (snap, point_marks(snap, self._points, self.pose, walls, self._gone))
        return self._points_view[1]

    def _footprints(self, direction: int = 0) -> tuple:
        fp, own = self.layer.footprints(False, direction)
        fp = fp if self.outline is None else self.outline
        if self.narrow:
            from forklift_core.survey.goto import beside

            near = self._along()
            if near is not self._near:
                self._near = near
                self.bundle.forget()  # its arcs are another width's
            fp = beside(fp, self.narrow) if near else fp
            # the sides keep the half centimetre and more that the coarser samples' pad gave them
            pad = max(0.0, self.layer.permission.config.step_m - NARROW_STEP_M) / 2
            fp = replace(fp, half_width_m=fp.half_width_m + pad)
        return fp, own

    def _along(self) -> bool:
        """Whether the truck is on the straight way into its spot or out of where it last stood for a look: along a trailer's wall."""
        from forklift_core.localization.slam_pose import compose
        from forklift_core.planning.spot_turn import along

        fix, w = self.fb_corr, self.wheel_pose.view()
        if fix is None or w is None or w.get("restarts") != fix.get("restarts"):
            return False
        at = compose(tuple(fix["corr"]), (float(w["x_m"]), float(w["y_m"]), float(w["yaw_rad"])))
        if self._lines[1] is None:
            self._lines[1] = at
        spot, out = self._lines
        return spot is not None and along(at, spot) or along(at, out, True)

    def set_explorer(self, on: bool) -> None:
        """The autonomous survey's explorer takes (or gives back) the wheel (lead 2026-12-22, a person watching beside
        the truck with STOP): what the LiDAR has not seen does not hold it -- far walls return nothing, and on the
        truck that held it at 0 both ways at every standing place of 2026-12-21. A cell seen occupied stops it as
        before, unseen floor before it or not, and it goes on doing so when its returns drop out, until its floor is
        seen free or looked through for a while (perception.seen_obstacles: the layer itself forgets a cell 0.35 s after
        its last beam); so does a silent scan. The hand-driven part's scans were placed at any motion: the layer starts
        anew and nothing is driven on before a fresh scan; the obstacles seen in that part are kept through it."""
        on = bool(on)
        if on == self.explorer:
            return
        self.explorer = on
        self._keep_seen = self._keep_seen or on
        self.place_any_motion = False if on else self._hand_any_motion
        self._new_layer()

    def _seen_only(self, snap):
        """``snap`` as the explorer is held by it: the cells kept occupied (``SeenObstacles``) are occupied, the rest is
        floor -- what was never seen without an age, what was seen free with its own, so an old grid closes
        by its evidence as before. The console's grid stays as it is."""
        if self._explorer_view[0] is not snap:
            kept = snap.state == OCCUPIED if self._kept is None else self._kept
            self._explorer_view = (snap, replace(
                snap, state=np.where(kept, OCCUPIED, FREE).astype(snap.state.dtype),
                free_stamp=np.where(snap.state == FREE, snap.free_stamp, np.inf)))
        return self._explorer_view[1]

    def command_cap_mps(self) -> float:
        """The teleop command cap a judging permit keeps the scans placed under: the table's speed less the gate's
        acceleration allowance (A' 2026-12-09); v_max when only advisory (the commands are the person's)."""
        if self.advisory_only:
            return self.v_max
        return max(0.0, float(self.timing["v_table_mps"]) - self.accel * (MOTION_GAP_S + self.state_delay_s)
                   - COUNT_MARGIN_MPS)

    def _count_step(self, s) -> bool:
        """(a): whether a wheel in use rolled uncounted, once a STATE, DEGRADE or not (Codex impl r3-r7 P1): how far it
        rolled is then not known, a few mm of one wheel turn the frame, and the fix waits for the next look. Two readings
        of the counts:
        - one wheel against the other: what it rolled less than the steering lets it, summed; ordinary driving within the
          steering's band pays it back.
        - a wheel's own speed round a stand under duty, for both wheels' counts gone at once: a start or a stop is slow at
          both ends (the 2026-12-21 truck records: under 0.02 m/s before it, under 0.005 m/s after)."""
        now = (s.boot_id, int(s.mcu_time_us), (int(s.wheel_count_left), int(s.wheel_count_right)),
               (int(s.duty_e4[0]), int(s.duty_e4[1])))
        prev, self._count_prev = self._count_prev, now
        dt = 0.0 if prev is None or prev[0] != s.boot_id else (now[1] - prev[1]) / 1e6
        if dt <= 0.0:
            self._stand, self._short, self._fast_us = [None, None], [0.0, 0.0], [None, None]
            self._short_add = None
            return False
        dc = [wheel_count_delta(now[2][w], prev[2][w]) for w in (0, 1)]
        roll = [dc[w] * 2 * math.pi * self.vehicle.wheel_radius_m[w] / self.vehicle.counts_per_wheel_rev[w]
                for w in (0, 1)]
        lost = False
        if len(self.used_wheels) == 2:
            half = self.vehicle.track_m / 2.0
            band = self._curvature_band(s)
            self._short_add = [0.0, 0.0]
            for w, side in ((0, -1.0), (1, 1.0)):
                least = min((1.0 + side * k * half) / (1.0 - side * k * half) for k in band)
                other = roll[1 - w]
                self._short_add[w] = least * abs(other) - math.copysign(1.0, other) * roll[w]
                self._short[w] = max(0.0, self._short[w] + self._short_add[w])
            self._short_top = max(self._short_top, *self._short)
            if max(self._short) > SHORT_ROLL_M:
                lost, self._short = True, [0.0, 0.0]
        else:
            self._short, self._short_add = [0.0, 0.0], None
        if self.unseen_shown:
            # only the survey's walls rest on the fix here, no FREE does. Both wheels breaking loose together after a
            # stand look the same as counts gone (goto_run5 and 6, 2026-12-22: the walls off for a leg each), so a goto
            # is judged by the distance one wheel falls short of the other alone
            return lost
        fast = [False, False]
        for w in (0, 1):
            was, self._speed[w] = self._speed[w], abs(roll[w]) / dt
            if w not in self.used_wheels:
                self._stand[w] = None
            elif dc[w] == 0 and (now[3][w] or prev[3][w]):
                stood = (self._stand[w] or (0.0, None))[0] + dt
                self._stand[w] = (stood, 0.0)
                fast[w] = was > STAND_SPEED_MPS
                lost |= stood > self.layer.permission.config.evidence_max_age_s
            elif self._stand[w] is not None:  # from a stand no wheel gains more than the axle can
                stood, back = self._stand[w]
                fast[w] = (self._speed[w]
                           > STAND_SPEED_MPS + min(was + self.wheel_accel * dt, self.wheel_accel * (back + dt)))
                self._stand[w] = (stood, back + dt) if back + dt <= STAND_WATCH_S else None
            if fast[w]:
                self._fast_us[w] = now[1]
        # one wheel alone breaking loose faster than the axle can is the truck's play (goto 2026-12-22): what it rolls
        # past the other is summed above. Both at once is what this reading is for
        both = all(self._fast_us[w] is not None and now[1] - self._fast_us[w] <= STAND_WATCH_S * 1e6
                   for w in self.used_wheels)
        return lost or (any(fast) and both)

    def _curvature_band(self, s) -> tuple[float, float]:
        """The curvatures the wheels may hold now: the loose link's band at the motor angle, or every one the truck has."""
        q = float(s.steering_rad)
        if (self.steer_link is None or not math.isfinite(q)
                or int(s.fault_flags) & int(FaultFlag.STEER_SENSOR_INVALID)):
            return -ANY_CURVATURE_INV_M, ANY_CURVATURE_INV_M
        from forklift_core.plant.steer_link import wheel_curvature_band

        return wheel_curvature_band(self.steer_link, q, self._link_base)

    def _hold_step(self, s) -> str | None:
        """Plan 2.6's scan hold, judged on every STATE interval: a wheel with a nonzero applied duty and no count
        increment holds the scans; the counts moving again release it ("moved": the layer stays, the history starts
        again), both duties zero for ``t_coast_s`` release it with a new layer ("coast")."""
        counts = (int(s.wheel_count_left), int(s.wheel_count_right))
        duty = (int(s.duty_e4[0]), int(s.duty_e4[1]))
        prev, self._prev = self._prev, (s.boot_id, int(s.mcu_time_us), counts, duty)
        if prev is not None and prev[0] != s.boot_id:
            # a reboot: the old boot's count evidence and its MCU clock do not carry over; a hold stays until the
            # wheels count in the new boot or t_coast on its own clock (Codex impl review round 3 P2-7)
            self._hold_counted, self._zero_since_us = set(), None
            self._hold_from_us = int(s.mcu_time_us)
        zero = duty == (0, 0)
        self._zero_since_us = (self._zero_since_us if self._zero_since_us is not None else int(s.mcu_time_us)) \
            if zero else None
        if prev is None or prev[0] != s.boot_id:
            return None
        if self.hold:
            self.held_s = (int(s.mcu_time_us) - self._hold_from_us) / 1e6
        dc = [wheel_count_delta(counts[w], prev[2][w]) for w in (0, 1)]
        # a missing MT's counts standing under duty are no evidence (the odometry does not rest on it, lead
        # 2026-12-09): only the wheels in use hold the scans
        used = self.used_wheels
        if not used:
            # no wheel trusted at both ends of this interval: its counts neither hold nor release (Codex odo r2
            # P2-1); only the duties' coast still ends a hold
            if self.hold and self._zero_since_us is not None \
                    and int(s.mcu_time_us) - self._zero_since_us >= self.t_coast_s * 1e6 - 1:
                self.hold, self._hold_wheels, self._hold_counted = False, set(), set()
                return "coast"
            return None
        stood = any((duty[w] != 0 or prev[3][w] != 0) and dc[w] == 0 for w in used)
        standing = {w for w in used if (duty[w] != 0 or prev[3][w] != 0) and dc[w] == 0}
        if not self.hold and self.unseen_shown:
            # a goto starts and creeps at small duties: a wheel misses a count for a STATE now and then (2.5 mm of the
            # other's roll at most, 2026-12-21/22), and a hold for each threw the scans away for 0.3 s, which zeroed the
            # target a dozen times over 5.5 m. A dead encoder is the MT rule's there (teleop_parts: 29 mm of the other
            # wheel, or both still under duty), which stops the drive.
            return None
        if not self.hold:
            if stood:
                self.hold, self.holds, self._hold_wheels = True, self.holds + 1, set(standing)
                self._hold_from_us = prev[1]
                self.held_s = (int(s.mcu_time_us) - prev[1]) / 1e6
                self._hold_counted = set()
            return None
        # a wheel no longer in use (its MT now missing) neither keeps the hold nor releases it (Codex odo r1 P2-2):
        # with none of the held wheels left the hold ends as "moved", the history starting again
        self._hold_wheels = (self._hold_wheels & set(used)) | standing
        # a wheel that stood is back once it counts again, in any interval since (L and R may come back in turn,
        # Codex impl review round 2 P2-2); standing under duty again takes it back out
        self._hold_counted = ((self._hold_counted | {w for w in used if dc[w] != 0}) & set(used)) - standing
        if not stood and self._hold_wheels <= self._hold_counted:
            # every wheel that stood counts again -- not the other wheel's coasting alone (Codex impl review P2-1)
            self.hold, self._hold_wheels, self._hold_counted = False, set(), set()
            return "moved"
        if self._zero_since_us is not None and int(s.mcu_time_us) - self._zero_since_us >= self.t_coast_s * 1e6 - 1:
            self.hold, self._hold_wheels, self._hold_counted = False, set(), set()
            return "coast"
        return None

    def poll(self, now_ns: int) -> None:
        """The scans received since the last cycle, each into the grid at its pose, then a new snapshot."""
        self.now_ns = int(now_ns)
        self.answers = {}  # this cycle's permit answers only (permit_block)
        self._poll_t0 = self._clock()
        self._take()
        batch = []
        for scan in self.feed.poll():
            self.scans_seen += 1
            if self.hold:
                self._drop("hold")  # DEGRADE: a driven wheel's counts stand -- where the truck is is unknown
                continue
            if scan.meta.get("stamp_kind") not in (None, "call_start"):
                # first, before anything reads it into the stamp history: the bridge places a scan at (stamp -
                # period), a call-start stamp only -- a first-sample stamp would put it a rotation early and shift
                # the period the permit checks (Codex 7a-2 rounds 1-2); run the adapter with --source raw
                self._drop("stamp_kind")
                continue
            if scan.stamp_to_recv_ns > self.max_lag_ns:
                self._drop("late")
                continue
            self.stamps.append(int(scan.stamp_mono_ns))
            period = self.period_s() or self.period_nominal
            period = min(max(period, 0.05), 0.2)
            t_scan = (int(scan.stamp_mono_ns) - int(period * 1e9)) / 1e9
            if not self.hist or t_scan < self.hist[0][0]:
                self._drop("before_states")
                continue
            pose = _interp_pose(self.hist, t_scan)
            if pose is None:
                self._drop("after_states")
                continue
            t_recv = (int(scan.stamp_mono_ns) + int(scan.stamp_to_recv_ns)) / 1e9
            bound = self._yaw_rate_bound(t_scan, t_recv)
            if bound is None:
                why = "motion_uncovered"
            elif self.place_any_motion:
                why = None  # the display and the advisory only: placed at any speed or turn
            elif bound[0] > self.timing["v_table_mps"] + 1e-9:
                why = "moving_fast"
            elif bound[1] > self.timing["yaw_rate_max_rad_s"] + 1e-9:
                why = "turning_fast"
            else:
                why = None
            if why is not None:
                # motion_uncovered: no STATE cover over the scan's timing window (the first scans of a history, a
                # STATE gap, a time not proven) or a steering that cannot be read -- the motion is unbounded;
                # moving_fast / turning_fast: faster or turning harder than the table allows (lead 2026-12-09).
                # Not placed either way
                self._drop(why)
                self.refused = (t_recv, why)
                continue
            angles = np.asarray(scan.angles, dtype=float)
            ranges = np.asarray(scan.ranges, dtype=float)
            if angles.shape != ranges.shape or angles.ndim != 1 or not np.isfinite(angles).all():
                self._drop("bad_scan")
                continue
            self_hit = self_hit_mask(angles, self.mask)
            own = self.layer.footprints(False)[1]  # the layer's fixed outlines (read-only, the worker never sets them)
            mx, my, _mz, myaw = self.mount
            batch.append(ObstacleScan(
                t_scan, SENSOR, pose, (mx, my, myaw), angles, ranges, self_hit, True,
                (own.front_m, own.rear_m, own.half_width_m), np.full(len(angles), self.limit_m)))
            self.last_used_s = t_scan
            # references the permit already holds, for the console display only (never read back by the permit)
            self.shown_scan = (t_scan, pose, angles, ranges, self.generation)
            self.scans_used += 1
            self.refused = None
        if batch and self.worker.alive:  # a dead worker gets nothing more (layer_worker_dead closes the permit)
            # the layer is the worker's from here: the scans and one refresh there, the cycle goes on
            self._pending.append(self.now_ns)
            self.worker.submit(LayerJob(self.layer, self.generation, tuple(batch), self.now_ns, self.now_ns / 1e9,
                                        tuple(self.pose), self.fb_seen, self.fb_on, self.driven_m,
                                        odom_run=self._odom_run if self._keep_seen else None,
                                        points=self.now_ns < self._points_until, forget=self._forget))
            self._forget = None
            self._take()  # an inline worker has published already
        self._lagging = bool(self._pending) and self._read_ns() - self._pending[0] > self.layer_budget_s * 1e9
        self.lag_events += self._lagging or self._late
        self._fb_step()

    def _read_ns(self) -> int:
        """Now on the cycle's clock: now_ns plus the time this poll has taken so far."""
        if self._poll_t0 is None:
            return self.now_ns
        return self.now_ns + max(0, int(self._clock() - self._poll_t0))

    def _take(self) -> None:
        """The worker's newest result, when it is of the current layer: the snapshot the permit judges on."""
        r = self.worker.latest()
        if r is None or r is self._seen:
            return
        self._seen = r
        self.refresh_ms.append(r.refresh_ms)
        if r.generation != self.generation:
            return
        # a result first read later than layer_budget_s after its input is counted (lag_events, the record's
        # check of the budget); it is judged on while its scan is within the age limit (lead 2026-12-07: closing on
        # it made the permit flicker between results on the Jetson)
        self._late = self._read_ns() - r.input_ns > self.layer_budget_s * 1e9
        self.snapshot, self.snap_last_s, self.snap_input_ns = r.snapshot, dict(r.last_scan_s), r.input_ns
        self._kept, self._points = r.kept, r.points
        while self._pending and self._pending[0] <= r.input_ns:
            self._pending.popleft()

    def close(self) -> None:
        self.worker.close()

    # ------------------------------------------------------------------ the permit
    def __call__(self, curvatures, direction, check_speed):
        out, block = self._answer(curvatures, direction, check_speed)
        self.answers[int(direction)] = (self.now_ns, float(out[0]), block)
        return out

    def _grid_for_answer(self) -> tuple:
        """``(grid, key)``: the grid this cycle's answers are given on and the bundle's cache key of it, chosen together
        (an answer kept from one grid is never given for another)."""
        if self.fb_snap is not None and self.fb_on and self.fb_lease_ok():  # (a): the lease at the call itself
            return self.fb_snap, (("fb", self._fb_ver), float(self.fb_snap.stamp_s), self.generation)
        snap = self._seen_only(self.snapshot) if self.explorer or self.unseen_shown else self.snapshot
        return snap, (id(snap), float(snap.stamp_s), self.generation)

    def _answer(self, curvatures, direction, check_speed) -> tuple:
        if getattr(self.feed, "synthetic_frames", 0) and not self.allow_synthetic:
            return (0.0, "synthetic_scan"), None  # a rehearsal sender's frames never open a real bridge (arrival-day D6)
        if self.delay_over:
            return (0.0, "state_delay_over_budget"), None
        why = self.health()
        if why is not None:
            return (0.0, why), None
        if (self.explorer or self.unseen_shown) and not self.snapshot.scans_used:
            return (0.0, "no_scan_in_grid"), None  # every scan of it was too old when it was made: nothing seen
        snap, key = self._grid_for_answer()
        sub = self.fb_snap is not None and snap is self.fb_snap
        if self.narrow and self.unseen_shown:
            snap = self._at_points(snap)
        fp, own = self._footprints(direction)
        args = dict(pose=self.pose, curvatures=list(curvatures), direction=direction, check_speed_mps=check_speed,
                    footprint=fp, own_footprint=own)
        out = self.bundle.limit(snap, key, self.now_ns / 1e9, self.snap_last_s, **args)
        block = self.bundle.last_block
        if sub:
            block = self._fb_annotate(block)
            if self.fb_asked is not None and out[0] > 0.0 and self.fb_counts["free"] > 0:
                self.fb_asked.append((self.now_ns, 1 if direction >= 0 else -1, self.snapshot, self.snap_last_s, args))
        return out, block

    def permit_block(self, reason) -> dict | None:
        """The block record of the deciding answer -- among this cycle's answers (``poll`` clears them) the smallest
        limit, a tie to the lower direction as TeleopDrive takes it (min over the sorted directions) -- when it blocked
        for ``reason`` (the arbiter's published one), else None (as the Isaac live runtime's, PR-2c)."""
        if not self.answers or reason is None:
            return None
        _, _, rec = min((self.answers[d] for d in sorted(self.answers)), key=lambda v: v[1])
        return rec if rec is not None and rec.get("blocked") == reason else None

    def log_permit_block(self, reason, limit_mps=None) -> tuple:
        """``(block, new)``: this cycle's block record (``permit_block``) and whether it starts or changes a block --
        its reason, check, nearest cell or direction --, so the record carries it once per block. A cycle whose
        permit (``limit_mps``, the arbiter's, after the DEGRADE cap) is 0 for another reason (a late scan, a late STATE)
        lets nothing go: the block goes on through it."""
        block = self.permit_block(reason)
        if block is None and reason is not None and limit_mps is not None and limit_mps <= 0.0:
            return None, False
        key = None if block is None else tuple(str(block.get(k)) for k in ("blocked", "check", "first_cell_xy_m",
                                                                           "direction"))
        new = key != self._block_key
        self._block_key = key
        return block, new and block is not None

    def health(self) -> str | None:
        """Why the layer cannot judge a permit now, None when it can: a dead worker first; in DEGRADE (plan 2.6) the
        odometry's reason, then (no scan in work) no_scan_yet and scan_stale; then no snapshot yet, a snapshot past
        its age limit (sensor_timeout_s + layer_budget_s) with a newer scan in work, and a slow scan period. A late
        first use or a lagging worker is counted (lag_events), not closed on (lead 2026-12-07, Jetson). The console's
        lidar row reads it before any drive asks."""
        if not self.worker.alive:
            return "layer_worker_dead"
        if self.degrade:
            if self.odo_reason is not None:
                return f"odometry_invalid:{self.odo_reason}"
        if self.degrade and not self._pending:
            # with a scan of this layer in work, layer_pending / layer_lag below come first: a scan_stale here would
            # be the DEGRADE cap while a result that may close it is being computed (Codex r2 P2-1)
            last = self.last_used_s  # across layer restarts: a stale lidar stays scan_stale (Codex P2-2)
            timeout = self.layer.permission.config.sensor_timeout_s
            now_s = self.now_ns / 1e9
            if last is None or now_s - last > timeout:
                # no placed scan judges: a lidar still delivering scans that are refused placement is a stop under
                # its reason, never the DEGRADE operator cap of a silent one (Codex #869 r4-r5 P2)
                if self.refused is not None and now_s - self.refused[0] <= timeout:
                    return self.refused[1]
            if last is None and self.scans_seen == 0:
                return "no_scan_yet"
            if last is not None and now_s - last > timeout:
                return "scan_stale"
        if self.snapshot is None:
            # a scan handed over and being computed: held at 0 until its result (never the DEGRADE cap of
            # no_snapshot -- the scan may show an obstacle, Codex plan P2-1)
            return "layer_pending" if self._pending else "no_snapshot"
        last = self.snap_last_s.get(SENSOR)
        if self._pending and (last is None or
                              self.now_ns / 1e9 - last > self.layer.permission.config.sensor_timeout_s):
            # the published snapshot's scan has aged out while a newer one is being computed: held at 0 (a
            # sensor_silent here would be the DEGRADE cap over an obstacle the last snapshot held, Codex plan P2-2)
            return "layer_pending"
        period = self.period_s()
        if period is not None and period > 1.5 * self.period_nominal:
            return "scan_period"
        return None

    def status(self) -> dict:
        out = {"scans_used": self.scans_used, "dropped": dict(self.dropped), "breaks": self.breaks,
               "last_scan_s": self.snap_last_s.get(SENSOR), "driven_m": self.driven_m,
               "period_s": self.period_s(), "generation": self.generation, "delay_over": self.delay_over,
               "layer": {"refresh_ms_max": max(self.refresh_ms, default=None), "refreshes": len(self.refresh_ms),
                         "lag_events": self.lag_events, "worker_error": getattr(self.worker, "error", None)}}
        if self.degrade:
            out.update(hold=self.hold, holds=self.holds, odometry_invalid=self.odo_reason, odometry=self.odo_mode)
        return out

    def shown_pose(self, now_s: float) -> dict | None:
        """The console's ``state.pose`` (display only): the newest pose in the history the scans are placed on (rear
        axle, odometry frame) with its age; None while there is none -- held, an invalid step, a fresh layer."""
        if self.hold or not self.hist:
            return None
        t, (x, y, yaw) = self.hist[-1]
        # ``odom``: the same pose kept in odometry whatever view the console places it in, with its measurement time
        # on the scans' clock and the history's restart count (the autonomous survey's explorer, plan 2026-10-27
        # A-v6 PR-4a: a stand begins at this stamp, a restart moves the odometry's origin)
        return {"x_m": x, "y_m": y, "yaw_rad": yaw, "frame": "odom", "age_s": max(0.0, float(now_s) - float(t)),
                "odom": {"x_m": x, "y_m": y, "yaw_rad": yaw, "stamp_s": float(t), "restarts": self.restarts,
                         # the path the odometry has driven (every step, either way): the explorer's guard and path cap
                         # count what the truck moved, not what it planned (Codex PR-4b r1 P2-4)
                         "driven_m": self.driven_m}}

    # ------------------------------------------------------------------ drive to a spot (a): the survey fallback
    def set_fallback(self, cfg, dmap) -> None:
        """The settings (permit_fallback.load_config) and the survey map: a drive-map session only. What the scans see
        OCCUPIED is remembered from here on, whoever drives."""
        from forklift_core.survey.permit_fallback import SeenMemory

        self.fb_cfg, self.fb_map = cfg, dmap
        g = self.layer.grid.config
        self.fb_seen = SeenMemory(g.resolution_m, g.x_min_m, g.y_min_m, self.pose, path_m=cfg.memory_path_m)
        self._keep_seen = self._keep_seen or not cfg.unseen_blocks

    def put_fix(self, fix: dict | None) -> None:
        """The goto client's newest look as a fix ({look_id, status, corr, restarts, driven_m, stamp_s}): an accepted
        one frames the map and clears a coast it was taken after, a refused one turns FREE off until the next accepted
        one. One matched on the way (``moving``) keeps what a wheel lost since its scan, and an older one is nothing."""
        moving = fix is not None and fix.get("moving") is True
        if moving and self.fb_corr is not None and float(fix["stamp_s"]) < float(self.fb_corr["stamp_s"]):
            return
        if fix is not None and not moving:
            self._lines[1] = None  # stood for a look, taken or refused: the next way is planned out of here
        self.fb_fix = fix
        if fix is not None and fix.get("status") == "accepted" and fix.get("corr") is not None:
            if self.fb_corr is not None and float(fix["stamp_s"]) < float(self.fb_corr["stamp_s"]):
                self._fb_step()  # an older look than the one in use is not taken, and FREE stays off (look_refused)
                return  # until a newer one (Codex impl r4 P2-3)
            self.fb_corr = fix
            if float(fix["stamp_s"]) > self._fb_void_s:
                self.fb_void = None
            self._short, self._short_top = [0.0, 0.0], 0.0  # what came before the look is in it
            for t, add in self._short_log if moving else ():
                if t > float(fix["stamp_s"]):  # ... and what came after the scan is not
                    self._short = [0.0, 0.0] if add is None else [max(0.0, a + b) for a, b in zip(self._short, add)]
                    self._short_top = max(self._short_top, *self._short)
                    if max(self._short) > SHORT_ROLL_M:
                        self._short = [0.0, 0.0]
        self._fb_step()  # this cycle's answers are the new fix's, never the last one's (Codex impl r1 P2-5)

    def _fb_free_off(self, w, fix) -> str | None:
        """Why FREE is not substituted now (None: it may be)."""
        if self.fb_broken:
            return "continuity"
        if self.fb_void is not None:
            return self.fb_void
        if self.fb_fix is not fix:
            return "look_refused"
        if fix.get("ambiguous"):
            return "ambiguous"  # the look holds at another place of the map too (Codex impl r2 P1-1)
        path = float(w["driven_m"]) - float(fix["driven_m"])
        if not (0.0 <= path <= self.fb_cfg.path_max_m):
            return "path"
        return None

    def _fb_step(self) -> None:
        """Once per cycle, and again when a fix arrives: this cycle's substituted snapshot (or None) and its counts."""
        t0 = time.perf_counter()
        self._fb_substitute()
        if self.fb_on:
            self.fb_ms.append((time.perf_counter() - t0) * 1e3)

    def _fb_substitute(self) -> None:
        self.fb_snap = None
        if self.unseen_shown:
            return self._walls_step()
        c = self.fb_counts
        c["free"] = c["occupied"] = c["refused"] = 0
        if not self.fb_on or self.snapshot is None:
            c["off"] = None if not self.fb_on else "no_snapshot"
            return
        fix, w = self.fb_corr, self.wheel_pose.view()
        if fix is None or w is None or w.get("restarts") != fix.get("restarts"):
            c["off"] = "no_fix" if fix is None else "no_wheel" if w is None else "encoder_restart"
            return
        from forklift_core.survey import permit_fallback as pf

        t = pf.map_from_layer(tuple(fix["corr"]), (float(w["x_m"]), float(w["y_m"]), float(w["yaw_rad"])),
                              self.pose)
        off = self._fb_free_off(w, fix)
        path = max(0.0, float(w["driven_m"]) - float(fix["driven_m"]))
        # a wheel that rolled past the other: real play or counts gone, the heading is that much less sure
        cfg = replace(self.fb_cfg, theta0_rad=self.fb_cfg.theta0_rad + self._short_top / self.vehicle.track_m)
        sub = pf.substitute(self.snapshot, self.pose, *self._footprints(), cfg, self.fb_map, t,
                            free_ok=off is None, path_m=path,
                            seen_occupied=self.fb_seen.window(self.snapshot, self.driven_m))
        c["free"], c["occupied"], c["refused"], c["off"] = sub.free, sub.occupied, sub.refused, off
        if sub.snapshot is self.snapshot:
            self._fb_prev = None
            return
        prev = self._fb_prev
        if prev is not None and prev[0] is self.snapshot and prev[1] == sub.cells:
            self.fb_snap = prev[2]  # unchanged: the same object, so the bundle's install cache keys as before
            return
        freed = [(i, j) for i, j, v in sub.cells if v == FREE]
        aged = [k for k in self.fb_seen.aged_near(self.snapshot, freed, self.driven_m) if k not in self._fb_aged_told]
        if aged:  # (a mark let go changes the cells) each mark once: how often the 5 m limit matters on the real truck (lead 2026-12-22)
            self._fb_aged_told.update(aged)
            m = self.fb_seen
            self.fb_aged.append({"pose": [round(v, 3) for v in self.pose], "driven_m": round(self.driven_m, 3), "marks": [
                [round(m.x0 + (i + 0.5) * m.res, 3), round(m.y0 + (j + 0.5) * m.res, 3),
                 round(self.driven_m - float(m.occ_path[i, j]), 2)] for i, j in aged[:20]], "n": len(aged)})
        self.fb_snap = sub.snapshot
        self._fb_ver += 1
        self._fb_prev = (self.snapshot, sub.cells, sub.snapshot)
        res = self.snapshot.resolution_m
        self._fb_occ_xy = {(round(self.snapshot.origin_x_m + (i + 0.5) * res, 3),
                            round(self.snapshot.origin_y_m + (j + 0.5) * res, 3)) for i, j, v in sub.cells
                           if v == 2}  # OCCUPIED

    @property
    def unseen_shown(self) -> bool:
        """The goto client drives past what the LiDAR has not seen (lead 2026-12-22, a person beside it with STOP)."""
        return self.fb_on and not self.fb_cfg.unseen_blocks

    def _walls_step(self) -> None:
        """This cycle's grid of a goto that unseen cells do not hold: the cells seen occupied and, while the look's fix
        holds, the survey map's walls where the LiDAR sees nothing. Made anew with a new grid or another fix."""
        c, snap = self.fb_counts, self.snapshot
        c["free"] = c["refused"] = 0
        fix, w = self.fb_corr, self.wheel_pose.view()
        off = ("no_snapshot" if snap is None else "no_fix" if fix is None else "no_wheel" if w is None
               else "encoder_restart" if w.get("restarts") != fix.get("restarts") else self._fb_free_off(w, fix))
        c["off"] = off
        key = (snap, None if off else fix["look_id"])
        if self._fb_prev is not None and self._fb_prev[0][0] is snap and self._fb_prev[0][1] == key[1]:
            self.fb_snap = self._fb_prev[1]
            return
        c["occupied"], self._fb_occ_xy, self._fb_prev, self._fb_walls = 0, set(), None, None
        if snap is None:
            return
        view = self._seen_only(snap)
        if off is None:
            from forklift_core.survey import permit_fallback as pf

            t = pf.map_from_layer(tuple(fix["corr"]), (float(w["x_m"]), float(w["y_m"]), float(w["yaw_rad"])), self.pose)
            walls = pf.map_walls(snap, self.pose, self._footprints()[0], self.fb_map, t)
            self._fb_walls = (snap, self.pose, self._footprints()[0], self.fb_map, t)
            walls = walls & (view.state != OCCUPIED)
            c["occupied"] = int(walls.sum())
            if c["occupied"]:
                view = replace(view, state=np.where(walls, OCCUPIED, view.state).astype(view.state.dtype))
                self._fb_occ_xy = {(round(snap.origin_x_m + (i + 0.5) * snap.resolution_m, 3),
                                    round(snap.origin_y_m + (j + 0.5) * snap.resolution_m, 3))
                                   for i, j in np.argwhere(walls)}
        self._fb_ver += 1
        self.fb_snap, self._fb_prev = view, (key, view)

    def _fb_annotate(self, block):
        """A block on cells the survey made OCCUPIED says how many (``map_cells``): the goto client's reverse
        avoidance reads it as it reads ``unknown`` (Codex design r3 P2-1)."""
        if block is None or block.get("blocked") != "occupied" or not getattr(self, "_fb_occ_xy", None):
            return block
        cells = block.get("cells_xy_m") or ([block["first_cell_xy_m"]] if block.get("first_cell_xy_m") else [])
        s = self.snapshot
        if self.narrow and s is not None:  # its cells are finer than the ones the survey's walls are kept in
            r = s.resolution_m
            cells = {tuple(o + (math.floor((v - o) / r) + 0.5) * r for v, o in zip(c, (s.origin_x_m, s.origin_y_m), strict=True))
                     for c in cells}
        n = sum((round(float(x), 3), round(float(y), 3)) in self._fb_occ_xy for x, y in cells)
        return {**block, "map_cells": n} if n else block

    def note_held(self, now_ns: int, applied_mps: float, error_mps: float, asked: bool = True) -> None:
        """Which side keeps a standing truck from starting, once a cycle: a side with a cell in the way allowing less
        than the encoders' speed error. Not always the side asked for: a standing truck starts forward only when
        backward allows that error too. ``asked``: a speed is asked for (a truck turning its wheels first is not
        held). Kept over 1 s without an answer (a stop between two tries)."""
        self._held, was = None, self._held
        if applied_mps:
            return
        sides = {d: a for d, a in self.answers.items()
                 if asked and a[1] < error_mps and (a[2] or {}).get("cells_xy_m")}
        if sides:
            d = min(sides, key=lambda k: sides[k][1])
            if self.narrow and sides[d][2].get("blocked") == "occupied":
                self._hidden(now_ns, sides[d][2]["cells_xy_m"])
            since = was[1] if was is not None and was[0] == d else now_ns
            self._held = (d, since, now_ns, sides[d][2].get("blocked"))
        elif was is not None and now_ns - was[2] < 1_000_000_000:
            self._held = was

    def held_view(self) -> dict | None:
        """{"side": "ahead" | "behind", "blocked"} once one side has kept the truck standing for 2 s, else None."""
        h = self._held
        if h is None or h[2] - h[1] < 2_000_000_000:
            return None
        return {"side": "ahead" if h[0] > 0 else "behind", "blocked": h[3]}

    def fallback_view(self) -> dict | None:
        """The state's and the record's (a) counts while the goto drives, else None. ``estimated``: the look bounds
        the margins rest on are not measured (the console says so)."""
        return ({**self.fb_counts, "estimated": self.fb_cfg.estimated, "unseen_blocks": self.fb_cfg.unseen_blocks}
                if self.fb_on else None)

    def fallback_settings(self) -> dict | None:
        """The bounds in use with their sources, for the record (one row per goto)."""
        c = self.fb_cfg
        return None if c is None else {"enabled": c.enabled, "unseen_blocks": c.unseen_blocks,
                                       "band_m": c.band_m, "path_max_m": c.path_max_m,
                                       "memory_path_m": c.memory_path_m,
                                       "estimated": c.estimated, "bounds": c.bounds}

    def record_view(self) -> dict:
        """What each cycle record carries (small): scans used, the newest scan time and the drops so far."""
        lag = None if not self._pending else round((self.now_ns - self._pending[0]) / 1e6, 3)
        return {"used": self.scans_used, "last_s": self.snap_last_s.get(SENSOR), "breaks": self.breaks,
                "dropped": sum(self.dropped.values()), "pending_ms": lag,
                "refresh_ms": self.refresh_ms[-1] if self.refresh_ms else None,
                **({"install": inst} if (inst := self.bundle.take_installs()) is not None else {}),
                **({"odometry": self.odo_mode} if self.single_wheel() else {})}

    def single_wheel(self) -> str | None:
        """DEGRADE: "L" or "R" while the odometry runs on that wheel alone, else None (the console's line)."""
        m = self.odo_mode if self.degrade else None
        return m[-1] if m is not None and m.startswith("single_wheel_") else None


def parse_mask(text: str | None) -> list:
    """``a:b,c:d`` (degrees, sensor frame) -> [(a, b), (c, d)]; empty or None -> []."""
    if not text:
        return []
    out = []
    for part in text.split(","):
        a, b = (float(v) for v in part.split(":"))
        if not (math.isfinite(a) and math.isfinite(b) and -180.0 <= a <= b <= 180.0):
            raise ValueError("--lidar-mask takes a:b,c:d with -180 <= a <= b <= 180 (degrees)")
        out.append((a, b))
    return out
