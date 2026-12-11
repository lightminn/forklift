"""The priority-5 obstacle layer between the Isaac runner and forklift_core (no Isaac imports).

docs/plans/2026-10-04-lidar-obstacle-map.md. The runner casts the obstacle
LiDARs at every scan tick and hands the raw rays here; this module turns them
into REP-117 scans with the synthetic noise contract (sigma 0.02 m cut at
+-0.06 m, P0a), keeps the rolling grid, refreshes the drive permission with
a local snapshot around the truck, answers the per-tick speed limit, and
builds the hall-wide occupancy grid the planner replans with. Everything is
in the frame control uses: the applied SLAM correction o wheel odometry.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np
import yaml

from forklift_core.control.drive_permission import DrivePermission, PermissionConfig, StoppingModel, parts_of, shape_meets
from forklift_core.control.shadow_memory import ShadowMemory
from forklift_core.perception.obstacle_grid import (
    A2_SPEC_MEASURED_FACTOR,
    FREE,
    AgeErrorTable,
    GridConfig,
    ObstacleGrid,
    ObstacleScan,
    a2_spec_cut_m,
    a2_spec_sigma_m,
    snapshot_to_occupancy,
)
from forklift_core.planning.geometry import Footprint


def _arc_slice(poses, start_m: float, end_m: float):
    """The stretch of a pose array between two arc lengths, its end points interpolated (leg-failures plan A1)."""
    poses = np.asarray(poses, dtype=float)
    seg = np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1]))
    cum = np.concatenate(([0.0], np.cumsum(seg)))

    def at(s_):
        i = int(np.clip(np.searchsorted(cum, s_, side="right") - 1, 0, len(poses) - 2))
        f = 0.0 if seg[i] <= 0 else (s_ - cum[i]) / seg[i]
        a_, b_ = poses[i], poses[i + 1]
        dyaw = float(np.arctan2(np.sin(b_[2] - a_[2]), np.cos(b_[2] - a_[2])))
        return np.array([a_[0] + f * (b_[0] - a_[0]), a_[1] + f * (b_[1] - a_[1]), a_[2] + f * dyaw])

    inner = poses[(cum > start_m) & (cum < end_m)]
    return np.vstack([at(start_m)] + ([inner] if len(inner) else []) + [at(end_m)])


@dataclass(frozen=True)
class ObstacleSensor:
    name: str
    xyz_m: tuple[float, float, float]  # base_link
    yaw_rad: float
    may_clear: bool


def load_layer_config(path: Path) -> dict:
    data = yaml.safe_load(Path(path).read_text())
    clear_max = float(data["clear_max_height_m"])
    sensors = [
        ObstacleSensor(
            s["name"], tuple(float(v) for v in s["xyz"]), math.radians(float(s["yaw_deg"])),
            float(s["xyz"][2]) <= clear_max,
        )
        for s in data["sensors"]
    ]
    return {**data, "sensors": sensors}


LATENCY_EPS_S = 1e-6  # the layer latency watchdog's boundary allowance (the recorded tick is a hair over 1/120 s)


def load_budget_file(path) -> dict:
    """The layer latency budget file (config/layer_latency_budget.yaml): exactly latency_budget_s (finite, >= 0) and
    overdue_end_s (finite, > 0). Kept apart from the obstacle-layer file, which survey map bundles hash as a shared
    input (forklift_core.localization.slam_map.SHARED_INPUTS)."""
    doc = yaml.safe_load(Path(path).read_text()) or {}
    if not isinstance(doc, dict) or set(doc) != {"latency_budget_s", "overdue_end_s"}:
        raise ValueError(f"{path}: the budget file holds exactly latency_budget_s and overdue_end_s")
    b, end = float(doc["latency_budget_s"]), float(doc["overdue_end_s"])
    if not (math.isfinite(b) and b >= 0.0 and math.isfinite(end) and end > 0.0):
        raise ValueError(f"{path}: latency_budget_s >= 0 and overdue_end_s > 0, both finite")
    return {"latency_budget_s": b, "overdue_end_s": end}


def budget_config(config: dict, budget_s: float | None = None) -> dict:
    """A copy of the layer config with its latency budget B applied (docs/plans/2026-11-11-layer-latency-budget.md,
    the lead's decisions): B bounds the delay from a scan to the first control tick that uses its result. Closed as
    worker_config does (#417): the stopping model's latency takes B and the FREE evidence's use age becomes
    free_max_age_s + B (rounded: 0.2 + 0.1 must read the 0.3 s row of the age table); what accepts evidence keeps
    free_max_age_s. ``budget_s`` overrides the file's ``latency_budget_s`` (a test arm); 0 or absent applies nothing.
    The copy carries ``latency_budget_applied_s``, which turns the layer's watchdog on when above 0."""
    b = float(config.get("latency_budget_s") or 0.0) if budget_s is None else float(budget_s)
    if not (math.isfinite(b) and b >= 0.0):
        raise ValueError(f"latency budget {b!r}: a finite number >= 0")
    out = dict(config)
    out["latency_budget_applied_s"] = b
    if b > 0.0:
        out["permission"] = dict(config["permission"])
        out["permission"]["latency_s"] = round(float(config["permission"]["latency_s"]) + b, 9)
        out["grid"] = dict(config["grid"])
        out["grid"]["free_use_age_s"] = round(float(config["grid"]["free_max_age_s"]) + b, 9)
    return out


def worker_config(config: dict, k: int, *, added_s: float | None = None) -> dict:
    """A copy of the layer config for a layer worker installing at the scan tick + k (real-time plan 5.28): every use
    of a scan's result comes up to s = (k-1)/120 s later than in place. The stopping model's latency takes s (D5: the
    farther drive before the late check takes effect), and the FREE evidence's use age becomes free_max_age_s + s
    (docs/validation/2026-11-10-g3-1e0-run.md: the grid's FREE shrink is sized for it, and the permission's age checks,
    the shadow memory's and the known pallets' horizons take it). What accepts evidence keeps free_max_age_s. Every
    permission built from this config (the layer's, the teleop bundle's, the exit and withdrawal copies, the
    candidates') carries both; the truth evaluation keeps the file's stopping model. The input is not changed."""
    # added_s: the latency test's declared batch layer gives its own (k/120: its k counts from the first control read,
    # docs/plans/2026-11-11-latency-tolerance.md 2.2); the live worker keeps (k-1)/120
    s = (int(k) - 1) / 120.0 if added_s is None else float(added_s)
    out = dict(config)
    out["permission"] = dict(config["permission"])
    out["permission"]["latency_s"] = float(config["permission"]["latency_s"]) + s
    out["grid"] = dict(config["grid"])
    out["grid"]["free_use_age_s"] = float(config["grid"]["free_max_age_s"]) + s
    return out


def beam_limits(origin, directions, *, band_top_m: float, floor_margin_m: float = 0.05,
                band_bottom_m: float | None = None) -> np.ndarray:
    """Per beam, the range up to which a tilted planar beam stays between the
    floor and band_top_m (h_det): rising beams leave the band, sinking ones hit
    the floor (Codex L0b P1). With band_bottom_m (h_lo, plan v10 D0) a sinking
    beam stops speaking where it drops below h_lo instead of at the floor: the
    single-plane operating assumption covers only [h_lo, h_det], and below it a
    beam could pass under a cover between supports (Codex v10 2nd P1-3)."""
    z0 = float(origin[2])
    dz = np.asarray(directions, dtype=float)[:, 2]
    out = np.full(len(dz), np.inf)
    up = dz > 1e-9
    down = dz < -1e-9
    out[up] = (band_top_m - z0) / dz[up]
    floor = floor_margin_m if band_bottom_m is None else max(float(band_bottom_m), floor_margin_m)
    out[down] = np.maximum(z0 - floor, 0.0) / -dz[down]
    return np.maximum(out, 0.0)


def exempt_region(snapshot, region):
    """Cells wholly inside the rectangle become FREE at the snapshot time: the
    depth pocket check, not the grid, answers for them (it must gate every
    control tick while this is set)."""
    from forklift_core.perception.obstacle_grid import FREE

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


def moving_shape(hull_shape, parts_shape, *, loaded: bool, direction: int, mode: str):
    """The shape the permission drives with in ``direction`` (``ObstacleLayer.footprints(loaded, direction)``'s first,
    from the hull it gives without a direction and the body-and-blades parts): reversing unloaded under hull_forward,
    the parts; otherwise the hull shape as given (under ``parts`` it already is the parts). The truth evaluator takes it
    so: a second call to the layer would be a boundary call the recorded runs do not have."""
    if not loaded and direction < 0 and mode == "hull_forward" and parts_shape is not None:
        return parts_shape
    return hull_shape


def stop_arc_hits(arc, rects, hull_shape, moving_shape_, *, margin_m: float, skip=()) -> tuple[list, list]:
    """The truth evaluator's check (sim/isaac/run_transport.py; docs/interfaces/2026-10-28-obstacle-truth-evaluation.md):
    the indices of ``rects`` the stop arc ``arc`` (poses from the truck, the first its own) meets with the envelope
    ``margin_m`` -- with ``hull_shape`` (``footprints(loaded)``, every tick's shape since L0b) and with
    ``moving_shape_`` (``moving_shape``: the body and the blades reversing unloaded under hull_forward, else the same
    hull). ``skip``: indices left out. A bounding-circle prefilter per shape (exact: a rectangle farther than the
    shape's reach plus its own half diagonal from every pose cannot meet it)."""
    poses = [tuple(float(v) for v in p) for p in arc[1:]]
    xy = np.asarray(arc, dtype=float)[1:, :2]

    def reach(shape):
        return max(math.hypot(abs(lon) + max(fp.front_m, fp.rear_m) + margin_m, abs(lat) + fp.half_width_m + margin_m)
                   for fp, lat, lon in parts_of(shape))

    def hits(shape):
        r = reach(shape)
        out = []
        for oid, rect in enumerate(rects):
            if oid in skip or not len(xy):
                continue
            if float(np.min(np.hypot(xy[:, 0] - rect.x_m, xy[:, 1] - rect.y_m))) > (
                    r + math.hypot(rect.length_m, rect.width_m) / 2 + 1e-6):
                continue
            if any(shape_meets(rect, shape, p, margin_m) for p in poses):
                out.append(oid)
        return out

    hull = hits(hull_shape)
    return hull, (list(hull) if moving_shape_ is hull_shape else hits(moving_shape_))


class WindowGeometry:
    """A window snapshot's geometry before its cells exist (plan 5.28 D3): what the depth support reads (origin,
    resolution, ``state.shape``) -- reading anything else fails loudly."""

    __slots__ = ("origin_x_m", "origin_y_m", "resolution_m", "state")

    def __init__(self, x0: float, y0: float, res: float, shape: tuple):
        from types import SimpleNamespace

        self.origin_x_m, self.origin_y_m, self.resolution_m = x0, y0, res
        self.state = SimpleNamespace(shape=tuple(shape))


class ObstacleLayer:
    def __init__(self, config: dict, *, hall, error_table: AgeErrorTable, unloaded: Footprint,
                 loaded: Footprint, body_front_m: float, rear_axle_x_in_base_m: float, noise_seed: int,
                 blades_rear_m: tuple = ()):
        self.config = config
        self.sensors: list[ObstacleSensor] = config["sensors"]
        self.beam_angles = np.linspace(-math.pi, math.pi, int(config["beams"]), endpoint=False)
        self.range_min_m = float(config["range_min_m"])
        self.range_max_m = float(config["range_max_m"])
        self.noise_std_m = float(config["noise_std_m"])
        self.noise_cut_m = float(config["noise_cut_m"])
        # P3a (docs/plans/2026-10-23-planner-permission-clearance.md): range_noise.model "a2_spec" draws each beam's
        # noise with sigma = acc / 2 cut at max(0.02, 1.5 acc) of its true range (Slamtec's A2 spec rows, read as
        # +-2 sigma -- an assumption) and gives the grid the same model; absent: the constant sigma / cut above.
        self.range_noise_model = str((config.get("range_noise") or {}).get("model", "const"))
        if self.range_noise_model not in ("const", "a2_spec"):
            raise ValueError(f"unknown range_noise model {self.range_noise_model!r}")
        if self.range_noise_model == "a2_spec":
            # the widest bound the grid can use (a hit at max_mark_m): what a caller that needs one bound takes
            self.noise_cut_m = float(a2_spec_cut_m(np.array(A2_SPEC_MEASURED_FACTOR * float(config["grid"]["max_mark_m"]))))
        self.band_top_m = float(config["band_top_m"])  # h_det: a beam above it no longer clears
        # Plan v10: the brief's one LiDAR feeds SLAM and this layer from one raw scan.
        self.shared_with_slam = bool(config.get("shared_with_slam", False))
        # h_lo (plan v10 D0): a sinking beam below it no longer clears; absent = the floor margin.
        self.band_bottom_m = float(config["band_bottom_m"]) if config.get("band_bottom_m") is not None else None
        g = config["grid"]
        self.grid_config = GridConfig(
            hall.x_min_m, hall.x_max_m, hall.y_min_m, hall.y_max_m, error_table,
            resolution_m=float(g["resolution_m"]), max_mark_m=float(g["max_mark_m"]),
            max_clear_m=float(g["max_clear_m"]), range_min_m=self.range_min_m,
            free_max_age_s=float(g["free_max_age_s"]), occupied_max_age_s=float(g["occupied_max_age_s"]),
            free_use_age_s=None if g.get("free_use_age_s") is None else float(g["free_use_age_s"]),
            sensor_bound_m=self.noise_cut_m, free_r_cap_m=float(g["free_r_cap_m"]),
            free_rho_m=float(g["free_rho_m"]), close_gap_m=float(g.get("close_gap_m", 0.0)),
            free_min_width_m=float(g.get("free_min_width_m", 0.0)),
            taper_m=float(g.get("taper_m", 0.0)),
            range_bound_model=self.range_noise_model,
        )
        self.grid = ObstacleGrid(self.grid_config)
        # the oldest age FREE evidence is used at (worker_config): the permission's age checks, the shadow memory's and
        # the known pallets' horizons; acceptance (fresh scans, memory clears, exit verification) keeps free_max_age_s
        use_age = self.grid_config.use_age_s
        self.exit_stamp_back_s = use_age - self.grid_config.free_max_age_s
        self.error_table = error_table
        # Known pallets (plan v10 D5): the 1.05 m plane never sees an EPAL 6, so the
        # pickup zone, the recognised pallet and the delivered pallet reach the
        # permission as rectangles (forklift_core.perception.known_obstacles).
        kp = config.get("known_pallets") or {}
        self.known_enabled = bool(kp.get("enabled", False))
        self.known_config = kp
        self.known: list = []
        self.corridor = None  # (path, shape, until_m) while a withdrawal is certified
        p = config["permission"]
        self.permission = DrivePermission(
            PermissionConfig(
                StoppingModel(float(p["latency_s"]), float(p["decel_mps2"]), float(p["margin_m"])),
                envelope_offset_m=float(p["envelope_m"]),
                evidence_max_age_s=use_age,
                envelope_ramp_m=float(p["envelope_ramp_m"]),
                sensor_timeout_s=float(p["sensor_timeout_s"]),
                lookahead_m=float(p["lookahead_m"]),
                shadow_band_m=float(p.get("shadow_band_m", 0.0)),
            )
        )
        self.window_m = float(g["window_m"])
        # Shadow-band memory (D4 delta approved 2026-10-05); absent = strict rule.
        band = p.get("shadow_band_m")
        self.shadow = None if band is None else ShadowMemory(float(band), error_table, evidence_max_age_s=use_age)
        self.unloaded, self.loaded = unloaded, loaded
        self.body = Footprint(body_front_m, unloaded.rear_m, unloaded.half_width_m)
        # Unloaded, the permission checks the body and the fork blades (rear-axle
        # frame (x0, x1, y0, y1)), not their hull: an object between the blades
        # is met only by the body's front face, which the body part checks (D4).
        # The planner checks the hull, and driving forward the permission checks
        # it too, so the truck never enters a pose the planner cannot start
        # from (L3b v23: an object beside a blade, inside the hull, made every
        # replan invalid_start). Reversing, the forks leave the hull's front:
        # the body and blades are checked instead (L3c v19: after the withdraw
        # the hull's fork end lay in the delivered pallet's grid swelling and
        # no reverse could start). permission.shape: hull_forward (default),
        # hull or parts.
        mode = str(p.get("shape", "hull_forward"))
        self.parts_shape = None if not blades_rear_m else (
            [(self.body, 0.0, 0.0)] + [
                (Footprint((x1 - x0) / 2, (x1 - x0) / 2, (y1 - y0) / 2), (y0 + y1) / 2, (x0 + x1) / 2)
                for x0, x1, y0, y1 in blades_rear_m
            ]
        )
        self.shape_mode = mode if self.parts_shape is not None else "hull"
        self.unloaded_shape = self.parts_shape if self.shape_mode == "parts" else unloaded
        self.rear_x = rear_axle_x_in_base_m
        self.rng = np.random.default_rng([noise_seed, 7])
        self.last_scan_s: dict = {}
        self.checked_scan_s: dict = {}  # the scans the installed refresh checked (plan 5.28 D3)
        self.worker = None  # a LayerWorker (plan 5.28), attached by a live run with --layer-worker
        # The layer latency budget's watchdog (docs/plans/2026-11-11-layer-latency-budget.md): on only when the config
        # came through budget_config with B > 0
        self.latency_budget_s = float(config.get("latency_budget_applied_s") or 0.0)
        self.overdue_end_s = float(config.get("overdue_end_s", 1.0))
        self._scan_stamps: list = []  # the scans taken (their stamps), the most recent kept
        self._installed_scan_s = None  # the newest scan the installed snapshot holds
        self._first_use_pending = False
        self._late = False  # the installed snapshot was first used with D > B
        self._last_d = None
        self._overdue_since = None
        self._watch_cache = None  # (now_s, reason): one judgement per control tick
        self.latency_log = {"scans": [], "overdue_ticks": []}  # [t_scan, t_use, D]; [t, required, installed, D, kind, reason, held]
        self.overdue_stats = {"events": 0, "ticks": 0, "longest_s": 0.0, "total_s": 0.0, "longest_event_s": 0.0}
        self.snapshot = None
        # Docking exemption (plan D5): (x, y, length, width, yaw) in the control
        # frame; set only while the depth pocket check gates every tick.
        self.exempt = None
        self.depth_support = None  # callable(snapshot, now) -> {cell: certification time}, set with exempt
        # Exit-prefix exemption (docs/plans/2026-10-28-exit-prefix-extract-rules.md D1, D2): the watch region the
        # mission core set (rear-frame poses relative to the truck), the latest region a scan verified (map frame)
        # and what the core reads back each tick. None: off.
        self.exit_region_rel = None
        self.exit_verified = None
        self.exit_status: dict = {}
        # Planning-only memory and SLAM static layer (D2/D3 delta 2026-10-06):
        # never seen by the permission.
        self.memory = None
        if g.get("planning_memory", False):
            from forklift_core.perception.planning_memory import PlanningMemory

            hit_radius_ = float(g.get("memory_hit_radius_m", 0.1))
            if self.range_noise_model == "a2_spec":
                # an endpoint marks a fixed disk of cells: at least the widest range bound it can need (Codex P3a
                # review P2 -- 0.1 m left a hit read 0.135 m short at 4.5 m outside the memory once its scan expired),
                # plus the quantization (round 2 P2): the endpoint's cell and the memory cell under the planning grid
                # cell holding the truth sit < bound/res + 1.5 cells apart on each axis, so 1.5 sqrt(2) res more
                hit_radius_ = max(hit_radius_, self.noise_cut_m + 1.5 * math.sqrt(2.0) * float(g["resolution_m"]))
            self.memory = PlanningMemory(hall.x_min_m, hall.y_min_m, hall.x_max_m, hall.y_max_m,
                                         float(g["resolution_m"]), hit_radius_m=hit_radius_)

    def _memory_hits(self, now_s: float, correction) -> None:
        """Every raw scan not yet taken, once, with its own stamp (never a
        snapshot's re-raised mark -- Codex design review P1)."""
        mem = self.memory
        cfg = self.grid.config
        for scan in self.grid.scans:
            if scan.stamp_s <= mem.last_scan_stamp or scan.stamp_s > now_s + 1e-9:
                continue
            _, laser, ranges, cos_a, sin_a, usable, limit = self.grid._geometry(scan, correction)
            hit = (usable & np.isfinite(ranges) & (ranges >= cfg.range_min_m) & (ranges <= cfg.max_mark_m)
                   & (ranges <= limit))
            mem.add_hits(laser[0] + ranges[hit] * cos_a[hit], laser[1] + ranges[hit] * sin_a[hit], scan.stamp_s)
        newest = max((sc.stamp_s for sc in self.grid.scans if sc.stamp_s <= now_s + 1e-9), default=None)
        if newest is not None:
            mem.last_scan_stamp = max(mem.last_scan_stamp, newest)

    def _memory_clears(self, snapshot, now_s: float) -> None:
        """Fresh FREE cells of the raw snapshot (before the shadow memory and the
        exemption), with their own observation times."""
        fresh = (snapshot.state == FREE) & (now_s - snapshot.free_stamp <= self.grid_config.free_max_age_s + 1e-9)
        ii, jj = np.nonzero(fresh)
        if len(ii):
            res = snapshot.resolution_m
            self.memory.add_clears(snapshot.origin_x_m + (ii + 0.5) * res, snapshot.origin_y_m + (jj + 0.5) * res,
                                   snapshot.free_stamp[ii, jj])

    stage_snapshots = None  # (raw grid, after the shadow memory) of the installed snapshot

    def cell_source(self, ij) -> str | None:
        """Which stage gave the installed permission snapshot's cell ``ij`` its state (autonomous survey PR-2c, a
        diagnostic): "live" -- the scans' own grid already had it; "shadow" -- the shadow-band memory; "known" --
        later (the known pallets, the docking exemption, the exit prefix). The planning memory and the SLAM static
        layer never reach the permission. None: no stages kept or the cell is outside them."""
        stages, final = self.stage_snapshots, self.snapshot
        if not stages or final is None:
            return None
        i, j = (int(v) for v in ij)
        if not (0 <= i < final.state.shape[0] and 0 <= j < final.state.shape[1]):
            return None
        want = final.state[i, j]
        for name, stage in zip(("live", "shadow"), stages, strict=True):
            if stage is not None and stage.state.shape == final.state.shape and stage.state[i, j] == want:
                return name
        return "known"

    def footprints(self, loaded: bool, direction: int = 0) -> tuple[Footprint, Footprint]:
        """(footprint checked, own outline excluded): a carried pallet is part of the truck."""
        if loaded:
            return self.loaded, self.loaded
        if self.shape_mode == "hull_forward" and direction < 0:
            # Reversing, the present body and blades are the truck: a cell the
            # blade tips cover now is entered only where the reverse sweep
            # reaches its part outside them (L3c v21: the delivered pallet's
            # swelling at the tips held every return start).
            return self.parts_shape, self.parts_shape
        return self.unloaded_shape, self.body

    def _sigma_cut(self, true_m: np.ndarray):
        """Per beam (sigma, cut) at its true range: constant, or P3a's A2 spec model."""
        if self.range_noise_model == "const":
            return self.noise_std_m, self.noise_cut_m
        d = np.where(np.isfinite(true_m), true_m, 0.0)
        return a2_spec_sigma_m(d), a2_spec_cut_m(d)

    def _draw(self, true_m: np.ndarray) -> np.ndarray:
        # one normal draw per beam either way, so a run's random stream stays the same length
        sigma, cut = self._sigma_cut(true_m)
        return np.clip(self.rng.normal(0, sigma, len(true_m)), -cut, cut)

    def ranges(self, distances, hits) -> np.ndarray:
        """REP-117 ranges with the truncated noise contract."""
        out = np.where(hits, np.asarray(distances, dtype=float), np.inf)
        finite = np.isfinite(out)
        noise = self._draw(out[finite])
        out[finite] = out[finite] + noise
        out[finite & (out > self.range_max_m)] = np.inf
        out[finite & (out < self.range_min_m)] = -np.inf
        return out

    def beam_noise(self, count: int, distances=None) -> np.ndarray:
        """One truncated noise draw per beam, for a scan shared with SLAM (plan v10, one raw scan). ``distances``: the
        beams' true ranges (inf for no return), which the A2 spec model needs; the constant model ignores them."""
        if self.range_noise_model == "const":
            return np.clip(self.rng.normal(0, self.noise_std_m, int(count)), -self.noise_cut_m, self.noise_cut_m)
        if distances is None or len(distances) != count:
            raise ValueError("the A2 spec range noise needs every beam's true range")
        return self._draw(np.asarray(distances, dtype=float))

    def ranges_from(self, distances, hits, noise) -> np.ndarray:
        """REP-117 ranges from a given per-beam noise draw (the shared scan's)."""
        out = np.where(hits, np.asarray(distances, dtype=float), np.inf)
        finite = np.isfinite(out)
        out[finite] = out[finite] + np.asarray(noise, dtype=float)[finite]
        out[finite & (out > self.range_max_m)] = np.inf
        out[finite & (out < self.range_min_m)] = -np.inf
        return out

    def add_scans(self, stamp_s: float, raw: dict, *, odom_rear, loaded: bool, correction=None,
                  version: int | None = None) -> None:
        """raw: sensor name -> (distances, hits, own) from planar_lidar.cast_scan_flags. correction / version: the
        map-from-odom correction (and its version) this scan goes into the grid with -- the exit-prefix watch places
        the scan there, as the grid marks it; without them the watch does not verify this scan."""
        self.barrier("add_scans")
        _, own_outline = self.footprints(loaded)
        seen = []
        for sensor in self.sensors:
            if sensor.name not in raw:
                continue  # a silent sensor (L4 N9/N13): its last stamp ages
            distances, hits, own, *rest = raw[sensor.name]
            limit = rest[0] if rest else None
            given = rest[1] if len(rest) > 1 else None  # ranges already drawn for the shared scan
            ranges_ = self.ranges(distances, hits) if given is None else np.asarray(given, dtype=float)
            own_ = np.asarray(own, dtype=bool)
            self.grid.add_scan(
                ObstacleScan(
                    float(stamp_s), sensor.name, tuple(float(v) for v in odom_rear),
                    (sensor.xyz_m[0] - self.rear_x, sensor.xyz_m[1], sensor.yaw_rad),
                    self.beam_angles, ranges_, own_,
                    sensor.may_clear, (own_outline.front_m, own_outline.rear_m, own_outline.half_width_m),
                    None if limit is None else np.asarray(limit, dtype=float),
                )
            )
            self.last_scan_s[sensor.name] = float(stamp_s)
            seen.append((sensor, ranges_, own_))
        if seen and getattr(self, "latency_budget_s", 0.0) > 0.0:
            self._scan_stamps.append(float(stamp_s))
            del self._scan_stamps[:-64]
        if self.exit_region_rel is not None:
            self._exit_watch(float(stamp_s), seen, odom_rear, correction, version)

    def _exit_watch(self, stamp_s: float, seen, odom_rear, correction, version) -> None:
        """The exit-prefix raw watch (plan D2): this scan's ranges -- the ones the grid got -- placed where the grid
        marks them (the correction composed with the scan's odometry pose), against the region the core set, carried
        to the same pose. No non-own hit inside: the region, in the map frame, is this scan's verification. A hit:
        the verification goes and the ring is kept for the core."""
        from forklift_core.control.exit_prefix_exempt import VerifiedCorridor, watch_hits
        from forklift_core.perception.obstacle_grid import compose

        st = self.exit_status
        if not seen:  # no sensor delivered (silenced, or nothing in raw): nothing was observed, nothing is verified
            st["empty_calls"] = st.get("empty_calls", 0) + 1
            return
        if correction is None or version is None:
            st["unplaced_scans"] = st.get("unplaced_scans", 0) + 1
            return
        pose = compose(tuple(float(v) for v in correction), tuple(float(v) for v in odom_rear))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        rel = np.asarray(self.exit_region_rel, dtype=float).reshape(-1, 3)
        region = np.column_stack((pose[0] + rel[:, 0] * c - rel[:, 1] * s, pose[1] + rel[:, 0] * s + rel[:, 1] * c,
                                  pose[2] + rel[:, 2]))
        near = [(sensor.name, int(i)) for sensor, r_, own_ in seen
                for i in np.flatnonzero(np.isneginf(np.asarray(r_, dtype=float)) & ~np.asarray(own_, dtype=bool))]
        if near:
            # a non-own return closer than the sensor's minimum range: the grid marks it as near occupancy, and the
            # sensor sits inside the loaded outline, so it is inside the region -- it rings (Codex impl round 2 P1)
            self.exit_verified = None
            st["scans"] = st.get("scans", 0) + 1
            if st.get("rang") is None:
                st["rang"] = {"stamp_s": stamp_s, "hits": len(near), "near": True,
                              "first": [{"sensor": n, "beam": i} for n, i in near[:5]]}
            return
        pts, owns, info = [], [], []
        for sensor, ranges_, own_ in seen:
            ok = np.isfinite(ranges_) & (ranges_ > 0)
            ang = self.beam_angles[ok] + sensor.yaw_rad
            r = ranges_[ok]
            x = (sensor.xyz_m[0] - self.rear_x) + r * np.cos(ang)
            y = sensor.xyz_m[1] + r * np.sin(ang)
            pts.append(np.column_stack((pose[0] + x * c - y * s, pose[1] + x * s + y * c)))
            owns.append(own_[ok])
            info.extend((sensor.name, float(xx), float(yy), float(rr)) for xx, yy, rr in zip(x, y, r))
        points = np.vstack(pts) if pts else np.zeros((0, 2))
        own_all = np.concatenate(owns) if owns else np.zeros(0, dtype=bool)
        hits = watch_hits(points, own_all, region, self.loaded, self.exit_margin_m)
        st["scans"] = st.get("scans", 0) + 1
        if not len(hits) and any(np.isnan(np.asarray(r_, dtype=float)).any() for _, r_, _ in seen):
            # a beam that read nothing is no evidence of free space: no verification from this scan, and the last one
            # goes too -- after the danger checks above, which the beams that did read still answer (Codex impl
            # rounds 2 and 3 P1)
            self.exit_verified = None
            st["invalid_scans"] = st.get("invalid_scans", 0) + 1
            return
        if len(hits):
            self.exit_verified = None
            if st.get("rang") is None:
                st["rang"] = {"stamp_s": stamp_s, "hits": len(hits),
                              "first": [{"sensor": n, "x_m": round(x_, 4), "y_m": round(y_, 4), "range_m": round(r_, 4)}
                                        for n, x_, y_, r_ in (info[i] for i in hits[:5])]}
            return
        if st.get("rang") is None:
            self.exit_verified = VerifiedCorridor(stamp_s, int(version), region)
            st["verified_s"], st["verified_version"] = stamp_s, int(version)

    exit_margin_m = 0.06  # the watch's margin and the corridor's: the noise cut (plan D2)

    exit_speed_mps = 0.18  # the exemption's speed (the extract's cruise): the stop length the region adds
    exit_scan_m = 0.018  # one scan's travel at that speed (10 Hz)

    def exit_exempt_set(self, window_rel, *, measured_kappa: float, commanded_kappa: float, direction: int) -> None:
        """The core's watch input for the exit-prefix exemption (plan D1, D2), set each permission tick while the
        latch is armed or active: the remaining exempt path as rear-frame poses relative to the truck now, the
        measured and commanded curvature and the direction. The region adds this layer's stop length at the
        exemption's speed and one scan's travel, along the path's end and both stop arcs."""
        from forklift_core.control.drive_permission import arc_poses
        from forklift_core.control.exit_prefix_exempt import region_poses

        if self.exit_region_rel is None:  # a new latch: nothing from an earlier one carries over
            self.exit_verified = None
            self.exit_status = {}
        stop_m = float(self.permission.config.stopping.distance_m(self.exit_speed_mps))
        window = np.asarray(window_rel, dtype=float).reshape(-1, 3)
        d = int(direction) or -1
        tail = arc_poses(tuple(float(v) for v in window[-1]), 0.0, d, stop_m, 0.02)[0]  # past the window's end
        self.exit_region_rel = region_poses(np.vstack((window, tail)), (0.0, 0.0, 0.0),
                                            measured_kappa=float(measured_kappa),
                                            commanded_kappa=float(commanded_kappa), direction=d, stop_m=stop_m,
                                            scan_m=self.exit_scan_m)

    def exit_exempt_status(self) -> dict:
        """What the core reads back each tick: the last verification, the last refresh's transform and the ring."""
        return {k: (dict(v) if isinstance(v, dict) else v) for k, v in self.exit_status.items()}

    def exit_exempt_clear(self, reason: str) -> None:
        """The latch closed: no region, no verification, later refreshes untransformed."""
        self.barrier("exit_exempt_clear")
        self.exit_region_rel = None
        self.exit_verified = None
        self.exit_status = {"closed": str(reason)}

    def refresh(self, now_s: float, correction, version: int, *, current_pose, path_ahead, loaded: bool,
                direction: int = 0):
        """New local snapshot and path check around the truck (synchronous). With a layer worker attached (real-time
        plan 5.28) a pending scan refresh is installed first (a barrier), so this refresh runs on the state the
        synchronous path would have had."""
        self.barrier("refresh")
        job = self.refresh_prepare(now_s, correction, version, current_pose=current_pose, path_ahead=path_ahead,
                                   loaded=loaded, direction=direction, detach=False)
        return self.refresh_install(job, self.refresh_compute(job))

    def refresh_prepare(self, now_s: float, correction, version: int, *, current_pose, path_ahead, loaded: bool,
                        direction: int = 0, detach: bool) -> dict:
        """Plan 5.28 D3, on the main thread: the window, the planning memory's hits and every input the computation
        reads, as the synchronous refresh reads them now. ``detach``: for a worker -- the inputs the main thread may
        change later are copied and the depth support is evaluated here on the window's geometry (it reads only the
        snapshot's origin, resolution and shape); otherwise the callback is called inside the computation, as
        before."""
        import copy as _copy

        x, y = current_pose[0], current_pose[1]
        w, res = self.window_m, self.grid_config.resolution_m
        x0 = math.floor((x - w) / res) * res
        y0 = math.floor((y - w) / res) * res
        if self.memory is not None:
            self._memory_hits(now_s, correction)
        footprint, own = self.footprints(loaded, direction)
        job = {"now_s": now_s, "correction": correction, "version": version, "current_pose": current_pose,
               "path_ahead": path_ahead, "loaded": loaded, "direction": direction, "x0": x0, "y0": y0,
               "footprint": footprint, "own": own, "permission_config": self.permission.config,
               "known": self.known, "corridor": self.corridor, "exempt": self.exempt,
               "exit_region_rel": self.exit_region_rel, "exit_verified": self.exit_verified,
               "scan_stamps": dict(self.last_scan_s), "depth_support": self.depth_support, "support_value": None}
        if detach:
            job["known"] = _copy.deepcopy(self.known)
            job["corridor"] = _copy.deepcopy(self.corridor)
            job["exempt"] = _copy.deepcopy(self.exempt)
            job["exit_region_rel"] = _copy.deepcopy(self.exit_region_rel)
            job["exit_verified"] = _copy.deepcopy(self.exit_verified)
            job["known_config"] = _copy.deepcopy(self.known_config)
            if self.shadow is not None and self.depth_support is not None:
                shape = replace(self.grid_config, x_min_m=x0, x_max_m=x0 + 2 * w, y_min_m=y0, y_max_m=y0 + 2 * w).shape
                job["support_value"] = self.depth_support(WindowGeometry(x0, y0, res, shape), now_s)
            job["depth_support"] = None
        else:
            job["known_config"] = self.known_config
        return job

    def refresh_compute(self, job: dict) -> dict:
        """Plan 5.28 D3: the grid snapshot, the shadow memory, the known pallets, the exemption and the exit-prefix
        verification -- the synchronous refresh's own code, on the job's inputs. Changes only the grid's and the
        shadow memory's own state (a worker owns them while the job is in flight); the layer's snapshot and exit
        status are the install's."""
        now_s, correction, version = job["now_s"], job["correction"], job["version"]
        current_pose, direction = job["current_pose"], job["direction"]
        x0, y0, w = job["x0"], job["y0"], self.window_m
        self.grid.config = replace(self.grid_config, x_min_m=x0, x_max_m=x0 + 2 * w, y_min_m=y0, y_max_m=y0 + 2 * w)
        try:
            raw = self.grid.snapshot(now_s, correction, version)
        finally:
            self.grid.config = self.grid_config
        snapshot = raw
        own = job["own"]
        # The shadow-band memory may lean on cells the depth pocket check saw
        # free (observation, with its time), never on the exemption itself
        # (Codex checkpoint P1: exempt cells as fresh FREE spread RETAINED past
        # the region). The face cells straddling the region's edge need that
        # evidence (L3c v8, insertion start).
        if self.shadow is not None:
            if job["depth_support"] is not None:
                support = job["depth_support"](raw, now_s)
            else:
                support = job["support_value"]
            snapshot = self.shadow.apply(snapshot, current_pose, own if isinstance(own, Footprint) else self.body,
                                         extra_support=support)
        shadowed = snapshot
        known, pconf, kc = job["known"], job["permission_config"], job["known_config"]
        if known:
            from forklift_core.perception.known_obstacles import apply_known, corridor_mask

            mask = None
            if job["corridor"] is not None:
                c_path, c_shape, c_until = job["corridor"]
                mask = corridor_mask(snapshot, c_path, c_shape, pconf, direction=-1,
                                     until_m=c_until, tracking_m=float(kc.get("tracking_m", 0.006)))
            snapshot = apply_known(
                snapshot, known, now_s, exclude=mask, table=self.error_table, current_pose=current_pose,
                cap_m=float(self.grid_config.free_r_cap_m),
                horizon_s=float(pconf.evidence_max_age_s),
                empirical_m=kc.get("empirical_m"),
                empirical_max_age_s=kc.get("empirical_max_age_s"),
            )
        if job["exempt"] is not None:
            snapshot = exempt_region(snapshot, job["exempt"])
        exit_update = None
        if job["exit_region_rel"] is not None:
            from forklift_core.control.exit_prefix_exempt import apply_verified

            snapshot, freed, skipped = apply_verified(
                snapshot, job["exit_verified"], self.loaded, self.exit_margin_m, now_s=now_s,
                max_age_s=float(self.grid_config.free_max_age_s), stamp_back_s=self.exit_stamp_back_s)
            exit_update = {"transformed": skipped is None, "skipped": skipped, "freed": freed, "refresh_s": float(now_s)}
        return {"raw": raw, "shadowed": shadowed, "snapshot": snapshot, "exit_update": exit_update}

    def _note_install(self, job: dict) -> None:
        """The layer latency budget: the newest scan the installed snapshot holds; its first control use is judged at
        the next watchdog (D = t_use - t_scan). A re-installation without a newer scan -- a correction's re-projection,
        a core refresh -- keeps the judgement its scan had: D is judged once per scan, at the first use of the snapshot
        that brought it."""
        stamps_ = [float(v) for v in (job.get("scan_stamps") or {}).values()]
        newest_ = max(stamps_) if stamps_ else None
        if newest_ is not None and (self._installed_scan_s is None or newest_ > self._installed_scan_s):
            self._installed_scan_s = newest_
            self._first_use_pending = True

    def refresh_install(self, job: dict, result: dict):
        """Plan 5.28 D3, on the main thread: the planning memory's clears (at the job's time), the snapshot, the exit
        status, the permission's path check (with the job's path and pose) and the times of the scans this result
        checked (restart confirmation and the cusp watch read them -- D5)."""
        now_s = job["now_s"]
        if getattr(self, "latency_budget_s", 0.0) > 0.0:
            self._note_install(job)
        self.snapshot = result["raw"]
        if self.memory is not None:
            self._memory_clears(result["raw"], now_s)
        self.snapshot = result["snapshot"]
        # the stages the permission's snapshot was made through (references, no copies), for cell_source
        self.stage_snapshots = (result["raw"], result.get("shadowed"))
        if result["exit_update"] is not None:
            self.exit_status.update(result["exit_update"])
        self.checked_scan_s = dict(job["scan_stamps"])
        return self.permission.update(self.snapshot, job["path_ahead"], job["footprint"], job["own"],
                                      current_pose=job["current_pose"], direction=job["direction"])

    # ---- the layer worker's barrier (real-time plan 5.28 D4) ----------------------------------------------------
    _BARRIER_ATTRS = frozenset({"exempt", "depth_support", "corridor", "known"})

    def __setattr__(self, name, value):
        if name in ObstacleLayer._BARRIER_ATTRS and self.__dict__.get("worker") is not None:
            self.barrier(f"set_{name}")
        object.__setattr__(self, name, value)

    def __deepcopy__(self, memo):
        """A copy (the scratch plans copy the layer) after any pending refresh is installed, without the worker: the
        copy is never refreshed by it (plan 5.28 D4). Otherwise the default deep copy of every attribute."""
        import copy as _copy

        self.barrier("deepcopy")
        new = type(self).__new__(type(self))
        memo[id(self)] = new
        for key, value in self.__dict__.items():
            # the stage snapshots are a diagnostic of the live layer's install (cell_source), not copied
            object.__setattr__(new, key, None if key in ("worker", "stage_snapshots") else _copy.deepcopy(value, memo))
        return new

    def barrier(self, reason: str) -> None:
        """Install a pending scan refresh before the main thread touches what it owns or reads (plan 5.28 D4)."""
        worker = self.__dict__.get("worker")
        if worker is not None and worker.pending:
            worker.install_now(reason)

    def check_candidate(self, path_ahead, *, current_pose, direction: int, loaded: bool, extra_margin_m: float = 0.0,
                        extra_ramp_m: float | None = None, unknown_passes: bool = False,
                        lookahead_m: float | None = None, permission=None):
        """Obstacle recovery v4 D1: a candidate path checked on the snapshot the permission uses
        (shadow memory, known pallets and exemptions applied), leaving the permission as it is.
        lookahead_m: DrivePermission.check_path's walk length for this check (None: the config's).
        permission: the permission to judge with (None: the layer's own) -- the escape probe's copy, so its start-band
        walk leaves the driving permission's anchor and counts alone (docs/plans/2026-10-27-escape-presteer.md D2-2)."""
        footprint, own = self.footprints(loaded, direction)
        return (permission or self.permission).check_path(self.snapshot, path_ahead, footprint, own, current_pose=current_pose,
                                          direction=direction, extra_margin_m=extra_margin_m,
                                          extra_ramp_m=extra_ramp_m, unknown_passes=unknown_passes,
                                          lookahead_m=lookahead_m)

    def check_turnaround_arc(self, poses, *, current_pose) -> str | None:
        """Return turnaround (docs/plans/2026-10-12-return-forward-turnaround.md): None when the unloaded
        reverse arc ``poses`` (rear-axle samples from current_pose) meets the spatial conditions for a
        turnaround candidate to be compared, else why not. It does not decide the start itself: evidence
        age, a silent sensor and the stop arc at the present steering stay allowed_speed's.
        What a start needs -- the permission's own walk ahead -- must be verified as for any path, and no
        cell known occupied may lie anywhere on the arc (a walk past unknown cells). The rest is verified
        by the permission on the way, as for every path: the grid clears cells only within max_clear_m
        of the sensor and its last rho band (4 m from the rear axle by default), so an arc whose body
        sweeps farther cannot be verified whole from its start (the
        cusp position-stall prefix check of plan design v7 has the same two parts)."""
        from forklift_core.control.turnaround_check import turnaround_arc_reason

        footprint, own = self.footprints(False, -1)
        return turnaround_arc_reason(self.permission, self.snapshot, footprint, own, poses,
                                     current_pose=current_pose)  # one function with the frozen checker (plan D11)

    def turnaround_arc_check(self, callback_spec: dict | None = None):
        """Persistent console plan D11: the arc check frozen now (permission and snapshot copied) for the planning
        worker -- the same verdicts the layer gives at this instant."""
        from forklift_core.control.turnaround_check import TurnaroundArcCheck

        footprint, own = self.footprints(False, -1)
        return TurnaroundArcCheck(self.permission, self.snapshot, footprint, own,
                                  callback_spec or {"kind": "turnaround_arc"})

    def candidate_permit(self, now_s: float, path_ahead, *, current_pose, direction: int, loaded: bool,
                         curvature_inv_m: float, measured_curvature_inv_m: float, cap_mps: float,
                         strict: bool = True, strict_from_m: float = 0.0, permission=None,
                         with_cells: bool = False) -> dict:
        """The scene-mode replan's check before a candidate is installed (docs/plans/2026-10-23-scene-replan.md
        2.1 step 6, 7판): ``path_ahead`` -- the candidate tracker's first gear leg -- on the processed snapshot, in a
        fresh DrivePermission so the layer's own (its path check, the distance driven since, its last stop arc) is
        neither read nor changed. Always: no occupied cell within the lookahead, walked past unknown cells (an
        occupied one behind an unknown is still found), and the start allowed above zero both at the first command's
        curvature and at the wheels' measured one -- the driving permission's own start rule. strict (the leg reaches
        where the permission does not act, Codex Isaac round 2 P2): also verified min(lookahead, the leg's length)
        with nothing blocked; otherwise an unknown beyond the verified distance is the driving permission's, as on
        any path. ``strict_from_m`` (leg-failures plan A1): where along the leg the zone the permission does not act on
        begins -- strict then verifies [strict_from_m, min(lookahead, the leg's length)] only (empty when reversed),
        the unknown before it being the driving permission's; 0 is the whole stretch from the truck, as before."""
        poses = np.asarray(path_ahead, dtype=float)
        out = {"ok": False, "verified_m": 0.0, "blocked": None, "allowed_mps": 0.0, "measured_allowed_mps": 0.0,
               "why": None}
        if self.snapshot is None:
            out["why"] = "no_snapshot"
            return out
        footprint, own = self.footprints(loaded, direction)
        base = permission or self.permission  # the escape probe's copy (escape presteer plan D2-2), else the layer's
        candidate = DrivePermission(base.config)
        if base.release_anchor is not None:
            # the start-band release's anchor (docs/plans/2026-10-24-start-band-release.md): the same truck standing at
            # the same place; a copy, so the candidate's checks never move the driving permission's best distances
            import copy as _copy

            candidate.release_anchor = _copy.deepcopy(base.release_anchor)
        check = candidate.update(self.snapshot, poses, footprint, own, current_pose=current_pose, direction=direction)
        length = float(np.sum(np.hypot(np.diff(poses[:, 0]), np.diff(poses[:, 1])))) if len(poses) > 1 else 0.0
        need = min(float(base.config.lookahead_m), length)
        zone_from = max(0.0, float(strict_from_m))
        zone_len = max(0.0, need - zone_from) if strict else 0.0
        allowed = [candidate.allowed_speed(now_s, self.last_scan_s, current_pose=current_pose, curvature_inv_m=k,
                                           direction=direction, footprint=footprint, own_footprint=own,
                                           speed_cap_mps=cap_mps)
                   for k in (curvature_inv_m, measured_curvature_inv_m)]
        ahead = candidate.check_path(self.snapshot, poses, footprint, own, current_pose=current_pose,
                                     direction=direction, unknown_passes=True)
        if zone_len > 0.0 and zone_from > 0.0:
            # the zone's part of the leg alone, its own walk over just that stretch (no lookahead re-applied past it);
            # its arc starts at 0, so it walks with the full envelope rather than re-ramping it (Codex plan round 4 P3)
            zone_permission = DrivePermission(replace(base.config, envelope_ramp_m=0.0))
            zone_permission.release_anchor = candidate.release_anchor
            zone_check = zone_permission.check_path(self.snapshot, _arc_slice(poses, zone_from, need), footprint, own,
                                                    current_pose=current_pose, direction=direction,
                                                    lookahead_m=zone_len)
            zone_verified = float(zone_check.verified_m)
            # the driving permission ages only its own prefix and stop arc: the zone's evidence is aged here (P2)
            zone_stale = now_s - float(zone_check.oldest_free_s) > float(base.config.evidence_max_age_s)
        else:
            zone_check, zone_verified = check, float(check.verified_m)  # from the truck: the walk above, as before
            zone_stale = False  # its age is allowed_speed's (the candidate's own path check)
        out.update(verified_m=float(check.verified_m), blocked=check.blocked, allowed_mps=float(allowed[0][0]),
                   measured_allowed_mps=float(allowed[1][0]), allowed_why=allowed[0][1],
                   measured_allowed_why=allowed[1][1], need_m=need, strict=bool(strict),
                   strict_from_m=zone_from, strict_checked_m=zone_len, occupied_ahead=ahead.blocked == "occupied")
        need_zone = zone_len if zone_from > 0.0 else need
        if with_cells:
            # --occupied-dumps (diagnostic): the cells of this permit's own walks, read off the checks already made
            out["cells"] = {name: [[int(i), int(j)] for i, j in getattr(c_, "blocked_cells", ()) or ()]
                            for name, c_ in (("walk", check), ("ahead", ahead), ("zone", zone_check))}
        if check.blocked == "occupied" or ahead.blocked == "occupied":
            out["why"] = "blocked:occupied"
        elif zone_len > 0.0 and zone_check.blocked is not None:
            out["why"] = f"blocked:{zone_check.blocked}"
        elif zone_len > 0.0 and zone_verified + 1e-6 < need_zone:
            out["why"] = "unverified"
        elif zone_stale:
            out["why"] = "zone_evidence_stale"
        elif allowed[0][0] <= 0.0:
            out["why"] = f"start:{allowed[0][1]}"
        elif allowed[1][0] <= 0.0:
            out["why"] = f"measured_start:{allowed[1][1]}"
        else:
            out["ok"], out["why"] = True, "ok"
        return out

    def check_arc_candidate(self, *, current_pose, curvature_inv_m: float, direction: int, loaded: bool,
                            cap_mps: float, permission=None):
        """The emergency-stop arc the permission would walk at this curvature and direction (``permission``: as
        check_candidate's)."""
        footprint, own = self.footprints(loaded, direction)
        return (permission or self.permission).check_arc(self.snapshot, current_pose, curvature_inv_m, direction,
                                                         footprint, own, cap_mps)

    def certify_withdrawal(self, path, shape, until_m: float, gaps_m) -> bool:
        """Plan v10 D5 withdrawal corridor: certified only when the smallest of the
        four blade-to-pocket gaps covers the checker's side width plus b_w and e_w
        (both measured at the gate; unmeasured -> refused). While certified the
        permission samples every withdraw_step_m and the delivered pallet is not
        applied inside the checker's own corridor."""
        from forklift_core.perception.known_obstacles import withdraw_certified

        kp = self.known_config
        step = float(kp.get("withdraw_step_m", 0.005))
        side = float(self.permission.config.envelope_offset_m) + step / 2 + float(kp.get("tracking_m", 0.006))
        ok = withdraw_certified(gaps_m, b_w=kp.get("b_w_m"), e_w=kp.get("e_w_m"), side_m=side)
        if ok:
            self._normal_config = self.permission.config
            self.permission.config = replace(self.permission.config, step_m=step)
            self.corridor = (np.asarray(path, dtype=float), shape, float(until_m))
        return ok

    def end_withdrawal(self, now_s: float | None = None) -> None:
        """End the corridor. A certified withdrawal re-fixes the delivered pallet: at the
        stop its relative pose is known to b_w + e_w (release error plus the measured
        drift to the stop), so its age restarts there instead of growing from the
        release -- otherwise it turns unknown around the truck that just left it
        (Codex stage-1 P1-6, plan v10 D5)."""
        if self.corridor is not None:
            self.permission.config = self._normal_config
            self.corridor = None
            kp = self.known_config
            # e_w is the lateral drift the certificate needs; the re-fix needs the full
            # relative error at the stop (all four corners, along the pallet too), measured
            # separately -- without it the pallet keeps ageing from the release (Codex
            # stage-1 2nd P1-2: a 0.163 m longitudinal drift left a pallet cell FREE).
            if now_s is not None and self.known and kp.get("b_w_m") is not None and kp.get("e_w_full_m") is not None:
                self.known = [replace(k, fix_stamp_s=float(now_s), r_fix_m=float(kp["b_w_m"]) + float(kp["e_w_full_m"]))
                              if k.kind == "pallet" else k for k in self.known]

    def watchdog(self, now_s: float) -> str | None:
        """The layer latency watchdog (plan 2026-11-11 layer budget, 1): None while the layer in use may drive; else
        ``layer_overdue`` -- (i) a scan older than B (its fixed deadline t_scan + B passed) is not in the installed
        snapshot, or (ii) the installed snapshot was first used with D = t_use - t_scan > B -- and
        ``layer_latency_exceeded`` once the stop has lasted over ``overdue_end_s`` in a row. One judgement per control
        tick (the permission and the watch read the layer in the same tick). Off (None) without a budget."""
        b = getattr(self, "latency_budget_s", 0.0)
        if b <= 0.0:
            return None
        clock_ = (getattr(self, "clock_box", None) or {}).get("fn")
        if clock_ is not None:  # the sim clock, not the caller's tick start (a capture steps past it)
            now_s = float(clock_())
        if self._watch_cache is not None and self._watch_cache[0] == now_s:
            return self._watch_cache[1]
        eps = LATENCY_EPS_S
        if self._first_use_pending:
            self._first_use_pending = False
            if self._installed_scan_s is not None:
                self._last_d = float(now_s) - self._installed_scan_s
                self._late = self._last_d > b + eps
                self.latency_log["scans"].append([self._installed_scan_s, float(now_s), self._last_d])
        required = max((t for t in self._scan_stamps if t < now_s - b - eps), default=None)
        overdue = required is not None and (self._installed_scan_s is None or self._installed_scan_s < required - 1e-12)
        reason = None
        if overdue or self._late:
            if self._overdue_since is None:
                self._overdue_since = float(now_s)
                self.overdue_stats["events"] += 1
            else:  # the stop's time between two judged ticks of one event
                self.overdue_stats["total_s"] += float(now_s) - self._watch_cache[0]
            held = float(now_s) - self._overdue_since
            self.overdue_stats["ticks"] += 1
            self.overdue_stats["longest_s"] = max(self.overdue_stats["longest_s"], held)
            reason = "layer_latency_exceeded" if held > self.overdue_end_s else "layer_overdue"
            self.latency_log["overdue_ticks"].append(
                [float(now_s), required, self._installed_scan_s, self._last_d, "deadline" if overdue else "late",
                 reason, held])
        else:
            if self._overdue_since is not None:  # the stop's last stretch, up to the tick that released it
                self.overdue_stats["total_s"] += float(now_s) - self._watch_cache[0]
                # the whole event to its release (longest_s stays the longest stop a watchdog tick held: the limit's)
                self.overdue_stats["longest_event_s"] = max(self.overdue_stats["longest_event_s"],
                                                            float(now_s) - self._overdue_since)
            self._overdue_since = None
        self._watch_cache = (now_s, reason)
        return reason

    def limit(self, now_s: float, *, current_pose, curvature_inv_m: float, direction: int, loaded: bool, cap_mps: float):
        watch_ = self.watchdog(now_s)
        if watch_ is not None:
            return 0.0, watch_  # the layer in use is late: no motion on it (plan 2026-11-11 layer budget, 1)
        footprint, own = self.footprints(loaded, direction)
        return self.permission.allowed_speed(
            now_s, self.last_scan_s, current_pose=current_pose, curvature_inv_m=curvature_inv_m,
            direction=direction, footprint=footprint, own_footprint=own, speed_cap_mps=cap_mps,
        )

    def planner_grid(self, now_s: float, correction, version: int, *, use_slam: bool = True,
                     own_pose=None, loaded: bool = False):
        """Hall-wide OccupancyGrid of the occupied cells for a (re)plan: the live
        grid, and with the planning memory its remembered and SLAM cells."""
        return self._planner(now_s, correction, version, use_slam=use_slam, own_pose=own_pose, loaded=loaded,
                             layers=None)

    def planner_layers(self, now_s: float, correction, version: int, *, use_slam: bool = True,
                       own_pose=None, loaded: bool = False) -> dict:
        """planner_grid's grid with its layers apart, by the same steps (a record only, run on a copy of the layer:
        like planner_grid it moves the memory's hits and clears): ``occupancy``, ``live`` (the snapshot's occupied
        cells), ``memory_observed`` (the memory's observed cells) and ``slam_layer`` (its SLAM, i.e. survey, layer's
        own cells, used only with ``use_slam``), both on the snapshot's cells, ``own_left_out`` (the remembered cells wholly under the truck, left out of this copy),
        ``use_slam``, the snapshot's stamp and correction version. Without a memory only the live grid."""
        out: dict = {}
        out["occupancy"] = self._planner(now_s, correction, version, use_slam=use_slam, own_pose=own_pose,
                                         loaded=loaded, layers=out)
        return out

    def _planner(self, now_s: float, correction, version: int, *, use_slam: bool, own_pose, loaded: bool,
                 layers: dict | None):
        self.barrier("planner")
        if self.memory is not None:
            self._memory_hits(now_s, correction)
        snap = self.grid.snapshot(now_s, correction, version)
        if layers is not None:
            layers.update(live=snap.occupied.copy(), snapshot_stamp_s=snap.stamp_s,
                          correction_version=snap.correction_version, use_slam=bool(use_slam))
        if self.memory is None:
            return snapshot_to_occupancy(snap)
        self._memory_clears(snap, now_s)
        occupied = snap.occupied.copy()
        nx, ny = occupied.shape
        res = snap.resolution_m
        ci, cj = self.memory.cell(snap.origin_x_m + (np.arange(nx) + 0.5) * res,
                                  snap.origin_y_m + (np.arange(ny) + 0.5) * res)
        mem = self.memory.occupied(use_slam=use_slam)
        oki = (ci >= 0) & (ci < mem.shape[0])
        okj = (cj >= 0) & (cj < mem.shape[1])
        sub = np.zeros_like(occupied)
        sub[np.ix_(oki, okj)] = mem[np.ix_(ci[oki], cj[okj])]
        if layers is not None:  # the memory's observed cells and its SLAM (survey) layer apart, on the snapshot's cells
            for name, m_ in (("memory_observed", self.memory.occupied(use_slam=False)),
                             ("slam_layer", self.memory.slam_occupied())):
                on_ = np.zeros_like(occupied)
                on_[np.ix_(oki, okj)] = m_[np.ix_(ci[oki], cj[okj])]
                layers[name] = on_
            layers["own_left_out"] = np.zeros_like(occupied)
        if own_pose is not None:
            # Where the truck stands nothing else can: the remembered cells wholly
            # inside its parts (blades and body apart, or the loaded outline) are
            # left out of this plan's copy only -- the memory keeps them, and a
            # cell straddling the outline stays (Codex design review P1).
            from forklift_core.control.drive_permission import parts_of
            from forklift_core.control.shadow_memory import whole_cells

            # Several poses (obstacle recovery v4: an escape's end region): only the cells wholly
            # inside the parts at every one of them, so the copy holds each pose's own cells.
            shape = self.loaded if loaded else (self.parts_shape or self.unloaded)
            poses = [own_pose] if np.ndim(own_pose) == 1 else list(own_pose)
            out = None
            for x, y, yaw in poses:
                c, s = math.cos(yaw), math.sin(yaw)
                cells = set()
                for fp, lat, lon in parts_of(shape):
                    part = (x + lon * c - lat * s, y + lon * s + lat * c, yaw)
                    cells.update((a, b) for a, b in whole_cells(snap, part, fp) if 0 <= a < nx and 0 <= b < ny)
                out = cells if out is None else out & cells
            for a, b in out:
                if layers is not None:
                    layers["own_left_out"][a, b] = bool(sub[a, b])
                sub[a, b] = False
        from forklift_core.planning.grid_collision import OccupancyGrid

        return OccupancyGrid(snap.origin_x_m, snap.origin_y_m, res, occupied | sub, version=snap.correction_version)


__all__ = ["ObstacleLayer", "ObstacleSensor", "load_layer_config"]
