"""The teleoperated drive command (M-b plan B8; design 4.4): ratio to physical, the curvature rate limit, the dead-man
switch, the shared speed chain (creep, slew, final permission cap, preempt) and the arc-bundle permission.

The permission is asked on the arbiter's own ``DrivePermission`` (the mission's installed path is left alone): the
curvatures span the measured steering curvature and the output curvature, grown by ``curvature_margin_inv_m`` on
each side and rounded outward to the ``KAPPA_STEP`` grid; for each, the arc is installed with ``update()`` and
``allowed_speed`` read at that curvature; the smallest limit counts. The margin is there because the truck's path
does not curve as its steering joints say (Isaac, 2026-10-17: up to about 0.037 1/m off while the steering holds,
more while it moves -- docs/plans/2026-10-17-teleop-bundle-margin.md); the gaps between grid arcs are left to the
permission's envelope offset, which that plan checks over the distance a check is relied on. What that plan shows
(recorded Isaac runs, at the points and poses measured -- not a continuous guarantee): a stop begun at any checked
cycle kept the true body inside the checked region while the output curvature stayed inside the bundle; a new
input's path is the next check's (design 4.4).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass

import numpy as np

from forklift_core.control.drive_permission import (
    DrivePermission,
    arc_poses,
    block_record,
)
from forklift_core.control.speed_chain import creep, slew_cap_stop
from forklift_core.mission.permit_stop import blocked_rectangles
from forklift_core.perf import RECORDING

KAPPA_STEP = 0.05  # 1/m between the arcs of the bundle
REFRESH_M = 0.25  # BundlePermit installs again after this much driving
# An arc's walk needs reach only what its speed limit can use: the refresh distance and the stop from this speed,
# above every teleop limit, after which speed_for() returns more than any cap (teleop bundle margin plan D6). The
# 3 m lookahead walked four times as far for nothing and, with the margin's extra arcs, cost the live runner its
# pacing at f 0.08 (job 3889).
WALK_SPEED_MPS = 1.0
# Teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md 2.3): without a measured speed, a request the
# other way waits this long after the applied speed reached 0 -- an open-loop truck may still be rolling. A rule, not
# a confirmation step.
REVERSE_HOLD_S = 0.5


def walk_m(config, check_speed_mps: float, walk_mps: float = WALK_SPEED_MPS) -> float:
    """The verified distance a teleop arc walks: the refresh distance and the stop from the larger of the check
    speed and ``walk_mps``, plus a sample."""
    return REFRESH_M + config.stopping.distance_m(max(walk_mps, abs(check_speed_mps))) + config.step_m


@dataclass(frozen=True)
class TeleopLimits:
    """Provisional until H3 (design 5.4). Video starts no lower than direct (design 5.3)."""

    video_forward_mps: float = 0.5
    video_reverse_mps: float = 0.25
    direct_forward_mps: float = 0.5
    direct_reverse_mps: float = 0.25
    loaded_mps: float = 0.30
    curvature_inv_m: float = 0.36
    curvature_rate_inv_m_s: float = 0.5
    accel_mps2: float = 0.8
    stop_speed_mps: float = 0.012  # below this the measured direction is not trusted (the stop detector's gate)
    # The bundle's allowance for the path curving otherwise than the steering joints say. Measured on the Isaac
    # baseline plant only (docs/plans/2026-10-17-teleop-bundle-margin.md: 0.02 still let the body out of the
    # checked region in 5 of about 177,000 checks, 0.04 in none); the real truck's comes from H3.
    curvature_margin_inv_m: float = 0.04
    # Persistent console plan D14 (main session conditions 2, 4, 5): the manual lift's rate (within the autonomous
    # ramp's lift_rate_mps -- the runner checks), the recovery's straight reverse cap (below the autonomous withdraw's
    # 0.12 m/s) and the measured steering it moves within.
    lift_rate_mps: float = 0.02
    recovery_reverse_mps: float = 0.10
    recovery_steer_tol_rad: float = 0.01
    # Sim-to-real 4a' (design D2): the creep tolerance on the measured steering, in the kinematics' own steering
    # angle (the simulation's front wheel angle by default; the real truck's mechanism angle from vehicle.yaml).
    creep_threshold_rad: float = 0.05
    # Main session 2026-10-19 (condition 3 amended): an event stops the lift where it is -- the target is held within
    # this much of the measured lift, so a standing lift's gravity sag (target - measured, the sim's position drive:
    # carriage 1.6 kg x 9.81 / 1800 N/m = 8.7 mm plus the blades; 8.5 and 12.6 mm observed) leaves the target alone.
    # The sim's value; the real truck's waits for its actuator's measurement.
    lift_hold_tolerance_m: float = 0.02

    def __post_init__(self):
        for name in ("lift_rate_mps", "recovery_reverse_mps", "recovery_steer_tol_rad", "lift_hold_tolerance_m",
                     "creep_threshold_rad"):
            value = getattr(self, name)
            if not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a positive finite number")
        if self.direct_forward_mps > self.video_forward_mps or self.direct_reverse_mps > self.video_reverse_mps:
            raise ValueError("direct limits must not exceed video limits (design 5.3)")
        if not self.curvature_margin_inv_m >= 0:
            raise ValueError("the bundle's curvature margin must be non-negative")


def bundle(kappa_from: float, kappa_to: float, margin_inv_m: float = 0.0) -> list[float]:
    """The arcs' curvatures: the KAPPA_STEP grid points covering [low - margin, high + margin] of the two, the
    outer ones rounded outward (one arc only when that span is a single grid point). On the grid, the cached and
    the full checks install the same arcs, and an end that drifts inside its grid cell keeps them."""
    low, high = min(kappa_from, kappa_to) - margin_inv_m, max(kappa_from, kappa_to) + margin_inv_m
    first, last = math.floor(low / KAPPA_STEP + 1e-9), math.ceil(high / KAPPA_STEP - 1e-9)
    return [round(i * KAPPA_STEP, 12) for i in range(first, max(first, last) + 1)]


def arc_permit(permission: DrivePermission, snapshot, now_s: float, sensors_last_s: dict, *, pose, curvatures,
               direction: int, check_speed_mps: float, footprint, own_footprint) -> tuple[float, str]:
    """The smallest (limit, reason) over the bundle. Each arc is longer than the permission's walk so its end is
    never reached -- a teleoperated drive has no goal to slow down for."""
    cfg = permission.config
    walk = walk_m(cfg, check_speed_mps)
    length = walk + cfg.stopping.distance_m(check_speed_mps) + cfg.step_m  # past the walk: no end to stop at
    best = (math.inf, "ok")
    for kappa in curvatures:
        path, _ = arc_poses(tuple(pose), kappa, direction, length, cfg.step_m)
        permission.update(snapshot, path, footprint, own_footprint, current_pose=pose, direction=direction,
                          lookahead_m=walk)
        limit, why = permission.allowed_speed(now_s, sensors_last_s, current_pose=pose, curvature_inv_m=kappa,
                                              direction=direction, footprint=footprint, own_footprint=own_footprint,
                                              speed_cap_mps=check_speed_mps)
        if limit < best[0]:
            best = (limit, why)
    return best


class TeleopLift:
    """Plan D14 (5th ed.): the manual lift's target, in the autonomous ramp's form (a position moved at a capped
    rate, clipped to [0, the model's travel]). It starts from the target it takes over (never the measurement: a
    loaded lift sags) and moves while a permitted command's active stretch lasts -- TELEOP, armed, the dead-man
    held, a lift direction the policy allows, a measurement in hand. When the stretch ends, for any reason, the
    target is held within lift_hold_tolerance_m of the measured lift, once (main 2026-10-19: stop where it is -- a ramp
    that ran ahead stops near the lift, a standing lift's sag does not lower the target; the core's stop latch,
    core 3118, has the same concern). A lift never moved by hand keeps its target. ``step`` returns the target to
    apply, or None when the arbiter does not own the lift (the tick after TELEOP was left, which hands the last target
    over)."""

    def __init__(self, limits: TeleopLimits, *, limit_m: float, dt: float) -> None:
        if not (math.isfinite(limit_m) and limit_m > 0):
            raise ValueError("limit_m must be a positive finite number")
        self.limits, self.limit_m, self.dt = limits, float(limit_m), float(dt)
        self.target: float | None = None
        self.active = False
        # Main 2026-10-19: loaded, the tolerance is the loaded sag plus a margin (the runner sets it from the model and
        # the configured pallet); None: the plain one.
        self.loaded_tolerance_m: float | None = None

    def sync(self, value: float) -> None:
        """A target set from outside while owned -- the stop gate's latch (Codex D14 impl round 1 P1-1): the old
        target must not come back when the gate lifts."""
        if self.target is not None:
            self.target, self.active = float(value), False

    def step(self, teleop_mode: bool, teleop: dict | None, *, armed: bool, dirs, measured: float | None,
             start_from: float | None, loaded: bool = False) -> float | None:
        measured = None if measured is None or not math.isfinite(measured) else float(measured)
        if not teleop_mode:
            if self.target is None:
                return None
            out = (self.hold(self.target, measured, loaded) if self.active and measured is not None
                   else self.target)  # handed over once
            self.target, self.active = None, False
            return out
        if self.target is None:
            self.target = float(start_from) if start_from is not None else (measured or 0.0)
        direction = int((teleop or {}).get("lift_dir") or 0)
        if (armed and teleop is not None and teleop.get("deadman") and direction != 0 and direction in dirs
                and measured is not None):
            step = direction * self.limits.lift_rate_mps * self.dt
            self.target = float(min(self.limit_m, max(0.0, self.target + step)))
            self.active = True
        elif self.active:
            if measured is not None:
                # A ramp that ran ahead, or a lift held back (at the travel's end, by contact), stops near where the lift
                # is; a sag within the tolerance -- the loaded one when loaded -- keeps the target (Codex D14 impl
                # round 4 P1-1: a target that merely stood was not a lift standing at its target).
                self.target = self.hold(self.target, measured, loaded)
            self.active = False
        return self.target

    def hold(self, target: float, measured: float, loaded: bool = False) -> float:
        """Where an event stops the lift (main 2026-10-19): the target as it was, within the hold tolerance of the
        measurement -- a ramp that ran ahead stops near the lift; a standing lift's sag does not move the target.
        Loaded, the tolerance is the loaded one (the load's sag would otherwise set a pallet just lifted down)."""
        a = self.limits.lift_hold_tolerance_m
        if loaded and self.loaded_tolerance_m is not None:
            a = max(a, float(self.loaded_tolerance_m))
        return float(min(measured + a, max(measured - a, target)))


REGION_RECTS_KEPT = 24  # the block record's region rectangles (PR-4d): a 0.5 m region is a few dozen cells at most


class TeleopDrive:
    def __init__(self, limits: TeleopLimits, decel_mps2: float, dt: float) -> None:
        self.limits, self.decel_mps2, self.dt = limits, float(decel_mps2), float(dt)
        self.kappa = 0.0  # the output curvature (rate limited)
        self.reverse_wait = False  # this cycle's request the other way is held at 0 (no measured speed, plan 2.3)
        self._moving_dir = 0  # the last applied direction while no speed is measured (0: none to wait for)
        self._zero_s = 0.0  # how long the applied speed has been 0 since

    def target(self, teleop: dict | None, *, loaded: bool) -> tuple[float, float]:
        """(speed, curvature) the ratios ask for, before the dead-man switch and the chain."""
        if teleop is None:
            return 0.0, self.kappa
        lim = self.limits
        ratio = teleop["speed_ratio"]
        if teleop["mode"] == "video":
            cap = lim.video_forward_mps if ratio >= 0 else lim.video_reverse_mps
        else:
            cap = lim.direct_forward_mps if ratio >= 0 else lim.direct_reverse_mps
        if loaded:
            cap = min(cap, lim.loaded_mps)
        return ratio * cap, teleop["curvature_ratio"] * lim.curvature_inv_m

    def step(self, teleop: dict | None, *, armed: bool, drive_allowed: bool, loaded: bool, preempt: bool,
             last_applied_mps: float, measured_mps: float | None, measured_kappa: float, steering_error_rad: float,
             permit, mode: str = "normal", steering_rad: float | None = 0.0,
             creep_floor_mps: float = 0.0) -> tuple[float, float, tuple[float, str]]:
        """(speed, curvature, (limit, reason)) for this cycle. ``permit(curvatures, direction, check_speed)`` asks
        the arc bundle; ``steering_error_rad`` is how far the measured steering is from this cycle's target.
        ``mode`` "reverse_straight" (plan D14): curvature 0, backward only, at most recovery_reverse_mps, and no
        speed at all this cycle while the measured steering (``steering_rad``) is off zero. ``measured_mps`` None
        (teleop degraded parts, plan 2.3): no measured speed -- the directions are the applied and the asked ones, and
        a request the other way waits REVERSE_HOLD_S after the applied speed reached 0."""
        lim = self.limits
        speed_target, kappa_target = self.target(teleop, loaded=loaded)
        straight = mode == "reverse_straight"
        if straight:
            speed_target, kappa_target = max(-lim.recovery_reverse_mps, min(0.0, speed_target)), 0.0
        step_k = lim.curvature_rate_inv_m_s * self.dt
        self.kappa += float(np.clip(kappa_target - self.kappa, -step_k, step_k))
        if teleop is None or not armed or not teleop["deadman"]:
            speed_target = 0.0
        # the applied direction and its time at zero are followed every cycle, measured or not: a speed reading lost
        # right after the output reached 0 still waits the rest of REVERSE_HOLD_S (Codex impl review P1-6)
        held = self._reverse_hold(last_applied_mps, speed_target)
        if measured_mps is None:
            speed_target = held
            measured = 0.0
        else:
            self.reverse_wait = False  # a measured speed: the directions below carry the truck's own motion
            measured = measured_mps
        # Every direction the truck may move this cycle (design 4.4): the measured one when it moves, the last
        # applied one (the slew keeps its sign until zero) and the request's. A sign change is checked both ways
        # (Codex M-b review P1: forward checked while the output still ran -0.24 m/s).
        directions = {1 if v > 0 else -1 for v in (measured if abs(measured) > lim.stop_speed_mps else 0.0,
                                                    last_applied_mps, speed_target) if v != 0.0} or {1}
        check = max(abs(measured), abs(last_applied_mps), abs(speed_target))
        if not drive_allowed:
            # The cap is 0 whatever the arcs say: they are not asked (the live runner spent about 1.7 wall s per sim
            # s on them while pacing forbade every drive, console session profile 2026-10-17).
            limit, why = 0.0, "drive_forbidden"
        elif straight and (steering_rad is None or abs(float(steering_rad)) > lim.recovery_steer_tol_rad):
            # Main condition 5: a straight command while the wheels still turn draws an arc -- no speed this cycle
            # (the cap is a step after the slew: the output is 0 now, Codex D14 design round 1 P1-2).
            limit, why = 0.0, "recovery:steering"
        else:
            arcs = bundle(measured_kappa, self.kappa, lim.curvature_margin_inv_m)
            limit, why = min((permit(arcs, d, check) for d in sorted(directions)), key=lambda r: r[0])
        crept = creep(speed_target, steering_error_rad, lim.creep_threshold_rad, creep_floor_mps)
        speed = slew_cap_stop(last_applied_mps, crept, decel_mps2=self.decel_mps2,
                              accel_mps2=lim.accel_mps2, dt=self.dt, cap_mps=max(0.0, limit), stop=preempt)
        return speed, self.kappa, (limit, why)

    def _reverse_hold(self, last_applied_mps: float, speed_target: float) -> float:
        if last_applied_mps != 0.0:
            self._moving_dir, self._zero_s = (1 if last_applied_mps > 0 else -1), 0.0
        elif self._moving_dir:
            self._zero_s += self.dt
            if self._zero_s >= REVERSE_HOLD_S - 1e-9:
                self._moving_dir = 0
        self.reverse_wait = self._moving_dir != 0 and speed_target * self._moving_dir < 0
        return 0.0 if self.reverse_wait else speed_target


class BundlePermit:
    """The arc bundle's permission at the batch runner's cost (M-c live runs, plan C4a): per direction, the arcs'
    path checks are installed again only when the grid changed, the bundle's ends moved by a step or the truck has
    driven ``refresh_m`` since; between, each installed check is advanced by the distance driven, as the batch's
    obstacle layer does between scans. Every cycle: the two ends are asked in full (their emergency-stop arcs, the
    sensor silence, the evidence age), and every arc between by its advanced path distance and its FREE evidence's
    age (Codex M-c round 10 P1 x2). Asking every arc in full every cycle cost 32 ms for two arcs and 150 ms for eight
    (2026-10-17), more than a live physics step. The curvatures are on the ``bundle`` grid, so an installed set is
    exactly the set a full check would install, and the ends asked are its own outer arcs."""

    def __init__(self, config, refresh_m: float = REFRESH_M, walk_mps: float = WALK_SPEED_MPS):
        self.config, self.refresh_m, self.walk_mps = config, refresh_m, walk_mps
        self._cache: dict = {}  # direction -> {"key", "perms": [(kappa, DrivePermission)], "since_m"}
        self._prepared: dict = {}  # direction -> (what the arcs were prepared for, {kappa: (path, DrivePermission.kept_path)})
        # what the last answer's deciding arc met when it was not "ok"/"limit" (drive_permission.block_record; the
        # autonomous survey's PR-2c diagnostic, nothing decides on it), else None
        self.last_block: dict | None = None
        self._installs: list = []  # (direction, arcs, wall ms, main-thread CPU ms) since take_installs
        self._region: tuple = (None, {})  # (snapshot key, {seeds: rows}): this snapshot's block regions (PR-4d)

    def take_installs(self) -> dict | None:
        """The installs since the last call and each direction's installed arc count (plan 2026-12-11-teleop-permit-
        cycle 4.1: the cycle record's measure of the bundle's cost); None when nothing was installed."""
        done, self._installs = self._installs, []
        if not done:
            return None
        return {"n": len(done), "arcs": [a for _, a, _, _ in done], "wall_ms": round(sum(w for *_, w, _ in done), 3),
                "cpu_ms": round(sum(c for *_, c in done), 3), "dirs": [d for d, *_ in done]}

    def forget(self) -> None:
        """Every installed arc dropped: the next question installs at its own pose (a policy change)."""
        self._cache.clear()

    def advance(self, driven_m: float) -> None:
        """Distance driven since the last call (sim distance, both directions count), for every installed arc."""
        for entry in self._cache.values():
            entry["since_m"] += abs(driven_m)
            for _, perm in entry["perms"]:
                perm.advance(driven_m)

    def limit(self, snapshot, snapshot_key, now_s: float, sensors_last_s: dict, *, pose, curvatures, direction: int,
              check_speed_mps: float, footprint, own_footprint) -> tuple[float, str]:
        cfg = self.config
        ends = (round(curvatures[0] / KAPPA_STEP), round(curvatures[-1] / KAPPA_STEP))  # grid indices (bundle)
        key = (snapshot_key, ends, len(curvatures))
        entry = self._cache.get(direction)
        if entry is None or entry["key"] != key or entry["since_m"] > self.refresh_m:
            t0, c0 = time.perf_counter(), time.thread_time()
            walk = walk_m(cfg, check_speed_mps, self.walk_mps) + max(0.0, self.refresh_m - REFRESH_M)
            length = walk + cfg.stopping.distance_m(check_speed_mps) + cfg.step_m
            perms, grid = [], {}
            # to the bit: a -0.0 is another pose. A truck that stands asks the same arcs of every scan's grid
            asked = (cfg, repr((tuple(pose), direction, walk, length, footprint)))
            if self._prepared.get(direction, (None,))[0] != asked:
                self._prepared[direction] = (asked, {})
            arcs = self._prepared[direction][1]
            for gone in arcs.keys() - set(curvatures):
                del arcs[gone]
            for kappa in curvatures:
                perm = DrivePermission(cfg)
                if kappa not in arcs:
                    arcs[kappa] = (arc_poses(tuple(pose), kappa, direction, length, cfg.step_m)[0], {})
                path, kept = arcs[kappa]
                if not RECORDING:  # two kernels side by side, or a dump, compare the permission with all it holds
                    perm.kept_path, perm.kept_grid = kept, grid
                perm.update(snapshot, path, footprint, own_footprint, current_pose=pose, direction=direction,
                            lookahead_m=walk)
                perm.kept_path = perm.kept_grid = None  # what is asked of it later is asked from where the truck is then
                perms.append((kappa, perm))
            entry = self._cache[direction] = {"key": key, "perms": perms, "since_m": 0.0}
            if len(self._installs) < 256:  # a caller that never takes them (Isaac live) keeps a bounded list
                self._installs.append((direction, len(perms), (time.perf_counter() - t0) * 1e3,
                                       (time.thread_time() - c0) * 1e3))
        best, why = (math.inf, "ok"), None
        perms = entry["perms"]
        for index, (kappa, perm) in enumerate(perms):
            if index in (0, len(perms) - 1):
                kappa_now = curvatures[0] if index == 0 else curvatures[-1]
                result = perm.allowed_speed(now_s, sensors_last_s, current_pose=pose, curvature_inv_m=kappa_now,
                                            direction=direction, footprint=footprint, own_footprint=own_footprint,
                                            speed_cap_mps=check_speed_mps)
                found = ("end", kappa_now, perm)
            elif now_s - perm.path_check.oldest_free_s > cfg.evidence_max_age_s:
                result = (0.0, "evidence_stale")
                found = ("arc", kappa, None)
            else:
                left = perm.path_check.verified_m - perm._driven_since_m
                result = (cfg.stopping.speed_for(left), perm.path_check.blocked or "ok")
                found = ("arc", kappa, perm, left)
            if result[0] < best[0]:
                best, why = result, found
        self.last_block = None if why is None or best[1] in ("ok", "limit") else self._block(
            snapshot, why, best[1], direction=direction, pose=pose, footprint=footprint)
        return best

    def _region_rows(self, snapshot, cells) -> list:
        """The occupied region the blocked ``cells`` belong to (0.5 m, 8-connected: the scene replan's
        blocked_rectangles on the same snapshot) as [x, y, length, width] rows, axis-aligned in the snapshot's frame;
        the rectangles holding a blocked cell first, then at most REGION_RECTS_KEPT. Computed once per snapshot and
        cells, for every direction asked on it -- a held truck asks again every cycle, both ways (Codex PR-4d r1
        P2-7, r2 P2-6)."""
        seeds = tuple(sorted((int(i), int(j)) for i, j in cells))
        key = (id(snapshot), float(getattr(snapshot, "stamp_s", 0.0)))
        if self._region[0] != key:
            self._region = (key, {})
        done = self._region[1].get(seeds)
        if done is not None:
            return done
        res = float(snapshot.resolution_m)
        centres = [(snapshot.origin_x_m + (i + 0.5) * res, snapshot.origin_y_m + (j + 0.5) * res) for i, j in seeds]

        def holds_seed(r) -> bool:
            return any(abs(x - r.x_m) <= r.length_m / 2 and abs(y - r.y_m) <= r.width_m / 2 for x, y in centres)

        rects = sorted(blocked_rectangles(snapshot, seeds), key=lambda r: not holds_seed(r))[:REGION_RECTS_KEPT]
        rows = [[round(r.x_m, 3), round(r.y_m, 3), round(r.length_m, 3), round(r.width_m, 3)] for r in rects]
        if len(self._region[1]) >= 8:  # a handful of arcs a snapshot; never grows without bound
            self._region[1].clear()
        self._region[1][seeds] = rows
        return rows

    def _block(self, snapshot, found, reason: str, *, direction: int, pose, footprint) -> dict:
        """The deciding arc's block record: an end arc by the branch its own answer took (its stop arc or its path),
        an arc between by its advanced path."""
        kind, kappa, perm = found[:3]
        cells, verified, check = (), None, "arc"
        if perm is not None and kind == "end":
            ans = perm.last_answer or {}
            if str(ans.get("branch")) in ("stop_arc", "stop_arc_only", "against_path_arc"):
                check, cells, verified = "stop_arc", ans.get("arc_cells") or (), ans.get("arc_verified_m")
            else:  # the path's distance left, as its limit reads it
                left = None if ans.get("path_verified_m") is None else (
                    float(ans["path_verified_m"]) - float(ans.get("driven_m") or 0.0))
                check, cells, verified = "path", ans.get("path_cells") or (), left
        elif perm is not None:
            cells, verified = perm.path_check.blocked_cells, found[3]
        if reason not in ("occupied", "unknown", "edge"):
            cells = ()  # an answer stopped for another reason (stale evidence, a silent sensor) met no cell
        rec = block_record(snapshot, cells, reason=reason, check=check, verified_m=verified, curvature_inv_m=kappa,
                           direction=direction, pose=pose, footprint=footprint)
        if reason == "occupied" and snapshot is not None and cells:
            # the region round the blocked cells, in the snapshot's frame (the pose's own): the autonomous survey's
            # explorer plans its next decision round it (PR-4d)
            rec["region_xy_m"] = self._region_rows(snapshot, cells)
        return rec
