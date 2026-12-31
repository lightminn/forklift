"""Rear-axle geometric tracking and generic Ackermann conversion.

These calculations are hardware independent. Poses and curvature are synthetic
or adapter-supplied values; this module provides no obstacle or contact sensing.
"""

from dataclasses import dataclass, field
from math import atan, atan2, cos, hypot, isfinite, pi, sin, sqrt, tan
from typing import Literal

import numpy as np
from numpy.typing import ArrayLike

from forklift_core._validation import _finite_scalar


# The leg end the 1.5 x remaining creep cannot finish (docs/plans/2026-10-22-leg-end-missed-stop.md). That cap only
# approaches zero, and every receiver of a stop outside tolerance (the stall replan, the docking stop, the cusp stall,
# observe's loose arrival) waits for the remaining length to reach zero; odometry noise or an overshoot used to get it
# there. In the last LEG_END_SLACK_M of a leg whose end a straight run crosses beyond the tolerance (plus a margin),
# or whose pose has fallen more than LEG_END_BEHIND_M behind the progress on the last segment, with the heading within
# about 45 degrees of the end's, the speed cap is at least LEG_END_MIN_SPEED_MPS (within the cruise and path caps and
# the speed that brakes in LEG_END_BEHIND_M). Provisional values: 10 mm/s is above the 0.05 rad/s (6 mm/s) under
# which the engine's reported wheel rates were wrong; the real truck's deadband is not measured.
LEG_END_SLACK_M = 0.004
LEG_END_MIN_SPEED_MPS = 0.010
LEG_END_ACROSS_MARGIN_M = 0.0005
LEG_END_BEHIND_M = 0.001
LEG_END_ALIGNED_COS = 0.7
# The leg end filter (docs/plans/2026-10-24-goal-creep-stall.md G1): leg_end_out_of_reach() allows the curvature cap
# to bend the run back over the travel left -- the pose's distance to the end normal, the overshoot allowance and a
# braking margin -- and asks a margin above the tolerance on top. A filter for the core's own observation, not a proof.
OUT_OF_REACH_BRAKE_M = 1e-4
OUT_OF_REACH_MARGIN_M = 1e-5


def _positive(name: str, value: float) -> None:
    if _finite_scalar(value, name) <= 0:
        raise ValueError(f"{name} must be finite and positive")


def _angle(value: float) -> float:
    return atan2(sin(value), cos(value))


@dataclass(frozen=True)
class TrackerConfig:
    """Geometric tracking limits in SI units; defaults are synthetic tuning."""

    cruise_speed_mps: float = 0.18
    max_curvature_inv_m: float = 0.50
    max_acceleration_mps2: float = 0.30
    lookahead_m: float = 0.35
    position_tolerance_m: float = 0.035
    yaw_tolerance_rad: float = 0.07
    stop_speed_mps: float = 0.015
    max_cross_track_error_m: float = 0.65
    # Tolerances at intermediate gear-change cusps. None applies the goal
    # tolerances there too. A cusp is not a goal: the next leg starts from the
    # measured pose, while a car-like vehicle stopped just off the cusp cannot
    # close a sideways offset and would otherwise wait at zero speed forever.
    cusp_position_tolerance_m: float | None = None
    cusp_yaw_tolerance_rad: float | None = None
    # How close to a cusp, along the path, braking and the cusp's heading
    # check begin. None begins them as soon as the cusp position tolerance is
    # entered. A wide cusp tolerance then also cuts steering short: entering a
    # 30 mm window yawed and judging there failed loaded transports at
    # 54-57 mrad against 50 (G5 1011/1019, 2026-10-02). A narrower window keeps
    # steering to it; the cusp's acceptance tolerances are unchanged.
    cusp_brake_window_m: float | None = None
    # How far past an endpoint, along the direction of travel, a stop still
    # counts as arrived. The sideways and heading limits stay as they are.
    # Braking lag carries a truck a few millimetres beyond the goal; with no
    # allowance it neither arrives nor backs up. None keeps the round tolerance.
    overshoot_tolerance_m: float | None = None
    # Optional speed caps along the path; None leaves speed to cruise and
    # braking alone. The lateral limit caps speed at sqrt(a / |curvature|) and
    # brakes ahead of a curve at max_acceleration_mps2, so a fast cruise does
    # not carry into a turn the steering cannot follow.
    max_lateral_acceleration_mps2: float | None = None
    max_reverse_speed_mps: float | None = None
    # A cusp reached inside its window whose heading misses cusp_yaw_tolerance_rad but stays within
    # this holds (zero command, ``cusp_pending``) instead of failing, for the caller to judge the
    # next leg from the stopped pose and release_cusp() or fail_pending() (EPAL 6 fork spacing plan,
    # fix A). None fails at once as before. Rollouts ignore it (rollout.py).
    cusp_heading_pending_rad: float | None = None
    # How far before an endpoint, along the path, a leg is taken as driven (docs/plans/2026-12-29-leg-ends.md): the
    # truck's wheels hardly turn under the creep of the last centimetres. Only within the end's own limit across it
    # and a quarter of that of heading (else it drives on to where they are judged), and at most a quarter of the leg, so a short move
    # still moves. ``short_final``: at the path's last end too, not at its gear changes alone. None: the windows above.
    # Left out of a boundary record while off, so the records from before replay (as PlanResult.exit_prefix is).
    short_end_m: float | None = field(default=None, metadata={"record_omit_default": True})
    short_final: bool = field(default=False, metadata={"record_omit_default": True})
    # The least speed a gear change is come to at (docs/plans/2026-12-31-cusp-ends.md): the truck's wheels stand under
    # 4.5 cm/s, and 1.5 times what is left is under that in the last centimetres. Its braking begins as far before the gear
    # change as it takes from there. Never at the path's last end. None: slower and slower to every end, as before.
    cusp_end_mps: float | None = field(default=None, metadata={"record_omit_default": True})

    def __post_init__(self) -> None:
        for name in self.__dataclass_fields__:
            value = getattr(self, name)
            optional = (
                "cusp_",
                "overshoot_",
                "max_lateral_",
                "max_reverse_",
                "short_",
            )
            if name == "short_final":
                continue
            if name.startswith(optional) and value is None:
                continue
            _positive(name, value)
        if self.yaw_tolerance_rad >= pi:
            raise ValueError("yaw_tolerance_rad must be less than pi")


@dataclass(frozen=True)
class TrackingCommand:
    """One calculation result, without a transport timestamp or clock domain.

    ``segment_index`` is the departure sample of the current path segment.
    ``progress_m`` never decreases. Errors refer to the current gear-leg endpoint.
    A failed result requires the caller to stop/replan; it is never arrival.
    """

    speed_mps: float
    curvature_inv_m: float
    status: Literal["tracking", "braking", "arrived", "failed"]
    progress_m: float
    segment_index: int
    position_error_m: float
    yaw_error_rad: float
    # Why a failed result failed: "cross_track" (off the path) or
    # "endpoint_heading" (at a leg end out of heading tolerance); None otherwise.
    # The latter at a gear cusp leaves the vehicle on the path, stopping, so a
    # caller may stop and replan from there instead of aborting.
    failure: Literal["cross_track", "endpoint_heading"] | None = None
    # Whether the leg being driven ends at a gear cusp rather than the goal.
    at_cusp: bool = False
    # Whether this pose is beyond max_cross_track_error_m right now. failure
    # keeps the first cause; this says whether the vehicle has since left the path.
    off_path: bool = False
    # Holding at a cusp whose heading miss is within cusp_heading_pending_rad: status "braking",
    # speed 0, until the caller releases the cusp or fails the hold.
    cusp_pending: bool = False


class RearAxlePathTracker:
    """Track ordered rear-axle poses while stopping at every gear cusp.

    ``poses`` is finite float-like (N, 3), x/y metres and body yaw radians in
    one fixed frame, N >= 2. ``directions`` and ``curvatures_inv_m`` have shape
    (N,). Entry i describes the segment arriving at sample i; entry 0 repeats
    entry 1. Direction is +1/-1 and curvature is yaw change per signed distance.
    Adjacent samples must have different positions. Inputs are copied.

    The caller supplies measured signed rear-axle speed on every update. The
    return value is a numerical setpoint, so an adapter must attach its own
    timestamp, clock domain and watchdog before using it as a device command.
    """

    def __init__(
        self,
        poses: ArrayLike,
        directions: ArrayLike,
        curvatures_inv_m: ArrayLike,
        config: TrackerConfig | None = None,
    ) -> None:
        config = TrackerConfig() if config is None else config
        self.config = config
        self._poses = np.array(poses, dtype=float, copy=True)
        self._directions = np.array(directions, dtype=float, copy=True)
        self._curvatures = np.array(curvatures_inv_m, dtype=float, copy=True)
        if (
            self._poses.ndim != 2
            or self._poses.shape[1:] != (3,)
            or len(self._poses) < 2
        ):
            raise ValueError("poses must have shape (N, 3), N >= 2")
        size = len(self._poses)
        if self._directions.shape != (size,) or self._curvatures.shape != (size,):
            raise ValueError("directions and curvatures must have shape (N,)")
        if not all(
            np.isfinite(a).all()
            for a in (self._poses, self._directions, self._curvatures)
        ):
            raise ValueError("path values must be finite")
        if not np.isin(self._directions, [-1, 1]).all():
            raise ValueError("directions must be +1 or -1")
        if (
            self._directions[0] != self._directions[1]
            or self._curvatures[0] != self._curvatures[1]
        ):
            raise ValueError("sample 0 must repeat sample 1 segment metadata")
        if np.max(np.abs(self._curvatures)) > config.max_curvature_inv_m + 1e-9:
            raise ValueError("path curvature exceeds tracker curvature limit")
        self._vectors = np.diff(self._poses[:, :2], axis=0)
        self._lengths = np.linalg.norm(self._vectors, axis=1)
        if np.any(self._lengths <= 1e-9):
            raise ValueError("adjacent path positions must differ")
        self._distance = np.r_[0.0, np.cumsum(self._lengths)]
        self._speed_cap = self._speed_profile()
        self._leg_ends = (
            np.flatnonzero(self._directions[1:-1] != self._directions[2:]) + 1
        ).tolist() + [size - 1]
        self._leg = 0
        self._segment = 0
        self._progress = 0.0
        self._ahead: tuple | None = None  # ``leg_ahead``'s last answer, with the leg and the progress it is of
        self._failed = False
        self._failure = None
        self._arrived = False
        self._command_speed: float | None = None
        # A cusp held for the caller's judgement (cusp_heading_pending_rad): latched until
        # release_cusp() or fail_pending(), whatever the pose does meanwhile.
        self._pending = False
        # Every leg switch with the pose and errors of the update that led to it (fork spacing plan,
        # V5 cusp arrivals): the caller stamps and keeps them; control does not read them.
        self.leg_switches: list[dict] = []
        self._last_eval = None
        self._braking_against_motion = False
        # Diagnostic (docs/plans/2026-11-03-near-end-stand-c2-injection.md 1.2): a rigid offset of the input pose about
        # the final goal, None when off (every earlier run); its clear and any arrival under it, for the caller.
        self._input_offset = None
        self.input_offset_events: list[dict] = []
        # The path length at its head driven without looking past its end (docs/plans/2026-12-27-too-close-start.md): the
        # lookahead goes on along the start heading there, so the wheels do not turn before it. 0: as ever.
        self.straight_first_m = 0.0

    def set_input_offset(self, dx_left_m: float, dpsi_rad: float, clear_within_m: float) -> None:
        """Diagnostic (docs/plans/2026-11-03-near-end-stand-c2-injection.md 1.2): from the next update() on, follow the
        path as if it were moved rigidly about its final goal -- dx_left_m to the goal heading's left and turned by
        dpsi_rad -- by reading each input pose through the inverse move. The path arrays are not changed (every other
        reader sees the original path). Cleared inside update(), before that update runs, when its projection would
        leave clear_within_m or less to the goal, so no end judgement is made under it."""
        for name, value in (("dx_left_m", dx_left_m), ("dpsi_rad", dpsi_rad), ("clear_within_m", clear_within_m)):
            _finite_scalar(value, name)
        goal = self._poses[-1]
        self._input_offset = (float(goal[0]), float(goal[1]), float(goal[2]), float(dx_left_m), float(dpsi_rad),
                              float(clear_within_m))

    def input_offset_active(self) -> bool:
        """Whether set_input_offset() still applies."""
        return self._input_offset is not None

    def _offset_input(self, pose: np.ndarray) -> np.ndarray:
        """The input pose read through the inverse of the rigid move about the goal."""
        gx, gy, gyaw, dx, dpsi, _ = self._input_offset
        x = pose[0] + dx * sin(gyaw) - gx
        y = pose[1] - dx * cos(gyaw) - gy
        c, s = cos(dpsi), sin(dpsi)
        return np.array([gx + c * x + s * y, gy - s * x + c * y, _angle(float(pose[2] - dpsi))])

    def _project(self, pose: np.ndarray, signed_speed_mps: float, dt_s: float) -> tuple[int, float, float]:
        """The segment, the fraction along it and the advance limit update() projects pose onto (no state changed)."""
        endpoint = self._leg_ends[self._leg]
        # Only walk adjacent segments; repeated spatial locations cannot select
        # a later leg. Bound projection advance to a local motion-sized window.
        advance_limit = (
            self._progress + abs(signed_speed_mps) * dt_s + self.config.lookahead_m / 2
        )
        i = self._segment
        while True:
            fraction = float(
                np.dot(pose[:2] - self._poses[i, :2], self._vectors[i])
                / self._lengths[i] ** 2
            )
            if (
                fraction < 1
                or i + 1 >= endpoint
                or self._distance[i + 1] > advance_limit
            ):
                break
            i += 1
        return i, fraction, advance_limit

    def _speed_profile(self) -> np.ndarray:
        """Largest speed on the segment arriving at each sample, braked ahead."""
        cfg = self.config
        cap = np.full(len(self._poses), cfg.cruise_speed_mps)
        if cfg.max_reverse_speed_mps is not None:
            cap[self._directions < 0] = np.minimum(
                cap[self._directions < 0], cfg.max_reverse_speed_mps
            )
        if cfg.max_lateral_acceleration_mps2 is not None:
            curved = np.abs(self._curvatures) > 1e-9
            cap[curved] = np.minimum(
                cap[curved],
                np.sqrt(
                    cfg.max_lateral_acceleration_mps2 / np.abs(self._curvatures[curved])
                ),
            )
        # Reach each segment's cap by braking over the segments before it.
        for i in range(len(cap) - 2, -1, -1):
            cap[i] = min(
                cap[i],
                sqrt(
                    cap[i + 1] ** 2 + 2 * cfg.max_acceleration_mps2 * self._lengths[i]
                ),
            )
        return cap

    def nominal_duration_s(self) -> float:
        """Path time at each segment's speed cap, ignoring acceleration.

        Without speed caps this is length / cruise speed; a timeout scaled from
        it then allows for the slow curves the caps impose.
        """
        return float(np.sum(self._lengths / self._speed_cap[1:]))

    def remaining_to_goal_m(self) -> float:
        """Path length still to drive to the final pose, from current progress."""
        return max(0.0, float(self._distance[-1] - self._progress))

    def here_to_goal_m(self) -> float | None:
        """Path length from the last update's pose to the final pose: it grows again when the truck goes back or a
        correction is withdrawn, where ``remaining_to_goal_m`` keeps the nearest there was (None before an update)."""
        if self._last_eval is None:
            return None
        pose = np.asarray(self._last_eval[0], dtype=float)
        i, fraction, _ = self._project(pose, 0.0, 0.0)
        start = 0 if self._leg == 0 else self._leg_ends[self._leg - 1]
        while fraction < 0.0 and i > start:  # gone back past the segment's start: the ones before it, on a curve too
            i -= 1
            fraction = float(np.dot(pose[:2] - self._poses[i, :2], self._vectors[i]) / self._lengths[i] ** 2)
        return float(self._distance[-1] - self._distance[i] - min(fraction, 1.0) * self._lengths[i])

    def progress_m(self) -> float:
        """Path length driven so far (the tracker's progress along its path)."""
        return float(self._progress)

    def leading_reverse_straight_m(self) -> float:
        """Length of the reverse straight the path starts with: samples reversing at zero curvature, the start heading
        kept (0 when it starts otherwise) -- the transport exit prefix's shape (pallet_mission.ExitPrefix)."""
        reverse = (self._directions[1:] < 0) & (self._curvatures[1:] == 0.0) & (
            np.abs(np.arctan2(np.sin(self._poses[1:, 2] - self._poses[0, 2]), np.cos(self._poses[1:, 2] - self._poses[0, 2])))
            < 1e-9)
        broken = np.flatnonzero(~reverse)
        last = len(reverse) if not broken.size else int(broken[0])
        return float(self._distance[last]) if last > 0 else 0.0

    # Cusp position stall (docs/plans/2026-10-04-lidar-obstacle-map.md, "cusp 위치 정체 복구
    # 설계 7판"): read-only views of the leg being driven, and a release of its cusp from the
    # measured pose. None of them changes how update() tracks or accepts.
    @property
    def braking_against_motion(self) -> bool:
        """Whether the last update() reported ``braking`` because the measured speed ran against the leg's
        direction (docs/plans/2026-10-22-cusp-latch-braking.md) -- not an endpoint, arrival or held-cusp brake.
        A view only: it is not part of the result, whose fields the records and replays compare."""
        return self._braking_against_motion

    @property
    def leg_index(self) -> int:
        """The leg being driven (0 first; it advances at each accepted cusp)."""
        return self._leg

    @property
    def leg_start_index(self) -> int:
        """The path sample the current leg starts at (the start, or the cusp before it)."""
        return int(self._leg_ends[self._leg - 1]) if self._leg else 0

    @property
    def leg_end_index(self) -> int:
        """The path sample the current leg ends at (a cusp, or the goal)."""
        return int(self._leg_ends[self._leg])

    def leg_end_out_of_reach(self) -> bool:
        """The leg end filter (docs/plans/2026-10-24-goal-creep-stall.md G1), from the last update()'s pose and
        progress: a final goal not yet reached, 0 < remaining <= LEG_END_SLACK_M, the floor off, and the end -- on
        the present heading -- across the tolerance by more than the curvature cap bends back over the travel left
        (the pose's distance to the end normal, the overshoot allowance, OUT_OF_REACH_BRAKE_M), plus
        OUT_OF_REACH_MARGIN_M. A filter for the core's observation of a truck that does not move, not a proof that
        it cannot arrive."""
        endpoint = int(self._leg_ends[self._leg])
        if (self._last_eval is None or endpoint != len(self._poses) - 1
                or self._pending or self._failed or self._arrived):
            return False
        remaining = max(0.0, float(self._distance[endpoint] - self._progress))
        if not 0.0 < remaining <= LEG_END_SLACK_M:
            return False
        cfg = self.config
        pose, goal = np.asarray(self._last_eval[0], dtype=float), self._poses[endpoint]
        if self._leg_end_floor(pose, goal, endpoint, remaining, cfg.position_tolerance_m) != 0.0:
            return False
        _, to_normal, across_end, _ = self._leg_end_geometry(pose, goal, endpoint, remaining)
        travel = to_normal + (cfg.overshoot_tolerance_m or 0.0) + OUT_OF_REACH_BRAKE_M
        bent = cfg.max_curvature_inv_m * travel**2 / 2
        return across_end - bent - OUT_OF_REACH_MARGIN_M > cfg.position_tolerance_m

    def leg_end_in_band(self) -> bool:
        """The goal creep band (docs/plans/2026-11-17-goal-band-and-cusp-retry.md A): the leg end filter's own
        preconditions (a final goal not yet reached, 0 < remaining <= LEG_END_SLACK_M, the floor off) and the end -- on
        the present heading -- across the position tolerance at all. It holds wherever ``leg_end_out_of_reach`` does
        and also in the filter's bend allowance band, which the filter leaves to a curvature that may still bend the
        truck back in (#567: 8.10 mm across, along 0)."""
        endpoint = int(self._leg_ends[self._leg])
        if (self._last_eval is None or endpoint != len(self._poses) - 1
                or self._pending or self._failed or self._arrived):
            return False
        remaining = max(0.0, float(self._distance[endpoint] - self._progress))
        if not 0.0 < remaining <= LEG_END_SLACK_M:
            return False
        cfg = self.config
        pose, goal = np.asarray(self._last_eval[0], dtype=float), self._poses[endpoint]
        if self._leg_end_floor(pose, goal, endpoint, remaining, cfg.position_tolerance_m) != 0.0:
            return False
        _, _, across_end, _ = self._leg_end_geometry(pose, goal, endpoint, remaining)
        return across_end > cfg.position_tolerance_m

    def distance_to_end_normal_m(self) -> float:
        """How far the last update()'s pose stands short of the current leg end's normal (0 at or past it)."""
        if self._last_eval is None:
            return 0.0
        endpoint = int(self._leg_ends[self._leg])
        pose, goal = np.asarray(self._last_eval[0], dtype=float), self._poses[endpoint]
        heading = np.array([cos(goal[2]), sin(goal[2])])
        return max(0.0, -float(self._directions[endpoint]) * float(np.dot(pose[:2] - goal[:2], heading)))

    def leg_remaining_m(self) -> float:
        """Path length still to drive to the end of the current leg, from current progress."""
        return max(0.0, float(self._distance[self._leg_ends[self._leg]] - self._progress))

    def leg_end_window_m(self) -> float:
        """The brake window update() applies at the current leg's end."""
        cfg = self.config
        if self._leg_ends[self._leg] == len(self._poses) - 1:
            return max(cfg.position_tolerance_m, self._short_end_m())
        tolerance = cfg.position_tolerance_m if cfg.cusp_position_tolerance_m is None else cfg.cusp_position_tolerance_m
        if cfg.cusp_brake_window_m is None:
            return tolerance
        return max(min(cfg.cusp_brake_window_m, tolerance), self._short_end_m())

    CUSP_END_LATE_S = 0.1  # from a speed asked for to the wheels' (the truck's steps, 2026-12-23)
    _cut: tuple | None = None  # (leg, window): the braking for a gear change come to at ``cusp_end_mps`` has begun

    def _cusp_cut_m(self, endpoint: int) -> float:
        """How far before the current gear change the braking from the speed asked for begins; kept once it has. 0: not one
        come to at ``cusp_end_mps``."""
        cfg = self.config
        if cfg.cusp_end_mps is None or endpoint == len(self._poses) - 1:
            return 0.0
        if self._cut is not None and self._cut[0] == self._leg:
            return self._cut[1]
        v = min(abs(self._command_speed or 0.0), cfg.cusp_end_mps)
        return v * self.CUSP_END_LATE_S + v * v / (2 * cfg.max_acceleration_mps2)

    # of the end's heading limit: what a curved leg leaves out is turned neither there nor on the way back, and over turns
    # on the spot (six legs of 8 cm) it added up to a refused end; of the truck's 90 leg ends on 2026-12-28 14 were over it
    SHORT_END_YAW = 0.25

    def _short_end_m(self) -> float:
        """``short_end_m`` at the current leg's end: at most a quarter of the leg, 0 where it does not count."""
        cfg, end = self.config, self._leg_ends[self._leg]
        if cfg.short_end_m is None or (end == len(self._poses) - 1 and not cfg.short_final):
            return 0.0
        begin = 0 if self._leg == 0 else self._leg_ends[self._leg - 1]
        return min(cfg.short_end_m, 0.25 * float(self._distance[end] - self._distance[begin]))

    def release_cusp(self, stopped: bool, within_m: float | None = None) -> bool:
        """Start the next leg from the measured pose at a cusp the tracker would not accept.

        Only when the current leg ends at a cusp, its remaining length is within the leg end's
        brake window, the tracker has neither failed nor arrived, and ``stopped`` (the caller's
        stop decision with a zero command applied). The leg switch is update()'s own; the
        requested-speed slew restarts from zero. ``within_m``: the caller's own bound on the remaining
        length in place of the window (a real truck standing just before it). Returns whether it released.
        """
        if (
            not stopped
            or self._failed
            or self._arrived
            or self._leg_ends[self._leg] == len(self._poses) - 1
            or self.leg_remaining_m() > (self.leg_end_window_m() if within_m is None else within_m)
        ):
            return False
        self._advance_leg("release")
        self._command_speed = 0.0
        return True

    def fail_pending(self) -> None:
        """Latch the endpoint_heading failure of a cusp held for judgement (cusp_pending): the
        caller judged it not releasable (EPAL 6 fork spacing plan, fix A)."""
        if not self._failed:
            self._failure = "endpoint_heading"
        self._failed = True
        self._pending = False

    def skip_legs(self, count: int) -> None:
        """Start ``count`` legs later, as if their cusps had been accepted (for dry runs)."""
        for _ in range(int(count)):
            if self._leg_ends[self._leg] == len(self._poses) - 1:
                raise ValueError("no further leg to start")
            self._advance_leg("skip")
        self._command_speed = 0.0

    def _advance_leg(self, via: str = "arrival") -> None:
        """The one leg switch: the next leg, from the end of this one."""
        self._pending = False
        endpoint = self._leg_ends[self._leg]
        pose, position_error, yaw_error = self._last_eval or (None, None, None)
        self.leg_switches.append({
            "via": via, "leg": self._leg, "endpoint_index": int(endpoint),
            "endpoint_pose": [float(v) for v in self._poses[endpoint]],
            "pose": pose, "position_error_m": position_error, "yaw_error_rad": yaw_error,
        })
        self._leg += 1
        self._segment = endpoint
        self._progress = float(self._distance[endpoint])

    def restart_speed_slew(self, speed_mps: float = 0.0) -> None:
        """Restart the requested-speed slew from ``speed_mps``.

        For a stop imposed outside the tracker (plan D8b calibration dwells): the
        slew kept its own command meanwhile, so without this the first command
        after the stop would jump back to it instead of accelerating.
        """
        if not np.isfinite(speed_mps):
            raise ValueError("speed_mps must be finite")
        self._command_speed = float(speed_mps)

    def path_arrays(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Copies of the path this tracker follows (poses, directions, curvatures).

        The tracker copied them when it was built; a runner that replaces a path
        records these to show which path was actually followed (plan D8 S4b).
        """
        return self._poses.copy(), self._directions.copy(), self._curvatures.copy()

    def leg_ahead(self) -> tuple[np.ndarray, int]:
        """Rear-axle poses from the current progress to the end of the current
        leg (the next cusp or the goal), and that leg's direction (+1 / -1).

        For the obstacle layer's drive permission (priority-5 plan D4): a cusp
        is a stop, so the look-ahead ends there.
        """
        at = (self._leg, self._progress)
        if self._ahead is not None and self._ahead[0] == at:  # asked several times a control cycle
            return self._ahead[1].copy(), self._ahead[2]
        end = self._leg_ends[self._leg]
        k = int(np.clip(np.searchsorted(self._distance, self._progress, side="right") - 1, 0, end - 1))
        along = float(np.clip((self._progress - self._distance[k]) / self._lengths[k], 0.0, 1.0))
        start = self._poses[k] + along * (self._poses[k + 1] - self._poses[k])
        start[2] = self._poses[k, 2] + along * float(
            np.arctan2(np.sin(self._poses[k + 1, 2] - self._poses[k, 2]), np.cos(self._poses[k + 1, 2] - self._poses[k, 2]))
        )
        poses = np.vstack((start, self._poses[k + 1 : end + 1]))
        self._ahead = (at, poses, int(self._directions[min(k + 1, end)]))
        return poses.copy(), self._ahead[2]

    def _overshoot_accepted(
        self, pose: np.ndarray, goal: np.ndarray, endpoint: int, tolerance: float
    ) -> bool:
        limit = self.config.overshoot_tolerance_m
        if limit is None:
            return False
        along, across = self._off_end(pose, goal, endpoint)
        return across <= tolerance and 0.0 <= along <= limit

    def _off_end(self, pose: np.ndarray, goal: np.ndarray, endpoint: int) -> tuple[float, float]:
        """How far the pose is past the end along the way driven (negative before it), and beside it."""
        offset = pose[:2] - goal[:2]
        heading = np.array([cos(goal[2]), sin(goal[2])])
        return (float(self._directions[endpoint] * np.dot(offset, heading)),
                abs(float(np.dot(offset, [-heading[1], heading[0]]))))

    def _leg_end_geometry(self, pose: np.ndarray, goal: np.ndarray, endpoint: int, remaining: float):
        """The leg end as the floor reads it: (turn, distance to the end normal, the end's offset across it on the
        present heading, how far the pose stands behind the progress on the last segment)."""
        heading = np.array([cos(goal[2]), sin(goal[2])])
        offset = pose[:2] - goal[:2]
        turn = _angle(float(pose[2] - goal[2]))
        direction = float(self._directions[endpoint])
        to_normal = max(0.0, -direction * float(np.dot(offset, heading)))
        across_end = abs(float(np.dot(offset, [-heading[1], heading[0]])) + direction * to_normal * tan(turn))
        behind = 0.0
        if self._segment == endpoint - 1:
            axis = self._vectors[endpoint - 1] / self._lengths[endpoint - 1]
            behind = float(np.dot(-offset, axis)) - remaining
        return turn, to_normal, across_end, behind

    def _leg_end_floor(
        self, pose: np.ndarray, goal: np.ndarray, endpoint: int, remaining: float, position_tolerance: float
    ) -> float:
        """The speed floor for a leg end the 1.5 x remaining creep cannot finish (LEG_END_SLACK_M above), or 0.

        (a) A straight run on the present heading crosses the end's normal more than the tolerance plus
        LEG_END_ACROSS_MARGIN_M across it: an end a straight run brings inside keeps the old creep, so a floor that
        switched off near the circle cannot carry an arrival past it. (b) The pose more than LEG_END_BEHIND_M behind
        the progress, measured on the progress's own axis -- the leg's last segment, and only while the progress is
        on it."""
        turn, _, across_end, behind = self._leg_end_geometry(pose, goal, endpoint, remaining)
        if cos(turn) < LEG_END_ALIGNED_COS:
            return 0.0  # a floor would only move the truck, not the progress
        if across_end <= position_tolerance + LEG_END_ACROSS_MARGIN_M and behind <= LEG_END_BEHIND_M:
            return 0.0
        cfg = self.config
        return min(LEG_END_MIN_SPEED_MPS, cfg.cruise_speed_mps, float(self._speed_cap[self._segment + 1]),
                   sqrt(2 * cfg.max_acceleration_mps2 * LEG_END_BEHIND_M))

    # (dx, dy, dyaw) added to the next update's pose where the curvature is made, and nowhere else (the mission core's
    # ``steady_aim``): how far along, off the path, at an end and how fast stay the pose's
    aim_offset = None

    def update(
        self, pose_rear_axle: ArrayLike, signed_speed_mps: float, dt_s: float
    ) -> TrackingCommand:
        """Compute a bounded setpoint from finite (3,) x/y/yaw and measured speed.

        Local segment projection is ordered, never a global nearest-point search.
        A cusp is released only after a zero command and measured stopping speed.
        Failure latches on excessive deviation or endpoint heading mismatch; no
        elapsed-time heuristic converts stalled motion to success or failure.
        A leg end the 1.5 x remaining creep cannot finish gets a speed floor in its
        last LEG_END_SLACK_M (``_leg_end_floor``), so the remaining length reaches zero
        and the caller's stop-outside-tolerance rules take it.
        """
        pose = np.asarray(pose_rear_axle, dtype=float)
        if pose.shape != (3,) or not np.isfinite(pose).all():
            raise ValueError("pose_rear_axle must be a finite (3,) array")
        if not isfinite(signed_speed_mps):
            raise ValueError("signed_speed_mps must be finite")
        _positive("dt_s", dt_s)
        cfg = self.config
        if self._input_offset is not None:
            moved = self._offset_input(pose)
            i, fraction, advance_limit = self._project(moved, signed_speed_mps, dt_s)
            projected = self._distance[i] + float(np.clip(fraction, 0, 1)) * self._lengths[i]
            remaining = float(self._distance[-1] - max(self._progress, min(projected, advance_limit)))
            if remaining <= self._input_offset[5]:
                # cleared before this update runs: its projection, end judgement and _last_eval use the pose as given
                self._input_offset = None
                self.input_offset_events.append({"event": "cleared", "progress_m": float(self._progress),
                                                 "segment": int(self._segment),
                                                 "remaining_m": float(self._distance[-1] - self._progress),
                                                 "projected_remaining_m": remaining})
            else:
                pose = moved
        aim_offset, self.aim_offset = self.aim_offset, None
        self._braking_against_motion = False
        endpoint = self._leg_ends[self._leg]
        goal = self._poses[endpoint]
        position_error = float(np.linalg.norm(goal[:2] - pose[:2]))
        yaw_error = _angle(float(goal[2] - pose[2]))
        self._last_eval = ([float(v) for v in pose], position_error, float(yaw_error))

        i, fraction, advance_limit = self._project(pose, signed_speed_mps, dt_s)
        self._segment = i
        projected = (
            self._distance[i] + float(np.clip(fraction, 0, 1)) * self._lengths[i]
        )
        self._progress = max(self._progress, min(projected, advance_limit))
        nearest = self._poses[i, :2] + np.clip(fraction, 0, 1) * self._vectors[i]
        off_path = bool(
            np.linalg.norm(pose[:2] - nearest) > cfg.max_cross_track_error_m
        )
        if off_path:
            if not self._failed:
                self._failure = "cross_track"
            self._failed = True
        remaining = max(0.0, float(self._distance[endpoint] - self._progress))
        position_tolerance, yaw_tolerance = (
            cfg.position_tolerance_m,
            cfg.yaw_tolerance_rad,
        )
        if endpoint != len(self._poses) - 1:
            if cfg.cusp_position_tolerance_m is not None:
                position_tolerance = cfg.cusp_position_tolerance_m
            if cfg.cusp_yaw_tolerance_rad is not None:
                yaw_tolerance = cfg.cusp_yaw_tolerance_rad
        brake_window = position_tolerance
        if endpoint != len(self._poses) - 1 and cfg.cusp_brake_window_m is not None:
            brake_window = min(cfg.cusp_brake_window_m, position_tolerance)
        # the heading is judged where it was: one not there yet has the rest of the leg to turn (Codex q114)
        cut_ = min(self._cusp_cut_m(endpoint), position_tolerance) if abs(yaw_error) <= yaw_tolerance else 0.0
        brake_window = max(brake_window, cut_)
        at_endpoint = remaining <= brake_window and (
            position_error <= position_tolerance
            or self._overshoot_accepted(pose, goal, endpoint, position_tolerance)
        )
        if at_endpoint and cut_ > 0.0 and (self._cut is None or self._cut[0] != self._leg):
            self._cut = (self._leg, float(cut_))  # the braking's own: what the short end takes is judged each time
        come_to = remaining > brake_window  # not beside the end already, where there is no arriving at it
        if not at_endpoint and remaining <= self._short_end_m() and abs(yaw_error) <= self.SHORT_END_YAW * yaw_tolerance:
            along, across = self._off_end(pose, goal, endpoint)
            if -self._short_end_m() - 1e-9 <= along <= 0.0 and across <= position_tolerance:
                at_endpoint, brake_window = True, self._short_end_m()
        if getattr(self, "keep_endpoint", False):
            # 8.1 follow-up 2 (docs/plans/2026-12-08-motion-hold-diagnostics.md D1): this update's own leg-end judgement,
            # for the real core's motion-hold record only (set when the caller asks; nothing reads it otherwise)
            self.last_endpoint = {"leg": int(self._leg), "endpoint": int(endpoint), "remaining_m": float(remaining),
                                  "window_m": float(brake_window), "position_tolerance_m": float(position_tolerance),
                                  "position_error_m": float(position_error), "yaw_error_rad": float(yaw_error),
                                  "at_endpoint": bool(at_endpoint), "pending": bool(self._pending)}
        if self._pending:
            pass  # held: only release_cusp(), fail_pending() or a cross-track failure end it
        elif at_endpoint and abs(yaw_error) > yaw_tolerance:
            if (
                not self._failed
                and endpoint != len(self._poses) - 1
                and cfg.cusp_heading_pending_rad is not None
                and abs(yaw_error) <= cfg.cusp_heading_pending_rad
            ):
                self._pending = True  # held for the caller's judgement, not failed
            else:
                if not self._failed:
                    self._failure = "endpoint_heading"
                self._failed = True
        pending = self._pending and not self._failed
        direction = self._directions[self._segment + 1]
        curvature = 0.0
        status = "tracking"
        if self._failed or self._arrived or at_endpoint or pending:
            target_speed = 0.0
            status = "failed" if self._failed else "braking"
        else:
            target_distance = self._progress + cfg.lookahead_m
            if self._progress < self.straight_first_m < target_distance:
                x, y, yaw = self._poses[0]
                target = np.array([x, y]) + direction * target_distance * np.array([cos(yaw), sin(yaw)])
            elif target_distance >= self._distance[endpoint]:
                extra = target_distance - self._distance[endpoint]
                signed_extra = direction * extra
                endpoint_curvature = self._curvatures[endpoint]
                if abs(endpoint_curvature) < 1e-9:
                    target = goal[:2] + signed_extra * np.array(
                        [cos(goal[2]), sin(goal[2])]
                    )
                else:
                    extended_yaw = goal[2] + endpoint_curvature * signed_extra
                    target = (
                        goal[:2]
                        + np.array(
                            [
                                sin(extended_yaw) - sin(goal[2]),
                                cos(goal[2]) - cos(extended_yaw),
                            ]
                        )
                        / endpoint_curvature
                    )
            else:
                j = min(
                    endpoint - 1,
                    int(
                        np.searchsorted(self._distance, target_distance, side="right")
                        - 1
                    ),
                )
                ratio = (target_distance - self._distance[j]) / self._lengths[j]
                target = self._poses[j, :2] + ratio * self._vectors[j]
            aim = pose if aim_offset is None else pose + np.asarray(aim_offset, dtype=float)
            delta = target - aim[:2]
            lateral = -sin(aim[2]) * delta[0] + cos(aim[2]) * delta[1]
            curvature = float(
                np.clip(
                    2 * lateral / max(float(np.dot(delta, delta)), 1e-9),
                    -cfg.max_curvature_inv_m,
                    cfg.max_curvature_inv_m,
                )
            )
            speed_limit = min(
                cfg.cruise_speed_mps,
                sqrt(2 * cfg.max_acceleration_mps2 * remaining),
                1.5 * remaining,
                float(self._speed_cap[self._segment + 1]),
            )
            if cfg.cusp_end_mps is not None and endpoint != len(self._poses) - 1 and come_to:
                speed_limit = max(speed_limit, min(cfg.cusp_end_mps, cfg.cruise_speed_mps,
                                                   float(self._speed_cap[self._segment + 1])))
            if 0.0 < remaining <= LEG_END_SLACK_M:
                speed_limit = max(speed_limit, self._leg_end_floor(pose, goal, endpoint, remaining, position_tolerance))
            target_speed = float(direction * speed_limit)
            if (
                target_speed * signed_speed_mps < 0
                and abs(signed_speed_mps) > cfg.stop_speed_mps
            ):
                target_speed = 0.0
                status = "braking"
                self._braking_against_motion = True
        delta_speed = cfg.max_acceleration_mps2 * dt_s
        # Slew the requested speed, not the measured actuator response. Rebasing
        # every tick on measured speed weakens braking by dt / actuator_tau.
        if self._command_speed is None:
            self._command_speed = signed_speed_mps
        speed = float(
            np.clip(
                target_speed,
                self._command_speed - delta_speed,
                self._command_speed + delta_speed,
            )
        )
        if pending:
            # A zero command at once, as the caller's stop for a failed observe leg is
            # (Codex fix A implementation review 1 P2); release_cusp() restarts the slew from 0.
            speed = 0.0
        self._command_speed = speed
        if (
            at_endpoint
            and not self._failed
            and not pending
            and abs(signed_speed_mps) <= cfg.stop_speed_mps
            and abs(speed) < 1e-12
        ):
            if endpoint == len(self._poses) - 1:
                self._arrived = True
                status = "arrived"
                if self._input_offset is not None:  # never expected: the clear above runs first (plan 1.2)
                    self.input_offset_events.append({"event": "arrived_under_offset",
                                                     "progress_m": float(self._progress)})
            else:
                self._advance_leg()
        if self._arrived:
            status = "arrived"
        return TrackingCommand(
            speed,
            curvature,
            status,
            self._progress,
            self._segment,
            position_error,
            yaw_error,
            self._failure if self._failed else None,
            endpoint != len(self._poses) - 1,
            off_path,
            pending,
        )


@dataclass(frozen=True)
class AckermannGeometry:
    """Explicit generic geometry and actuator limits; no hardware defaults."""

    wheelbase_m: float
    track_m: float
    wheel_radius_m: float
    max_steering_rad: float
    max_wheel_rate_rad_s: float

    def __post_init__(self) -> None:
        for name in self.__dataclass_fields__:
            _positive(name, getattr(self, name))
        if self.max_steering_rad >= pi / 2:
            raise ValueError("max_steering_rad must be below pi/2")


@dataclass(frozen=True)
class AckermannCommand:
    """Rear-axle speed/curvature, steer (FL, FR), wheel rates (FL, FR, RL, RR).

    Wheel rates are radians/s, positive for vehicle-forward rolling. Adapters
    must account for their wheel joint axes and attach command timing metadata.
    """

    speed_mps: float
    curvature_inv_m: float
    steering_rad: tuple[float, float]
    wheel_rates_rad_s: tuple[float, float, float, float]


def ackermann_command(
    speed_mps: float, curvature_inv_m: float, geometry: AckermannGeometry
) -> AckermannCommand:
    """Clamp curvature to both steering limits, then scale speed for wheel limits.

    Scaling all wheel rates together preserves the achievable curvature. Positive
    curvature turns the vehicle left when moving forward; steering does not flip
    on reversing, while each wheel rate does.
    """
    if not isfinite(speed_mps) or not isfinite(curvature_inv_m):
        raise ValueError("speed and curvature must be finite")
    half_track = geometry.track_m / 2
    tangent = tan(geometry.max_steering_rad)
    limit = tangent / (geometry.wheelbase_m + tangent * half_track)
    curvature = float(np.clip(curvature_inv_m, -limit, limit))
    left = 1 - curvature * half_track
    right = 1 + curvature * half_track
    yaw_factor = geometry.wheelbase_m * curvature
    steering = (atan(yaw_factor / left), atan(yaw_factor / right))
    factors = (hypot(left, yaw_factor), hypot(right, yaw_factor), left, right)
    allowed_speed = (
        geometry.max_wheel_rate_rad_s * geometry.wheel_radius_m / max(factors)
    )
    speed = float(np.clip(speed_mps, -allowed_speed, allowed_speed))
    wheels = tuple(speed * factor / geometry.wheel_radius_m for factor in factors)
    return AckermannCommand(speed, curvature, steering, wheels)
