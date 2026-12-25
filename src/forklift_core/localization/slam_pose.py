"""Online pose estimate from wheel odometry and a SLAM map<-odom correction.

Plan: docs/plans/2026-10-04-online-slam-closed-loop.md. The estimate is
map<-base(t) = map<-odom(last SLAM reply) * odom<-base(t, odometry): odometry
carries the pose between scans, SLAM corrects its drift. A correction older
than ``max_age_s`` stops the estimate (``LocalizationStale``) instead of letting
the robot drive on dead reckoning (roadmap: never drive on stale information).
Poses are planar (x, y metres, yaw radians).
"""

from __future__ import annotations

from math import atan2, cos, sin

import math

import numpy as np

from forklift_core._validation import _finite_scalar
from forklift_core.localization.wheel_odometry import (
    AckermannOdometryGeometry,
    _curvature_inv_m,
    advance_arc,
)


class LocalizationStale(RuntimeError):
    """No SLAM correction recent enough to drive on."""


def compose(a, b) -> tuple[float, float, float]:
    """a * b for planar poses (b expressed in a's frame)."""
    ax, ay, ayaw = (float(v) for v in a)
    bx, by, byaw = (float(v) for v in b)
    c, s = cos(ayaw), sin(ayaw)
    return ax + c * bx - s * by, ay + s * bx + c * by, ayaw + byaw


def invert(a) -> tuple[float, float, float]:
    x, y, yaw = (float(v) for v in a)
    c, s = cos(yaw), sin(yaw)
    return -(c * x + s * y), s * x - c * y, -yaw


def wrap(angle: float) -> float:
    return atan2(sin(angle), cos(angle))


class IncrementalWheelOdometry:
    """``integrate_wheel_odometry`` one sample at a time, bit for bit.

    Each interval uses the mean speed and curvature of its two end samples and
    advances along that exact arc; yaw is left unwrapped like the batch form.
    """

    def __init__(self, geometry: AckermannOdometryGeometry, *, initial_pose=(0.0, 0.0, 0.0)):
        self.geometry = geometry
        self.pose = [_finite_scalar(v, "initial pose") for v in initial_pose]
        self._last = None  # (stamp, speed, curvature)
        self._path = None  # "rates" or "increments": one object integrates one kind of input

    def _use(self, path: str) -> None:
        if self._path not in (None, path):
            raise ValueError(f"this odometry integrates {self._path}, not {path}")
        self._path = path

    def update_increments(self, stamp_s, rear_wheel_increments_rad, steering_rad) -> tuple[float, float, float]:
        """integrate_wheel_odometry_increments one sample at a time, bit for bit: the increments are
        the rear wheels' rotation over the interval ending at this stamp (ignored on the first)."""
        self._use("increments")
        stamp = _finite_scalar(stamp_s, "stamp_s")
        increments = np.asarray(rear_wheel_increments_rad, dtype=float)
        steering = np.asarray(steering_rad, dtype=float)
        if increments.shape != (2,) or steering.shape != (2,):
            raise ValueError("wheel increments and steering must each hold two values")
        if not (np.isfinite(increments).all() and np.isfinite(steering).all()):
            raise ValueError("wheel increments and steering must be finite")
        if np.any(np.abs(steering) >= np.pi / 2):
            raise ValueError("steering angles must be below pi/2")
        curvature = float(_curvature_inv_m(steering[None, :], self.geometry)[0])
        distance = 0.0
        if self._last is not None:
            last_stamp, _, last_curvature = self._last
            if stamp - last_stamp <= 0:
                raise ValueError("stamps must be strictly increasing")
            distance = increments.mean() * self.geometry.wheel_radius_m
            self.pose = list(advance_arc(*self.pose, distance, (last_curvature + curvature) / 2))
            self.interval_speed = distance / (stamp - last_stamp)
        else:
            self.interval_speed = 0.0
        self._last = (stamp, None, curvature)
        return tuple(self.pose)

    def update_increments_heading(self, stamp_s, rear_wheel_increments_rad, dyaw_rad: float) -> tuple[float, float, float]:
        """The gyro-heading odometry (gyro-heading plan G2 (A) D2): the distance from the rear wheels' increments, the heading
        change from the gyro, the position along the interval's mid heading. Same state as ``update_increments`` (the
        steering path); the curvature it remembers is not used."""
        self._use("increments")
        stamp = _finite_scalar(stamp_s, "stamp_s")
        increments = np.asarray(rear_wheel_increments_rad, dtype=float)
        if increments.shape != (2,) or not np.isfinite(increments).all():
            raise ValueError("wheel increments must be two finite values")
        dyaw = _finite_scalar(dyaw_rad, "dyaw_rad")
        if self._last is not None:
            last_stamp = self._last[0]
            if stamp - last_stamp <= 0:
                raise ValueError("stamps must be strictly increasing")
            distance = increments.mean() * self.geometry.wheel_radius_m
            x, y, yaw = self.pose
            mid = yaw + dyaw / 2
            self.pose = [x + distance * math.cos(mid), y + distance * math.sin(mid), yaw + dyaw]
            self.interval_speed = distance / (stamp - last_stamp)
        else:
            self.interval_speed = 0.0
        self._last = (stamp, None, self._last[2] if self._last is not None else 0.0)
        return tuple(self.pose)

    def update(self, stamp_s, rear_wheel_rates_rad_s, steering_rad) -> tuple[float, float, float]:
        self._use("rates")
        stamp = _finite_scalar(stamp_s, "stamp_s")
        rates = np.asarray(rear_wheel_rates_rad_s, dtype=float)
        steering = np.asarray(steering_rad, dtype=float)
        if rates.shape != (2,) or steering.shape != (2,):
            raise ValueError("wheel rates and steering must each hold two values")
        if not (np.isfinite(rates).all() and np.isfinite(steering).all()):
            raise ValueError("wheel rates and steering must be finite")
        if np.any(np.abs(steering) >= np.pi / 2):
            raise ValueError("steering angles must be below pi/2")
        speed = rates.mean() * self.geometry.wheel_radius_m
        curvature = float(_curvature_inv_m(steering[None, :], self.geometry)[0])
        if self._last is not None:
            last_stamp, last_speed, last_curvature = self._last
            dt = stamp - last_stamp
            if dt <= 0:
                raise ValueError("stamps must be strictly increasing")
            x, y, yaw = self.pose
            distance = (last_speed + speed) / 2 * dt
            kappa = (last_curvature + curvature) / 2
            turn = distance * kappa
            if abs(turn) < 1e-12:
                x += distance * cos(yaw + turn / 2)
                y += distance * sin(yaw + turn / 2)
            else:
                x += (sin(yaw + turn) - sin(yaw)) / kappa
                y += (cos(yaw) - cos(yaw + turn)) / kappa
            yaw += turn
            self.pose = [x, y, yaw]
        self._last = (stamp, speed, curvature)
        return tuple(self.pose)


class SlamPoseEstimator:
    """Holds the latest map<-odom and composes it with the odometry pose."""

    def __init__(self, *, max_age_s: float):
        self.max_age_s = _finite_scalar(max_age_s, "max_age_s")
        if self.max_age_s <= 0:
            raise ValueError("max_age_s must be positive")
        self.map_from_odom = None
        self.correction_stamp_s = None

    def set_map_from_odom(self, stamp_s, map_from_odom) -> None:
        stamp = _finite_scalar(stamp_s, "stamp_s")
        if self.correction_stamp_s is not None and stamp < self.correction_stamp_s:
            raise ValueError("SLAM corrections must not go back in time")
        pose = tuple(_finite_scalar(v, "map_from_odom") for v in map_from_odom)
        self.map_from_odom, self.correction_stamp_s = pose, stamp

    def age_s(self, now_s) -> float | None:
        if self.correction_stamp_s is None:
            return None
        return _finite_scalar(now_s, "now_s") - self.correction_stamp_s

    def map_from_base(self, now_s, odom_from_base) -> tuple[float, float, float]:
        age = self.age_s(now_s)
        if age is None or age > self.max_age_s + 1e-12:
            raise LocalizationStale(
                "no SLAM correction yet" if age is None else f"correction {age:.3f} s old"
            )
        return compose(self.map_from_odom, odom_from_base)


# --- plan v3: received/applied corrections, stop detection, sensor noise ------


def correction_move(old, new, at) -> tuple[float, float]:
    """How far the pose ``at`` (in the odometry frame: the truck's, or a pallet's as it was seen) moves on the map when
    the correction ``old`` becomes ``new``: (m, rad)."""
    (ax, ay, ayaw), (x, y, yaw) = compose(old, at), compose(new, at)
    return float(np.hypot(x - ax, y - ay)), float(abs(wrap(yaw - ayaw)))


class SlamPoseTracker:
    """map<-base for control from SLAM replies, in three modes (plan v3.4).

    ``received`` is the last ``processed`` correction with the stamp of the
    last reply that confirmed it (``processed``, or ``skipped`` -- a scan the
    bridge did not send to slam_toolbox, or one slam_toolbox dropped at start-up;
    the bridge is alive and the correction stands); ``applied`` is the one
    control uses. warming_up: drive held until a ``processed`` reply for scan id
    >= ``bootstrap_scan_id`` (4: the bridge sends the first five scans; slam_toolbox answers the 1st
    and 5th; 6 in localization, plan L4). tracking: every processed correction is
    applied; stale when the received stamp is older than ``max_age_s``. holding (docking): new corrections are received but not
    applied; freshness is checked on the received stamp, and dead reckoning
    since the hold must stay within ``hold_limit_m``.
    """

    def __init__(self, *, max_age_s: float, hold_limit_m: float, bootstrap_scan_id: int = 4,
                 same_correction: float = 0.0, stand_correction: tuple[float, float] | None = None,
                 search_correction: tuple[float, float] | None = None):
        """``bootstrap_scan_id``: the processed scan id that ends warming up -- 4 for mapping (the 5th scan), 6 for
        localization, whose bridge sends seven start-up scans and checks the map before answering the 7th (SLAM
        localization plan L4). ``same_correction`` (m and rad; 0: every one is applied to the last bit): while tracking,
        a correction this near the applied one is the same one -- the applied pose stays, its stamp and scan id go on.
        The bridge computes map<-odom anew from every scan, so its last bits (1e-16 m) differ while the truck stands;
        whoever compares the applied pose exactly (the grid's generation, a plan's answer) took each for a new
        correction. Compared with the applied one, so small steps in one direction still add up to a new one.
        ``stand_correction`` (m, rad; None: none): the same while the truck stands (``set_stand``, after a tick's replies), of
        the place and heading the two corrections give it, not of their own numbers (they turn about odom's origin)
        -- the real bridge answers a standing truck's scans too, and their matches jump by the search's own steps
        (10 mm, 0.4 deg on a still A2M12; 22 mm in all on the model), while the simulation's bridge sends none of them.
        Once it moves the received one is applied as it is. ``search_correction`` (m, rad; None: the stand's): the same
        width while a way is searched for at that stand (``set_stand``'s ``searching``)."""
        self.bootstrap_scan_id = int(bootstrap_scan_id)
        self.same_correction = _finite_scalar(same_correction, "same_correction")
        if self.same_correction < 0:
            raise ValueError("same_correction must not be negative")
        self.stand_correction = None if stand_correction is None else tuple(
            _finite_scalar(v, "stand_correction") for v in stand_correction)
        if self.stand_correction is not None and not (len(self.stand_correction) == 2 and min(self.stand_correction) > 0):
            raise ValueError("stand_correction must be two positive numbers (m, rad)")
        self.search_correction = None if search_correction is None else tuple(
            _finite_scalar(v, "search_correction") for v in search_correction)
        if self.search_correction is not None and (
                self.stand_correction is None or len(self.search_correction) != 2
                or any(a < b for a, b in zip(self.search_correction, self.stand_correction))):
            raise ValueError("search_correction must be two numbers (m, rad), neither under the stand's")
        self.stand_searching = False  # a way is searched for at this stand
        self.stand_odom = None  # odom_from_base while the truck stands
        self.max_age_s = _finite_scalar(max_age_s, "max_age_s")
        self.hold_limit_m = _finite_scalar(hold_limit_m, "hold_limit_m")
        if self.max_age_s <= 0 or self.hold_limit_m <= 0:
            raise ValueError("limits must be positive")
        self.mode = "warming_up"
        self.received = None  # (map_from_odom, stamp_s, scan_id)
        self.applied = None
        self.version = 0
        self.jump = self.jump_watch = self.jump_end = None  # ``watch_jumps``; how the last candidate ended
        self.watch_taken: list = []  # the corrections processed and taken (near or confirmed) since the watch began
        self._hold_start = None
        self._hold_last = None
        self._stand = None  # (odom at the stand's start, travel before it) -- plan D15
        self.hold_travel_m = 0.0
        self.skipped_replies = 0
        self.offset = None  # test only (unconfirmed position revision plan 2 D): composed onto every correction received
        self.release_log: list = []  # every release: (correction before, correction after, odom_from_base at it)

    def inject_offset(self, offset) -> None:
        """Test only: the correction received and every one after it is offset, as a wrong SLAM jump would be. It reaches
        the applied pose the ordinary way, by the next reply of any status or, under a hold, by the release."""
        self.offset = tuple(float(v) for v in offset)
        if self.received is not None:
            self.received = (compose(self.offset, self.received[0]), *self.received[1:])

    def receive(self, scan_id: int, stamp_s: float, status: str, map_from_odom) -> None:
        stamp = _finite_scalar(stamp_s, "stamp_s")
        if self.received is not None and stamp < self.received[1]:
            raise ValueError("SLAM replies must not go back in time")
        if status == "skipped":
            if self.received is None:
                raise ValueError("a skipped reply before any processed one")
            # Liveness only: the correction is the last processed one.
            self.received = (self.received[0], stamp, int(scan_id))
            if self.mode == "tracking":
                if getattr(self, "jump", None) is not None:  # liveness: it says nothing about the candidate
                    self.applied = (self.applied[0], *self.received[1:])
                else:
                    self._apply_received()
            self.skipped_replies += 1
            return
        if status != "processed":
            raise ValueError(f"unexpected reply status {status!r}")
        pose = tuple(_finite_scalar(v, "map_from_odom") for v in map_from_odom)
        if self.offset is not None:
            pose = compose(self.offset, pose)
        self.received = (pose, stamp, int(scan_id))
        self.version += 1
        if self.mode == "warming_up":
            self.applied = self.received
            if getattr(self, "_relocalizing", False):
                pass  # real safety wiring design 6: applied, warming_up until relocalization_done()
            elif scan_id >= getattr(self, "bootstrap_scan_id", 4):  # a tracker restored from an older record has none
                self.mode = "tracking"
        elif self.mode == "tracking":
            self._apply_received()
            if getattr(self, "jump_watch", None) is not None and self.jump is None:
                self.watch_taken.append(pose)

    def _apply_received(self) -> None:
        """The received correction applied while tracking; within ``same_correction`` (``stand_correction`` at
        a stand) of the applied one only its stamp and scan id (a warm-up, a relocalization and a release apply the
        received one as it is). Under ``watch_jumps`` one past its limit waits for a second answer like it."""
        verdict = self._jump_verdict()
        if verdict == "wait":
            self.applied = (self.applied[0], *self.received[1:])
            return
        if verdict == "confirmed":  # a stand does not keep it back
            self.applied = self.received
            return
        limit = limit_rad = getattr(self, "same_correction", 0.0)  # a tracker restored from an older record has none
        here = getattr(self, "stand_odom", None) if getattr(self, "stand_correction", None) is not None else None
        if here is not None:
            limit, limit_rad = (self.search_correction if getattr(self, "stand_searching", False)
                                and getattr(self, "search_correction", None) is not None else self.stand_correction)
        if limit > 0.0 and self.applied is not None:
            new, old = self.received[0], self.applied[0]
            (x, y, yaw), (ax, ay, ayaw) = (new, old) if here is None else (compose(new, here), compose(old, here))
            if np.hypot(x - ax, y - ay) <= limit and abs(wrap(yaw - ayaw)) <= limit_rad:
                self.applied = (self.applied[0], *self.received[1:])
                return
        self.applied = self.received

    def watch_jumps(self, at, limit: tuple[float, float] | None = None) -> None:
        """From now a correction that moves the pose ``at`` (odometry frame) more than ``limit`` (m, rad) is not applied
        until the next processed answer says the same within it (``jump``: the one waiting); one back near the applied
        correction drops it, one elsewhere takes its place (docs/plans/2026-12-17-insert-follow-slam.md 3.3). Called
        each tick with the pose of now; None: no watch, the candidate forgotten."""
        self.jump_watch = None if at is None else (tuple(float(v) for v in at), (float(limit[0]), float(limit[1])))
        if at is None:
            self.jump, self.watch_taken = None, []

    def _jump_verdict(self) -> str:
        """The received correction against the watch: ``near`` the applied one, a jump said twice (``confirmed``), or a
        new candidate (``wait``). A tracker restored from an older record has no watch."""
        watch = getattr(self, "jump_watch", None)
        if watch is None or self.applied is None:
            return "near"
        at, limit = watch

        def near(a, b):
            d, yaw = correction_move(a, b, at)
            return d <= limit[0] and yaw <= limit[1]

        new = self.received[0]
        if near(self.applied[0], new):
            self.jump_end = "dropped" if self.jump is not None else self.jump_end
            self.jump = None
            return "near"
        if self.jump is not None and near(self.jump, new):
            self.jump, self.jump_end = None, "confirmed"
            return "confirmed"
        self.jump = new
        return "wait"

    def set_stand(self, odom_from_base, searching: bool = False) -> bool:
        """The truck stands at ``odom_from_base`` (None: it moves), after this tick's replies; ``searching``: a way is
        searched for from there, and a new correction would throw it away. As it starts to move,
        while tracking, a correction the stand kept back is applied at once, no reply waited for: True then."""
        was = getattr(self, "stand_odom", None)
        self.stand_odom = None if odom_from_base is None else tuple(float(v) for v in odom_from_base)
        self.stand_searching = bool(searching) and self.stand_odom is not None
        if was is None or self.stand_odom is not None or self.mode != "tracking" or self.received is None:
            return False
        if getattr(self, "jump", None) is not None or self._jump_verdict() == "wait":
            return False  # a jump is an answer's to confirm, never the motion's
        before, self.applied = self.applied, self.received
        return before[0] != self.applied[0]

    def may_drive(self) -> bool:
        return self.mode != "warming_up"

    def reset_for_relocalization(self) -> None:
        """The real truck's relocalization generation opened (real safety wiring design 6, 2): the hold goes, the mode
        is warming_up until ``relocalization_done``; ``applied`` and ``received`` stay (the control pose and the
        replies' time order keep going). Every processed reply meanwhile becomes ``applied`` whatever its scan id."""
        self.mode = "warming_up"
        self._hold_start = self._hold_last = self._stand = None
        self.watch_jumps(None)
        self.hold_travel_m = 0.0
        self._relocalizing = True

    def relocalization_done(self) -> None:
        """The generation closed (a confirmation or the operator's declaration): tracking again, the age read as usual."""
        if not getattr(self, "_relocalizing", False) or self.applied is None:
            raise ValueError("no relocalization to end")
        self._relocalizing = False
        self.mode = "tracking"

    def hold(self, *, odom_from_base) -> None:
        if self.mode != "tracking":
            raise ValueError("can only hold while tracking")
        self.mode = "holding"
        self.watch_jumps(None)
        self._hold_start = tuple(float(v) for v in odom_from_base)
        self._hold_last = self._hold_start
        self._stand = None
        self.hold_travel_m = 0.0

    def release(self, *, odom_from_base) -> tuple[float, float]:
        """Apply the received correction; return the position and yaw jump."""
        if self.mode != "holding":
            raise ValueError("not holding")
        before = compose(self.applied[0], odom_from_base)
        log = self.__dict__.setdefault("release_log", [])  # a tracker restored from an older record has none
        log.append((tuple(self.applied[0]), tuple(self.received[0]), tuple(float(v) for v in odom_from_base)))
        self.applied = self.received
        after = compose(self.applied[0], odom_from_base)
        self.mode, self._hold_start, self._hold_last, self._stand = "tracking", None, None, None
        return (
            float(np.hypot(after[0] - before[0], after[1] - before[1])),
            abs(wrap(after[2] - before[2])),
        )

    def map_from_base(self, now_s, odom_from_base, *, standing: bool = False,
                      closed: bool = False) -> tuple[float, float, float]:
        """``standing``: the applied wheel speed has been zero for a while (the live runner's choice). While
        holding, a stand counts its net displacement, not the sum of its steps: at rest the sum grows with the
        odometry noise linearly (U30: the 15 m limit filled after 1,228 s STOPPED), the net only as a random walk,
        and a creep still counts. Motion that comes back on itself within a stand is not counted (persistent
        console plan D15)."""
        now = _finite_scalar(now_s, "now_s")
        if self.applied is None:
            if closed:
                # real safety wiring design 6, 2b: the outputs are closed -- the odometry stands for the map pose
                return tuple(float(v) for v in odom_from_base)
            raise LocalizationStale("no SLAM correction yet")
        if self.mode != "warming_up" and not closed:
            age = now - self.received[1]
            if age > self.max_age_s + 1e-12:
                raise LocalizationStale(f"last processed correction {age:.3f} s old")
        if self.mode == "holding":
            # Distance travelled (sum of steps), not displacement: insert and
            # back out again is dead reckoning both ways.
            if not standing:
                self._stand = None
                self.hold_travel_m += float(
                    np.hypot(
                        odom_from_base[0] - self._hold_last[0],
                        odom_from_base[1] - self._hold_last[1],
                    )
                )
            else:
                if self._stand is None:
                    self._stand = (self._hold_last, self.hold_travel_m)
                anchor, before = self._stand
                self.hold_travel_m = before + float(
                    np.hypot(odom_from_base[0] - anchor[0], odom_from_base[1] - anchor[1])
                )
            self._hold_last = (float(odom_from_base[0]), float(odom_from_base[1]))
            if self.hold_travel_m > self.hold_limit_m and not closed:  # closed: the loop's hold_too_long check
                raise LocalizationStale(
                    f"dead reckoning {self.hold_travel_m:.2f} m while holding"
                )
        return compose(self.applied[0], odom_from_base)


class StopDetector:
    """Stopped = zero command held, and windowed mean speed and yaw rate small.

    Noisy odometry speed (sigma about 0.019 m/s at rest with the plan's wheel
    noise) cannot pass a per-sample 0.012 m/s gate reliably; the 0.1 s mean
    cuts the sigma by sqrt(12).
    """

    def __init__(
        self,
        *,
        tick_s: float,
        command_hold_s: float = 0.2,
        window_s: float = 0.1,
        run_s: float = 0.1,
        speed_mps: float = 0.012,
        yaw_rate_radps: float = 0.02,
    ):
        self.window = max(1, int(round(window_s / tick_s)))
        self.command_ticks = max(1, int(round(command_hold_s / tick_s)))
        self.run_ticks = max(1, int(round(run_s / tick_s)))
        self.speed_mps, self.yaw_rate_radps = speed_mps, yaw_rate_radps
        self._speeds, self._yaw_rates = [], []
        self._zero_command = self._run = 0
        self.stopped = False
        self._direction = 1.0

    def update(self, *, commanded_speed: float, speed: float, yaw_rate: float) -> bool:
        self._speeds = (self._speeds + [float(speed)])[-self.window :]
        self._yaw_rates = (self._yaw_rates + [float(yaw_rate)])[-self.window :]
        self._zero_command = self._zero_command + 1 if commanded_speed == 0.0 else 0
        if commanded_speed != 0.0:
            self._direction = math.copysign(1.0, commanded_speed)
        quiet = (
            len(self._speeds) == self.window
            and abs(sum(self._speeds) / self.window) <= self.speed_mps
            and abs(sum(self._yaw_rates) / self.window) <= self.yaw_rate_radps
        )
        self._run = self._run + 1 if quiet else 0
        self.stopped = self._zero_command >= self.command_ticks and self._run >= self.run_ticks
        return self.stopped

    @property
    def mean_speed(self) -> float:
        return sum(self._speeds) / len(self._speeds) if self._speeds else 0.0

    def tracker_speed(self, stop_speed_mps: float) -> float:
        """The speed to hand a path tracker that judges a stop by one sample.

        The windowed mean, except that while this detector has not passed a
        stop its magnitude is kept just above ``stop_speed_mps`` -- so the
        tracker's own arrival and gear-change checks wait for this detector
        (noisy odometry would otherwise pass them on a lucky sample). That
        magnitude carries the sign of the last non-zero command, never the
        noise: starting a reverse leg from rest must not read as still rolling
        forward, which the tracker would brake against.
        """
        mean = self.mean_speed
        if self.stopped or abs(mean) > stop_speed_mps:
            return mean
        return self._direction * stop_speed_mps * 1.01


class OdometryNoise:
    """The 9/26 replay's assumed noise, drawn online per sample (plan v3).

    Rear wheel rates sigma 0.2 rad/s and steering sigma 0.005 rad per 120 Hz
    joint sample, ranges sigma 0.02 m on measured beams clipped to the sensor
    range; independent streams per sensor from one seed, like
    forklift_ros.slam_replay. Assumed values, not A2M12 or encoder specs.
    """

    def __init__(
        self,
        *,
        seed: int,
        enabled: bool = True,
        wheel_rate_std_rad_s: float = 0.2,
        steering_std_rad: float = 0.005,
        range_std_m: float = 0.02,
        range_model: str = "constant",
        range_spec_scale: float = 1.0,
    ):
        self.enabled = bool(enabled)
        self.wheel_rate_std_rad_s = wheel_rate_std_rad_s
        self.steering_std_rad = steering_std_rad
        self.range_std_m = range_std_m
        # "constant": range_std_m on every beam. "a2m12": the RPLIDAR A2M12
        # datasheet maximum error as sigma -- 1 % of range up to 3 m, 2 % to
        # 5 m, 2.5 % beyond (week-6 spec-noise runs).
        if range_model not in ("constant", "a2m12"):
            raise ValueError("range_model must be 'constant' or 'a2m12'")
        self.range_model = range_model
        # sigma = scale x the datasheet row: 1.0 reads the maximum error as one
        # sigma, 1/3 reads it as three sigma.
        if not (math.isfinite(range_spec_scale) and range_spec_scale > 0):
            raise ValueError("range_spec_scale must be positive")
        self.range_spec_scale = float(range_spec_scale)
        self._ranges = np.random.default_rng([seed, 0])
        self._wheels = np.random.default_rng([seed, 1])
        self._steering = np.random.default_rng([seed, 2])

    def wheel_rates(self, rates) -> tuple[float, float]:
        rates = np.asarray(rates, dtype=float)
        if self.enabled:
            rates = rates + self._wheels.normal(0, self.wheel_rate_std_rad_s, 2)
        return tuple(float(v) for v in rates)

    def steering(self, angles) -> tuple[float, float]:
        angles = np.asarray(angles, dtype=float)
        if self.enabled:
            angles = angles + self._steering.normal(0, self.steering_std_rad, 2)
        return tuple(float(v) for v in angles)

    def ranges(self, ranges, *, range_min_m: float, range_max_m: float) -> np.ndarray:
        out = np.asarray(ranges, dtype=float).copy()
        if not self.enabled:
            return out
        measured = np.isfinite(out)
        if self.range_model == "a2m12":
            r = out[measured]
            sigma = np.where(r <= 3.0, 0.01, np.where(r <= 5.0, 0.02, 0.025)) * r * self.range_spec_scale
            out[measured] += self._ranges.normal(0, 1.0, int(measured.sum())) * sigma
        else:
            out[measured] += self._ranges.normal(0, self.range_std_m, int(measured.sum()))
        out[measured] = np.clip(out[measured], range_min_m, range_max_m)
        return out


__all__ = [
    "OdometryNoise",
    "SlamPoseTracker",
    "StopDetector",
    "IncrementalWheelOdometry",
    "LocalizationStale",
    "SlamPoseEstimator",
    "compose",
    "invert",
    "wrap",
]
