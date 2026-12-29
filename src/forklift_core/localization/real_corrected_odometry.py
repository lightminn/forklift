"""The corrected pose of the real odometry (real odometry plan 2026-12-09 v5.1, 3.0-3.2; PR-2a).

``RealOdometry`` keeps its own pose exactly as before: the two wheels' mean distance x the steering curvature. That
legacy pose stays the one every travel judgement reads (hold travel, retreat allowance, the obstacle layer's travel,
D5, stand-still). When it is given a ``CorrectedTurn``, every STATE is also shown here and each interval it integrates
is queued. The corrected pose takes the same wheel distance, but turns with the gyro (``RealGyroYaw``) and is used only
where the pose is an estimate of position.

- **Interval finalization.** Intervals finalize in order, each with one source, so no time is counted twice or dropped.
  An interval turns with the steering when its host boundaries do not follow the previous interval's, when the gyro was
  unavailable as it was queued (``GyroSnapshot``: before the first block, after a lift motion, axis suspect), or when it
  is still not covered ``finalize_timeout_s`` after its receipt; otherwise it turns with the gyro, using the bias and
  axis of the moment it was queued. ``pose()`` is the last finalized pose plus the queued tail turned with the steering.
- **Host time.** One offset per boot maps MCU time to host time: MCU + offset - the STATE delay bound / 2. Every STATE
  feeds the offset: the 10 s window's minimum of (receipt - MCU), followed down at once (none is read before it was sent; the first
  ones the program reads have waited for up to 1 s) and up at ``offset_slew`` (1 ms per s), so STATEs read together keep
  their MCU spacing. An interval that starts where the previous one ended starts at that
  boundary's host time, fixed once.
- **Play.** Every valid steering reading (integrated or not) feeds the detector. After the steering reverses
  (``reversal_rad`` hysteresis) it is in play until it has gone ``backlash_rad`` past the reversal point; after a break
  or at the start the contact side is unknown, so it is in play until the steering has moved ``backlash_rad`` one way.
- **Slip marks** (recorded, never acted on): ``differential`` when the wheels' differential yaw rate and the gyro's
  differ by more than ``slip_differential_rad_s``; ``wheel_accel`` when a wheel's acceleration exceeds
  ``wheel_accel_mark_mps2`` (None until the truck's records set it; the largest seen is recorded).
- **Straight correction.** Only with a measured straight zero ``q0_rad`` (steering plan 3: the mean of the two
  approach directions' zeros, so the zero of the side the steering rests on is q0 + direction x ``backlash_rad`` / 2).
  An interval whose both ends lie within ``q0_band_rad`` of that side's zero, out of play at both ends, both wheels, no
  slip mark of either kind and speed >= ``straight_min_mps`` feeds the gyro's yaw minus the steering's (the map's slope
  at q0 x the offset from the side's zero x the distance) into ``RealGyroYaw.correct_straight``.
- **Still.** Both wheels exactly unchanged, the drive command zero, the lift standing and the steering within
  ``still_q_rad`` of where the stand began; any other STATE (a break, a re-reference, motion) starts the stand over.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

from forklift_core.localization.real_gyro_yaw import GyroSnapshot, RealGyroYaw
from forklift_core.localization.wheel_odometry import advance_arc


@dataclass(frozen=True)
class CorrectedTurnConfig:
    backlash_rad: float = 0.117  # provisional (real_vehicle.STEERING_BACKLASH_RAD until steering plan 3 measures it)
    reversal_rad: float = 0.005
    q0_rad: float | None = None  # the measured straight zero; None: no straight correction
    q0_band_rad: float = 0.02
    straight_min_mps: float = 0.05
    state_delay_s: float = 0.03  # the STATE's delay bound, provisional (plan 3.1)
    offset_window_s: float = 10.0
    offset_slew: float = 1e-3  # s the offset goes up per s; down it goes at once
    finalize_timeout_s: float = 0.1
    slip_differential_rad_s: float = 0.15
    wheel_accel_mark_mps2: float | None = None
    still_q_rad: float = 0.002  # about one KTH count


@dataclass
class _Interval:
    t0: int
    t1: int
    rx: int
    mcu_t0_us: int
    distance: float
    kappa: float
    diff_yaw: float | None  # the wheels' differential yaw, or None (one wheel)
    straight_ref_yaw: float | None  # the steering's yaw when the interval is a straight candidate, else None
    accel_marked: bool
    bad_boundary: bool
    snap: GyroSnapshot
    tag: object = None  # the caller's word of when it was driven (``CorrectedTurn.tag``)


class CorrectedTurn:
    def __init__(self, gyro: RealGyroYaw, config: CorrectedTurnConfig | None = None, *,
                 initial_pose=(0.0, 0.0, 0.0)) -> None:
        self.gyro = gyro
        self.cfg = config or CorrectedTurnConfig()
        self.tag, self.on_final = None, None  # each interval queued keeps ``tag``; ``on_final(interval, its gyro yaw or None)``
        self.curvature = None  # the steering map, bound by RealOdometry
        self._slope: float | None = None
        self._final = tuple(float(v) for v in initial_pose)
        self._queue: deque[_Interval] = deque()
        self._last_boundary: tuple[int, int] | None = None  # (mcu_us, host_ns) of the last interval's end, this boot
        self._last_host_ns: int | None = None  # the last interval's host end, across boots (one IMU timeline)
        self._obs: deque[tuple[int, int]] = deque(maxlen=2)  # (mcu_us, host_ns) of the last STATEs, as observed
        # host time
        self._offset: float | None = None
        self._window: deque[tuple[int, float]] = deque()
        self._last_mcu: int | None = None
        # play
        self._dir = 0.0  # 0: contact side unknown
        self._extreme: float | None = None
        self._pivot: float | None = None
        self.in_play = True
        # still / speed
        self._still_q: float | None = None
        self._v_last: tuple[float, float] | None = None
        self._v_time: int | None = None
        # record
        self.counts = {"gyro": 0, "steer": 0}
        self.steer_reasons: dict[str, int] = {}
        self.seconds = {"gyro": 0.0, "steer": 0.0, "in_play": 0.0}
        self.slip_marks = {"differential": 0, "wheel_accel": 0}
        self.wheel_accel_max_mps2 = 0.0
        self.max_lag_s = 0.0
        self.queued_total = 0
        self.errors = 0
        self.last_error: str | None = None
        self.first_straight_mcu_us: int | None = None

    # ---- host time ----
    def observe(self, mcu_time_us: int, rx_ns: int) -> None:
        """Every STATE: its receipt feeds the boot's MCU -> host offset."""
        mcu_ns = int(mcu_time_us) * 1000
        if self._last_mcu is not None and mcu_ns <= self._last_mcu:
            return
        c = float(rx_ns - mcu_ns)
        while self._window and self._window[-1][1] >= c:
            self._window.pop()  # never the window's minimum again: the first left is it (1000 STATEs looked through before)
        self._window.append((mcu_ns, c))
        while self._window and self._window[0][0] < mcu_ns - self.cfg.offset_window_s * 1e9:
            self._window.popleft()
        target = self._window[0][1]
        if self._offset is None:
            self._offset = target
        else:
            self._offset = min(target, self._offset + self.cfg.offset_slew * (mcu_ns - self._last_mcu))
        self._last_mcu = mcu_ns
        self._obs.append((int(mcu_time_us), self.host_ns(mcu_time_us)))

    def _observed(self, mcu_time_us: int) -> int:
        """A STATE's host time as fixed when it was observed (else mapped now)."""
        for m, h in self._obs:
            if m == int(mcu_time_us):
                return h
        return self.host_ns(mcu_time_us)

    def host_ns(self, mcu_time_us: int) -> int:
        return int(int(mcu_time_us) * 1000 + self._offset - self.cfg.state_delay_s * 1e9 / 2)

    def note_break(self, boot_changed: bool) -> None:
        """Continuity broken: the contact side is unknown again; a new boot drops the time mapping too."""
        if boot_changed:
            self._offset, self._last_mcu, self._last_boundary = None, None, None
            self._window.clear()
            self._obs.clear()
        self._dir, self._extreme, self._pivot, self.in_play = 0.0, None, None, True
        self._v_last = None
        self._reset_still()

    def note_other(self, steering_rad: float | None, lift_moving: bool) -> None:
        """A STATE that integrated nothing (a re-reference, the boot's first sample, an invalid steering): the stand
        starts over, a lift motion still marks the axis, and a valid steering reading (None: not valid -- outside the
        map, or a refused STATE) still feeds the play detector."""
        self._reset_still()
        if lift_moving:
            self.gyro.note_lift()
        if steering_rad is not None and math.isfinite(steering_rad):
            self._play(float(steering_rad))

    def _reset_still(self) -> None:
        self._still_q = None
        self.gyro.reset_still()

    # ---- play ----
    def _play(self, q: float) -> bool:
        b, h = self.cfg.backlash_rad, self.cfg.reversal_rad
        if self._pivot is None:
            self._pivot = q
        if self._dir == 0.0:
            if abs(q - self._pivot) >= b:
                self._dir, self._extreme = math.copysign(1.0, q - self._pivot), q
        elif self._dir * (q - self._extreme) > 0:
            self._extreme = q
        elif abs(q - self._extreme) > h:
            self._dir, self._pivot, self._extreme = -self._dir, self._extreme, q
        self.in_play = self._dir == 0.0 or abs(q - self._pivot) < b
        return self.in_play

    def _side_zero(self) -> float | None:
        if self.cfg.q0_rad is None or self.in_play:
            return None
        return self.cfg.q0_rad + self._dir * self.cfg.backlash_rad / 2

    def _map_slope(self) -> float | None:
        if self._slope is None and self.curvature is not None and self.cfg.q0_rad is not None:
            lo, hi = self.curvature(self.cfg.q0_rad - 0.01), self.curvature(self.cfg.q0_rad + 0.01)
            if lo is not None and hi is not None:
                self._slope = (hi - lo) / 0.02
        return self._slope

    # ---- intervals ----
    def interval(self, *, mcu_t0_us: int, mcu_t1_us: int, rx_ns: int, distance: float, kappa_mid: float,
                 q0_end: float, q1_end: float, wheel_l_m: float | None, wheel_r_m: float | None,
                 track_m: float, drive_zero: bool, lift_moving: bool) -> None:
        self.finalize(int(rx_ns))  # what was due before this STATE, with the state it was queued under
        h1 = self._observed(mcu_t1_us)
        if self._last_boundary is not None and self._last_boundary[0] == int(mcu_t0_us):
            h0 = self._last_boundary[1]
        else:
            h0 = self._observed(mcu_t0_us)
        bad = h1 <= h0 or (self._last_host_ns is not None and h0 < self._last_host_ns)
        if not bad:
            self._last_boundary = (int(mcu_t1_us), h1)
            self._last_host_ns = h1
        dt = (h1 - h0) / 1e9 if not bad else (int(mcu_t1_us) - int(mcu_t0_us)) / 1e6
        side0 = self._side_zero()
        play0 = self.in_play
        play1 = self._play(q1_end)
        if play0 or play1:
            self.seconds["in_play"] += dt
        side1 = self._side_zero()
        both = wheel_l_m is not None and wheel_r_m is not None
        diff_yaw = (wheel_r_m - wheel_l_m) / track_m if both else None
        accel_marked = self._wheel_accel(h1, wheel_l_m, wheel_r_m, dt)
        ref = None
        slope = self._map_slope()
        if (side0 is not None and side1 is not None and side0 == side1 and slope is not None and both
                and not accel_marked and dt > 0 and abs(distance) / dt >= self.cfg.straight_min_mps
                and abs(q0_end - side1) <= self.cfg.q0_band_rad and abs(q1_end - side1) <= self.cfg.q0_band_rad):
            ref = slope * ((q0_end + q1_end) / 2 - side1) * distance
        if lift_moving:
            self.gyro.note_lift()
        snap = self.gyro.snapshot()  # the state this interval was driven under (taken before its own block)
        still = (wheel_l_m == 0.0 and wheel_r_m == 0.0 and drive_zero and not lift_moving)
        if still:
            if self._still_q is None:
                self._still_q = q1_end
            still = abs(q1_end - self._still_q) < self.cfg.still_q_rad
        if still:
            self.gyro.note_still(h1)
        else:
            self._reset_still()
        self._queue.append(_Interval(h0, h1, int(rx_ns), int(mcu_t0_us), float(distance), float(kappa_mid), diff_yaw,
                                     ref, accel_marked, bad, snap, self.tag))
        self.queued_total += 1
        self.finalize(int(rx_ns))

    def _wheel_accel(self, t_ns: int, l_m, r_m, dt: float) -> bool:
        if l_m is None or r_m is None or dt <= 0:
            self._v_last = None
            return False
        v = (l_m / dt, r_m / dt)
        marked = False
        if self._v_last is not None and self._v_time is not None and t_ns > self._v_time:
            gap = (t_ns - self._v_time) / 1e9
            a = max(abs(v[0] - self._v_last[0]), abs(v[1] - self._v_last[1])) / gap
            self.wheel_accel_max_mps2 = max(self.wheel_accel_max_mps2, a)
            if self.cfg.wheel_accel_mark_mps2 is not None and a > self.cfg.wheel_accel_mark_mps2:
                self.slip_marks["wheel_accel"] += 1
                marked = True
        self._v_last, self._v_time = v, t_ns
        return marked

    def _steer(self, it: _Interval, why: str) -> None:
        self._final = advance_arc(*self._final, it.distance, it.kappa)
        self.counts["steer"] += 1
        self.seconds["steer"] += (it.t1 - it.t0) / 1e9
        self.steer_reasons[why] = self.steer_reasons.get(why, 0) + 1
        if self.on_final is not None:
            self.on_final(it, None)

    def finalize(self, now_ns: int) -> None:
        """Finalize queued intervals in order: the gyro when it covers one in time, the steering otherwise."""
        while self._queue:
            it = self._queue[0]
            deadline = it.rx + int(self.cfg.finalize_timeout_s * 1e9)
            why = "boundary" if it.bad_boundary else self.gyro.unavailable_since(it.snap, it.t1)
            yaw = None
            if why is None:  # covered with the samples that had arrived by its deadline, whenever this runs
                yaw = self.gyro.yaw(it.t0, it.t1, it.snap, arrived_by=deadline)
                if yaw is None:
                    if now_ns <= deadline:
                        return  # wait for the gyro to cover it
                    why = "timeout"
            if yaw is None:
                self._steer(it, why)  # the pose moves before the interval leaves the queue
                self._queue.popleft()
                self.max_lag_s = max(self.max_lag_s, (now_ns - it.rx) / 1e9)
                continue
            if abs(it.distance) > 1e-12:
                new = advance_arc(*self._final, it.distance, yaw / it.distance)
            else:
                x, y, th = self._final
                new = (x, y, th + yaw)
            self._final = new
            self._queue.popleft()
            self.max_lag_s = max(self.max_lag_s, (now_ns - it.rx) / 1e9)
            dt = (it.t1 - it.t0) / 1e9
            self.counts["gyro"] += 1
            self.seconds["gyro"] += dt
            if self.on_final is not None:
                self.on_final(it, yaw)
            marked = False
            if it.diff_yaw is not None and dt > 0 and abs(it.diff_yaw - yaw) / dt > self.cfg.slip_differential_rad_s:
                self.slip_marks["differential"] += 1
                marked = True
            if it.straight_ref_yaw is not None and not marked:
                if self.first_straight_mcu_us is None:
                    self.first_straight_mcu_us = it.mcu_t0_us
                self.gyro.correct_straight(dt, yaw, it.straight_ref_yaw)

    def fault(self, exc: BaseException, distance: float | None, kappa: float | None) -> None:
        """The corrected path raised: record it, finalize the queue with the steering, and turn this STATE's interval
        (``distance``/``kappa``, not queued) with the steering too, so the corrected pose loses no distance."""
        self.errors += 1
        self.last_error = f"{type(exc).__name__}: {exc}"
        if distance is not None:  # queued as a steering-only interval, behind the rest, so nothing is skipped
            t = self._last_host_ns or 0
            self._queue.append(_Interval(t, t, 0, 0, float(distance), float(kappa), None, None, False, True,
                                         GyroSnapshot("error", None, None)))
            self.queued_total += 1
        while self._queue:  # each leaves the queue only after it moved the pose; a failure leaves the rest queued
            self._steer(self._queue[0], "error")
            self._queue.popleft()

    def pose(self) -> tuple[float, float, float]:
        p = self._final
        for it in self._queue:
            p = advance_arc(*p, it.distance, it.kappa)
        return p

    def summary(self) -> dict:
        return {"intervals": dict(self.counts), "seconds": {k: round(v, 3) for k, v in self.seconds.items()},
                "steer_reasons": dict(self.steer_reasons), "slip_marks": dict(self.slip_marks),
                "wheel_accel_max_mps2": round(self.wheel_accel_max_mps2, 3), "max_finalize_lag_s": round(self.max_lag_s, 4),
                "queued": len(self._queue), "errors": self.errors, "last_error": self.last_error,
                "gyro": self.gyro.summary()}


__all__ = ["CorrectedTurn", "CorrectedTurnConfig"]
