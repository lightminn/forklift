"""The stand window: when the truck may move its lift while standing (docs/plans/2026-12-03-lift-height-surfaces.md 2.3).

Open when the wheel output actually sent (after the arbiter) has been zero for ``zero_hold_s`` and the mean speed and
yaw rate over ``window_s`` are within StopDetector's thresholds (slam_pose.StopDetector). Each sample must carry its own
time; a sample with any non-finite field empties the window; a repeated time adds no sample but still carries a wheel output or a new generation (either closes the window),
a gap past ``max_gap_s`` or a new odometry generation empties the window. The window holds the samples after
``stamp - window_s`` and the last one at or before it, so it spans ``window_s`` at any sample rate. Wheel
stillness bounds neither a jump nor a lateral slip, so the window also closes when the pose has moved more than
``move_xy_m`` / ``move_yaw_rad`` from where it opened (the sweep check counts this allowance).
"""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class StandSample:
    stamp_s: float
    speed_mps: float
    yaw_rate_radps: float
    wheels_zero: bool
    pose: tuple[float, float, float]
    generation: int = 0


class StandWindow:
    def __init__(self, *, window_s: float = 0.1, zero_hold_s: float = 0.2, speed_mps: float = 0.012,
                 yaw_rate_radps: float = 0.02, max_gap_s: float = 0.05, move_xy_m: float = 0.005,
                 move_yaw_rad: float = math.radians(0.3)):
        self.window_s, self.zero_hold_s = float(window_s), float(zero_hold_s)
        self.speed_mps, self.yaw_rate_radps = float(speed_mps), float(yaw_rate_radps)
        self.max_gap_s, self.move_xy_m, self.move_yaw_rad = float(max_gap_s), float(move_xy_m), float(move_yaw_rad)
        self.moved_out = 0
        self._last: StandSample | None = None
        self._reset()

    def _reset(self) -> None:
        self._samples: list[StandSample] = []
        self._zero_since: float | None = None
        self._anchor: tuple[float, float, float] | None = None
        self.open = False

    def reset(self) -> None:
        self._last = None
        self._reset()

    def update(self, s: StandSample, now_s: float | None = None) -> bool:
        """One control tick's sample. ``now_s`` (the control time on the samples' clock): a sample older than
        ``max_gap_s`` then empties the window -- a repeated last sample is not evidence of standing."""
        if not all(math.isfinite(float(v)) for v in (s.stamp_s, s.speed_mps, s.yaw_rate_radps, *s.pose)):
            self._reset()  # a sample that is not finite is no evidence and never an anchor
            self._last = None
            return False
        last = self._last
        if now_s is not None and not float(now_s) - s.stamp_s <= self.max_gap_s:
            self._reset()
            self._last = s
            return False
        if last is not None and s.stamp_s <= last.stamp_s:
            if not s.wheels_zero or s.generation != last.generation:
                self._reset()  # not a new sample, but the wheels were commanded or the odometry restarted
                self._last = s
            return self.open  # otherwise not a new sample
        if last is not None and (s.stamp_s - last.stamp_s > self.max_gap_s or s.generation != last.generation):
            self._reset()
        self._last = s
        if not s.wheels_zero:
            self._reset()
            return False
        if self._anchor is not None:
            dx, dy = s.pose[0] - self._anchor[0], s.pose[1] - self._anchor[1]
            dyaw = math.atan2(math.sin(s.pose[2] - self._anchor[2]), math.cos(s.pose[2] - self._anchor[2]))
            if math.hypot(dx, dy) > self.move_xy_m or abs(dyaw) > self.move_yaw_rad:
                self.moved_out += 1
                self._reset()
                self._last = s
        if self._zero_since is None:
            self._zero_since = s.stamp_s
        self._samples.append(s)
        cut_ = s.stamp_s - self.window_s + 1e-9
        while len(self._samples) >= 2 and self._samples[1].stamp_s <= cut_:
            self._samples.pop(0)
        span_ok = s.stamp_s - self._zero_since >= self.zero_hold_s - 1e-9
        n = len(self._samples)
        quiet = (s.stamp_s - self._samples[0].stamp_s >= self.window_s - 1e-9 and n >= 2
                 and abs(sum(x.speed_mps for x in self._samples) / n) <= self.speed_mps
                 and abs(sum(x.yaw_rate_radps for x in self._samples) / n) <= self.yaw_rate_radps)
        was_open = self.open
        self.open = bool(span_ok and quiet)
        if self.open and not was_open:
            self._anchor = s.pose
        elif not self.open:
            self._anchor = None
        return self.open
