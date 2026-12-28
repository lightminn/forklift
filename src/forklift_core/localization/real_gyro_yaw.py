"""The real truck's gyro yaw source (real odometry plan 2026-12-09 v5.1, 3.1; PR-2a): one bias-feedback complementary
filter for the corrected odometry's turn.

The yaw over a STATE interval is the gyro's rate, bias-free and projected on the body-up axis, integrated over exactly
that interval (``gyro_yaw.yaw_change``: None until the gyro covers it). The bias is a 3-axis vector in the IMU's own
frame, so a new up axis never mixes an old scalar bias in. It is corrected two ways:

1. **Standstill blocks** (the main one): the caller reports the truck still (both wheels, the drive command, the
   steering and the lift standing) for ``settle_s``; then a ``block_s`` block, ending at the newest sample both streams
   have, which both streams cover with at least ``min_valid`` of the samples their configured rates expect, the
   accelerometer still (``imu_mount`` spread and gravity norm) and every gyro axis within ``zupt_k`` x its white-noise
   variance. The block mean updates the bias by the simulator's E2 rule (an approximate Kalman mean, the variance growing
   with the random walk and the warm-up slope between blocks) and its gravity sets the up axis. A refused block is
   retried after ``retry_s``; an accepted one is refreshed every ``refresh_s`` on a long stop.
2. **Verified straights** (slow): the caller hands an interval it verified straight; the gyro's bias-free yaw minus the
   steering's is fed back into the up component with time constant ``tau_b_s``. The steering is never mixed into the
   heading itself: it drifts with its own zero and table error (Codex round 4 P2-1).

The filter corrects the bias only; a heading error already integrated stays until the LiDAR corrects it on the map.

The source refuses to answer (the caller turns with the steering) before the first block (``no_bias``), after the lift
moved until a new block (``axis_stale``: the mast may have tilted), and when the rate off the up axis, weighted by how
far gravity has drifted from the up axis, has added up past ``axis_mix_limit_rad`` since the last block
(``axis_suspect``). ``snapshot`` freezes that answer with the bias, the axis, the block count and the straight
corrections so far, so an interval queued before a lift motion or a new block is turned with the state it was driven
under, plus the straight corrections finalized before it (the same result whether STATEs arrive one by one or batched).

Each sample may carry its host arrival time; an interval counts as covered by its deadline only with samples that had
arrived by then, whenever the caller gets to finalize it.

Times are host monotonic nanoseconds of acquisition. Non-finite samples are dropped. The noise figures are the static
desk model's (gyro_model_d435i_static_20261023); every threshold is provisional, to be set from the truck's records.
"""

from __future__ import annotations

import math
from bisect import bisect_left
from dataclasses import dataclass, field

import numpy as np

from forklift_core.sensors.gyro_yaw import covers, within, yaw_change
from forklift_core.sensors.imu_mount import G, STILL_NORM_TOL, STILL_SPREAD_MPS2, up_from_gravity

D2R = math.pi / 180


@dataclass(frozen=True)
class GyroYawConfig:
    settle_s: float = 1.0  # the stand before a block (a hard stop's mast ringing)
    block_s: float = 0.5
    refresh_s: float = 2.0
    retry_s: float = 0.1
    min_valid: float = 0.8  # of the samples the configured rate expects in a block
    gyro_hz: float = 200.0  # config/real/imu.yaml stream rates
    accel_hz: float = 200.0
    zupt_k: float = 4.0  # a block's gyro variance bound, x the white-noise variance (static model)
    noise_dps_rthz: float = 0.01177
    random_walk_dps_rts: float = 0.000177
    warmup_slope_dps_s: float = 0.0318 / 451.4
    gap_s: float = 0.05  # a gyro step over this breaks coverage
    tau_b_s: float = math.inf  # the straight correction's time constant; inf (the default, plan v5.2 10.8 5) turns it off
    axis_mix_limit_rad: float = 0.01
    gravity_lp_s: float = 1.0
    keep_s: float = 30.0  # samples kept for the intervals still to finalize


@dataclass(frozen=True)
class GyroSnapshot:
    reason: str | None
    bias: np.ndarray | None
    up: np.ndarray | None
    blocks: int = 0
    straight_sum: np.ndarray | None = None


@dataclass
class _Stream:
    """Samples in acquisition order; a window is sliced by bisection, so a STATE interval reads tens of samples, not
    the whole buffer (the Jetson runs this at the STATE rate)."""

    t: list = field(default_factory=list)
    v: list = field(default_factory=list)
    rx: list = field(default_factory=list)  # host arrival

    def push(self, t_ns: int, vec, keep_ns: int, rx_ns: int | None = None) -> bool:
        v = np.asarray(vec, float).reshape(3)
        if not np.all(np.isfinite(v)) or (self.t and t_ns <= self.t[-1]):
            return False  # non-finite, out of order or repeated: the timeline adds each good sample once
        self.t.append(int(t_ns))
        self.v.append(v)
        self.rx.append(int(t_ns if rx_ns is None else rx_ns))
        if len(self.t) > 64 and self.t[0] < t_ns - 2 * keep_ns:
            cut = bisect_left(self.t, t_ns - keep_ns)
            del self.t[:cut], self.v[:cut], self.rx[:cut]
        return True

    def window(self, lo_ns: int, hi_ns: int, arrived_by: int | None = None) -> tuple[np.ndarray, np.ndarray]:
        """The samples in [lo, hi] plus one on each side (yaw_change needs a sample at or beyond each end), only those
        that had arrived by ``arrived_by`` when given."""
        a = max(bisect_left(self.t, lo_ns) - 1, 0)
        b = min(bisect_left(self.t, hi_ns) + 1, len(self.t))
        if b <= a:
            return np.zeros(0, np.int64), np.zeros((0, 3))
        t, v = np.asarray(self.t[a:b], np.int64), np.vstack(self.v[a:b])
        if arrived_by is not None:
            keep = np.asarray(self.rx[a:b], np.int64) <= arrived_by
            t, v = t[keep], v[keep]
        return t, v


class RealGyroYaw:
    def __init__(self, config: GyroYawConfig | None = None) -> None:
        self.cfg = config or GyroYawConfig()
        self.gyro, self.accel = _Stream(), _Stream()
        self.bias: np.ndarray | None = None
        self.up: np.ndarray | None = None
        self._p = 0.0  # E2 variance of each bias axis
        self._p_ns: int | None = None
        self.axis_stale = False
        self.axis_mix_rad = 0.0
        self._mix_crossed_ns: int | None = None  # acquisition of the sample that took the mixing past its limit
        self._gravity_lp: np.ndarray | None = None
        self._still_since: int | None = None
        self._next_try: int | None = None
        self.blocks: list[dict] = []  # (t_ns, bias, up) of each accepted block, for the record
        self._last_block_hi: int | None = None
        self.straight_s = 0.0
        self.straight_sum = np.zeros(3)  # the straight corrections applied so far (bias vector)
        self.rejected_blocks: dict[str, int] = {}

    # ---- samples ----
    def push_gyro(self, t_ns: int, w_xyz, rx_ns: int | None = None) -> None:
        """``rx_ns``: the host arrival (default: the acquisition, i.e. on time)."""
        prev = self.gyro.t[-1] if self.gyro.t else None
        if not self.gyro.push(t_ns, w_xyz, int(self.cfg.keep_s * 1e9), rx_ns):
            return
        if self.up is None or prev is None or self._gravity_lp is None or t_ns - prev > self.cfg.gap_s * 1e9:
            return  # (over a gap one sample says nothing of the time before it)
        (wx, wy, wz), (ux, uy, uz) = (self.gyro.v[-1] - self.bias).tolist(), self.up.tolist()
        gx, gy, gz = self._gravity_lp.tolist()
        along = wx * ux + wy * uy + wz * uz
        off = math.hypot(wx - along * ux, wy - along * uy, wz - along * uz)
        sin_d = math.hypot(uy * gz - uz * gy, uz * gx - ux * gz, ux * gy - uy * gx)
        self.axis_mix_rad += off * sin_d * (t_ns - prev) / 1e9
        if self._mix_crossed_ns is None and self.axis_mix_rad > self.cfg.axis_mix_limit_rad:
            self._mix_crossed_ns = int(t_ns)

    def push_accel(self, t_ns: int, a_xyz) -> None:
        prev = self.accel.t[-1] if self.accel.t else None
        if not self.accel.push(t_ns, a_xyz, int(self.cfg.keep_s * 1e9)):
            return
        a = self.accel.v[-1]
        n = np.linalg.norm(a)
        if n <= 0:
            return
        d = a / n
        if self._gravity_lp is None or prev is None:
            self._gravity_lp = d
            return
        k = min(1.0, (t_ns - prev) / 1e9 / self.cfg.gravity_lp_s)
        g = (1 - k) * self._gravity_lp + k * d
        self._gravity_lp = g / np.linalg.norm(g)

    # ---- the truck's state ----
    def note_lift(self) -> None:
        """The lift moved: the axis is stale until the next block, and the stand starts over."""
        self.axis_stale = True
        self.reset_still()

    def reset_still(self) -> None:
        self._still_since, self._next_try = None, None

    def note_still(self, t_ns: int) -> None:
        """A STATE that found the truck still (the caller's whole condition); a block is tried when one is due."""
        if self._still_since is None:
            self._still_since = int(t_ns)
            self._next_try = self._still_since + int((self.cfg.settle_s + self.cfg.block_s) * 1e9)
        if t_ns < self._next_try or not self.gyro.t or not self.accel.t:
            return
        hi = min(int(t_ns), self.gyro.t[-1], self.accel.t[-1])
        lo = hi - int(self.cfg.block_s * 1e9)
        if lo < self._still_since + int(self.cfg.settle_s * 1e9) or (self._last_block_hi is not None
                                                                    and lo <= self._last_block_hi):
            self._next_try = int(t_ns) + int(self.cfg.retry_s * 1e9)
            self._reject("samples_late")  # not enough new samples since the settle or the last block (no reuse)
            return
        ok = self._try_block(lo, hi)
        self._next_try = int(t_ns) + int((self.cfg.refresh_s if ok else self.cfg.retry_s) * 1e9)

    def _reject(self, why: str) -> bool:
        self.rejected_blocks[why] = self.rejected_blocks.get(why, 0) + 1
        return False

    def _try_block(self, lo: int, hi: int) -> bool:
        cfg = self.cfg
        gt, gv = self.gyro.window(lo, hi)
        at, av = self.accel.window(lo, hi)
        span = (lo, hi)
        if not (covers(gt, span, cfg.gap_s) and covers(at, span, cfg.gap_s)):
            return self._reject("coverage")
        g, a = gv[within(gt, span)], av[within(at, span)]
        if len(g) < cfg.min_valid * cfg.block_s * cfg.gyro_hz or len(a) < cfg.min_valid * cfg.block_s * cfg.accel_hz:
            return self._reject("samples")
        if np.linalg.norm(a - a.mean(axis=0), axis=1).max() > STILL_SPREAD_MPS2 \
                or abs(np.linalg.norm(a.mean(axis=0)) - G) > STILL_NORM_TOL * G:
            return self._reject("accel_moving")
        white_var = (cfg.noise_dps_rthz * D2R) ** 2 * cfg.gyro_hz
        if g.var(axis=0).max() > cfg.zupt_k * white_var:
            return self._reject("gyro_moving")
        try:
            up = up_from_gravity(a)
        except ValueError:
            return self._reject("gravity")
        mean, middle = g.mean(axis=0), (lo + hi) // 2
        r = (cfg.noise_dps_rthz * D2R) ** 2 / cfg.block_s  # the block mean's white-noise variance
        if self.bias is None:
            self.bias, self._p = mean, r
        else:
            gap = max(middle - self._p_ns, 0) / 1e9
            p = self._p + (cfg.random_walk_dps_rts * D2R) ** 2 * gap + (cfg.warmup_slope_dps_s * D2R * gap) ** 2
            k = p / (p + r)
            self.bias = self.bias + k * (mean - self.bias)
            self._p = (1.0 - k) * p
        self._p_ns = middle
        self._last_block_hi = hi
        self.up = up
        self.axis_stale = False
        self.axis_mix_rad = 0.0
        self._mix_crossed_ns = None
        self.blocks.append({"t_ns": middle, "bias": self.bias.tolist(), "up": self.up.tolist()})
        return True

    # ---- answers ----
    def unavailable(self) -> str | None:
        """Why the gyro cannot turn the odometry now (None: it can)."""
        if self.bias is None:
            return "no_bias"
        if self.axis_stale:
            return "axis_stale"
        if self.axis_mix_rad > self.cfg.axis_mix_limit_rad:
            return "axis_suspect"
        return None

    def snapshot(self) -> GyroSnapshot:
        why = self.unavailable()
        return GyroSnapshot(why, None if why else self.bias.copy(), None if why else self.up.copy(), len(self.blocks),
                            self.straight_sum.copy())

    def unavailable_since(self, snap: GyroSnapshot, t1_ns: int) -> str | None:
        """Why an interval ending at ``t1_ns``, queued under ``snap``, cannot take the gyro: its own reason, or the axis
        mixing having crossed its limit, without a new block, at a sample acquired no later than the interval's end."""
        if snap.reason is not None:
            return snap.reason
        if len(self.blocks) == snap.blocks and self._mix_crossed_ns is not None and self._mix_crossed_ns <= t1_ns:
            return "axis_suspect"
        return None

    def yaw(self, t0_ns: int, t1_ns: int, snap: GyroSnapshot | None = None, *,
            arrived_by: int | None = None) -> float | None:
        """The yaw (rad) over exactly [t0, t1] with ``snap``'s bias and axis (default: now) plus the straight
        corrections applied since it, using only samples arrived by ``arrived_by``; None: not available, or not
        covered."""
        snap = snap or self.snapshot()
        if snap.reason is not None:
            return None
        pad = int(self.cfg.gap_s * 1e9)
        gt, gv = self.gyro.window(int(t0_ns) - pad, int(t1_ns) + pad, arrived_by)
        if len(gt) < 2:
            return None
        bias = snap.bias + (self.straight_sum - snap.straight_sum)
        return yaw_change(gt, gv, [{"t_ns": int(gt[-1]), "bias": bias}], snap.up, int(t0_ns), int(t1_ns),
                          gap_s=self.cfg.gap_s)

    def correct_straight(self, dt_s: float, gyro_yaw_rad: float, steering_yaw_rad: float) -> None:
        """A verified straight interval of ``dt_s``: the gyro's bias-free yaw minus the steering's moves the up
        component of the bias by dt / tau_b of that rate."""
        if self.bias is None or dt_s <= 0:
            return
        self.straight_s += dt_s  # the verified-straight (w = 1) time, counted with the correction off too
        if not math.isfinite(self.cfg.tau_b_s):
            return
        residual = (gyro_yaw_rad - steering_yaw_rad) / dt_s
        step = min(1.0, dt_s / self.cfg.tau_b_s) * residual * self.up
        self.bias = self.bias + step
        self.straight_sum = self.straight_sum + step

    def summary(self) -> dict:
        return {"blocks": len(self.blocks), "rejected_blocks": dict(self.rejected_blocks),
                "straight_s": round(self.straight_s, 3),
                "bias": None if self.bias is None else self.bias.tolist(),
                "up": None if self.up is None else self.up.tolist()}


__all__ = ["GyroSnapshot", "GyroYawConfig", "RealGyroYaw"]
