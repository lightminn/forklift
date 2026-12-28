"""The S6 teleop bridge's decisions, without I/O (docs/design/2026-11-12-teleop-bridge.md): console -> arbiter ->
encoder speed cap -> McuLinkHost, outside the Isaac live runtime.

This module holds the parts that decide; ``tools/teleop_bridge.py`` opens the device and the console server and runs
the wall-clock loop. Nothing here reads simulation truth: the speed a safety check reads is the host's difference of
two STATEs' encoder counts (design 2), never a dead-reckoning pose or the true speed.
"""

from __future__ import annotations

import itertools
import math
import secrets
from collections import OrderedDict, deque
from collections.abc import Callable, Sequence
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from forklift_core.hostclock import ELAPSED_SCALE, RATE_RHO_MAX, mcu_span_ms, mono_ceil_ns, mono_floor_ns, mono_span_ns
from forklift_core.mcu_link.messages import (
    ARM_DEGRADE, ARM_LIFT_OFF, ARM_STEER_OFF, FW_STOP_FAULTS, STOP_FAULTS, FaultFlag, Mode, kth_counter_delta,
    wheel_count_delta,
)
from forklift_core.safety.real_watch import current_skip
from forklift_core.plant.bringup import Sample
from forklift_core.plant.lift_timed import LiftPress
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD, DriveRefusal
from forklift_core.safety.arbiter import PARTS_LEASED, Feedback
from forklift_core.safety.teleop_drive import REVERSE_HOLD_S, TeleopLimits, bundle
from forklift_core.safety.truth_access import SafetySpeed

from forklift_core.live.teleop_lift import (
    LIFT_AFTER_WHEELS_S, LIFT_JOG_HI_M, LIFT_JOG_LO_M, OPEN_LOOP, LiftStep, TeleopLiftJog,
)
from forklift_core.live.teleop_parts import MISSING, OK, MtTracker, TeleopParts
from forklift_core.live.wheel_assist import WheelAssist

SCHEMA = "teleop_bridge/1"
STANDING_MPS = 0.01  # the stop confirmation's speed (MissionCore.STANDING_MPS)
_SPEED_BITS = (FaultFlag.ENCODER_GAP | FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_JUMP_R
               | FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_STUCK_R
               | FaultFlag.ENCODER_POLARITY_L | FaultFlag.ENCODER_POLARITY_R)
_WHEEL_SPEED_BITS = (FaultFlag.ENCODER_JUMP_L | FaultFlag.ENCODER_STUCK_L | FaultFlag.ENCODER_POLARITY_L,
                     FaultFlag.ENCODER_JUMP_R | FaultFlag.ENCODER_STUCK_R | FaultFlag.ENCODER_POLARITY_R)
# teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md): the board's feed-forward (vehicle.yaml
# wheel_feedforward, the header's FW_WHEEL_KFF_DUTY_PER_RAD_S) is the open-loop duty per wheel rad/s a DEGRADE arming
# applies; the operator's duty cap (2.4) and its range
# user 2026-12-21: no duty cap of ours; the current (6 A, 0.5 s) and the times protect. The full duty from the start on
# (user 2026-12-23). A board flashed before (up to 058c95572) clips a wheel at 8 rad/s, duty 0.80, whatever is asked: it
# then only turns wider than asked, by hand over 0.80 on the outer wheel -- lower the cap on the console for such a board
DUTY_CAP_DEFAULT = 1.00
DUTY_CAP_RANGE = (0.05, 1.00)
FRESHNESS_REASONS = ("no_state", "stale", "no_delay_bound")  # a DEGRADE session keeps stopping on these
PASSING_REASONS = (*FRESHNESS_REASONS, "no_interval")  # a STATE late or lost: the next ones tell the speed again
UNMEASURED = "unmeasured"
# plan 2.6: the floor permit's reasons that say it cannot judge (no scan source, none yet, stale, slow, no layer, the
# odometry under it invalid): a DEGRADE session takes the operator's cap on them instead of 0
# layer_worker_dead: the scan permit's layer worker ended (docs/plans/2026-12-07-teleop-scan-worker.md) -- the LiDAR
# function lost, as no_scan; layer_pending and layer_lag are not here: a result is due within the budget, held at 0
# lidar_off: the operator switched the LiDAR off in the parts table (hardware-day review item 20) -- as no_scan
UNJUDGEABLE = ("no_scan", "scan_unconfigured", "no_scan_yet", "scan_stale", "no_snapshot", "scan_period",
               "layer_worker_dead", "lidar_off")
UNJUDGEABLE_PREFIX = ("odometry_invalid", "sensor_silent:")
LATCH_CAP_FACTOR = 0.5  # plan 2.8: after a layer zero turns unjudgeable under the same input, half the cap
STOPS_ABOVE_CAP = ("synthetic_scan", "state_delay_over_budget")  # permits above the DEGRADE cap in priority
# the layer's judged obstacles (drive_permission: a blocked cell, edge or unseen cell on the arc or path, or the speed
# its verified distance allows) -- the only zeros a DEGRADE session's obstacle advisory shows instead of obeying; a
# scan in work (layer_pending), stale evidence, a lost rehearsal check or an unsure direction still hold at 0 (Codex
# truck-night P2)
OBSTACLE_REASONS = ("occupied", "edge", "unknown", "limit",
                    # a live lidar's scans refused placement (bridge_scan.REFUSALS, lead 2026-12-09): no judged
                    # evidence, but the lidar works -- advisory as unknown is, obeyed with --obstacle-stop
                    "motion_uncovered", "moving_fast", "turning_fast")
# a survey driven by hand shows free cells not seen anew within the evidence age too: the lidar is live there (a silent
# one is sensor_silent, asked first on every bundle), and in one bundle such an arc ties at 0 with an unseen one, so
# telling the two apart would only depend on the arcs' order (Codex survey-advisory r1 P1-2)
SURVEY_SHOWN = (*OBSTACLE_REASONS, "evidence_stale")
# what holds a DEGRADE output at 0 as the notes say it (console/web/js/parts.js STOPPED says the same)
STOP_NOTES = {"state_delay_over_budget": "상위 정지: 상태 지연 초과", "synthetic_scan": "상위 정지: 모형 스캔",
              "stop": "정지: STOP", "disarmed": "정지: 무장 해제", "blocked": "정지: 진행 방향 허가 0",
              "reverse_wait": "정지: 방향 전환 대기"}


def unjudgeable(reason: str) -> bool:
    return reason in UNJUDGEABLE or reason.startswith(UNJUDGEABLE_PREFIX)


# a steering error above STEER_STUCK_THRESHOLD_RAD that has not shrunk by STEER_PROGRESS_RAD for STEER_STUCK_S: warned once
# (console and record), the drive goes on at the creep speed (lead 2026-12-07, warn and go on)
STEER_STUCK_S = 2.0
# The stuck warning's own threshold (Codex #869 r2 P2): the AUTO creep threshold it used to share. The teleop creep is
# off since the 2026-12-08 truck night (teleop_creep_threshold_rad 10), which would have turned the warning off too.
STEER_STUCK_THRESHOLD_RAD = 0.05
STEER_PROGRESS_RAD = 0.005
# DEGRADE: the board applying more duty than the host's kff x the largest wheel target it sent in the last
# DUTY_OVER_S, for DUTY_OVER_S, is warned once per arming -- the board's kff (its flashed header) is not the host's
# (Codex kff review P2-1: the board reports no calibration id; r2 P2-1: judged against what was sent, so the latch's
# half cap and the creep floor are covered). Warned, not stopped (user 2026-12-05); the tolerance covers the duty's
# 1e-4 steps and the board's own rounding
DUTY_OVER_TOL = 0.01
DUTY_OVER_S = 1.0


def open_loop_start_duty(vehicle) -> float:
    """The open-loop duty that still starts the wheels (vehicle.yaml wheel_feedforward.start_duty; 0: none)."""
    return float(vehicle.wheel_start_duty)


def open_loop_kff(vehicle) -> float:
    """The board's wheel feed-forward (duty per wheel rad/s): vehicle.yaml's wheel_feedforward, the value the
    firmware header carries."""
    return float(vehicle.wheel_kff_duty_per_rad_s)


# --------------------------------------------------------------------------------------------- encoder speed (design 2)
@dataclass(frozen=True)
class EncoderSpeedParams:
    """The values the encoder speed's error width rests on. ``axle_accel_mps2`` is premise A1 (provisional, plan's
    provisional table): the bound holds only while it does. A STATE's delay is not a premise: it is measured by
    round trip (``DelayBound``) and counted in its age."""

    radius_m: tuple[float, float]
    counts_per_rev: tuple[float, float]
    track_m: float
    kappa_max: float  # the largest curvature the steering map can hold
    axle_accel_mps2: float  # A1: the axle's acceleration bound (each wheel's is this x (1 + kappa_max track / 2))
    max_age_s: float  # the newest STATE older than this (host receipt) is too old for a safety speed
    dt_min_s: float  # the two STATEs differenced are at least this far apart (MCU time) ...
    dt_max_s: float  # ... and at most this
    # 2026-12-09 (lead; the steering map went to +-45 deg on the truck night): with the map given, a reading's error
    # width rests on the curvatures the steering can reach from the measured q -- the backlash plus the steering
    # rate over the interval and the age either way -- not on the map's largest; with no q, the map's largest and its
    # steepest change. None (test fixtures only; every operating construction passes the map): kappa_max, no change
    steering: object = field(default=None, compare=False)
    steering_rate_rad_s: float = 0.0
    backlash_rad: float = STEERING_BACKLASH_RAD

    def __post_init__(self) -> None:
        for name in ("track_m", "axle_accel_mps2", "max_age_s", "dt_min_s", "dt_max_s"):
            v = getattr(self, name)
            if not (isinstance(v, (int, float)) and math.isfinite(v) and v > 0):
                raise ValueError(f"{name} must be a positive finite number")
        if not (math.isfinite(self.kappa_max) and self.kappa_max >= 0):
            raise ValueError("kappa_max must be finite and >= 0")
        if self.dt_min_s >= self.dt_max_s:
            raise ValueError("dt_min_s must be below dt_max_s")
        for pair in (self.radius_m, self.counts_per_rev):
            if len(pair) != 2 or not all(math.isfinite(x) and x > 0 for x in pair):
                raise ValueError("radius_m and counts_per_rev are two positive finite values")

    @property
    def turn_factor(self) -> float:
        """The outer wheel's speed over the axle's at the largest curvature."""
        return 1.0 + self.kappa_max * self.track_m / 2.0

    @property
    def wheel_accel_mps2(self) -> float:
        return self.axle_accel_mps2 * self.turn_factor

    def turn_bound(self, angles, span_s: float) -> tuple[float, float]:
        """(|curvature| bound, curvature change bound) for a reading. The bound: the curvatures within the backlash
        plus the steering rate over ``span_s`` of the measured ``angles`` -- the wheels may sit anywhere in the play.
        The change: the largest change the steering rate allows over ``span_s`` beyond the measured spread, anywhere
        in that band (premise S1, lead 2026-12-09: the wheel angle moves no faster than steering_rate_rad_s,
        provisional and valid only while it holds, plus the play's width once; Codex #869 r4 P1-2: a wheel's speed
        changes with the curvature as well as with the axle's speed). None: the steering unknown -- the map's largest
        and its steepest change over the same width."""
        if self.steering is None:
            return self.kappa_max, 0.0
        move = self.steering_rate_rad_s * max(0.0, float(span_s))
        m = self.backlash_rad + move
        span = None if angles is None else self.steering.curvature_span(angles, m)
        if span is None:
            return self.kappa_max, min(self.steering.max_curvature_change(self.backlash_rad + 2.0 * move),
                                       2.0 * self.kappa_max)
        # the wheel moves through the play unseen by the motor-side KTH (Codex #869 r6 P1-1): up to the play's width
        # once, plus the rate's move; the measured spread does not widen it (S1 bounds the wheel, not the KTH), so a
        # reading's change is never above the unknown case's (worst_curvature_change, the command cap)
        qs = [float(a) for a in angles]
        dk = self.steering.max_curvature_change(self.backlash_rad + 2.0 * move, (min(qs) - m, max(qs) + m))
        return min(max(abs(span[0]), abs(span[1])), self.kappa_max), dk

    def error(self, wheel: int, dt_s: float, age_s: float, kappa: float | None = None, dkappa: float = 0.0,
              v_axle_mps: float = 0.0) -> float:
        """A wheel's speed error width over half the interval and the age (its receipt age plus its measured delay):
        the axle's acceleration at the curvature bound ``kappa`` (None: kappa_max), the curvature change ``dkappa``
        at the axle speed bound ``v_axle_mps`` (``v dk track / 2``), plus one count at each end of the interval."""
        quant = 2.0 * math.pi * self.radius_m[wheel] / (self.counts_per_rev[wheel] * dt_s)
        k = self.kappa_max if kappa is None else min(float(kappa), self.kappa_max)
        t = dt_s / 2.0 + age_s
        return (self.axle_accel_mps2 * (1.0 + k * self.track_m / 2.0) * t
                + abs(float(v_axle_mps)) * max(0.0, float(dkappa)) * self.track_m / 2.0 + quant)

    def worst_curvature_change(self) -> float:
        """The largest curvature spread a valid reading's error width can take (``turn_bound`` with the steering
        unknown, the longest interval and age); 0 without a map."""
        return self.turn_bound(None, self.dt_max_s + self.max_age_s)[1]

    def worst_error(self) -> float:
        """The largest error width a valid reading can have: the longest interval and age, the shortest interval's
        quantization."""
        return max(self.wheel_accel_mps2 * (self.dt_max_s / 2.0 + self.max_age_s)
                   + 2.0 * math.pi * self.radius_m[w] / (self.counts_per_rev[w] * self.dt_min_s) for w in (0, 1))


@dataclass(frozen=True)
class EncoderReading:
    speed: SafetySpeed  # valid=False with reason when it cannot be read
    yaw_rate: float | None
    reason: str | None
    dt_s: float | None = None
    age_s: float | None = None
    steering_rad: float | None = None
    wheel_mps: tuple | None = None  # each wheel's measured speed (left, right), wheel forward positive
    wheel_err: tuple | None = None  # each wheel's error width
    steering_known: bool = True  # False: a DEGRADE session without its steering reading (steering_rad 0.0)
    estimate: dict | None = None  # DEGRADE, unmeasured: one wheel's speed for the display only (never judged)
    cause: str | None = None  # DEGRADE, unmeasured: what the encoders' reading itself said (``reason`` is UNMEASURED)


_INVALID = SafetySpeed(0.0, 0.0, (1, -1), valid=False)


def _invalid(reason: str, *, age_s=None) -> EncoderReading:
    return EncoderReading(replace(_INVALID, age_s=age_s), None, reason, age_s=age_s)


def encoder_speed(samples: Sequence[Sample], now_ns: int, p: EncoderSpeedParams,
                  steering_ok: Callable[[float], bool], delay_s: float | None = 0.0, *,
                  steering_unknown_zero: bool = False, elapsed_scale: float = 1.0) -> EncoderReading:
    """The safety speed from the newest STATE and the latest earlier STATE of the same boot at least ``dt_min_s``
    before it (MCU time), at most ``dt_max_s``: per wheel ``v = 2 pi r dc / (CPR dt)``, the mean, the yaw rate from
    the wheel difference, the bound on the outer wheel, the directions from ``signed +- e`` (design 2).

    ``elapsed_scale``: the most real time per host-clock time over the receipt age (``hostclock.ELAPSED_SCALE`` on
    the link's PairClock, where the host clock may be slewed slow; 1 otherwise) -- the age feeds the acceleration and
    steering envelopes, so it is an upper bound on the physical time since the measurement."""
    if not samples:
        return _invalid("no_state")
    cur = samples[-1]
    s1 = cur.state
    # the receipt age plus the STATE's own measurement-to-receipt delay (an upper bound by round trip, design 2);
    # none known: no safety speed
    if delay_s is None:
        return _invalid("no_delay_bound")
    rx_age = (now_ns - cur.host_ns) / 1e9
    age = (rx_age * float(elapsed_scale) if rx_age > 0 else rx_age) + max(0.0, float(delay_s))
    if age > p.max_age_s or age < -1e-3:
        return _invalid("stale", age_s=age)
    age = max(age, 0.0)
    prev = None
    for smp in reversed(samples[:-1]):
        if smp.state.boot_id != s1.boot_id:
            break
        dt = (s1.mcu_time_us - smp.state.mcu_time_us) / 1e6
        if dt < p.dt_min_s:
            continue
        if dt <= p.dt_max_s:
            prev = smp
        break
    if prev is None:
        return _invalid("no_interval", age_s=age)
    s0 = prev.state
    if (s0.fault_flags | s1.fault_flags) & _SPEED_BITS:
        return _invalid("encoder_fault", age_s=age)
    q = float(s1.steering_rad)
    known = True
    if not (math.isfinite(q) and steering_ok(q)):
        if not steering_unknown_zero:
            return _invalid("steering_invalid", age_s=age)
        q, known = 0.0, False  # DEGRADE (plan 2.2): the steering unknown reads as straight, the mean of two wheels
    dt = (s1.mcu_time_us - s0.mcu_time_us) / 1e6
    # the curvatures over the interval and the age: both ends' measured steering, the backlash and the rate over that
    # time; an unknown steering (DEGRADE) or an end that cannot be read takes the whole map
    kappa, dkappa = p.turn_bound((float(s0.steering_rad), float(s1.steering_rad)) if known else None, dt + age)
    v = []
    for c1, c0 in ((s1.wheel_count_left, s0.wheel_count_left), (s1.wheel_count_right, s0.wheel_count_right)):
        v.append(2.0 * math.pi * p.radius_m[len(v)] * wheel_count_delta(c1, c0) / (p.counts_per_rev[len(v)] * dt))
    v_axle = (abs(v[0]) + abs(v[1])) / 2.0 + p.axle_accel_mps2 * (dt / 2.0 + age)
    e = [p.error(w, dt, age, kappa, dkappa, v_axle) for w in (0, 1)]
    signed = (v[0] + v[1]) / 2.0
    err = max(e)
    bound = max(abs(v[0]) + e[0], abs(v[1]) + e[1])
    lo, hi = signed - err, signed + err
    directions = (1, -1) if (lo < 0.0 < hi) else ((1,) if lo >= 0.0 else (-1,))
    return EncoderReading(SafetySpeed(signed, bound, directions, valid=True, age_s=age),
                          (v[1] - v[0]) / p.track_m, None, dt_s=dt, age_s=age, steering_rad=q,
                          wheel_mps=(v[0], v[1]), wheel_err=(e[0], e[1]), steering_known=known)


def wheel_speed_estimate(samples: Sequence[Sample], p: EncoderSpeedParams, wheel: int) -> float | None:
    """One wheel's speed over the newest STATE and the latest same-boot one at least ``dt_min_s`` before it, with no
    freshness or error width: the DEGRADE display's one-wheel estimate (plan 2.2), never a judged speed."""
    if not samples:
        return None
    s1 = samples[-1].state
    for smp in reversed(samples[:-1]):
        s0 = smp.state
        if s0.boot_id != s1.boot_id:
            return None
        dt = (s1.mcu_time_us - s0.mcu_time_us) / 1e6
        if dt < p.dt_min_s:
            continue
        if dt > p.dt_max_s:
            return None
        c1, c0 = (s1.wheel_count_left, s0.wheel_count_left) if wheel == 0 else \
            (s1.wheel_count_right, s0.wheel_count_right)
        return 2.0 * math.pi * p.radius_m[wheel] * wheel_count_delta(c1, c0) / (p.counts_per_rev[wheel] * dt)
    return None


# teleop console (e) design 4: a STOPPING is that video-cut DRIVE's own end only near it (host ns; the MCU's clock
# runs it out within the link's delay; a 16-bit number reused by a later DRIVE is far from it -- Codex impl r1 P2-4)
VIDEO_CUT_EARLY_NS = 200_000_000
VIDEO_CUT_LATE_NS = 1_000_000_000

WRITES_KEPT = 128  # frames written (50 a second) before the ones past the anchors' age are dropped: 2.56 s


class DelayBound:
    """An upper bound on each STATE's delay from its measurement to its receipt, by round trip (design 2; Codex
    re-review 3 P1: no offset baseline survives a clock rate difference -- a fast MCU clock hid a growing delay).

    The firmware runs one cycle at a time: inputs read, the link's frames handled, a STATE sent (``app.c``). When a
    STATE's ``last_rx_seq`` moves to ``k`` -- a frame this session wrote (the host starts each session at a random
    seq: re-review 5 P1, an earlier session's late STATE) -- ``k`` was handled in that STATE's cycle or before. The
    **next** STATE of the boot was measured in a later cycle, so after ``k`` was handled and so after ``k`` was
    written: its delay is at most ``its receipt - write of k`` whatever either clock's rate or how long a cycle took
    (re-review 5 P2: the overrun count is updated a cycle late; re-review 4 P1: the initial seq 0 is no
    acknowledgement). That STATE is an anchor ``(offset, receipt, MCU time, bound)``, ``offset = receipt - MCU time``.
    Another STATE ``j`` of the same boot is bounded from an anchor ``a`` by
    ``bound_a + (offset_j - offset_a) + drift |MCU_j - MCU_a| / (1 - drift)`` -- the measurement interval taken from the
    MCU clock (re-review 4 P2) -- over at most ``anchor_max_age_s`` (premise A3); the smallest counts. No recent
    anchor: no bound, no safety speed.

    **Session check** (re-review 6 P1: a random start seq still meets an earlier session's consecutive seqs). No
    anchor is taken until a STATE shows ``last_rx_seq`` step from ``a`` to ``b`` for a pair this session wrote a random
    distance apart (``expect_step``, a step of 1024 to 64512) -- an earlier session's late STATEs step by one, or by a
    few where STATEs went missing or frames were refused; a step of 1024 or more needs 20 s of its frames between two
    of its STATEs, or its own session check's step -- matching this one's start and step: two random 16-bit values,
    about 2^-32 (Codex re-review 7 P3). The host accepts STATEs in increasing MCU time only, so once
    such a STATE is accepted no earlier one can follow it: everything after it is this session's. A write is forgotten after ``anchor_max_age_s``, long before a 16-bit seq comes
    round (22 min at 50 Hz)."""

    def __init__(self, *, anchor_max_age_s: float = 2.0, drift_max: float | None = None, anchors_max: int = 256,
                 raw_of=None) -> None:
        # raw_of (docs/plans/2026-12-08-host-clock-monotonic-raw.md, v3): the link's PairClock lookup. Given, every
        # receipt and write stamp is replaced by its CLOCK_MONOTONIC_RAW twin for the anchor arithmetic (a stamp without
        # one is not used), the drift allowance before the rate guard narrows it is the guard's own bound (RAW carries
        # the Jetson crystal's error as well as the MCU's), and ``delay_s`` hands the RAW bound out as a MONOTONIC
        # duration (``hostclock.mono_span_ns``). Not given (records, tests): the stamps as they are, as before.
        self.raw_of = raw_of
        self.anchor_max_age_ns = int(anchor_max_age_s * 1e9)
        self.drift_max = float((RATE_RHO_MAX if raw_of is not None else 100e-6) if drift_max is None else drift_max)
        # A guard on memory, not a rule: the age alone says how long an anchor counts. At most one comes per STATE, 100 a
        # second: 200 in the 2.0 s. (32, until 2026-12-24, held 0.64 s: a stretch in which each new round trip is 10 ms
        # longer lasts up to 0.72 s in the mock, and the good ones were gone within it.)
        self.anchors_max = int(anchors_max)
        self._writes: dict[int, int] = {}  # seq -> write host ns (this session's frames)
        self._anchors: list[tuple[int, int, int, int, int]] = []  # (offset_ns, receipt_ns, mcu_ns, bound_ns, boot)
        self._prev: tuple[int, int] | None = None  # the previous accepted STATE: (boot, last_rx_seq)
        self._pending: tuple[int, int, int] | None = None  # an acknowledgement seen: (write ns, its STATE's MCU ns, boot)
        self._step: tuple[int, int] | None = None  # the session check's (a, b)
        self.verified_boot: int | None = None  # the boot the session check passed on
        self.last_anchor: tuple[int, int, int, int, int] | None = None  # the newest anchor taken (the rate guard's)
        self.base_drift = self.drift_max

    def _rx(self, stamp_ns: int) -> int | None:
        """The stamp the anchor arithmetic runs on: its RAW twin (strict), or the stamp itself."""
        return int(stamp_ns) if self.raw_of is None else self.raw_of(int(stamp_ns))

    def written(self, seq: int, write_ns: int) -> None:
        write_ns = self._rx(write_ns)
        if write_ns is None:
            return  # no RAW twin: this frame is no round-trip start (its acknowledgement gives no anchor)
        self._writes[int(seq) & 0xFFFF] = int(write_ns)
        if len(self._writes) > WRITES_KEPT:
            cut = write_ns - self.anchor_max_age_ns
            self._writes = {q: t for q, t in self._writes.items() if t >= cut}

    def restart_check(self) -> None:
        """Forget the session check and every anchor (a lost link)."""
        self.verified_boot, self._step, self._pending, self._prev = None, None, None, None
        self._anchors = []

    def expect_step(self, a: int, b: int) -> None:
        self._step = (int(a) & 0xFFFF, int(b) & 0xFFFF)

    @property
    def verified(self) -> bool:
        return self.verified_boot is not None

    def add(self, sample: Sample) -> None:
        st = sample.state
        seq = int(st.last_rx_seq) & 0xFFFF
        mcu_ns = st.mcu_time_us * 1000
        rx = self._rx(sample.host_ns)
        prev, self._prev = self._prev, (st.boot_id, seq)
        if prev is None or prev[0] != st.boot_id:
            self._anchors = [a for a in self._anchors if a[4] == st.boot_id]
            self._pending = None
            if self.verified_boot != st.boot_id:
                self.verified_boot = None  # a new boot: check the session again
            return  # nothing seen before on this boot: no acknowledgement can be told from the initial value
        if self.verified_boot != st.boot_id:
            if self._step is not None and (prev[1], seq) == self._step and seq in self._writes:
                self.verified_boot = st.boot_id  # this STATE and every later one are this session's
            else:
                return
        if rx is None:
            self._pending = None  # no RAW twin: neither an anchor nor the next one's acknowledgement
            return
        # a STATE after an acknowledging one: measured after the acknowledged frame's handling -> an anchor
        p = self._pending
        if p is not None and p[2] == st.boot_id and mcu_ns > p[1] and rx >= p[0] \
                and rx - p[0] <= self.anchor_max_age_ns:
            self._pending = None
            self._anchors.append((rx - mcu_ns, rx, mcu_ns, rx - p[0], st.boot_id))
            self.last_anchor = self._anchors[-1]
            cut = rx - self.anchor_max_age_ns
            self._anchors = [a for a in self._anchors if a[1] >= cut and a[4] == st.boot_id][-self.anchors_max:]
        if prev[1] != seq:
            w = self._writes.pop(seq, None)
            if w is not None and rx >= w:
                self._pending = (w, mcu_ns, st.boot_id)

    def delay_s(self, sample: Sample) -> float | None:
        """The STATE was measured within ``[receipt - delay_s, receipt]`` on the clock of ``sample.host_ns``. Strict:
        the bound is computed on RAW and widened to a MONOTONIC duration (``mono_span_ns``); the receipt itself needs
        no conversion, it is one stamp read on both clocks."""
        rx = self._rx(sample.host_ns)
        if rx is None:
            return None
        mcu_ns = sample.state.mcu_time_us * 1000
        off = rx - mcu_ns
        k = self.drift_max / (1.0 - self.drift_max)
        best, boot_id, oldest = None, sample.state.boot_id, self.anchor_max_age_ns
        for a_off, a_rx, a_mcu, a_b, boot in self._anchors:
            b = a_b + (off - a_off)
            if best is not None and b >= best or boot != boot_id or abs(rx - a_rx) > oldest:
                continue  # (its drift share only adds to it)
            b += k * abs(mcu_ns - a_mcu)
            if best is None or b < best:
                best = b
        if best is None:
            return None
        best = max(0.0, best)
        return (mono_span_ns(best) if self.raw_of is not None else best) / 1e9

    def terms(self, sample: Sample) -> dict | None:
        """What made ``delay_s(sample)``: the winning anchor's own bound, the offset difference to it, the drift
        share, its age and how many anchors were in reach (diagnostics for the record; the bound is unchanged). The
        three shares sum to the bound before ``delay_s`` clamps it at 0, so a negative sum reads as a bound of 0, and
        the rounding to the microsecond leaves up to 1.5 us between the sum and the bound (Codex review P3-note)."""
        rx = self._rx(sample.host_ns)
        if rx is None:
            return None
        mcu_ns = sample.state.mcu_time_us * 1000
        off = rx - mcu_ns
        k = self.drift_max / (1.0 - self.drift_max)
        best, n = None, 0
        for a_off, a_rx, a_mcu, a_b, boot in self._anchors:
            if boot != sample.state.boot_id or abs(rx - a_rx) > self.anchor_max_age_ns:
                continue
            n += 1
            parts = (a_b, off - a_off, k * abs(mcu_ns - a_mcu), rx - a_rx)
            if best is None or sum(parts[:3]) < sum(best[:3]):
                best = parts
        if best is None:
            return None
        # rounded to the microsecond: the record carries this every cycle (50 Hz)
        return {"anchor_bound_ms": round(best[0] / 1e6, 3), "offset_diff_ms": round(best[1] / 1e6, 3),
                "drift_ms": round(best[2] / 1e6, 3), "anchor_age_ms": round(best[3] / 1e6, 3), "anchors": n,
                "drift_k": float(f"{self.drift_max:.4g}"), "clock": "raw" if self.raw_of is not None else "host"}


# D5 3.11: the MCU clock rate verified within 1 +- this (10 x premise A3; HSI is +-0.4 %), against the host's RAW clock
# since the v3 clock change (hostclock)
RATE_UNVERIFIED, RATE_VERIFIED, RATE_OUT = "unverified", "verified", "out_of_range"
DRIFT_PREMISE = 100e-6  # premise A3: the delay bound's drift allowance floor once the rate is verified


class RateGuard:
    """The MCU clock rate checked online (docs/design/2026-11-15-d5-link-gap-mcu-time.md 3.11). An anchor of the
    delay bound is (offset, receipt ``rx``, MCU time ``m``, bound ``b``, boot): its MCU instant happened at a host
    time within ``[rx - b, rx]`` (after the acknowledged frame was written, before the receipt). Two anchors i < j
    bound the rate whatever the path delay or its asymmetry: ``r in [dm / (rx_j - w_i), dm / (w_j - rx_i)]``. The
    width is about ``(b_i + b_j) / (rx_j - rx_i)``, so the guard keeps the boot's tightest early anchor as the far
    end and waits for the baseline: verified when the range lies within ``1 +- rho_max``, out of range (for the
    rest of the boot) when it lies wholly outside, otherwise unverified. A boot change or a lost link starts over.
    The bridge arms only on a verified rate; the delay bound's drift allowance is then the range's deviation."""

    EARLY_S = 2.0  # the far end is the tightest anchor of the boot's first this-many seconds

    def __init__(self, rho_max: float = RATE_RHO_MAX) -> None:
        if not 0.0 < rho_max < 0.1:
            raise ValueError("rho_max out of range")
        self.rho_max = float(rho_max)
        self.reset()

    def reset(self) -> None:
        self.verdict = RATE_UNVERIFIED
        self._ref: tuple[int, int, int, int] | None = None  # (rx, m, b, boot)
        self._first_rx: int | None = None
        self._last: tuple[int, int, int, int] | None = None
        self.range: tuple[float, float] | None = None

    def add(self, anchor: tuple[int, int, int, int, int]) -> None:
        _off, rx, m, b, boot = anchor
        if self._ref is not None and self._ref[3] != boot:
            self.reset()
        if self._first_rx is None:
            self._first_rx = rx
        self._last = (rx, m, b, boot)
        if self._ref is None or (rx - self._first_rx <= self.EARLY_S * 1e9 and b < self._ref[2]):
            self._ref = (rx, m, b, boot)
            return
        if self.verdict == RATE_OUT:
            return
        rx_i, m_i, b_i, _ = self._ref
        dm, w_i, w_j = m - m_i, rx_i - b_i, rx - b
        if dm <= 0 or rx - w_i <= 0:
            return
        lo = dm / (rx - w_i)
        hi = dm / (w_j - rx_i) if w_j > rx_i else float("inf")
        # every pair's range holds the true rate: keep their intersection (a later loose anchor -- a stall's long
        # round trip -- never widens it); an empty intersection is a clock that did not keep one rate
        if self.range is not None:
            lo, hi = max(lo, self.range[0]), min(hi, self.range[1])
        self.range = (lo, hi)
        if lo > hi or hi < 1.0 - self.rho_max or lo > 1.0 + self.rho_max:
            self.verdict = RATE_OUT
        elif lo >= 1.0 - self.rho_max and hi <= 1.0 + self.rho_max:
            self.verdict = RATE_VERIFIED

    def drift_allowance(self, base: float) -> float:
        """The delay bound's drift allowance (D5 3.11): once verified, the measured range's own deviation from 1 --
        the true rate lies inside it, so it holds even for an HSI that happened to pass, and it narrows as the
        baseline grows (at most ``rho_max``); before, the premise A3 value ``base`` (the arm is blocked then)."""
        if self.verdict != RATE_VERIFIED or self.range is None:
            return base
        lo, hi = self.range
        return max(base, 1.0 - lo, hi - 1.0)

    def progress_s(self) -> tuple[float, float] | None:
        """(baseline so far, the baseline the newest two ends need) for the console's waiting line."""
        if self._ref is None or self._last is None:
            return None
        have = (self._last[0] - self._ref[0]) / 1e9
        need = max(self._ref[2], self._last[2]) / 1e9 / self.rho_max  # each side's error is about b / baseline
        return max(0.0, have), need


WHEEL_HELD = "wheel_held"  # a permit's word: the wheels would not turn that way (``_wheel_shuts``)
WHEEL_ANEW_M = 0.3  # from where a way was shut: another place, and another way may be looked for again
WHEEL_SOON_S = 0.08  # a wheel's stand and its current's word, where the other wheel's way ended the speed first
WHEEL_LET_GO_NS = 1_000_000_000
STILL_WINDOW_S = 0.2  # a stand before an MCU ARM: counts still over at least this much of contiguous STATEs ...
STILL_COUNTS = 2  # ... within this many counts per wheel


def clamp_duty_cap(value: float) -> float:
    """The operator's duty cap as a session applies it (plan 2.4): within DUTY_CAP_RANGE, the default when not a
    number -- the record header writes the same value (Codex impl review round 18 P2-2)."""
    lo, hi = DUTY_CAP_RANGE
    v = float(value)
    return min(hi, max(lo, v)) if math.isfinite(v) else DUTY_CAP_DEFAULT


def counts_still(samples: Sequence[Sample], p: EncoderSpeedParams, *, window_s: float = STILL_WINDOW_S,
                 tol_counts: int = STILL_COUNTS, wheels: Sequence[int] = (0, 1)) -> bool:
    """A measured stand (design 4): the newest STATEs of one boot, contiguous (no gap over ``dt_max_s``) and fault
    free, cover ``window_s`` of MCU time, and no wheel's count moved more than ``tol_counts`` over them. Not the
    encoder bound: its acceleration term (premises A1, A2) keeps it above any stand threshold by construction.
    ``wheels`` names the counts judged (L 0, R 1): DEGRADE's lowering judges only the MT readings that are ok."""
    if not samples:
        return False
    last = samples[-1].state
    # the judged wheels' own diagnostic bits and the shared gap: a fault on a wheel not judged does not block the
    # other's stand (Codex L2a-2 r3 P2-3); both wheels give _SPEED_BITS
    bits = FaultFlag.ENCODER_GAP
    for w in wheels:
        bits |= _WHEEL_SPEED_BITS[w]
    span = 0.0
    for a, b in zip(reversed(samples[:-1]), reversed(samples[1:])):
        sa, sb = a.state, b.state
        if sa.boot_id != last.boot_id or (sa.fault_flags | sb.fault_flags) & bits:
            return False
        dt = (sb.mcu_time_us - sa.mcu_time_us) / 1e6
        if not 0.0 < dt <= p.dt_max_s:
            return False
        for w, c_last, c_a in ((0, last.wheel_count_left, sa.wheel_count_left),
                               (1, last.wheel_count_right, sa.wheel_count_right)):
            if w in wheels and abs(wheel_count_delta(c_last, c_a)) > tol_counts:
                return False
        span += dt
        if span >= window_s:
            return True
    return False


START_BACK_M = 0.001  # a wheel this far back from its best progress since the stand: it is not turning the asked way
START_BACK_TOTAL_M = 0.01  # such backs of one direction, less the way made in it since: past it both ways are asked


class FromStand:
    """Whether the truck stands, or has turned only the asked way since it stood -- by the wheels' counts, which tell a
    direction the speed reading's error width (0.017-0.044 m/s about 0) cannot. The command's sign alone proves nothing
    (docs/design/2026-11-12-standing-direction-rule.md 3: a wheel's PI may turn it back), so every STATE is followed as
    it arrives, whether or not the cycle drives: a wheel over ``START_BACK_M`` back from its best progress, a gap or
    an encoder fault ends it until the next stand. The farthest back of each stretch is added up per wheel and direction, kept
    over direction changes and stands until the next arming, and ends it at ``START_BACK_TOTAL_M``; the way that wheel
    made in that direction pays it back (each stop gives 3-6 mm back at the motor: summed from the arming on, two legs
    ahead or four back ended it for a whole survey, 2026-12-25). It begins only at a measured stand with nothing nonzero in effect. In m at the motor-side encoders: the gearbox's play is in it."""

    def __init__(self, p: EncoderSpeedParams) -> None:
        self.p = p
        self.d: int | None = None  # the direction followed
        self.key: tuple | None = None  # (boot, arming) the totals are of
        self.used = {1: [0.0, 0.0], -1: [0.0, 0.0]}  # m, each wheel's
        self.good, self.back, self.last = False, [0, 0], None
        self.prog, self.best = [0, 0], [0, 0]

    def end(self) -> None:
        if self.d is not None:
            self.used[self.d] = self._owed()
        self.d, self.good, self.back = None, False, [0, 0]

    def _m(self, w: int, counts: int) -> float:
        return counts * 2.0 * math.pi * self.p.radius_m[w] / self.p.counts_per_rev[w]

    def _owed(self) -> list:
        return [max(0.0, self.used[self.d][w] + self._m(w, self.back[w] - self.best[w])) for w in (0, 1)]

    def observe(self, st) -> None:
        """Every STATE taken, in order."""
        if self.d is None:
            return
        if st.boot_id != self.last.boot_id:
            self.end()
            return
        gap_s = (st.mcu_time_us - self.last.mcu_time_us) / 1e6
        if gap_s > self.p.dt_max_s or st.fault_flags & _SPEED_BITS:
            self.good = False
        pairs = ((st.wheel_count_left, self.last.wheel_count_left), (st.wheel_count_right, self.last.wheel_count_right))
        for w, (now, was) in enumerate(pairs):
            self.prog[w] += wheel_count_delta(now, was) * self.d
            self.best[w] = max(self.best[w], self.prog[w])
            self.back[w] = max(self.back[w], self.best[w] - self.prog[w])
        self.last = st
        if max(self._m(w, self.back[w]) for w in (0, 1)) > START_BACK_M:
            self.good = False

    def ok(self, d: int, *, newest, standing: bool, arm_gen: int, commanded_mps: float) -> bool:
        """``newest``: the newest STATE taken; ``standing``: a measured stand with nothing nonzero in effect or on its
        way."""
        if self.key != (newest.boot_id, arm_gen):
            self.end()
            self.key, self.used = (newest.boot_id, arm_gen), {1: [0.0, 0.0], -1: [0.0, 0.0]}
        if self.d is not None and (d != self.d or commanded_mps * d < 0.0):
            self.end()
        if standing and not self.good:
            self.end()
            self.d, self.good, self.last = d, True, newest
            self.prog, self.best = [0, 0], [0, 0]
        return self.good and max(self._owed()) <= START_BACK_TOTAL_M


# ------------------------------------------------------------------------------------------------ the cap (design 3)
def command_cap_mps(limit_mps: float, p: EncoderSpeedParams) -> float:
    """The teleop command cap that keeps a normal command's encoder bound at or under ``limit_mps`` at the largest
    curvature, the oldest reading and the longest interval: ``(V - M - A T dk b/2) / (1 + kappa_max b/2 + dk b/2)``
    -- the outer wheel at the command plus the error width, whose curvature-change term grows with the axle speed
    (command + A T; dk the worst spread, Codex #869 r5 P2)."""
    dk_b2 = p.worst_curvature_change() * p.track_m / 2.0
    t = p.dt_max_s / 2.0 + p.max_age_s
    cap = (float(limit_mps) - p.worst_error() - p.axle_accel_mps2 * t * dk_b2) / (p.turn_factor + dk_b2)
    if not cap > 0.0:
        raise ValueError(f"no command cap fits under {limit_mps} m/s with an error width of {p.worst_error():.4f}")
    return cap


def overspeed_bound_mps(cap_mps: float, p: EncoderSpeedParams) -> float:
    """The overspeed bound a command cap needs -- ``command_cap_mps`` turned round: the encoder bound a command at
    ``cap_mps`` may read at the largest curvature, the oldest reading and the longest interval. DEGRADE manual teleop
    (user 2026-12-09: a real 0.5 m/s) commands up to the vehicle limit and stops on a bound above this, so the truck
    may run up to this bound before the overspeed stop."""
    dk_b2 = p.worst_curvature_change() * p.track_m / 2.0
    t = p.dt_max_s / 2.0 + p.max_age_s
    return float(cap_mps) * (p.turn_factor + dk_b2) + p.worst_error() + p.axle_accel_mps2 * t * dk_b2


def open_loop_vehicle(vehicle):
    """``vehicle`` as a DEGRADE session commands it: its wheels run open loop, so a wheel may be asked for what the most
    duty is (DUTY_CAP_RANGE over kff, 10 rad/s; the firmware's open_loop_wheel_rad_s), not only for the closed loop's
    wheel rate limit (8). Its calibration id and feed-forward are the file's own. A drive to a spot in such a session
    asks under 0.5 m/s, below both."""
    kff = open_loop_kff(vehicle)
    return replace(vehicle, wheel_rate_limit_rad_s=max(float(vehicle.wheel_rate_limit_rad_s), DUTY_CAP_RANGE[1] / kff),
                   wheel_kff=kff)


def vehicle_max_axle_mps(vehicle) -> float:
    """The fastest rear-axle speed a DEGRADE session's commands can ask: the open-loop wheel rate (``open_loop_vehicle``)
    on the smaller wheel, straight ahead. In a turn ``rear_drive_command`` lowers it so the outer wheel stays at it."""
    return float(open_loop_vehicle(vehicle).wheel_rate_limit_rad_s) * min(float(r) for r in vehicle.wheel_radius_m)


def hand_speed_mps(vehicle, duty_cap: float) -> float:
    """The axle speed a full stick asks for by hand in a DEGRADE session: the wheel rate limit's until the operator raises
    the duty cap over what that limit gives (0.80), then the cap's. So a stick half way gives what it gave before, and
    only a raised cap reaches further (Codex duty-full r1 P2)."""
    top = max(float(vehicle.wheel_rate_limit_rad_s), float(duty_cap) / open_loop_kff(vehicle))
    return min(top * min(float(r) for r in vehicle.wheel_radius_m), vehicle_max_axle_mps(vehicle))


def vehicle_max_wheel_mps(vehicle) -> float:
    """The fastest a wheel's rim can be asked to move in a DEGRADE session: the open-loop wheel rate on the larger wheel
    (the overspeed bound's wheel side; Codex no-cap r2 -- the radii are read per wheel)."""
    return float(open_loop_vehicle(vehicle).wheel_rate_limit_rad_s) * max(float(r) for r in vehicle.wheel_radius_m)


def vehicle_physical_wheel_mps(vehicle) -> float:
    """The fastest a wheel's rim can turn at all: the firmware's encoder bound (vehicle.yaml ``encoder_jump_limit``:
    duty 1.0 unloaded on a full battery, x 1.25) on the larger wheel."""
    return float(vehicle.enc_jump_rad_s) * max(float(r) for r in vehicle.wheel_radius_m)


def uncapped_teleop_limits(base: TeleopLimits, cap_mps: float) -> TeleopLimits:
    """DEGRADE manual teleop (user 2026-12-09, "no teleop speed cap"): every teleop speed limit set to ``cap_mps``,
    the vehicle's own maximum -- raised as well as lowered; the person's duty cap and stick set the speed."""
    names = ("video_forward_mps", "video_reverse_mps", "direct_forward_mps", "direct_reverse_mps", "loaded_mps",
             "recovery_reverse_mps")
    return replace(base, **{n: float(cap_mps) for n in names})


def teleop_speed_caps(limit_mps: float, p: EncoderSpeedParams, *, degrade: bool,
                      permit_cap_mps: float | None = None,
                      degrade_max_mps: float | None = None,
                      degrade_wheel_mps: float | None = None,
                      degrade_phys_mps: float | None = None) -> tuple[float, float]:
    """(command cap, overspeed bound) for a teleop session. Judging teleop: the bound is the vehicle limit and the
    command cap sits under it by the encoder error width (``command_cap_mps``). DEGRADE manual teleop (user
    2026-12-09: a real 0.5 m/s, the person's judgement first): the cap is the limit itself and the bound is what that
    cap needs (``overspeed_bound_mps``), never below the limit -- the truck may run up to the bound before the
    overspeed stop. A scan permit's cap (``permit_cap_mps``; an advisory-only permit gives the limit back) lowers the
    command cap in both, and in DEGRADE the bound follows the lower cap. ``degrade_max_mps`` (user 2026-12-09, "no
    teleop speed cap"): DEGRADE's cap is that instead of the limit -- the vehicle's own maximum
    (``vehicle_max_axle_mps``) -- and the bound rises with it; the limit stays the bound's floor. ``degrade_phys_mps``
    (user 2026-12-23: manual driving at the full duty must not disarm; ``vehicle_physical_wheel_mps``): with DEGRADE's
    cap at that maximum, the bound is what the wheels' physical top speed may read. The wheels run faster than the
    assumed kff says (truck 2026-12-23: duty 0.8 read 0.93-0.98 m/s with a bound of 1.284, over the 1.267 the commands
    gave), so no duty the operator can ask stops the truck for its speed. A judging permit's lower cap keeps the
    bound that follows it."""
    limit = float(limit_mps)
    if degrade:
        cap = limit if degrade_max_mps is None else float(degrade_max_mps)
    else:
        cap = command_cap_mps(limit, p)
    if permit_cap_mps is not None:
        cap = min(cap, float(permit_cap_mps))
    if not degrade:
        return cap, limit
    bound = overspeed_bound_mps(cap, p)
    if degrade_max_mps is not None:
        # the commands never ask a wheel past the wheel rate limit (rear_drive_command), so the outer wheel's
        # commanded rim speed is at most that (degrade_wheel_mps, the larger wheel) and the turn factor is not applied
        # twice: the limit plus the curvature change over the window at this cap, the error width and the
        # acceleration term (1.249 m/s at 1.0; Codex no-cap r1)
        dk_b2 = p.worst_curvature_change() * p.track_m / 2.0
        t = p.dt_max_s / 2.0 + p.max_age_s
        wheel = float(degrade_max_mps if degrade_wheel_mps is None else degrade_wheel_mps)
        bound = min(bound, wheel + cap * dk_b2 + p.worst_error() + p.axle_accel_mps2 * t * dk_b2)
        if degrade_phys_mps is not None and cap >= float(degrade_max_mps):
            bound = max(bound, overspeed_bound_mps(float(degrade_phys_mps), p))
    return cap, max(limit, bound)


def real_teleop_limits(base: TeleopLimits, cap_mps: float) -> TeleopLimits:
    """Every teleop speed limit cut to ``cap_mps`` (never raised)."""
    names = ("video_forward_mps", "video_reverse_mps", "direct_forward_mps", "direct_reverse_mps", "loaded_mps",
             "recovery_reverse_mps")
    return replace(base, **{n: min(getattr(base, n), float(cap_mps)) for n in names})


# ------------------------------------------------------------------------------------- the direction rule (design 8)
def direction_limits(limit_fn, speed: SafetySpeed, direction, cap_mps: float, commanded_mps: float, *,
                     from_stand: bool = False):
    """The core's real-truck rule (``MissionCore._direction_limits``, 4d-1), with the command still in effect given:
    every direction the measured speed may have at the bound, and the command in effect at its magnitude; the
    driving check is ``direction`` at ``cap_mps`` (none asked: every motion direction at the largest of its speeds);
    any other motion direction that does not allow its own speed stops the truck (a hold). Returns
    ``(allowed, why, hold, driving, unsure)``. Tests pin it to the core's.

    ``from_stand`` (the goto client's drive alone; ``FromStand``): the wheels' counts say the truck stands, or has
    turned only toward ``direction`` since it stood. A reading too slow to tell its direction (both) is then not
    asked the other way: with a corner beside the nose no reverse ever started (HIL 2026-12-22, 0.33-0.39 m). A
    reading that names the other way alone, or a command that way still in effect, is asked as ever."""
    motion = {}
    if speed.bound_mps > 0.0:
        for d_ in speed.directions:
            if from_stand and direction is not None and d_ != direction and len(speed.directions) > 1:
                continue
            motion[d_] = speed.bound_mps
    if commanded_mps != 0.0:
        c_ = 1 if commanded_mps > 0 else -1
        motion[c_] = max(motion.get(c_, 0.0), abs(commanded_mps))
    possible = set(motion) | ({direction} if direction is not None else set())
    if direction is not None:
        driving, cap = [direction], cap_mps
    else:
        driving = list(motion) or [speed.directions[0]]
        cap = max([cap_mps, *motion.values()])
    allowed, why = min((limit_fn(d_, cap) for d_ in driving), key=lambda r: r[0])
    hold = False
    for d_, v_ in motion.items():
        if d_ == direction:
            continue
        a_, w_ = limit_fn(d_, v_)
        if a_ < v_:
            allowed, why, hold = 0.0, (w_ if w_ != "ok" else "direction_unsure"), True
    return allowed, why, hold, driving, len(possible) > 1


def output_direction_check(limit_fn, speed: SafetySpeed, requested_mps: float, output_mps: float,
                           commanded_mps: float, *, from_stand: bool = False) -> tuple[float, str | None]:
    """Design 8 on this cycle's output: the driving direction is the operator's request (before the slew -- a slew
    still on the old command's side must not take the residual motion out of the unasked check, Codex round 3 P1),
    none when nothing is asked; the output passes only when ``direction_limits`` neither holds nor limits it below
    its magnitude. Returns (speed, why cut or None)."""
    direction = None if requested_mps == 0.0 else (1 if requested_mps > 0 else -1)
    allowed, why, hold, _drv, _uns = direction_limits(limit_fn, speed, direction, abs(output_mps), commanded_mps,
                                                   from_stand=from_stand)
    if hold or allowed < abs(output_mps):
        return 0.0, why
    return output_mps, None


# ---------------------------------------------------------------------------------------- the safety state (design 7)
# What the standalone run takes for granted without asking (lead assignment 2026-12-07, the user's 2026-11-30 principle:
# no formal check gates, no confirmation steps): the operator states nothing; the console shows these as what to look at
# before driving, and the record header lists them as assumed. The open recovery the fourth statement used to cover is
# read from the recovery record by the bridge itself (warned and shown, never a refusal).
START_GUIDANCE = ("empty_forks", "forks_clear", "lift_low")
START_GUIDANCE_TEXT = ("출발 전 눈으로 확인: 포크 비어 있음 · 포크 앞 비어 있음 · 승강 낮음 "
                       "(묻지 않고 빈 포크로 보고 시작합니다)")


def bench_safety() -> dict:
    """The standalone S6 run's safety picture: empty forks out of any pocket, no SLAM, no mission -- always, with no
    operator statement (``START_GUIDANCE``)."""
    return {"load": {"loaded": False}, "fork_in_pocket": {"value": False}, "near": None,
            "frame": {"hold": "none", "slam": False}, "mission": {"phase": "idle"}}


def real_auto_refusal(safety: dict | None) -> str | None:
    """The real truck's AUTO permit from the mission core's safety picture (plan 2026-11-18 PR 4: the real loop reads
    it at arm and every tick; a submit is refused on the same cargo state already): unknown, a field recovery still
    required, or a relocalization not yet confirmed for the generation the recovery's end asked for. None: open."""
    if not safety:
        return "state_unknown"
    if safety.get("recovery_required"):
        return "recovery_required"
    if safety.get("relocalize_required"):
        return "relocalize_required"
    return None


def enforce_real(safety: dict | None) -> dict | None:
    """The real truck's refusals put before the policy, whatever the provider gave (design 7): loaded teleop, a
    recovery still required, forks in a pocket or a recovery context (the policy would open its straight reverse;
    the real truck recovers by hand -- field recovery decision (B))."""
    if safety is None:
        return None
    s = dict(safety)
    if (s.get("load") or {}).get("loaded"):
        s["teleop_refused"] = "real_loaded"
    elif s.get("recovery_required"):
        s["teleop_refused"] = "real_recovery_required"
    elif s.get("relocalize_required"):
        # 4d-2b-2's end: the truck may have been carried away -- nothing moves before this generation's
        # relocalization (design 2026-11-19-known-pallet-start 4; the policy alone opened both)
        s["teleop_refused"] = "real_relocalize_required"
    elif (s.get("fork_in_pocket") or {}).get("value") or s.get("recovery"):
        s["teleop_refused"] = "real_in_pocket"
    return s


# ------------------------------------------------------------------------------------------------------ config file
def load_bridge_params(path: str | Path, vehicle, *, text: str | None = None) -> EncoderSpeedParams:
    """``config/real/teleop_bridge.yaml`` (strict: exactly its keys, each block with a provenance) with the vehicle's
    radii, counts per revolution, track and steering map. ``text``: the file's content already read (the caller
    hashed those bytes); None reads ``path``."""
    import yaml

    data = yaml.safe_load(Path(path).read_text(encoding="utf-8") if text is None else text)
    if not isinstance(data, dict) or set(data) != {"schema", "encoder_speed"} or data["schema"] != SCHEMA:
        raise ValueError(f"teleop bridge config must hold schema {SCHEMA!r} and encoder_speed only")
    es = data["encoder_speed"]
    keys = {"axle_accel_mps2", "max_age_s", "dt_min_s", "dt_max_s"}
    if not isinstance(es, dict) or set(es) != keys | {"provenance"}:
        raise ValueError(f"encoder_speed must hold {sorted(keys)} and provenance")
    prov = es["provenance"]
    if not isinstance(prov, dict) or not {"source", "measured"} <= set(prov):
        raise ValueError("encoder_speed.provenance needs source and measured")
    return EncoderSpeedParams(radius_m=tuple(vehicle.wheel_radius_m), counts_per_rev=tuple(vehicle.counts_per_wheel_rev),
                              track_m=vehicle.track_m, kappa_max=max(abs(k) for k in vehicle.steering.curvature_range),
                              steering=vehicle.steering,
                              steering_rate_rad_s=float(vehicle.steering_control["steering_rate_rad_s"]),
                              **{k: float(es[k]) for k in keys})


# ------------------------------------------------------------------------------------- the bridge's cycle (design 4-6)
STEP_MIN = 1024  # the session check's step: an earlier session's ACKs only step this far after 20 s of missed frames
STEP_RETRY_NS = 1_000_000_000  # a session check not passed within this is started again
MIN_LIFE_NS = 1_000_000  # a command with less life left than the link's 1 ms validity step is not followed
# A DRIVE's life from its decision, before the console's own deadlines cut it: the board holds it 100 MCU ms (D5 10:
# a 30-80 ms bridge stall keeps the arm), so the host's MONOTONIC life is the longest MONOTONIC length of those 100 MCU
# ms (hostclock v3: ~112.7 ms) -- ``valid_after_echo_ms`` turns it back into 100 MCU ms. The operator's command
# deadline and the lease stay host-clock contracts and are converted the safe way (the board never outlives them).
BOARD_LIFE_MS = 100
OUT_LIFE_NS = mono_ceil_ns(BOARD_LIFE_MS)
OUT_LIFE_REAL_S = BOARD_LIFE_MS / 1e3 / (1.0 - RATE_RHO_MAX)  # the most real time the board acts on one DRIVE
STOPPING_WAIT_NS = 1_000_000_000  # an MCU-originated STOPPING runs out before the DISARM, for at most this
IDLE, ARMING, READY, DISARMING, HELD = "idle", "arming", "ready", "disarming", "held"
LOOP_SLOW_GAP_S = 0.080  # (user 2026-12-23: 41 ms ended a survey; the board stops by itself when the commands stop) D5 3.12 (provisional, lead 2026-11-15): a cycle gap over this counts as slow ...
LOOP_SLOW_WINDOW_S = 1.0  # ... and this many of them within this window
LOOP_SLOW_COUNT = 5  # ... stop the armed truck (loop_slow, not a link loss)
SLEW_DT_MAX_S = 0.1  # the steering slew's step never takes more than this of a long gap
RECORDS_TAIL = 64

# --------------------------------------------------------------- the wall escape (standing-direction-rule design 4)
ESCAPE_MPS = 0.05  # the escape's command cap (the physical speed is watched per wheel)
ESCAPE_WHEEL_MARGIN_MPS = 0.02  # a wheel over ESCAPE_MPS + this is a STOP
ESCAPE_DISTANCE_M = 0.20  # the operating budget: per wheel cumulative absolute travel, to the stand
ESCAPE_TIME_S = 4.0
ESCAPE_END_ALLOWANCE_NS = 5_000_000  # the end's zero from its decision to the board (queue, write, USB)
ESCAPE_END_STALL_S = 0.08  # D5 10: a bridge stall up to 80 ms keeps the arm -- the escape's end allows one too
ESCAPE_BRAKE_MIN_MPS2 = 0.3  # b_min: provisional, set by S5's stop measurement (plan's provisional table)
ESCAPE_REVERSE_COUNTS = 3  # back from a wheel's best progress; re-set only from S6's count jitter (with a mm cap)
ESCAPE_YAW_RAD_S = 0.02
ESCAPE_SETTLE_S = 5.0  # the travel after an end is followed this long at most for the record


def escape_stop_reach_m(travel_m: float, reading: EncoderReading, p: EncoderSpeedParams, *, cycle_s: float) -> float:
    """Design 4.3 (5th ed.): the travel so far plus the farthest the truck may still go once a stop is decided --
    ``v T + A T^2 / 2 + (v + A T)^2 / (2 b_min)``, with ``v = max_w(|v_w| + e_w)`` (the safety bound, never signed),
    ``A`` premise A1's wheel acceleration and ``T`` the reading's age (its delay included), a cycle and a DRIVE's
    life."""
    if reading.wheel_mps is not None and reading.wheel_err is not None:
        v = max(abs(w) + e for w, e in zip(reading.wheel_mps, reading.wheel_err))
    else:
        v = reading.speed.bound_mps
    a = p.wheel_accel_mps2
    t = (reading.age_s or 0.0) + cycle_s + OUT_LIFE_REAL_S
    return travel_m + v * t + 0.5 * a * t * t + (v + a * t) ** 2 / (2.0 * ESCAPE_BRAKE_MIN_MPS2)


def kth_raw_zero(samples, axis: int) -> bool:
    """The absolute axis ``axis`` (0 steering, 1 lift) is invalid on frames that arrive and pass the CRC: the board
    takes a 0x0000 as a stuck-low MISO unless the last trusted angle was next to raw 0 (firmware abs_axis.h), so this is
    a sensor reading raw 0 since boot (or stuck low) -- turning the axis a little by hand clears it. Two adjacent
    STATEs of one boot: the frame counter rose, the CRC error counter did not, the sensor-invalid flag is up."""
    if len(samples) < 2:
        return False
    a, b = samples[-2].state, samples[-1].state
    flag = FaultFlag.STEER_SENSOR_INVALID if axis == 0 else FaultFlag.LIFT_SENSOR_INVALID
    if a.boot_id != b.boot_id or not b.fault_flags & flag:
        return False
    return kth_counter_delta(b.kth_frames[axis], a.kth_frames[axis]) > 0 \
        and kth_counter_delta(b.kth_crc_errors[axis], a.kth_crc_errors[axis]) == 0


class TeleopBridge:
    """One cycle of the S6 bridge (design 5, step 2): read the encoder speed, run the arbiter through ``link``, keep
    the MCU authorization paired with the arbiter's ``arm_gen`` and put this cycle's DRIVE (or none) on the port.
    The caller receives before and transmits after (design 5, steps 1 and 3), and feeds every STATE received to
    ``samples`` (a log tap on the host, as the bring-up tools do).

    ``floor_permit(curvatures, direction, check_speed) -> (limit, reason)`` is the obstacle layer's (the CLI's has no
    scan source: always 0); ``safety_provider(now_mono) -> dict | None`` the safety picture (``bench_safety`` here,
    the mission core's ``safety_state`` in 4e-2) -- the real truck's refusals are put on it here (``enforce_real``)."""

    def __init__(self, *, link, host, port, kinematics, params: EncoderSpeedParams, limit_mps: float, floor_permit,
                 safety_provider, cycle_s: float = 0.02, samples_max: int = 64,
                 rate_rho: float = RATE_RHO_MAX, safety_watch=None, parts: TeleopParts | None = None,
                 kff: float | None = None, duty_cap: float = DUTY_CAP_DEFAULT, start_duty: float = 0.0,
                 obstacle_advisory: bool = False, survey_advisory: bool = False,
                 lift_ends: tuple[float, float] = (LIFT_JOG_LO_M, LIFT_JOG_HI_M),
                 lift_lower_calibration: int | None = None, lift_press=None, raw_of=None, handover=None) -> None:
        self.link, self.arbiter = link, link.a
        # the console hub's hand-over gate (handover_gate; plan 2026-12-10-console-hub 3): a hub-started session holds
        # every ARM -- the DEGRADE exception included -- and its automatic DISARM until its own connection saw a stand
        self.handover = handover
        self.host, self.port, self.kin, self.params = host, port, kinematics, params
        self.limit_mps = float(limit_mps)
        self.floor_permit, self.safety_provider = floor_permit, safety_provider
        self.cycle_s = float(cycle_s)
        self.samples: list[Sample] = []
        self.samples_max = int(samples_max)
        self.rx_count = 0  # every STATE taken into ``samples``, numbered: the escape's cursor (one read shares a time)
        self.delays = DelayBound(raw_of=raw_of)  # raw_of: the link's PairClock lookup (hostclock, v3)
        self.rate = RateGuard(rate_rho)
        self._rate_seen = RATE_UNVERIFIED
        self._last_anchor = None
        self._last_cycle_ns: int | None = None
        self.gap_s: float | None = None  # the real time since the previous cycle (D5 3.12)
        self._slow_cycles: deque = deque()  # cycle starts whose gap exceeded LOOP_SLOW_GAP_S (D5 3.12)
        # the count that stops the armed truck; the operating value is LOOP_SLOW_COUNT -- only a harness that is not
        # itself real time (the end-to-end tests under a loaded CI node) raises it
        self.loop_slow_count = LOOP_SLOW_COUNT
        self._newest_mcu: dict[int, int] = {}
        self.dropped_old = 0
        self._disconnects_seen = 0
        self._link_counts = (0, 0)
        self._step_b: int | None = None
        self._step_since = 0
        self.last_ping_ns: int | None = None
        self.phase = IDLE
        self.bound_gen: int | None = None  # the arbiter arm_gen the MCU authorization belongs to
        self.used_gens: set[int] = set()  # arm_gens an MCU ARM was asked for (once each, never again)
        self.seen_control_gen = self.arbiter.control_gen
        self.q_cmd: float | None = None  # the steering command the slew runs from
        self.holding = True  # the steering is held (not following the teleop curvature)
        self.last_cmd: tuple[float, int] = (0.0, 0)  # (speed, expiry ns) of the last DRIVE queued
        self.mcu_wait: dict | None = None  # an MCU-originated STOPPING: {"control_gen", "until_ns"}
        # a stop that lifts by itself (``_pause``): {"why", "ns", "faults"} until the board is armed again; then what it
        # was, for the console's top line: {"why", "ns"}
        self.paused: dict | None = None
        self.resumed: dict | None = None
        self.hold_for: str | None = None  # the bridge's: stand, disarmed, for this until it says None (the goto's page away)
        self.arbiter.unpowered = self._outputs_off
        # teleop console (e) design 4: the MCU's own expiry at a video deadline is the arbiter's stale_video -- the
        # DRIVEs whose life the video deadline cut (wire seq -> (boot, arm_gen)), the faults the armed MCU already
        # showed, and the braking being waited out ({"boot", "arm_gen", "faults", "until_ns"})
        self._video_cut: OrderedDict = OrderedDict()
        self._armed_faults = 0
        self.video_brake: dict | None = None
        self._urgent = False  # this cycle took a higher-priority stop than an MCU STOPPING
        self.reading: EncoderReading | None = None
        # the newest cycle records only (a debugging tail): the record file is the bridge's RecordWriter (D5 (나): an
        # unbounded list grew by 50 rows a second for the whole run)
        self.records: deque = deque(maxlen=RECORDS_TAIL)
        # the wall escape (standing-direction-rule design 4): the current offer, the approval waiting to start, the
        # escape running, every step's record; the arbiter takes escape_approve only through this handler
        self.offer: dict | None = None
        self._approved: int | None = None
        self.escape: dict | None = None
        self.escape_log: list[dict] = []
        self._events_out: list[dict] = []  # logged since the last cycle record (the JSONL and the console's events)
        self._tail: dict | None = None  # an ended escape's travel followed to the stand or the hand-over
        self._offer_ids = itertools.count(secrets.randbelow(1 << 20) + 1)
        self.arbiter.escape = self.approve_escape
        # the real truck's safety watch (docs/design/2026-11-16-real-safety-watch.md): None = off
        self.watch = safety_watch
        self._watch_rx: int | None = None  # the STATE receipt the watch last judged
        # a STATE accepted since the last watch step reported its current sense invalid (Codex impl r1 #2: the watch
        # judges the newest STATE only; an older one of the same cycle still resets the current hold)
        self._cs_invalid_seen = False
        self._wheel_target: tuple[tuple[float, float], int] = ((0.0, 0.0), 0)  # last queued DRIVE's wheels, expiry
        # teleop degraded parts (docs/plans/2026-12-04-teleop-degraded-parts.md): None = the session as before
        self.parts = parts
        self.degrade = parts is not None
        # DEGRADE only (user 2026-12-08: in manual teleop the person's judgement first): a judged obstacle below the
        # cap is shown (advisory:<why>), never cut; off keeps plan 2.6/2.8 (the obstacle stops, a later unjudgeable
        # permit halves the cap)
        self.obstacle_advisory = bool(obstacle_advisory) and self.degrade
        # a survey a person drives (truck day 2026-12-21: unseen cells held the truck both ways): the same rule outside
        # DEGRADE -- a judged obstacle is shown, the command cap stays; what cannot be judged still holds at 0
        self.survey_advisory = bool(survey_advisory) and not self.degrade
        self._advisories: dict[int, tuple[int | None, str]] = {}  # direction -> (cycle, reason) shown, not obeyed
        # drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D6): True while the goto client drives -- the floor
        # permit is obeyed as it answers (no advisory, an unjudgeable permit is 0); the bridge sets it each cycle
        self.strict = False
        self.unattended = False  # the explorer holds the lease: nobody presses an escape (``_stood``)
        self.from_stand = FromStand(params)  # the goto's drive: which way the wheels turned since the truck stood
        # drive to a spot (plan D6): (q -> (k_lo, k_hi)) the curvatures the wheels may hold behind the loose steering
        # link; its band joins both permit checks' arcs. Set by the bridge with --drive-map only.
        self.link_band = None
        # steer_link.WheelSplit: the rear wheels' speeds split for the turn the measured steering makes. The bridge sets
        # it; closed-loop sessions only (a DEGRADE session's open-loop duties do not work against each other)
        self.wheel_split = None
        self._split_k: float | None = None  # this cycle's, None: the command's own curvature
        if self.degrade and not (isinstance(kff, (int, float)) and math.isfinite(kff) and kff > 0):
            raise ValueError("a DEGRADE session needs the board's kff")
        self.kff = None if kff is None else float(kff)
        if not (isinstance(start_duty, (int, float)) and math.isfinite(start_duty) and 0.0 <= start_duty < 1.0):
            raise ValueError("start_duty must be in [0, 1)")
        self.start_duty = float(start_duty)  # DEGRADE's creep floor (lead 2026-12-07); 0: none
        self._steer_best: tuple[float, int] | None = None  # (smallest error, when) while above the creep threshold
        self._steer_warned = False
        self._duty_over: int | None = None  # since when the board's applied duty is over what was sent (host ns)
        self._duty_over_warned: tuple | None = None  # the arming (boot-free arm_gen) already warned
        self._sent_tops: list[tuple[int, float]] = []  # (host ns, largest |wheel target|) of the DRIVEs sent
        self.mt = MtTracker(parts.config) if self.degrade else None
        # a wheel that falls behind while the goto client drives open loop gets a little more duty
        # (docs/plans/2026-12-23-wheel-stall-assist.md)
        self._asked_mps = 0.0  # this cycle's request before the slew
        self.wheel_shut = 0  # the way (1, -1) shut for wheels that would not turn, until the goto lets go of it (``_wheel_shuts``)
        self._shut_at: tuple | None = None  # (boot, counts) where one was shut last
        self._let_go_ns: int | None = None  # nothing asked that way since
        self.assist = None if not self.degrade else WheelAssist(
            kff=self.kff, radius_m=params.radius_m, counts_per_rev=params.counts_per_rev,
            duty_sign=parts.config.duty_sign)
        self.part_off = {"steering": False, "lift": False, "mt_left": False, "mt_right": False, "lidar": False}
        # hardware-day review item 6: R1/L1 lift on the real truck, DEGRADE sessions only (teleop_lift.py)
        self.lift_jog = TeleopLiftJog(*lift_ends) if self.degrade else None
        self._lift_why: str | None = "not_armed"  # this cycle's reason no press may jog (None: a press may)
        self._lift_step: LiftStep | None = None
        # lift L2a-2 (plan 3): L1 lowers a multi-turn lift its sensor cut, open loop, only on a board that reports this
        # short calibration id and whose product string names a multi-turn image (``lift_lower_board``, set by the
        # bridge from the link's opening); None: this session never lowers
        self.lift_lower_calibration = lift_lower_calibration
        self.lift_lower_board = False
        # lift by drive time (docs/plans/2026-12-17-lift-by-drive-time.md 3): a board that names ``ol=1`` raises (R1)
        # and lowers (L1) a lift its sensor cut, multi-turn or not, at the duties ``lift_press()`` gives -- read again
        # at every arming, so the operator's next try needs no restart
        self.lift_open_board: bool | None = None  # None: no board has named its image yet (the link opens with the start)
        self._press_source = lift_press
        self.lift_press = LiftPress() if lift_press is None else lift_press()
        self._press_arm: tuple | None = None
        self._press_dir = 0  # the way of the press in force: +1 R1, -1 L1
        self._press_from_ns = 0  # when it began (its soft start)
        self._raise_why: str | None = "not_armed"
        self._lower_frames: list = []  # the lowering DRIVEs queued in this press: dropped when it ends
        self._lower_why: str | None = "unsupported"
        # a press that ended while L1 stayed down (a stop, a blocker, R1 alongside, lift off -> on) does not start again
        # until the console reports the lift input released (Codex L2a-2 r1 P1-2): the board restarts on any DRIVE
        # without the bit, so the host never lets a held L1 resume
        self._lower_active = False
        self._lower_need_release = False
        self._lower_need_msg = None  # the (arm_gen, teleop_seq) when the need was set: only a later release counts
        self.duty_cap = clamp_duty_cap(duty_cap)  # the start's cap: nothing made yet to cut
        self._obstacle_zero: dict[int, str] = {}  # per direction, the layer's last zero reason (plan 2.8)
        self._latch: dict[int, str] = {}  # per direction, the obstacle zero an unjudgeable permit followed
        self._lift_cut: tuple[int, int] | None = None  # (boot, arm_gen) of the arming whose lift KTH was cut
        self._permit_last: str | None = None
        self.permit_events: list[dict] = []  # transitions for the record (drained by the cycle)
        # per direction, a latch's transition waiting for the board's first nonzero duty: {"event", "seq"} -- seq the
        # first nonzero DRIVE in that direction made after it (Codex impl review round 13 P2-5: both directions may
        # latch in one cycle)
        self._first_duty: dict[int, dict] = {}
        self._out_kappa = 0.0  # the curvature of the last nonzero DRIVE (the shown permit's cap)
        self._out_dir = 1  # its direction (forward before any; the console's cap, Codex impl review round 26 P2-1)
        self._out_moving = False  # the last DRIVE queued was nonzero (a zero after it cuts what is pending, round 28)
        self._dir_cut = None  # this cycle's output held at 0 by the asked direction's permit (round 28 P2-2)
        self._perm_lim = None  # this cycle's arbiter permit limit (round 29 P1-1)
        # the arcs (lowest, highest curvature) this cycle's permit was judged over in the output's direction: a
        # DRIVE whose own arcs reach past them is not covered (Codex impl review round 33 P1-1)
        self._perm_arcs: tuple | None = None
        self._held_zeros: deque = deque(maxlen=8)  # the zero frames held cycles queued (kept by later cuts)
        # the arbiter's (control_gen, arm_gen, armed) the last DRIVE was made under: a DEGRADE cycle that finds them
        # changed cuts what is still on its way (Codex impl review round 12 P1-1)
        self._made_under: tuple | None = None
        # the nonzero DRIVEs made lately with their largest wheel target: a lowered cap cuts the ones over it
        self._made_nonzero: deque = deque(maxlen=32)  # (Outgoing, top wheel rate, axle speed)
        self._fd_rx = 0  # the receive number up to which the STATEs were checked for a latch's first duty
        # every DRIVE made lately: (Outgoing, made under, signed axle speed, top wheel rate, curvature) -- the send
        # gate's record of what each frame is (lead 2026-12-05)
        self._made_all: deque = deque(maxlen=64)
        # the board's own direction: the sign of the duty its STATEs report applied, and the MCU time its applied duty
        # went to 0 (a reversal waits REVERSE_HOLD_S of the board's zero, Codex impl review round 31 P1-1)
        self._board_dir = 0
        self._board_zero_us: tuple | None = None  # (boot id, MCU time)
        self._board_hold = False
        # the seq of the last nonzero DRIVE the gate let through: the board may have applied it, so a STATE naming an
        # earlier receipt says nothing of the board's direction (Codex impl review round 33 P1-2)
        self._zero_after_seq: int | None = None
        # per nonzero DRIVE let through, the board's (direction, zero) before it first passed: asked again while it
        # is written, its reversal is judged on those, not on the direction it set itself (lead 2026-12-05)
        self._pass_base: dict = {}
        self._speed_valid = False  # the last cycle's speed reading was valid (measured)
        if self.degrade:
            host.drive_gate = self._drive_gate

    # ------------------------------------------------------------------ inputs
    def add_sample(self, sample: Sample) -> None:
        """A STATE the host accepted. The host forgets its last STATE on a disconnect, so after a reconnect it can
        accept an older one; the bridge keeps each boot's newest MCU time across reconnects and drops anything not
        newer (Codex re-review 7 P2: a 200 ms regression read as fresh) -- the session check's order argument rests
        on it."""
        st = sample.state
        newest = self._newest_mcu.get(st.boot_id)
        if newest is not None and st.mcu_time_us <= newest:
            self.dropped_old += 1
            return
        self._newest_mcu[st.boot_id] = st.mcu_time_us
        if self.handover is not None:
            self.handover.on_state(int(sample.host_ns), st)
        self.delays.add(sample)
        if self.delays.last_anchor is not self._last_anchor:
            self._last_anchor = self.delays.last_anchor
            self.rate.add(self._last_anchor)
            # verified: the measured range's deviation, at least premise A3 (as before the RAW clock); unverified: the
            # base, which on RAW is the guard's own bound (the arm is blocked then)
            self.delays.drift_max = (self.rate.drift_allowance(DRIFT_PREMISE) if self.rate.verdict == RATE_VERIFIED
                                     else self.delays.base_drift)
        self.samples.append(sample)
        self.rx_count += 1
        self.from_stand.observe(st)
        if self.mt is not None:
            self._board_duty(st)
            self.mt.on_state(st)  # before its counts reach any odometry (plan 2.6's order)
            self.assist.on_state(st)
            self.mt.held = tuple(self.assist.stalled())
            if st.mode == Mode.ARMED and st.fault_flags & FaultFlag.LIFT_SENSOR_INVALID:
                self._lift_cut = (st.boot_id, st.arm_gen)  # the firmware keeps the axis cut for this arming (1.3)
        if self.lift_jog is not None:
            self.lift_jog.arming((st.boot_id, st.arm_gen) if st.mode == Mode.ARMED else None)
            if st.mode == Mode.ARMED:
                self._read_press((st.boot_id, st.arm_gen))
            self.lift_jog.observe(st)

    # ------------------------------------------------------------------ the host's freshness source (D5 3.3a)
    def delay_s(self, state, rx_ns: int) -> float | None:
        """The delay bound of a STATE about to be accepted (from anchors earlier STATEs made)."""
        return self.delays.delay_s(Sample(rx_ns, state))

    def delay_terms(self, state, rx_ns: int) -> dict | None:
        """What ``delay_s(state, rx_ns)`` is made of, from the same anchors (diagnostics for a stale's record)."""
        return self.delays.terms(Sample(rx_ns, state))

    def rate_verified(self) -> bool:
        return self.rate.verdict == RATE_VERIFIED

    def rate_bound(self) -> float:
        return self.rate.rho_max

    def _elapsed_scale(self) -> float:
        """The receipt age's real-time factor: the link's PairClock stamps may come from a slewed MONOTONIC clock."""
        return ELAPSED_SCALE if self.delays.raw_of is not None else 1.0

    def on_disconnect(self) -> None:
        """The host lost the device: no anchor or rate verdict of the old link survives into the new one (D5 3.10:
        the first read after a reopen comes before the cycle's own restart check)."""
        self.delays.restart_check()
        self.delays.drift_max = self.delays.base_drift
        self.rate.reset()
        self._last_anchor = None
        self._step_b = None

    def frame_written(self, seq: int, write_ns: int) -> None:
        """Every frame the link wrote (the host's log): the round-trip anchors' start times."""
        self.delays.written(seq, write_ns)
        if len(self.samples) > self.samples_max:
            del self.samples[: len(self.samples) - self.samples_max]

    def _steering_ok(self, q: float) -> bool:
        return self.kin.cfg.steering.curvature(q) is not None

    # ------------------------------------------------------------------ teleop degraded parts
    def set_duty_cap(self, value: float) -> float:
        """The operator's open-loop duty cap (plan 2.4), clamped to DUTY_CAP_RANGE; no confirmation step."""
        old, self.duty_cap = self.duty_cap, clamp_duty_cap(value)
        if self.degrade and self.duty_cap < old:
            # with no delay (plan 2.4): a nonzero DRIVE made under the old cap never reaches the board after it --
            # queued or being written (Codex impl review round 13 P1-2); this cycle's output is under the new one
            self._cut_cap(self._last_cycle_ns or 0)
        return self.duty_cap

    def set_part_off(self, part: str, off: bool) -> None:
        """The operator's off per part (plan 2.7): steering and lift go out with the next ARM, an MT at once (host
        side only: a DEGRADE arming does not control with them), the LiDAR at once (host side: the floor permit reads
        as no scan, the operator's cap -- hardware-day review item 20)."""
        if part not in self.part_off:
            raise ValueError(f"unknown part {part!r}")
        if part == "lift" and self.part_off[part] and not off and self.lift_jog is not None:
            # a held R1/L1 does not start the lift the moment it comes back; a teleop message already waiting in the
            # link (queued before this request) is not the release either (Codex impl r3). Set before the part goes
            # on, so a failure here leaves the lift off
            a = self.arbiter
            pending = [(m.get("arm_gen"), m.get("seq")) for m in self.link.pending_latest("teleop")
                       if m.get("arm_gen") == a.arm_gen and isinstance(m.get("seq"), int)]
            self.lift_jog.part_back_on(max(pending) if pending else None)
        self.part_off[part] = bool(off)
        if self.mt is not None:
            self.mt.set_off((self.part_off["mt_left"], self.part_off["mt_right"]))

    def _arm_flags(self) -> int:
        return ARM_DEGRADE | (ARM_STEER_OFF if self.part_off["steering"] else 0) \
            | (ARM_LIFT_OFF if self.part_off["lift"] else 0)

    def _steering_unknown(self) -> bool:
        """DEGRADE: the steering is cut or off in this arming (the host sends 0 for it). The operator's off goes with
        the next ARM (plan 2.7): it does not change the arming that is driving (Codex impl review P1-4)."""
        return self.host.steering_zeroed

    def _degrade_reading(self, reading: EncoderReading) -> EncoderReading:
        """Plan 2.2: a freshness failure stays what it was (a stop); a speed both MT readings stand behind stays
        measured; anything else is unmeasured -- the judged speed is the invalid one (bound 0, both directions), and
        one ok wheel's speed goes to ``estimate`` for the display only."""
        if reading.reason in FRESHNESS_REASONS or (reading.speed.valid and self.mt.measured()):
            return reading
        st = self.samples[-1].state if self.samples else None
        q = None if st is None else float(st.steering_rad)
        known = q is not None and math.isfinite(q) and self._steering_ok(q) and not self._steering_unknown()
        w = self.mt.single()
        est = None
        if w is not None:
            v = wheel_speed_estimate(self.samples, self.params, w)
            est = None if v is None else {"wheel": w, "mps": v}
        return EncoderReading(replace(_INVALID, age_s=reading.age_s), None, UNMEASURED, age_s=reading.age_s,
                              steering_rad=q if known else 0.0, steering_known=known, estimate=est, cause=reading.reason)

    def _cap_axle_mps(self, direction: int = 1, kappa: float = 0.0) -> float:
        """The axle speed allowed in ``direction`` at curvature ``kappa`` (straight ahead by default): the effective
        cap -- the operator's duty cap (kff x the fastest wheel's rate <= cap) or the teleop command cap, the lower --
        halved while latched (plan 2.8: half the effective cap, Codex impl review P1-5; the turn's outer wheel,
        round 4 P2-2)."""
        per = None
        if kappa:
            ref = self.kin.command(0.01 * direction, float(kappa))  # small: never clipped at the wheel limit
            if not isinstance(ref, DriveRefusal) and ref.speed_mps:
                # the fastest wheel's rate per m/s of axle speed
                per = max(abs(float(w)) for w in ref.wheel_rates_rad_s) / abs(float(ref.speed_mps))
        duty_mps = self.duty_cap / self.kff * min(self.params.radius_m) if not per else self.duty_cap / self.kff / per
        return min(duty_mps, self._teleop_cap_mps(direction)) * self._cap_factor()

    def _teleop_cap_mps(self, direction: int) -> float:
        lim = self.arbiter.config.teleop_limits
        return float(lim.direct_forward_mps if direction > 0 else lim.direct_reverse_mps)

    def _cap_factor(self) -> float:
        return LATCH_CAP_FACTOR if self._latch else 1.0

    def _input_released(self) -> bool:
        """Only the console's own report of the controls let go ends the latch: no command (a disarm in between)
        says nothing of the keys (Codex impl review P1-5)."""
        t = self.arbiter.teleop
        # a release report replaced by the next press within one cycle is not seen: the console sends at most every
        # 33 ms against the 20 ms cycle, and the halved cap then stays to the next release -- the safe side (Codex
        # impl review round 18 P2-1, argued; the channel merge tried in round 19 let an expired report end the latch)
        return t is not None and t.get("drive_input_released") is True

    def _permit(self, curvatures, direction, check_speed):
        """The floor permit as the session reads it: unchanged without DEGRADE (a hand-driven survey shows a judged
        obstacle instead of obeying it, ``survey_advisory``); in DEGRADE (plan 2.6, 2.8) a permit
        that cannot be judged gives the operator's cap -- half of it, and the obstacle's reason kept, when it
        follows a layer zero in that direction while the same drive input is still held."""
        if self.link_band is not None:
            curvatures = self._link_arcs(curvatures)
        lim, why = self.floor_permit(curvatures, direction, check_speed)
        if self.degrade and self.part_off["lidar"] and why not in STOPS_ABOVE_CAP:
            # the scan's judgement is left out: no scan source (the latch rules hold); the stops above the cap stay
            # (Codex item 20 r1 P2-2)
            lim, why = 0.0, "lidar_off"
        if self.strict:
            self._advisories.pop(direction, None)
            if self.wheel_shut == direction:
                lim, why = 0.0, WHEEL_HELD
            self._permit_last = why
            return lim, why
        if not self.degrade:
            if not self.survey_advisory:
                return lim, why
            # the command cap, and never under the speed a motion check asks at (a residual motion's bound is above it)
            need = max(self._teleop_cap_mps(direction), float(check_speed))
            self._advisories.pop(direction, None)
            self._permit_last = why
            if lim >= need or not (why == "ok" or why in SURVEY_SHOWN):
                return lim, why
            if why != "ok":  # a clear layer's own slow-down: nothing to show, as in DEGRADE
                self._permit_last = f"advisory:{why}"
                self._advisories[direction] = (self._last_cycle_ns, why)
            return need, self._permit_last
        released = self._input_released()
        if released:
            self._latch.clear()
            self._obstacle_zero.clear()
        if why in STOPS_ABOVE_CAP:
            self._permit_last = why
            return lim, why  # above the cap in priority; an obstacle remembered stays remembered
        if unjudgeable(why):
            ob = self._obstacle_zero.get(direction)
            if ob is not None and direction not in self._latch and not released:
                self._latch[direction] = ob
                event = {"kind": "lidar_unjudgeable", "direction": direction, "from": ob, "to": why,
                         "cap_factor": LATCH_CAP_FACTOR}
                self.permit_events.append(event)
                self._first_duty[direction] = {"event": event, "seq": None}  # followed by the duty applied (P2-4)
                # a DRIVE made before the latch never goes out after it (Codex impl review round 4 P1-2): this
                # cycle's output queues one under the halved cap
                self._cut_pending(self._last_cycle_ns or 0, "latch")
            self._permit_last = f"unjudgeable:{why}" + (f":after:{self._latch[direction]}"
                                                         if direction in self._latch else "")
            # the cap bounds the output at the wheels (_submit); a permit that cannot judge never cuts a motion check
            # below its own speed -- a stand's speed bound above the halved cap would hold the truck at 0 for good
            # (Codex impl review round 2 P1-2)
            return max(self._cap_axle_mps(direction), float(check_speed)), self._permit_last
        # user 2026-12-08: in manual teleop (DEGRADE) the person's judgement comes first -- a judged obstacle is shown
        # (advisory:<why>) but never cuts the operator's cap; the stops above the cap and the MCU's own stops stay
        if self.obstacle_advisory and why == "ok" and lim < self._cap_axle_mps(direction):
            # a clear layer's own slow-down is the person's to judge too (lead 2026-12-09: DEGRADE keeps 0.5 m/s);
            # nothing to show
            self._latch.pop(direction, None)
            self._obstacle_zero.pop(direction, None)
            self._advisories.pop(direction, None)
            self._permit_last = why
            return max(self._cap_axle_mps(direction), float(check_speed)), why
        if self.obstacle_advisory and why in OBSTACLE_REASONS and lim < self._cap_axle_mps(direction):
            self._latch.pop(direction, None)
            self._obstacle_zero.pop(direction, None)
            self._permit_last = f"advisory:{why}"
            # per direction and cycle: a check of the other direction this cycle must not hide it (Codex P2)
            self._advisories[direction] = (self._last_cycle_ns, why)
            return max(self._cap_axle_mps(direction), float(check_speed)), self._permit_last
        self._advisories.pop(direction, None)
        self._latch.pop(direction, None)
        if lim <= 0.0 and not released:
            # an obstacle zero belongs to the input held while it is seen: with the controls let go there is none
            # (Codex impl review round 2 P2-3)
            self._obstacle_zero[direction] = why
        else:
            self._obstacle_zero.pop(direction, None)
        self._permit_last = why
        return lim, why

    def advisory_now(self) -> str | None:
        """An obstacle this cycle's permits only showed (any direction checked), or None."""
        for _d, (cyc, why) in sorted(self._advisories.items()):
            if cyc == self._last_cycle_ns:
                return why
        return None

    def permit_view(self) -> dict:
        return {"reason": self._permit_last, "latched": {str(d): r for d, r in self._latch.items()},
                "cap_mps": None if not self.degrade else self._cap_axle_mps(),
                "duty_now": None if not self.degrade else (0.0 if self._stopped_above() else self._duty_now()),
                "duty_turning": None if not self.degrade else self._duty_at_turn(),
                "stopped": None if not self.degrade else self._stopped_above()}

    def cap_note(self) -> str:
        """The cap line of the session's notes (plan 2.7, 2.8; the console's parts.js capView reads the same view): the
        operator's cap; while something holds the output at 0, that; while latched, the halved duty in force."""
        v = self.permit_view()
        text = f"개루프(DEGRADE) · duty 상한 {self.duty_cap:.2f}"
        if v["stopped"]:
            return text + f" → 지금 0({STOP_NOTES.get(v['stopped'], v['stopped'])})"
        if self._latch:
            return text + f" → 지금 {v['duty_now']:.2f}(장애물 정지 해제 · 현재 키 입력으로 주행 가능)"
        return text

    def _stopped_above(self) -> str | None:
        """What holds the output at 0 while any latch is kept (the console then shows no duty in force): a STOP
        ("stop"), no arming ("disarmed") or a permit above the cap in priority (plan 2.6) -- its reason (Codex impl
        review round 26 P2-2, round 27 P2-2)."""
        a = self.arbiter
        if a.mode == "STOPPED":
            return "stop"
        if not a.armed:
            return "disarmed"
        if self._permit_last in STOPS_ABOVE_CAP:
            return self._permit_last
        # the asked direction's permit cut this cycle's output to 0 -- a latch the other way says nothing of it
        # (Codex impl review round 28 P2-2)
        if self._dir_cut is not None:
            return "blocked"
        # the open-loop direction change waits REVERSE_HOLD_S at 0 (round 29 P2-3) -- once the old direction's output
        # has slowed to 0 (round 30 P2-2)
        waiting = getattr(a.drive, "reverse_wait", False) or self._board_hold
        return "reverse_wait" if waiting and not self._out_moving else None

    def _cut_pending(self, now_ns: int, why: str) -> None:
        """The DRIVEs made before this cycle never reach the board: the queued ones dropped, the one the adapter is
        writing voided -- abandoned with the poison (Codex impl review rounds 4, 6, 7); the arming zero goes on. At
        the latch only the nonzero ones (a zero is under any cap); at a boundary every one (round 12 P1-2: a zero-wheel
        DRIVE of the old control may still turn the steering); in a held cycle every DRIVE but the zeros held cycles
        made, by identity (round 8 P1-1: kept across held cycles; round 9 P1-3: a zero-wheel DRIVE may turn the
        steering; round 10 P1-1: a seq comes round)."""
        self._out_moving = False  # what was pending is cut here; the next zero needs no second cut
        if why in ("motion_held", "boundary"):
            keep = tuple(self._held_zeros) if why == "motion_held" else ()
            self.host.drop_frames(("DRIVE",), why, keep_arming_zero=True, keep=keep)
            self.host.void_inflight_drive(int(now_ns), why, keep=keep)
        else:
            self.host.drop_frames(("DRIVE",), why, keep_arming_zero=True, nonzero_only=True)
            self.host.void_inflight_drive(int(now_ns), why)

    def _cut_cap(self, now_ns: int) -> None:
        """A lowered cap (plan 2.4, no delay): the nonzero DRIVEs made over it go -- queued and in flight; the ones
        already under it go on (Codex impl review round 13 P1-2, round 14 P1-1: a needless void spends the link's
        room on the poison). The halved cap of a latch applies to both sides of the comparison alike."""
        lim = self.duty_cap / self.kff * self._cap_factor() + 1e-9
        over = tuple(o for o, top, _v in self._made_nonzero if top > lim)
        if over:
            self.host.drop_frames(("DRIVE",), "duty_cap", keep_arming_zero=True, only=over)
            self.host.void_inflight_drive(int(now_ns), "duty_cap", only=over)

    def _duty_after_latch(self, st, direction: int) -> bool:
        """The STATE shows a duty the board applied from a DRIVE made after the latch (its last received frame
        reached that one) and in the latch's direction (Codex impl review round 3 P2-4): the duty in hand when the
        latch formed -- a reverse braking before a forward press -- is not its first."""
        seq = self._first_duty[direction]["seq"]
        if seq is None or (int(st.last_rx_seq) - seq) & 0xFFFF >= 0x8000:
            return False
        sign = self.parts.config.duty_sign
        signed = [st.duty_e4[w] * sign[w] for w in (0, 1) if st.duty_e4[w]]
        return bool(signed) and all(d * direction > 0 for d in signed)

    def shown_permit(self, permit: dict | None) -> dict | None:
        """The state message's permit as the console shows it (Codex impl review round 3 P2-3): while the floor
        permit cannot be judged its limit passes the motion check at that motion's speed, so the console gets what
        the wheels may get -- the effective cap in the asked direction, halved while latched. Otherwise as given."""
        if permit is None or not self.degrade or not str(self._permit_last or "").startswith("unjudgeable"):
            return permit
        t = self.arbiter.teleop
        direction = -1 if t is not None and float(t.get("speed_ratio") or 0.0) < 0 else 1
        lim = permit.get("limit_mps")
        if lim is None:
            return permit  # no limit to show (a STOP): none is made up from the last reason (round 4 P2-2)
        return {**permit, "limit_mps": min(float(lim), self._cap_axle_mps(direction, self._out_kappa))}

    def _turn_duty(self) -> float | None:
        """The fastest wheel's duty at the turn last driven under the effective cap; None straight or before any."""
        k, d = self._out_kappa, self._out_dir
        if k:
            v = self._cap_axle_mps(d, k)
            ref = self.kin.command(d * v, k)
            if not isinstance(ref, DriveRefusal) and v > 0:
                return self.kff * max(abs(float(w)) for w in ref.wheel_rates_rad_s)
        return None

    def _duty_at_turn(self) -> bool:
        """Whether _duty_now is a turn's outer wheel (the console then does not call it straight; round 25 P2-1)."""
        return self._turn_duty() is not None

    def _duty_now(self) -> float:
        """The open-loop duty the effective cap allows the fastest wheel at the turn last driven (straight ahead
        before any): the operator's duty cap or the teleop command cap's wheel duty, the lower, halved while latched
        (the console's cap line; Codex impl review round 24 P2-1: the outer wheel of a turn)."""
        turn = self._turn_duty()
        if turn is not None:
            return turn
        ref = self.kin.command(self._out_dir * self._teleop_cap_mps(self._out_dir), 0.0)
        teleop = math.inf if isinstance(ref, DriveRefusal) else \
            self.kff * max(abs(float(w)) for w in ref.wheel_rates_rad_s)
        return min(self.duty_cap, teleop) * self._cap_factor()

    def _board_duty(self, st) -> None:
        """The direction the board drives in (its applied duty, vehicle-forward by duty_sign) and since when, in its
        own time, it has applied none. A STATE from before the board received the last nonzero DRIVE let through is
        not read: that DRIVE may run there whatever the STATE shows."""
        if self._zero_after_seq is not None:
            if ((st.last_rx_seq - self._zero_after_seq) & 0xFFFF) >= 0x8000:
                return
            self._zero_after_seq = None
        sign = self.parts.config.duty_sign
        signed = [st.duty_e4[w] * sign[w] for w in (0, 1) if st.duty_e4[w]]
        if signed:
            if all(d > 0 for d in signed):
                self._board_dir = 1
            elif all(d < 0 for d in signed):
                self._board_dir = -1
            self._board_zero_us = None
        elif self._board_zero_us is None or self._board_zero_us[0] != st.boot_id:
            self._board_zero_us = (st.boot_id, st.mcu_time_us)

    def _wheel_cap(self, direction: int, kappa: float) -> float:
        """The largest wheel rate a DRIVE may ask (plan 2.4): the operator's duty cap; latched (2.8), half the
        effective cap -- the lower of the duty cap and the teleop command cap at this curvature."""
        lim = self.duty_cap / self.kff
        if self._cap_factor() < 1.0:
            ref = self.kin.command(direction * self._teleop_cap_mps(direction), kappa)
            if not isinstance(ref, DriveRefusal):
                lim = min(lim, max(abs(float(w)) for w in ref.wheel_rates_rad_s))
            lim *= self._cap_factor()
        return lim

    def _drive_gate(self, o) -> str | None:
        """The last check on a DRIVE before the board (lead 2026-12-05; the host asks it when handing the frame to
        the adapter and again while the adapter is writing it): made under the arming and control in force; a
        nonzero one only while nothing holds the output at 0, in the direction last driven, within this moment's
        permit (over arcs covering its own) and cap, and -- with no measured speed -- not the other way before the board has applied 0 for
        REVERSE_HOLD_S. The queue-time cuts stay; safety rests on this one."""
        meta = next((m for m in reversed(self._made_all) if m[0] is o), None)
        if meta is None:
            return "unknown" if o.nonzero else None
        _o, made, v, top, kappa = meta
        a = self.arbiter
        if made != (a.control_gen, a.arm_gen, a.armed):
            return "generation"
        if self.lift_jog is not None and self.lift_jog.is_jog_frame(o) and not self._jog_now():
            return "lift_jog"  # a jog frame goes only while the jog it was made for still runs (item 6)
        if not o.nonzero:
            return None
        stopped = self._stopped_above()
        if stopped is not None:
            return stopped
        d = 1 if v > 0 else -1
        if not self._out_moving or d != self._out_dir:
            return "direction"
        if self._perm_lim is not None and abs(v) > self._perm_lim + 1e-6:
            return "permit"
        if self._perm_arcs is None:
            return "no_permit"
        own = bundle(kappa, kappa, self.arbiter.config.teleop_limits.curvature_margin_inv_m)
        if own[0] < self._perm_arcs[0] - 1e-9 or own[-1] > self._perm_arcs[1] + 1e-9:
            return "curvature"
        if top > self._wheel_cap(d, kappa) + 1e-9:
            return "duty_cap"
        seq = int(o.seq) & 0xFFFF
        base = self._pass_base.get(seq)
        if self._board_reverse_wait(d, base):
            return "reverse_hold"
        if base is None:
            self._pass_base[seq] = (self._board_dir, self._board_zero_us)
            while len(self._pass_base) > 16:
                del self._pass_base[next(iter(self._pass_base))]
        # let through: from now the board may drive this way, and no earlier STATE says otherwise (round 33 P1-2)
        self._board_dir, self._board_zero_us, self._zero_after_seq = d, None, seq
        return None

    def _board_reverse_wait(self, d: int, base: tuple | None = None) -> bool:
        """A DRIVE in direction ``d`` would reverse the board before it has reported no duty for REVERSE_HOLD_S of
        its own time -- unless the last cycle's speed was measured and valid (Codex impl review rounds 31-32: a late
        zero, an invalid reading over sound MTs)."""
        board_dir, z = base if base is not None else (self._board_dir, self._board_zero_us)
        if not board_dir or d == board_dir or (self._speed_valid and self.mt.measured()):
            return False
        st = self.host.state
        return z is None or st is None or st.boot_id != z[0] or st.mcu_time_us - z[1] < REVERSE_HOLD_S * 1e6

    def note_state(self, state) -> None:
        """Every STATE the host accepted (the bridge's on_state, plain and DEGRADE): what the watch must not miss
        between its steps."""
        self._cs_invalid_seen = self._cs_invalid_seen or bool(current_skip(state))

    def observe_state(self, state) -> dict:
        """DEGRADE (plan 2.6's order): take this STATE into the MT reading and say what the scan permit's odometry
        may rest on -- the steering (cut, off, flagged invalid or unreadable) and each MT (missing)."""
        self.mt.on_state(state)
        q = float(state.steering_rad)
        # the host's cut belongs to the DEGRADE arming this STATE is in, its first ARMED STATE included (Codex impl
        # review P1-3, round 2 P2-1); the operator's off goes with the next ARM (P1-4)
        unknown = (self.host.steering_unknown(state)
                   or bool(state.fault_flags & FaultFlag.STEER_SENSOR_INVALID)
                   or not (math.isfinite(q) and self._steering_ok(q)))
        return {"steering_unknown": unknown,
                "mt_missing": tuple(self.mt.status(w).state == MISSING for w in (0, 1))}

    def _unmeasured(self, reading: EncoderReading) -> bool:
        # strict (plan D6): the goto client drives only on a measured speed
        return self.degrade and not self.strict and reading.reason == UNMEASURED

    def _strict_measured(self, reading: EncoderReading) -> bool:
        """Plan D6: while the goto client drives, both encoders, the speed and the steering measured -- else no speed
        (a DEGRADE session's one-wheel speed or unknown steering is the operator's, not the client's)."""
        return (reading.speed.valid and reading.steering_known
                and (not self.degrade or self.mt.measured()))

    def _link_arcs(self, curvatures):
        """The arcs widened to the wheels' band behind the loose link at the measured and the commanded motor angle."""
        ks = list(curvatures)
        r = self.reading
        for q in ((r.steering_rad if r is not None else None), self.q_cmd):
            if q is not None and math.isfinite(float(q)):
                ks.extend(self.link_band(float(q)))
        return bundle(min(ks), max(ks)) if ks else curvatures

    def parts_view(self) -> dict | None:
        if not self.degrade:
            return None
        r = self.reading
        flags = self.host.arm_flags

        def off(part, bit):
            """The operator's off goes out with the next ARM (plan 2.7): while an arming runs without it (or with
            it, switched on since), the row says what the next arming will be."""
            if flags is None:
                return "off" if self.part_off[part] else None
            now = bool(flags & bit)
            return ("off" if now else "off_next") if self.part_off[part] else ("on_next" if now else None)
        steer = off("steering", ARM_STEER_OFF) or ("unknown" if r is not None and not r.steering_known else "ok")
        st = self.samples[-1].state if self.samples else None
        cut = st is not None and bool(st.fault_flags & FaultFlag.LIFT_SENSOR_INVALID
                                      or (st.mode == Mode.ARMED and self._lift_cut == (st.boot_id, st.arm_gen)))
        lift = off("lift", ARM_LIFT_OFF) or ("missing" if cut else "ok")
        return {"degrade": True, "duty_cap": self.duty_cap, "mt": self.mt.view(), "steering": steer, "lift": lift,
                "off": dict(self.part_off), "parts_sha256": self.parts.sha256,
                "direction_evidence": list(self.parts.direction_evidence),
                "raw_zero": {"steering": kth_raw_zero(self.samples, 0), "lift": kth_raw_zero(self.samples, 1)}}

    def _wheel_held(self, rec: dict, reading: EncoderReading, for_s: float = 0.0) -> bool:
        """While the goto client drives open loop: a wheel stands under its duty with a held-up motor's current --
        not an encoder that does not read (that wheel turns, and draws a turning motor's), nor states that stopped
        coming or a wheel the board reports a fault of."""
        if not self.strict or self.assist is None or reading.reason in FRESHNESS_REASONS:
            return False
        # (the speed judged already: the other wheel is 29 mm ahead in 0.12 s at 0.25 m/s)
        held = [i for i in self.assist.stalled(for_s or WHEEL_SOON_S) if not self.mt.w[i].diag]
        if any(w.diag for w in self.mt.w) or not held:
            return False
        rec["wheel_stalled"] = {"wheels": ["LR"[i] for i in held], **(self.assist.view() or {})}
        return True

    def _wheel_shuts(self, now_ns: int, rec: dict) -> bool:
        """Wheels that will not turn, the goto's: that way is shut once, as if something stood in it, and the goto looks for
        another (its ``HELD_FOR``). False where that was done at this place already: then it is a person's (lead 2026-12-27)."""
        st, d = self.host.state, 1 if self._asked_mps > 0.0 else -1
        if st is None or not self._asked_mps:
            return False
        if self.wheel_shut == d:
            return True  # its zero is on its way to the board
        counts = (int(st.wheel_count_left), int(st.wheel_count_right))
        if self._shut_at is not None and self._shut_at[0] == st.boot_id:
            gone = [abs(wheel_count_delta(c, o)) * 2.0 * math.pi * r / n for c, o, r, n in zip(
                counts, self._shut_at[1], self.params.radius_m, self.params.counts_per_rev, strict=True)]
            if max(gone) < WHEEL_ANEW_M:
                return False
        self._shut_at, self.wheel_shut, self._let_go_ns = (st.boot_id, counts), d, None
        self._cut_pending(now_ns, "permit")
        rec["wheel_shut"] = d
        return True

    def _shut_lets_go(self, now_ns: int) -> None:
        """The shut way opens once the goto asked for the other way or for none for a second: it stood and looked."""
        t = self.arbiter.teleop
        asked = 0.0 if t is None else float(t.get("speed_ratio") or 0.0) * self.wheel_shut
        if not self.strict or asked < 0.0:
            self.wheel_shut = 0
        elif asked:
            self._let_go_ns = None
        elif self._let_go_ns is None:
            self._let_go_ns = now_ns
        elif now_ns - self._let_go_ns >= WHEEL_LET_GO_NS:
            self.wheel_shut = 0

    def _assist_room(self, curvs, speed: float, q_cmd) -> float:
        """The speed the obstacle layer lets the truck go at on this cycle's arcs, up to what the most added duty turns
        a wheel nothing holds at: the layer answers no more than it is asked about, and it was asked about the command
        alone, which left the wheels nothing (HIL 2026-12-23: 0.007 of duty, the wheels stood)."""
        raw = self.kin.command(speed, self.kin.held_curvature(q_cmd) or 0.0)
        if isinstance(raw, DriveRefusal) or not raw.speed_mps:
            return 0.0
        top = max(abs(float(w)) for w in raw.wheel_rates_rad_s)
        most = self.assist.free_rate(top + self.assist.cfg.max_duty / self.kff) / top * abs(float(raw.speed_mps))
        said = self._permit_last
        lim, _why = self._permit(curvs, 1 if speed > 0 else -1, max(abs(speed), most))
        self._permit_last = said  # the command's own answer is what the console shows
        return max(0.0, float(lim))

    def _assisted(self, now_ns: int, drive, rec: dict):
        """(the DRIVE with the slow wheels' added duty, the axle speed it may come to): each wheel within its own rate at
        this cycle's permitted speed, were nothing to hold it any more (but one that starts), and the duty cap. The speed is what the send gate
        and the residual check hold against a permit that falls afterwards."""
        speed = float(drive.speed_mps)
        if self.assist is not None and self.strict and not speed and self._asked_mps:
            self.assist.pause(now_ns)  # asked and not let: a late scan's moment, or longer (it tells)
            return drive, speed
        if self.assist is None or not self.strict or not speed or self._asked_mps * speed <= 0.0:
            if self.assist is not None:
                self.assist.reset()  # by hand, standing, or on the way to a stop or the other way
            return drive, speed
        rates = tuple(float(w) for w in drive.wheel_rates_rad_s)
        d = 1 if speed > 0 else -1
        lim = self._teleop_cap_mps(d)
        if self._perm_lim is not None:
            lim = min(lim, self._perm_lim)
        cap = self._wheel_cap(d, self.kin.held_curvature(drive.steering_rad) or 0.0)
        permitted = [abs(w) * lim / abs(speed) for w in rates]
        out = self.assist.step(now_ns, rates, self.assist.ceilings(rates, permitted, cap),
                               easing=abs(self._asked_mps) < abs(speed) - 0.005, cap_rad_s=cap)
        view = self.assist.view()
        if view is not None:
            rec["wheel_assist"] = {**view, "lim_mps": round(lim, 4)}
        if out == rates:
            return drive, speed
        free = sum(max(abs(o), self.assist.free_rate(o)) for o in out) / sum(abs(w) for w in rates)
        # a wheel that starts gets more than turns a free one at the permit, until it turns: the gate holds it to the permit
        return replace(drive, wheel_rates_rad_s=out), d * min(abs(speed) * max(1.0, free), max(abs(speed), lim))

    def _deadline_ns(self, now_ns: int, teleop_cut: bool) -> int:
        """Design 6: decision + 100 ms, the teleop command's deadline (nonzero) and the lease's."""
        a = self.arbiter
        ends = [now_ns + OUT_LIFE_NS]
        if teleop_cut and a.teleop is not None and a.teleop.get("deadline") is not None:
            ends.append(int(a.teleop["deadline"] * 1e9))
        if a.lease is not None:
            ends.append(int((a.lease.renewed_mono + a.config.lease_timeout_s) * 1e9))
        return min(ends)

    def _commanded(self, now_ns: int) -> float:
        speed, expires = self.last_cmd
        return speed if now_ns < expires else 0.0

    # ------------------------------------------------------------------ the cycle
    def _read(self, now_ns: int, delay, lift):
        """The cycle's speed reading (kept as ``self.reading``) and the arbiter's feedback from it."""
        if self.degrade:
            unknown = self._steering_unknown()
            ok = (lambda q: False) if unknown else self._steering_ok
            reading = self._degrade_reading(encoder_speed(self.samples, now_ns, self.params, ok, delay,
                                                          steering_unknown_zero=True,
                                                          elapsed_scale=self._elapsed_scale()))
        else:
            reading = encoder_speed(self.samples, now_ns, self.params, self._steering_ok, delay,
                                    elapsed_scale=self._elapsed_scale())
        self.reading = reading
        if reading.speed.valid:
            return Feedback(self.samples[-1].host_ns / 1e9, reading.speed.signed_mps, reading.yaw_rate or 0.0,
                            lift_m=lift, steering_rad=abs(reading.steering_rad))
        if self._unmeasured(reading):
            return Feedback(self.samples[-1].host_ns / 1e9, None, 0.0, lift_m=lift,
                            steering_rad=abs(reading.steering_rad), speed_measured=False)
        return None

    def cycle(self, now_ns: int) -> dict:
        a, now = self.arbiter, now_ns / 1e9
        rec: dict = {"now_ns": now_ns}
        gap_ns = None if self._last_cycle_ns is None else now_ns - self._last_cycle_ns
        self._last_cycle_ns = now_ns
        self.gap_s = None if gap_ns is None else gap_ns / 1e9
        if self.gap_s is not None:
            rec["cycle_gap_ms"] = round(self.gap_s * 1e3, 3)
            if self.gap_s > LOOP_SLOW_GAP_S:
                self._slow_cycles.append(now_ns)
            while self._slow_cycles and now_ns - self._slow_cycles[0] > LOOP_SLOW_WINDOW_S * 1e9:
                self._slow_cycles.popleft()
        # the link's loss and STATE-gap counts before this cycle's I/O: a braking that begins in this cycle measures
        # from them, so a gap inside this cycle ends it (Codex impl r3 P2-1)
        self._link_counts = (self.host.disconnects, self.host.stales)
        if self.host.disconnects != self._disconnects_seen:
            self._disconnects_seen = self.host.disconnects
            self.delays.restart_check()  # a lost link: check the session again before any anchor
            self._step_b = None
        delay = self.delays.delay_s(self.samples[-1]) if self.samples else None
        rec["delay_s"] = delay
        if delay is not None:
            rec["delay_terms"] = self.delays.terms(self.samples[-1])
        st = self.host.state
        was_driving = a.mode == "TELEOP" and a.armed  # before observe can disarm it (design 4)
        lift = st.lift_m if st is not None and math.isfinite(st.lift_m) else None
        gen_before = a.control_gen
        if self.degrade:
            # the cycle's parts requests first, then the reading they change, then the arbiter's observe and the
            # other requests on it (Codex impl review round 2 P1-1)
            self.link.gate(now)
            self.link.begin(now, lambda: self._read(now_ns, delay, lift),
                            first=lambda msg: msg.get("t") in PARTS_LEASED)
            reading = self.reading
            if self.link.motion_held:
                rec["motion_held"] = True
                # the held cycle's cut, before anything this cycle may return on (an arming change, a disarm):
                # nothing made before it reaches the board (Codex impl review rounds 7-8 P1-1/P1-2)
                self._cut_pending(now_ns, "motion_held")
            elif self._made_under is not None and self._made_under != (a.control_gen, a.arm_gen, a.armed):
                # a boundary since the last DRIVE was made (a disarm, a STOP, a reconnect taking the lease, a new
                # arming -- this cycle's requests or the CLI's handle_first before it): the DRIVEs still on their way
                # go, queued and in flight (Codex impl review rounds 11-12 P1-1)
                self._cut_pending(now_ns, "boundary")
                self._made_under = None
        else:
            feedback = self._read(now_ns, delay, lift)
            reading = self.reading
            self.link.gate(now)
            self.link.begin(now, feedback)
        if self.hold_for is not None and a.mode == "TELEOP" and a.armed:
            self._pause(now_ns, self.hold_for, rec)
        safety = enforce_real(self.safety_provider(now))
        drive = None
        if reading.speed.valid or self._unmeasured(reading):
            q = reading.steering_rad
            kappa = self.kin.held_curvature((q,))
            target = self.kin.steering_targets(a.drive.kappa)
            error = math.inf if target is None else abs(target[0] - q)
            if not reading.steering_known:
                error = 0.0  # plan 2.2: the steering held at 0 is all there is -- no creep waiting for it
            drive = {"measured_mps": reading.speed.signed_mps if reading.speed.valid else None,
                     "measured_kappa": 0.0 if kappa is None else kappa, "steering_error_rad": error,
                     "permit": self._permit}
            if self.degrade and self.start_duty > 0.0:
                # the open loop's crept speed keeps the duty that starts the wheels (the duty cap still bounds it)
                drive["creep_floor_mps"] = min(self.start_duty, self.duty_cap) / self.kff * min(self.params.radius_m)
        out = self.link.end(now, [], safety, (0.0, 0.0), drive)
        # warned only while a speed is asked: a released deadman holds the steering where it is (Codex kff r2 P3-2)
        moving = drive is not None and a.armed and out.speed_mps != 0.0
        self._steer_watch(now_ns, drive["steering_error_rad"] if moving else None, rec)
        # a boundary the arbiter took this cycle (an operator STOP, a lease or feedback loss, a disarm): it outranks
        # an MCU STOPPING first seen in the same cycle (Codex impl P1-3)
        self._urgent = a.control_gen != gen_before
        rec.update(mode=a.mode, armed=a.armed, arm_gen=a.arm_gen, target_mps=out.speed_mps,
                   target_kappa=out.curvature_inv_m, policy=out.policy.reason,
                   speed=None if not reading.speed.valid else
                   {"signed": reading.speed.signed_mps, "bound": reading.speed.bound_mps,
                    "dirs": list(reading.speed.directions), "overspeed_at": self.limit_mps},
                   speed_invalid=reading.reason)
        if self.degrade:
            rec["speed_estimate"] = reading.estimate
            rec["parts"] = self.parts_view()
            rec["permit"] = self.permit_view()
        # design 3/4: an invalid speed while driving, or a bound over the limit, is a STOP (not only the latch); a
        # DEGRADE session's unmeasured speed is neither (plan 2.2: only a measured overspeed stops)
        # the board already braking (its STOPPING) is decided by the MCU STOPPING path below -- a newer image raises a
        # wheel bit there and keeps braking, and this STOP's DISARM would cut it (plan 2026-12-11-fw-minimal-stops 2,
        # Codex impl r1 #1); anything there that is not the video expiry is today's STOPPED
        st_now = self.host.state
        mcu_stopping = st_now is not None and st_now.mode == Mode.STOPPING
        if was_driving and not reading.speed.valid and not self._unmeasured(reading) and not mcu_stopping:
            if self._wheel_held(rec, reading):
                if self._wheel_shuts(now_ns, rec):  # its count reads as missing until the wheels were let go for a second
                    self._pause(now_ns, WHEEL_HELD, rec)
                else:
                    self._stop(now_ns, "wheel_stalled", rec)
            elif (reading.cause or reading.reason) in PASSING_REASONS:
                self._pause(now_ns, "speed_invalid", rec)
            else:  # a wheel or the steering that does not read: driven on, it would go on unmeasured
                self._stop(now_ns, "speed_invalid", rec)
            self._urgent = True
        elif was_driving and self.strict and self._wheel_held(rec, reading, self.parts.config.goto_held_s) and not mcu_stopping:
            # no way made for the time a start may take, though the counts tremble (their every change restarts the MT's)
            if not self._wheel_shuts(now_ns, rec):
                self._stop(now_ns, "wheel_stalled", rec)
            self._urgent = True
        elif a.armed and reading.speed.valid and reading.speed.bound_mps > self.limit_mps \
                and (not self.degrade or self.mt.measured()):
            # DEGRADE: both MTs still ok after this cycle's requests (an MT switched off in this cycle's link.begin
            # no longer stands behind the speed read before it -- Codex impl review P1-2)
            self._stop(now_ns, "overspeed", rec)
            self._urgent = True
        if a.armed and len(self._slow_cycles) >= self.loop_slow_count:
            # D5 3.12: the loop itself keeps running late -- every cycle-based bound is optimistic; not a link loss
            self._pause(now_ns, "loop_slow", rec)
            self._slow_cycles.clear()
            self._urgent = True
        if self.watch is not None:
            self._watch_step(now_ns, st, rec)
        if self.degrade:
            self._duty_check(now_ns, st, rec)
        rec["rate"] = self.rate.verdict
        tele = a.teleop
        # R2-3 (b): how long since the last accepted teleop and the console's own report (diagnostics only)
        rec["teleop_age_ms"] = None if tele is None or tele.get("rx_mono") is None \
            else round((now - tele["rx_mono"]) * 1e3, 1)
        rec["teleop_client"] = None if tele is None else tele.get("client")
        # what is left of the teleop command's deadline (its echo's send time + command_max_age_s): the MCU's DRIVE
        # deadline follows it, so a value near 0 before a gap is a COMMAND_TIMEOUT coming (2026-12-08 floor run)
        rec["teleop_left_ms"] = None if tele is None or tele.get("deadline") is None \
            else round((tele["deadline"] - now) * 1e3, 1)
        if self.rate.verdict != self._rate_seen:
            rec["rate_changed"] = self.rate.verdict
            self._rate_seen = self.rate.verdict
        if self.rate.verdict == RATE_OUT and self.phase in (ARMING, READY):
            # D5 3.11: a rate found out of range takes the authorization away (the host rule is back in force)
            self._stop(now_ns, "clock_rate", rec)
            self._disarm(now_ns, "clock_rate", rec)
            self._urgent = True
        if a.control_gen != self.seen_control_gen:
            self.seen_control_gen = a.control_gen
            self.port.new_control_generation()  # queued DRIVEs go before this cycle's transmit
        self._arm_machine(now_ns, reading, rec)
        self._ping(now_ns, rec)
        applied = self._output(now_ns, out, reading, rec)
        if self.mt is not None:
            self.mt.eased = self.strict and self._perm_lim is not None and self._perm_lim < abs(self._asked_mps) - 1e-3
        if self.degrade:
            rec["permit"] = self.permit_view()  # after this cycle's own output (Codex impl review round 29 P2-2)
        if self._tail is not None and self.escape is None:
            self._tail_step(now_ns, applied, rec)
        if self._events_out:
            rec["escape_events"], self._events_out = self._events_out, []
        fresh = [s.state for s in self._since(self._fd_rx)]  # every STATE of the cycle (round 15 P2-2)
        self._fd_rx = self.rx_count
        for d in list(self._first_duty):
            # the STATEs in hand first: they may show the first duty in the cycle its latch ends (round 14 P2-3)
            hit = next((s for s in fresh if s.mode == Mode.ARMED and self._duty_after_latch(s, d)), None)
            if hit is not None:
                ev = self._first_duty.pop(d)["event"]
                self.permit_events.append({"kind": "lidar_unjudgeable_first_duty", "direction": ev["direction"],
                                           "from": ev["from"], "to": ev["to"], "mcu_time_us": int(hit.mcu_time_us),
                                           "duty": [hit.duty_e4[0] / 1e4, hit.duty_e4[1] / 1e4]})
            elif self._latch.get(d) is None:
                del self._first_duty[d]  # its latch ended (released, the lidar judged again): nothing to tie
        if self.permit_events:
            rec["permit_events"], self.permit_events = self.permit_events, []
        a.last_applied = applied  # what was put on the port, not the arbiter's target (Codex P1-3)
        rec["applied_mps"] = applied
        rec["phase"] = self.phase
        q = self.q_cmd
        rec["applied"] = {"speed_mps": applied, "steering_rad": None if q is None else [q],
                          "curvature_inv_m": None if q is None else self.kin.held_curvature((q,))}
        self.records.append(rec)
        # the state after every stop this cycle took (Codex impl P3): the console reads the final mode and gen
        stopped = a.mode == "STOPPED" or a.preempt_latch is not None
        rec.update(mode=a.mode, armed=a.armed)
        rec["_out"] = replace(out, mode=a.mode, armed=a.armed, control_gen=a.control_gen, speed_mps=applied,
                              reason=a.preempt_latch,
                              **({"stop_kind": "preempt", "source": "zero"} if stopped else {}))
        return rec

    def _duty_check(self, now_ns: int, st, rec: dict) -> None:
        """Codex kff review P2-1: the open-loop duty the board applies is kff x target with the board's own kff; over
        the operator's cap for DUTY_OVER_S, the flashed kff is not the host's -- warned once per arming."""
        wheels, expires = self._wheel_target
        top = max(abs(float(w)) for w in wheels) if now_ns < expires else 0.0
        self._sent_tops = [(t, v) for t, v in self._sent_tops if now_ns - t <= DUTY_OVER_S * 1e9] + [(now_ns, top)]
        if not self.arbiter.armed:
            self._duty_over, self._sent_tops = None, []
            return
        applied = None if st is None else max(abs(st.duty_e4[0]), abs(st.duty_e4[1])) / 1e4
        expected = self.kff * max(v for _t, v in self._sent_tops)
        if applied is None or applied <= expected + DUTY_OVER_TOL:
            self._duty_over = None
            return
        if self._duty_over is None:
            self._duty_over = now_ns
        arming = self.arbiter.arm_gen
        if self._duty_over_warned != arming and now_ns - self._duty_over >= DUTY_OVER_S * 1e9:
            self._duty_over_warned = arming  # once per arming, a new arm_gen warns again (r2 P3-1)
            rec["duty_over_cap"] = {"applied": round(applied, 4), "expected": round(expected, 4),
                                    "cap": self.duty_cap, "kff": self.kff}

    def _steer_watch(self, now_ns: int, error: float | None, rec: dict) -> None:
        """Lead 2026-12-07: a steering error above STEER_STUCK_THRESHOLD_RAD that does not shrink for STEER_STUCK_S (a
        blocked or unpowered steering motor) is warned once -- the drive goes on at the creep speed."""
        threshold = STEER_STUCK_THRESHOLD_RAD
        if error is None or not math.isfinite(error) or error <= threshold:
            self._steer_best, self._steer_warned = None, False
            return
        if self._steer_best is None or error < self._steer_best[0] - STEER_PROGRESS_RAD:
            self._steer_best = (error, now_ns)
            return
        if not self._steer_warned and now_ns - self._steer_best[1] > STEER_STUCK_S * 1e9:
            self._steer_warned = True
            rec["steering_stuck"] = {"error_rad": round(float(error), 4),
                                     "since_s": round((now_ns - self._steer_best[1]) / 1e9, 2),
                                     # whether the drive is crept meanwhile (the teleop creep is off on the truck)
                                     "creep": bool(error > self.arbiter.drive.limits.creep_threshold_rad)}

    def _watch_step(self, now_ns: int, st, rec: dict) -> None:
        """The safety watch on this cycle's newest STATE against the wheels of the DRIVE last queued (judged only
        on a fresh, newly received STATE); a trip is an arbiter STOP like ``overspeed`` (STOPPED, disarmed). The wheel
        watch only warns (recorded and counted, no stop; user 2026-12-05: try to the end instead of stopping on
        quality) -- the current watch still stops."""
        rx = self.host.state_rx_ns
        new = st is not None and rx is not None and rx != self._watch_rx
        self._watch_rx = rx
        cs_seen, self._cs_invalid_seen = self._cs_invalid_seen, False
        wheels, expires = self._wheel_target
        target = wheels if now_ns < expires else (0.0, 0.0)  # an expired DRIVE: the MCU's own stop has the wheels
        res = self.watch.step(
            now_ns / 1e9, armed=self.arbiter.armed, fresh=self.host.health(now_ns).fresh, new_state=new,
            currents_a=None if st is None else st.current_a, wheel_targets_rad_s=target,
            wheel_rates_rad_s=None if st is None else (st.wheel_rate_left_rad_s, st.wheel_rate_right_rad_s),
            # plan 2.5: open-loop wheels differ from their targets by design -- the wheel watch is not judged in a
            # DEGRADE session (the current watch is); elsewhere it is judged and only warns. A current sense the board
            # reports invalid is not judged at all (plan 2026-12-11-fw-minimal-stops 2: the STATE keeps its last value)
            skip=(frozenset({"watch_wheel"}) if self.degrade else frozenset()) | current_skip(st)
            | (frozenset({"watch_current"}) if new and cs_seen else frozenset()),
            **({} if self.degrade else {"warn": frozenset({"watch_wheel"})}))
        if res.values:
            rec["watch"] = dict(res.values)
        if res.warn is not None:
            rec.setdefault("watch", {}).update(warn=res.warn, counts=dict(self.watch.counts))
        if res.trip is not None:
            rec.setdefault("watch", {}).update(trip=res.trip, counts=dict(self.watch.counts))
            over = [] if st is None else [i for i, (a, lim) in enumerate(zip(st.current_a, self.watch.cfg.current_limit_a, strict=False))
                                          if abs(a) > lim]
            if res.trip == "watch_current" and over and max(over) < 2 and self.reading is not None \
                    and self._wheel_held(rec, self.reading) and self._wheel_shuts(now_ns, rec):
                self._pause(now_ns, WHEEL_HELD, rec)  # let go of as at once; a goto looks for another way first
            else:
                self._stop(now_ns, res.trip, rec)
            self._urgent = True

    def _step_s(self) -> float:
        """The time this cycle stands for (D5 3.12): the real gap since the last cycle, capped for the slew."""
        g = self.gap_s
        return self.cycle_s if g is None or g <= 0.0 else min(g, SLEW_DT_MAX_S)

    def _decision_gap_s(self) -> float:
        """The wait to the next decision a stop-reach estimate must assume: never less than a cycle, never less
        than the last real gap (D5 3.12)."""
        g = self.gap_s
        return self.cycle_s if g is None else max(self.cycle_s, g)

    # ------------------------------------------------------------------ design 4
    def _want(self) -> bool:
        a = self.arbiter
        return a.mode == "TELEOP" and a.armed and a.preempt_latch is None

    def _disarm(self, now_ns: int, why: str, rec: dict) -> None:
        self.host.drop_drives(why)
        self.host.request_disarm(now_ns)
        self.phase, self.bound_gen = DISARMING, None
        self.last_cmd = (0.0, 0)
        rec.setdefault("disarm", why)

    def _stop(self, now_ns: int, why: str, rec: dict) -> None:
        self.arbiter.stop(now_ns / 1e9, why)
        self.seen_control_gen = self.arbiter.control_gen  # our own boundary: the port's generation follows below
        self.port.new_control_generation()
        rec.setdefault("stop", why)
        if self.degrade:
            # a stop the core takes itself (overspeed, the watch, the MCU's own end, ...) comes after the cycle's
            # boundary check: what is still on its way goes now (Codex impl review round 13 P1-1)
            self._cut_pending(now_ns, "boundary")
            self._made_under = None

    def _pause(self, now_ns: int, why: str, rec: dict) -> None:
        """A stop for something that passes (keep-going audit A2): disarmed and standing as at a STOP, but TELEOP and
        the lease stay and the arbiter's latch lifts at the confirmed stand -- whoever drives sends ``arm`` again, no
        person presses. For the link, a late cycle, a lost speed; never for the operator's STOP, the e-stop, a driver
        fault, an overcurrent, the steering past its end or a wheel that is held (``_stop``)."""
        if self.arbiter.mode not in ("TELEOP", "PAUSED"):
            self._stop(now_ns, why, rec)
            return
        if self.arbiter.mode == "TELEOP":
            self.arbiter._preempt(now_ns / 1e9, why)
        # PAUSED: the lease ran out in the same silence (its holder's commands stopped for both). It is disarmed and
        # latched until the stand already; STOPPED would lock out the one the lease is kept or offered for
        self.seen_control_gen = self.arbiter.control_gen
        self.port.new_control_generation()
        rec.setdefault("pause", why)
        self._note_pause(now_ns, why)
        if self.degrade:
            self._cut_pending(now_ns, "boundary")
            self._made_under = None

    def _note_pause(self, now_ns: int, why: str) -> None:
        self.resumed = None
        if self.paused is None:  # the first cause is the one told: a lost link takes the speed with it
            self.paused = {"why": why, "ns": now_ns, "faults": self._armed_faults}

    def _outputs_off(self, _now_mono: float) -> bool:
        """Whether a truck not seen standing can be no failed stop: nothing measures it (the link is lost: the board
        ended its outputs by itself within ``BOARD_LIFE_MS``), or the board says its outputs are off."""
        st = self.host.state
        return not self.arbiter.feedback_ok or (self.phase not in (ARMING, READY) and st is not None
                                                and st.mode in (Mode.DISARMED, Mode.FAULT, Mode.ESTOP))

    def _stop_bits(self, st, before: int) -> int:
        """The board's own stop bits that are more than its command life run out and were not there ``before``."""
        return int(st.fault_flags) & int(FW_STOP_FAULTS) & ~int(FaultFlag.COMMAND_TIMEOUT) & ~before

    def _passes(self, now_ns: int, st) -> bool:
        """Whether an authorization that ended on its own comes back by itself: the link lost, the board's own command
        timeout, or an ARM not taken in time -- not when the board stopped or refuses for a reason of its own."""
        if st is None or not self.host.health(now_ns).fresh:
            return True
        if self.phase == READY:
            # the board's own end for want of commands and nothing besides (user 2026-12-24: it goes on when the
            # commands come through again). The board stops at once as before; an ARM waits for its DISARMED. A board
            # still ARMED: the host let go over a gap in the STATEs that ended within this cycle (Codex)
            return not self._stop_bits(st, self._armed_faults) and (st.mode == Mode.ARMED or (
                st.mode in (Mode.STOPPING, Mode.DISARMED) and bool(st.fault_flags & FaultFlag.COMMAND_TIMEOUT)))
        if self.phase != ARMING:
            return False
        fault = st.mode in (Mode.FAULT, Mode.ESTOP) and (st.mode == Mode.ESTOP or bool(st.fault_flags & STOP_FAULTS))
        return not fault and not self._stop_bits(st, self._armed_faults) and self.host.build_refusal(st) is None

    def board_stopped(self) -> str | None:
        """The board's own stop, which a person lifts: an e-stop, a driver fault, an overcurrent, the steering's end --
        not its command life run out. What it showed while it was armed is not one."""
        st = self.host.state
        if st is None:
            return None
        if st.mode == Mode.ESTOP:
            return "mcu_estop"
        fault = st.mode == Mode.FAULT and bool(st.fault_flags & STOP_FAULTS)
        return "mcu_fault" if fault or self._stop_bits(st, self._armed_faults) else None

    def _pause_step(self, now_ns: int, st, rec: dict) -> None:
        """The pause's end: armed again; or a person's -- the board shows an e-stop or a fault of its own meanwhile
        (released and cleared, the truck must not leave by itself), or the operator took the truck."""
        a = self.arbiter
        if self.paused is None:
            if a.mode == "TELEOP" and a.preempt_latch is not None and a.lease_handoff is not None:
                self._note_pause(now_ns, a.preempt_latch)  # the arbiter's own (the commands late, no feedback)
        elif a.mode != "TELEOP":
            self.paused = None
        elif self.phase == READY and a.armed and self.bound_gen == a.arm_gen:
            rec["resumed"] = {"why": self.paused["why"], "after_s": round((now_ns - self.paused["ns"]) / 1e9, 2)}
            self.resumed = {"why": self.paused["why"], "ns": now_ns} if a.lease_handoff is not None else None
            self.paused = None
        if st is None or self.phase in (ARMING, READY) or not self.host.health(now_ns).fresh or a.mode != "TELEOP":
            return
        if (self.paused is not None or a.lease_handoff is not None) and (
                st.mode == Mode.ESTOP or (st.mode == Mode.FAULT and bool(st.fault_flags & STOP_FAULTS))
                or (self.paused is not None and self._stop_bits(st, self.paused["faults"]))):
            self._stop(now_ns, "mcu_estop" if st.mode == Mode.ESTOP else "mcu_fault", rec)
            self.paused = None

    def _arm_machine(self, now_ns: int, reading: EncoderReading, rec: dict) -> None:
        a, h = self.arbiter, self.host
        st = h.state
        mcu_mode = None if st is None else st.mode
        self._pause_step(now_ns, st, rec)
        if mcu_mode == Mode.ARMED:
            self._armed_faults = int(st.fault_flags)
        if self.video_brake is not None:
            self._video_brake_step(now_ns, st, rec)
            return
        # an MCU-originated STOPPING being let run out (design 4, DISARM priority 2)
        if self.mcu_wait is not None:
            operator_event = a.control_gen != self.mcu_wait["control_gen"]
            if mcu_mode != Mode.STOPPING or operator_event or now_ns >= self.mcu_wait["until_ns"]:
                why = "mcu_stopping_over" if mcu_mode != Mode.STOPPING else (
                    "operator_during_mcu_stopping" if operator_event else "mcu_stopping_timeout")
                self.mcu_wait = None
                self._disarm(now_ns, why, rec)
            return
        if self.phase in (ARMING, READY) and not h.authorized and not h.arming:
            # the host's authorization ended on its own: MCU STOPPING / FAULT / ESTOP / boot / link / build
            reason = "link" if mcu_mode is None or not h.health(now_ns).fresh else mcu_mode.name.lower()
            what = "mcu_arm_refused" if self.phase == ARMING else f"mcu_{reason}"
            if self.phase == READY and self._video_expiry(now_ns, st):
                self._video_brake_start(now_ns, st, rec)
                return
            (self._pause if self._passes(now_ns, st) else self._stop)(now_ns, what, rec)
            if mcu_mode == Mode.STOPPING and h.health(now_ns).fresh and not self._urgent:
                self.mcu_wait = {"control_gen": a.control_gen, "until_ns": now_ns + STOPPING_WAIT_NS}
                rec["mcu_stopping"] = True  # the console shows it (D5 decision 2: the grey zone's stop)
                self.phase, self.bound_gen = HELD, None
                self.host.drop_drives("mcu_stopping")
                return
            self._disarm(now_ns, what, rec)
            return
        want, g = self._want(), a.arm_gen
        if self.phase in (ARMING, READY) and (not want or g != self.bound_gen):
            self._disarm(now_ns, "arbiter_disarmed" if not want else "new_arm_gen", rec)
            return
        if self.phase == ARMING and h.ready:
            self.phase = READY
            self.q_cmd, self.holding = reading.steering_rad, True
            rec["ready"] = g
        if self.phase in (DISARMING, HELD):
            if st is not None and h.health(now_ns).fresh and mcu_mode in (Mode.DISARMED, Mode.FAULT, Mode.ESTOP) \
                    and not h.authorized:
                self.phase = IDLE
        if self.phase == IDLE and want and g not in self.used_gens:
            why = self._arm_blocker(now_ns, reading)
            rec["arm_wait"] = why
            if why is None:
                rec["arm_still"] = counts_still(self.samples, self.params)
                self.used_gens.add(g)
                if self.degrade:
                    rec["arm_flags"] = self._arm_flags()
                    blocked = h.request_arm(now_ns, teleop_flags=rec["arm_flags"])
                else:
                    blocked = h.request_arm(now_ns)
                if blocked is not None:
                    lasts = blocked.reason.split(":", 1)[0] in ("latched", "build_refused", "bench_image_arms_with_bench_arm")
                    (self._stop if lasts else self._pause)(now_ns, f"mcu_arm_refused:{blocked.reason}", rec)
                    self.phase = HELD
                else:
                    self.phase, self.bound_gen = ARMING, g
                    rec["arm"] = g

    def _video_expiry(self, now_ns: int, st) -> bool:
        """Teleop console (e) design 4: this STOPPING is the MCU running out a DRIVE the video deadline cut -- its
        last received DRIVE is one, in the same (boot, arm_gen), the faults carry COMMAND_TIMEOUT and nothing new
        besides, the link is fresh and no other stop came (the arbiter's own stale_video in this cycle is the same
        stop). Anything else or unclear: today's STOPPED."""
        a = self.arbiter
        if st is None or st.mode != Mode.STOPPING or not self.host.health(now_ns).fresh:
            return False
        cut = self._video_cut.get(int(st.last_rx_seq) & 0xFFFF)
        if cut is None or cut[:2] != (st.boot_id, st.arm_gen):
            return False
        # that DRIVE's own end, not one 65536 frames older under the same 16-bit number (Codex impl r1 P2-4)
        if not -VIDEO_CUT_EARLY_NS <= now_ns - cut[2] <= VIDEO_CUT_LATE_NS:
            return False
        faults = int(st.fault_flags)
        timeout = int(FaultFlag.COMMAND_TIMEOUT)
        # a part bit a newer image raises while it keeps braking is no other stop (plan 2026-12-11-fw-minimal-stops 2)
        if not faults & timeout or faults & ~timeout & ~self._armed_faults & int(FW_STOP_FAULTS):
            return False
        # the arbiter's own no_feedback in this cycle, taken only because a part bit (a wheel or the steering) made the
        # speed unmeasured, is the same stop too (Codex impl r1 #1, r2 #1): the braking goes on, under stale_video --
        # only when the speed's own reason is that part (r3 #1: a delay bound or a stale STATE is another loss)
        why = getattr(self.reading, "reason", None)
        part_only = a.preempt_latch == "no_feedback" and (
            (why == "encoder_fault" and bool(faults & int(_SPEED_BITS)))
            or (why == "steering_invalid" and bool(faults & int(FaultFlag.STEER_SENSOR_INVALID))))
        if a.mode != "TELEOP" or (self._urgent and a.preempt_latch != "stale_video" and not part_only):
            return False
        return True

    def _video_brake_start(self, now_ns: int, st, rec: dict) -> None:
        a = self.arbiter
        a.video_expired(now_ns / 1e9)  # disarmed and latched until a stand; kept if the arbiter took it already
        self.seen_control_gen = a.control_gen  # our own boundary: the port's generation follows
        self.port.new_control_generation()
        if self.degrade:
            self._cut_pending(now_ns, "boundary")
            self._made_under = None
        self.video_brake = {"boot": st.boot_id, "arm_gen": st.arm_gen, "faults": int(st.fault_flags),
                            "until_ns": now_ns + STOPPING_WAIT_NS, "disconnects": self._link_counts[0],
                            "stales": self._link_counts[1]}
        rec["video_brake"] = True
        rec["mcu_stopping"] = True  # the console shows the braking as for any MCU STOPPING
        self.phase, self.bound_gen = HELD, None
        self.host.drop_drives("video_stopping")  # no DISARM: it would cut the braking

    def _video_brake_step(self, now_ns: int, st, rec: dict) -> None:
        """Teleop console (e) design 4 (Codex plan r3 P2-2): every cycle of the braking checks the link, the
        generation, the faults and the wait's own limit; any of them, an ESTOP or an operator STOP is today's STOPPED.
        It ends normally only on a fresh DISARMED of the same generation -- no ARM before that."""
        vb, a = self.video_brake, self.arbiter
        why = None
        if st is None or not self.host.health(now_ns).fresh or self.host.disconnects != vb["disconnects"] \
                or self.host.stales != vb["stales"]:
            why = "link"  # a loss or a STATE gap between two cycles counts too (Codex impl r1 P2-3, r2 P2-2)
        elif st.boot_id != vb["boot"] or st.arm_gen != vb["arm_gen"]:
            why = "generation"
        elif st.mode in (Mode.FAULT, Mode.ESTOP) or int(st.fault_flags) & ~vb["faults"] & int(FW_STOP_FAULTS):
            why = "fault"
        elif a.mode == "STOPPED":
            why = "stop"
        elif a.mode != "TELEOP":
            why = "arbiter"  # the lease ran out (PAUSED) or the mode changed: no longer this braking's
        elif st.mode == Mode.DISARMED:
            self.video_brake = None
            self.phase = IDLE
            rec["video_brake_over"] = True
            return
        elif st.mode != Mode.STOPPING:
            why = "mode"
        elif now_ns >= vb["until_ns"]:
            why = "timeout"
        if why is None:
            return
        self.video_brake = None
        if a.mode != "STOPPED":
            self._stop(now_ns, f"video_brake_{why}", rec)
        self._disarm(now_ns, f"video_brake_{why}", rec)

    PING_NS = 500_000_000
    PING_FAST_NS = 100_000_000

    def _ping(self, now_ns: int, rec: dict) -> None:
        """While the MCU is not armed and nothing else goes out, a DISARM every 0.5 s: it changes nothing on a
        disarmed MCU but is acknowledged (``last_rx_seq``), which keeps a round-trip delay anchor -- so the safety
        speed (the stand check, the arbiter's feedback) stays measurable when no DRIVE flows."""
        h, st = self.host, self.host.state
        if self.phase not in (IDLE, HELD) or self.mcu_wait is not None or self.video_brake is not None \
                or h.authorized or h.arming:
            return
        if st is None or st.mode == Mode.STOPPING:
            return
        if self.handover is not None and self.handover.disarm_hold(now_ns) is not None:
            return  # hand-over: the board may still be braking the closed console's last arming (no DISARM cuts it)
        # faster while there is no delay bound at all (start, a new boot): the first acknowledgement needs a seq that
        # moves, and seq 0 cannot be told from the MCU's initial value
        every = self.PING_NS if self.samples and self.delays.delay_s(self.samples[-1]) is not None \
            else self.PING_FAST_NS
        if self.last_ping_ns is not None and now_ns - self.last_ping_ns < every:
            return
        if not self.delays.verified and self._step_b is None:
            # the session check (DelayBound): this ping is ``a``; the next one goes out a random distance after it
            a = h._seq
            h.request_disarm(now_ns)
            gap = STEP_MIN + secrets.randbelow(0x10000 - 2 * STEP_MIN)
            b = h.skip_seq(gap - 1)
            self.delays.expect_step(a, b)
            self._step_b, self._step_since = b, now_ns
        else:
            h.request_disarm(now_ns)
            if self._step_b is not None and (self.delays.verified or now_ns - self._step_since > STEP_RETRY_NS):
                self._step_b = None  # passed, or lost (a frame dropped): the next check starts afresh
        self.last_ping_ns = now_ns
        rec["ping"] = True

    def _arm_blocker(self, now_ns: int, reading: EncoderReading) -> str | None:
        """Design 4: every MCU ARM waits for a DISARMED MCU, no older nonzero DRIVE that could act, and a fresh
        confirmed stand (the encoder bound and the arbiter's stop detector)."""
        st = self.host.state
        if st is None or not self.host.health(now_ns).fresh:
            return "no_state"
        if self.handover is not None:
            why = self.handover.motion_hold(now_ns)
            if why is not None:
                return why  # before the DEGRADE part-fault exception: a hub-started session proves the stand first
        if self.rate.verdict == RATE_OUT:
            return "clock_rate"  # D5 3.11: this boot's clock is outside 1 +- rho_max
        if self.rate.verdict != RATE_VERIFIED:
            return "clock_rate_unverified"
        # a DEGRADE ARM may go from a FAULT with no stop bit latched (plan 1.2): the MCU decides from its own latch
        part_fault = self.degrade and st.mode == Mode.FAULT and not (st.fault_flags & STOP_FAULTS)
        if st.mode != Mode.DISARMED and not part_fault:
            if self.host.authorized:
                return "mcu_armed"
            return f"mcu_{st.mode.name.lower()}"
        if self.port.older_nonzero_may_act(now_ns):
            return "older_drive_may_act"
        if self._unmeasured(reading):
            return None  # plan 2.2: no stand to judge; the arbiter's speed_unmeasured waiver let the entry through
        if not (reading.speed.valid and counts_still(self.samples, self.params) and self.arbiter.stop_confirmed):
            return "not_standing"
        return None

    # ------------------------------------------------------------------ design 6
    def _output(self, now_ns: int, out, reading: EncoderReading, rec: dict) -> float:
        a = self.arbiter
        if self.wheel_shut:
            self._shut_lets_go(now_ns)
        self._dir_cut = None
        self._perm_lim = None  # this cycle's arbiter permit limit (m/s), None without one
        self._board_hold = False  # this cycle's output held at 0 for the board's reversal wait
        if not self._no_escape():
            self.from_stand.end()  # another hand drives: the next goto starts at its own stand
        self._perm_arcs = None
        self._speed_valid = bool(reading.speed.valid)
        if self.escape is not None and self._escape_lost(now_ns, rec):
            return 0.0
        if self.phase != READY or not self.host.ready:
            self._drop_offer()
            return 0.0  # arming: the host owns the zero; STOPPING/unauthorized: observe only
        q_meas = reading.steering_rad
        self._split_k = None if self.wheel_split is None else self.wheel_split.curvature(q_meas)
        # a teleop command counts until its deadline, not at it (Codex re-review P2: the arbiter expires only past
        # the deadline -- at it, the old steering target must not be renewed)
        active = a.teleop is not None and int(a.teleop["deadline"] * 1e9) - now_ns >= MIN_LIFE_NS
        # a request that takes motion away waits behind a parts request for the next cycle's reading: the motion is
        # held now -- a hard zero, the steering kept (Link.motion_held, Codex impl review rounds 5-6 P1-1)
        held = self.degrade and bool(getattr(self.link, "motion_held", False))
        follow = (out.source == "teleop" and out.policy.drive_allowed and a.armed and a.preempt_latch is None
                  and active and bool(a.teleop.get("deadman")) and not held
                  and (reading.speed.valid or self._unmeasured(reading))
                  and (not self.strict or self._strict_measured(reading)))
        requested = a.drive.target(a.teleop, loaded=out.policy.loaded)[0] if a.teleop is not None else 0.0
        self._asked_mps = float(requested)
        perm = getattr(out, "permit", None)
        if perm is not None and math.isfinite(float(perm[0])):
            self._perm_lim = max(0.0, float(perm[0]))
        if requested != 0.0 and perm is not None and float(perm[0]) <= 0.0:
            self._dir_cut = perm[1]  # the asked direction's permit holds the output at 0 (round 28 P2-2)
        if self.escape is not None:
            return self._escape_output(now_ns, out, reading, rec, follow=follow, active=active, requested=requested)
        if not follow:
            self._drop_offer()
            if not self.holding and q_meas is not None:
                self.q_cmd = q_meas  # entering the hold: the steering stays where it is measured
            self.holding = True
        else:
            self.holding = False
        if self.q_cmd is None:
            if q_meas is None:
                self._pause(now_ns, "steering_invalid", rec)
                self._disarm(now_ns, "steering_invalid", rec)
                return 0.0
            self.q_cmd = q_meas
        speed = float(out.speed_mps) if follow else 0.0
        lift_step = self._lift_cycle(now_ns, out, active, held, rec)
        if lift_step is not None and lift_step.wheels_zero:
            speed = 0.0  # the lift first: jogging or settling, the wheels stay at 0 (item 6)
        q_cmd = [self.q_cmd]
        if self.degrade and not reading.steering_known:
            self.q_cmd, q_cmd = 0.0, [0.0]  # plan 2.2: no steering reading -- the command is straight
        elif follow:
            target = self.kin.steering_targets(out.curvature_inv_m)
            if target is None:
                self._pause(now_ns, "steering_invalid", rec)
                self._disarm(now_ns, "steering_invalid", rec)
                return 0.0
            arr = np.array([self.q_cmd], dtype=float)
            self.kin.slew_steering(arr, np.array([target[0]], dtype=float), self._step_s())
            self.q_cmd = float(arr[0])
            q_cmd = [self.q_cmd]
        if speed != 0.0:
            # the bundle TeleopDrive checks (measured curvature to the output's, with the margin), widened to the
            # curvature the submitted steering holds (Codex impl P1-2)
            k_meas = self.kin.held_curvature((q_meas,)) if q_meas is not None else None
            k_cmd = self.kin.held_curvature(q_cmd)
            ends = [k for k in (k_meas, k_cmd, float(out.curvature_inv_m)) if k is not None]
            curvs = bundle(min(ends), max(ends), a.config.teleop_limits.curvature_margin_inv_m)
            out_dir = 1 if speed > 0 else -1

            def limit_fn(d, v):
                lim, why = self._permit(curvs, d, v)
                if d == out_dir:
                    self._perm_arcs = (min(curvs), max(curvs))
                if d == out_dir and math.isfinite(float(lim)):
                    # the final check's permit in the output's own direction bounds the DRIVEs pending too (Codex
                    # impl review round 30 P1-1)
                    lo = max(0.0, float(lim))
                    self._perm_lim = lo if self._perm_lim is None else min(self._perm_lim, lo)
                return lim, why
            commanded = self._commanded(now_ns)
            out_speed = speed
            stood = self._stood(now_ns, reading, requested, commanded)
            if stood:
                rec["from_stand"] = True
            speed, why = output_direction_check(limit_fn, reading.speed, requested, speed, commanded, from_stand=stood)
            if speed == 0.0 and why is not None:
                self._dir_cut = why
            if why is not None:
                rec["direction_cut"] = why
            if speed != 0.0 and self.strict and self.assist is not None and self.assist.wants():
                self._perm_lim = max(self._perm_lim or 0.0, self._assist_room(curvs, speed, q_cmd))
            started = self._offer_or_start(now_ns, reading, rec, limit_fn, requested, out_speed, commanded, why)
            if started:
                return self._escape_output(now_ns, out, reading, rec, follow=follow, active=active,
                                           requested=requested)
        else:
            self._drop_offer()
        applied = self._submit(now_ns, speed, q_cmd, q_meas, follow, rec, lift=lift_step)
        if held and rec.get("port") == "queued":
            self._held_zeros.append(self.host.last_queued)  # this held cycle's own zero goes on
        return applied

    # ------------------------------------------------------------------ the teleop lift (hardware-day review item 6)
    def _lift_common(self, out, active: bool, held: bool, *, pressing: bool) -> str | None:
        """The conditions a jog and a lowering share: armed teleop, the policy, the live press, no hold above."""
        a = self.arbiter
        if a.mode != "TELEOP" or not a.armed or a.preempt_latch is not None:
            return "not_armed"
        if out.source != "teleop" or not out.policy.drive_allowed:
            return "policy"
        if pressing and not (active and a.teleop is not None and bool(a.teleop.get("deadman"))):
            return "no_input"
        if held:
            return "motion_held"
        return self._stopped_above()

    def _read_press(self, arm: tuple) -> None:
        if arm != self._press_arm:
            self._press_arm = arm
            if self._press_source is not None:
                self.lift_press = self._press_source()

    def _lower_blocker(self, out, active: bool, held: bool, *, pressing: bool, way: int = -1) -> str | None:
        """Why L1 (``way`` -1) or R1 (+1) may not move the lift open loop this cycle (None: it may) -- lift L2a-2 (plan
        3), lift by drive time: the firmware takes the DRIVE flag only with the lift cut by its sensor (not switched
        off), upward only on an image that names ``ol=1``, downward before that only on a multi-turn one; any other
        DRIVE with it is a bad value, so the host checks each of those first."""
        if self.lift_open_board:
            if self.lift_press is None:
                return "lift_timed_unreadable"  # which way the motor turns is written there
        else:
            if way > 0:
                return "not_armed" if self.lift_open_board is None and not self.lift_lower_board else "board_no_raise"
            if self.lift_lower_calibration is None:
                return "unsupported"
            if not self.lift_lower_board:
                return "board_single_turn"
        why = self._lift_common(out, active, held, pressing=pressing)
        if why is not None:
            return why
        st = self.host.state
        if st is None or st.mode != Mode.ARMED:
            return "not_armed"
        # plan 2026-12-11-fw-minimal-stops row 25: another calibration on a multi-turn image lowers with a warning
        # (lift_view lower.calibration_mismatch) -- the press is open loop, the operator watches the forks
        if self.part_off["lift"] or getattr(self.link, "lift_off_held", False) or self.parts_view()["lift"] != "missing":
            return "not_cut"  # a lift that works jogs; one switched off stays off
        if not self._input_released():
            return "drive_input"
        zero = self.lift_jog.wheels_zero_s(st)
        if zero is None or zero < LIFT_AFTER_WHEELS_S:
            return "wheels_settling"
        ok = [w for w in (0, 1) if self.mt.status(w).state == OK]
        if self.mt.measured():
            # both MTs read: the measured stop, from a valid speed -- a STATE gap that voids the speed is no stand
            # (Codex L2a-2 r1 P1-1, r3 P1-1)
            if not (self._speed_valid and self.arbiter.stop_confirmed):
                return "stand_unconfirmed"
        elif ok and not counts_still(self.samples, self.params, wheels=ok):
            return "stand_unconfirmed"  # one MT off or lost: the other still has to stand (Codex L2a-2 r2 P1-1)
        if self._lower_need_release:
            return "release_first"
        return None

    def _lift_blocker(self, out, active: bool, held: bool, *, pressing: bool) -> str | None:
        """Why a press may not jog the lift this cycle (None: it may). ``pressing`` False leaves out the live-input
        conditions: the console's buttons show the permit before a press."""
        a, st = self.arbiter, self.host.state
        if a.mode != "TELEOP" or not a.armed or a.preempt_latch is not None:
            return "not_armed"
        if out.source != "teleop" or not out.policy.drive_allowed:
            return "policy"  # the real truck's refusals (loaded, in a pocket, recovery) keep the lift too
        if pressing and not (active and a.teleop is not None and bool(a.teleop.get("deadman"))):
            return "no_input"
        if held:
            return "motion_held"
        stopped = self._stopped_above()
        if stopped is not None:
            return stopped
        if st is None or st.mode != Mode.ARMED or not math.isfinite(st.lift_m) \
                or st.fault_flags & FaultFlag.LIFT_SENSOR_INVALID:
            return "lift_unmeasured"
        if self.part_off["lift"] or self.parts_view()["lift"] != "ok" or getattr(self.link, "lift_off_held", False):
            return "lift_off"  # the operator's off stops the jog now; the next ARM cuts the axis
        if not self._input_released():
            return "drive_input"  # R2/L2 or the stick held: the drive, not the lift
        zero = self.lift_jog.wheels_zero_s(st)
        if zero is None or zero < LIFT_AFTER_WHEELS_S:
            return "wheels_settling"
        if self._speed_valid and self.mt.measured() and not a.stop_confirmed:
            return "stand_unconfirmed"
        return None

    def _lift_cycle(self, now_ns: int, out, active: bool, held: bool, rec: dict) -> LiftStep | None:
        if self.lift_jog is None:
            return None
        a, st = self.arbiter, self.host.state
        why = self._lift_blocker(out, active, held, pressing=True)
        self._lift_why = self._lift_blocker(out, active, held, pressing=False)
        tele = a.teleop if active else None
        lift_dir = 0 if tele is None else int(tele.get("lift_dir") or 0)
        released = None if a.teleop is None else a.teleop.get("lift_input_released")
        measured = float(st.lift_m) if st is not None and math.isfinite(st.lift_m) else None
        step = self.lift_jog.step(permit=why is None, lift_dir=lift_dir, released=released, measured=measured,
                                  msg=None if a.teleop is None else (a.arm_gen, a.teleop_seq))
        msg = None if a.teleop is None else (a.arm_gen, a.teleop_seq)
        if (self._lower_need_release and released is True and lift_dir == 0 and msg is not None
                and (self._lower_need_msg is None or msg[0] != self._lower_need_msg[0]
                     or msg[1] > self._lower_need_msg[1])):
            self._lower_need_release = False  # the jog's rule (teleop_lift._after_need)
        lower_why = self._lower_blocker(out, active, held, pressing=True, way=lift_dir or -1)
        self._lower_why = self._lower_blocker(out, active, held, pressing=False)
        self._raise_why = self._lower_blocker(out, active, held, pressing=False, way=1)
        if lower_why is not None and (lift_dir != 0 or released is False):
            # L1 or R1 held while its press may not run (lift off, a jog, settling, ...), or a lift button held without a
            # release (L1 with R1 sends 0, not released): it lowers only after a release (Codex L2a-2 r2 P1-2, r3 P1-2)
            self._lower_need_release = True
            self._lower_need_msg = msg
        if lift_dir != 0 and lower_why is None and not step.jog and self._press_dir in (0, lift_dir):
            # L2a-2, lift by drive time: L1 or R1 held on a cut lift -- the board moves it open loop while each DRIVE
            # asks (3 s per press at most); the wheels stay at 0. ``lift_m`` carries the press's duty, 0 the board's own
            if not self._lower_active:
                self._press_from_ns = int(now_ns)
            held_s = (int(now_ns) - self._press_from_ns) / 1e9
            mode, duty = self.lift_press.frame(lift_dir, held_s) if self.lift_open_board else ("lower", 0.0)
            step = LiftStep(duty, mode, True, False, step.ended)
            self._lower_active, self._press_dir = True, lift_dir
        else:
            if self._lower_active:
                self._lower_active, self._press_dir = False, 0
                if not (released is True and lift_dir == 0 and msg is not None):
                    # ended with L1 down or by the press timing out: a later release starts the next; a message
                    # that is itself the release counts (Codex L2a-2 r2 P2-3)
                    self._lower_need_release = True
                    self._lower_need_msg = msg
        if step.mode not in OPEN_LOOP and self._lower_frames:
            # the press ended (released or no longer allowed): its lowering frames still queued or being written never
            # reach the board after it, as a jog's do not
            frames = tuple(self._lower_frames)
            self.host.drop_frames(("DRIVE",), "lift_stop", keep_arming_zero=True, only=frames)
            self.host.void_inflight_drive(int(now_ns), "lift_stop", only=frames)
            self._lower_frames = []
        if step.ended and self.lift_jog.jog_frames:
            frames = tuple(self.lift_jog.jog_frames)
            self.host.drop_frames(("DRIVE",), "lift_stop", keep_arming_zero=True, only=frames)
            self.host.void_inflight_drive(int(now_ns), "lift_stop", only=frames)
            self.lift_jog.jog_frames = []  # gone: a reversal's own frames are made after this
        self._lift_step = step
        rec["lift"] = {"state": self.lift_jog.state, "dir": lift_dir, "why": why, "target_m": step.lift_m,
                       "mode": step.mode, "wheels_zero": step.wheels_zero, "lower_why": lower_why}
        if self.lift_jog.events:
            rec["lift_events"], self.lift_jog.events = self.lift_jog.events, []
        return step

    def _jog_now(self) -> bool:
        """A jog frame may still go: this cycle's step jogs under a permit, and the host still holds the arming it
        was made under (a bridge close's direct DISARM revokes it between cycles -- Codex impl r1 P1-2)."""
        s = self._lift_step
        return (s is not None and s.jog and self._lift_why is None and self.lift_jog.state == "jog"
                and self.host.ready and self.host.state is not None and self.lift_jog.arm is not None
                and self.lift_jog.arm == (self.host.state.boot_id, self.host.state.arm_gen))

    def lift_view(self) -> dict | None:
        if self.lift_jog is None:
            return None
        v = self.lift_jog.view(self._lift_why)
        s = self._lift_step
        # lift L2a-2: whether L1 may lower the cut lift open loop now, why not, and whether this cycle lowers
        st = self.host.state
        pressing = self._press_dir if s is not None and s.mode in OPEN_LOOP else 0
        v["raise"] = {"available": self._raise_why is None, "why": self._raise_why, "active": pressing > 0,
                      "duty": None if self.lift_press is None else self.lift_press.up_duty}
        v["lower"] = {"available": self._lower_why is None, "why": self._lower_why,
                      "active": pressing < 0,
                      "calibration_mismatch": self.lift_lower_calibration is not None and st is not None
                      and int(st.vehicle_calibration) != self.lift_lower_calibration}
        return v

    def _submit(self, now_ns: int, speed: float, q_cmd: list, q_meas, follow: bool, rec: dict,
                deadline_ns: int | None = None, lift: LiftStep | None = None) -> float:
        if speed == 0.0:
            if self.degrade and self._out_moving:
                # the open-loop output turns to 0 (a permit zero, a stop above the cap, the keys let go): the nonzero
                # DRIVEs made before never reach the board ahead of it -- queued ones dropped, the one being written
                # voided, zeros left alone (Codex impl review rounds 27-28 P1-1)
                made = tuple(o for o, _top, _v in self._made_nonzero)
                self.host.drop_frames(("DRIVE",), "zero_output", keep_arming_zero=True, nonzero_only=True)
                if made:
                    self.host.void_inflight_drive(int(now_ns), "zero_output", only=made)
            drive = self.kin.stopped(q_cmd)
        elif self.degrade and self._board_reverse_wait(1 if speed > 0 else -1):
            # the board has not yet stood REVERSE_HOLD_S: a zero goes instead, so its command never runs out while
            # the gate would refuse the other way (Codex impl review round 32)
            self._board_hold = True
            rec["board_reverse_hold"] = True
            speed = 0.0
            drive = self.kin.stopped(q_cmd)
        else:
            if self.degrade and self._perm_lim is not None:
                # the permit fell below DRIVEs made before (the first valid scan after an unjudged drive): those
                # faster than it never reach the board -- queued dropped, the one being written voided (Codex impl
                # review round 29 P1-1); a slew down under an unchanged permit cuts nothing
                over = tuple(o for o, _top, v in self._made_nonzero if v > self._perm_lim + 1e-6)
                if over:
                    self.host.drop_frames(("DRIVE",), "permit", keep_arming_zero=True, only=over)
                    self.host.void_inflight_drive(int(now_ns), "permit", only=over)
            kappa = self.kin.held_curvature(q_cmd) or 0.0
            raw = self.kin.command(speed, kappa)
            if self.degrade and not isinstance(raw, DriveRefusal):
                # plan 2.4: every wheel's open-loop duty (kff x target) within the operator's cap; latched (2.8), half
                # the effective cap -- the lower of the duty cap and the teleop command cap at this curvature
                lim = self._wheel_cap(1 if speed > 0 else -1, kappa)
                top = max(abs(float(w)) for w in raw.wheel_rates_rad_s)
                if top > lim:
                    # from the speed the wheel rate limit already left (rear_drive_command lowers it in a turn), not
                    # the one asked: scaling the asked speed lands a hair over the cap and the send gate drops every
                    # DRIVE (Codex no-cap r1 P2)
                    speed = float(raw.speed_mps) * lim / top
                    raw = self.kin.command(speed, kappa)
                    rec["duty_cap_cut"] = self.duty_cap
            if isinstance(raw, DriveRefusal):
                self._pause(now_ns, f"port_refused:{raw.reason}", rec)
                self._disarm(now_ns, "port_refused", rec)
                return 0.0
            drive = self.kin.finalize(raw, q_cmd, self._split_k)
            if self._split_k is not None:
                rec["wheel_split_inv_m"] = round(self._split_k, 4)
            speed = drive.speed_mps
        expires = self._deadline_ns(now_ns, follow)  # an active teleop command, wheels or steering only
        tele = self.arbiter.teleop
        # teleop console (e) design 4: the video deadline is this DRIVE's end -- the MCU running it out is stale_video
        video_end = (int(tele["deadline"] * 1e9) if follow and tele is not None
                     and tele.get("expiry") == "stale_video" and tele.get("deadline") is not None else None)
        if deadline_ns is not None:
            expires = min(expires, deadline_ns)  # the escape's end (design 4.3)
        # the video deadline still this DRIVE's end, with or without an escape's (Codex impl r1 P2-5)
        video_cut = video_end is not None and expires == video_end
        if expires <= now_ns:
            video_cut = False
            # the lease's end has come: nothing renews the old target -- the steering held where it is measured
            if q_meas is not None and deadline_ns is None:
                self.q_cmd, self.holding = q_meas, True
            q_cmd = [self.q_cmd]
            speed, drive = 0.0, self.kin.stopped(q_cmd)
            expires = now_ns + OUT_LIFE_NS if self.arbiter.lease is None else self._deadline_ns(now_ns, False)
            if expires <= now_ns:
                return 0.0  # no lease life left: no frame at all (the MCU's own expiry stops it)
        drive, reach = self._assisted(now_ns, drive, rec)  # reach: the axle speed its duty stands for (the gate's)
        lift_m, lift_mode = (0.0, "keep") if lift is None else (lift.lift_m, lift.mode)
        cmd = self.port.make_command(now_ns, expires, drive, q_cmd, lift_m, lift_mode)
        res = self.port.command(cmd, now_ns)
        rec["port"] = res.kind if res.reason is None else f"{res.kind}:{res.reason}"
        if res.kind != "queued":
            self._pause(now_ns, f"port_{res.kind}:{res.reason}", rec)
            self._disarm(now_ns, "port_not_queued", rec)
            return 0.0
        self._wheel_target = (tuple(float(w) for w in drive.wheel_rates_rad_s), expires)
        if self.lift_jog is not None:
            if lift is not None:
                self.lift_jog.frame_queued(self.host.last_queued, self.host.last_queued_seq, lift)
                if lift.mode in OPEN_LOOP:
                    self._lower_frames.append(self.host.last_queued)
                    del self._lower_frames[:-32]
            if speed != 0.0:
                self.lift_jog.wheels_made(self.host.last_queued_seq)
        st = self.host.state
        if video_cut and st is not None and self.host.last_queued_seq is not None:
            self._video_cut[int(self.host.last_queued_seq) & 0xFFFF] = (st.boot_id, st.arm_gen, int(expires))
            while len(self._video_cut) > 64:
                self._video_cut.popitem(last=False)
        a = self.arbiter
        self._made_under = (a.control_gen, a.arm_gen, a.armed)
        if speed != 0.0:
            self._made_nonzero.append((self.host.last_queued, max(abs(float(w)) for w in drive.wheel_rates_rad_s),
                                       abs(reach)))
        self._made_all.append((self.host.last_queued, self._made_under, reach,
                               max(abs(float(w)) for w in drive.wheel_rates_rad_s), self.kin.held_curvature(q_cmd) or 0.0))
        self._out_moving = speed != 0.0
        if speed != 0.0:
            self._out_kappa = self.kin.held_curvature(q_cmd) or 0.0  # the console's cap at the turn driven
            self._out_dir = 1 if speed > 0 else -1
        wait = self._first_duty.get(1 if speed > 0 else -1) if speed != 0.0 else None
        if wait is not None and wait["seq"] is None:
            # the first nonzero DRIVE in the latch's direction made after it (round 4 P1-2: made, not written -- the
            # ones made before it were dropped); a STATE that has received it shows a duty decided under the latch
            wait["seq"] = int(self.host.last_queued_seq)
        if speed != 0.0:
            self.last_cmd = (reach, expires)  # a nonzero DRIVE may act until its expiry, whatever follows it
            if self.escape is not None:
                rec.setdefault("escape", {})["expires_ns"] = expires
        return speed

    # ------------------------------------------------------- the wall escape (standing-direction-rule design 4)
    def _log_escape(self, now_ns: int, event: str, **fields) -> None:
        entry = {"now_ns": now_ns, "event": event, **fields}
        self.escape_log.append(entry)
        self._events_out.append(entry)  # the cycle's record carries it (Codex impl review P2-2)

    def _no_escape(self) -> bool:
        """The goto client (``strict``) or the explorer (``unattended``) drives, or a DEGRADE session, where a person is
        offered none (with ``--obstacle-stop`` alone an obstacle holds there; it is only shown otherwise)."""
        return self.strict or self.unattended or self.degrade

    def _stood(self, now_ns: int, reading: EncoderReading, requested: float, commanded: float) -> bool:
        """``FromStand`` for this cycle's output, wherever no escape is offered (``_no_escape``): elsewhere the operator's
        approved escape is the way out (design 4). Without it a wall ahead held the explorer's way back at 0 for as long
        as it stood there (2026-12-25)."""
        if not self._no_escape() or requested == 0.0 or not reading.speed.valid or not self.samples:
            return False
        standing = (commanded == 0.0 and counts_still(self.samples, self.params)
                    and not self.port.older_nonzero_may_act(now_ns))
        return self.from_stand.ok(1 if requested > 0 else -1, newest=self.samples[-1].state, standing=standing,
                                  arm_gen=self.arbiter.arm_gen, commanded_mps=commanded)

    def _since(self, rx: int) -> list:
        """The STATEs taken after receive number ``rx`` (``samples`` is trimmed from the front only)."""
        first = self.rx_count - len(self.samples)  # the receive number before samples[0]
        return self.samples[max(0, rx - first):]

    def _follow(self, track: dict, d: int | None = None) -> str | None:
        """Every STATE since ``track["last_t"]``: each wheel's cumulative absolute travel and, while escaping (``d``),
        the count reverse against the best progress and the steering on every STATE (Codex impl review P2-1)."""
        for smp in self._since(track["last_rx"]):
            st = smp.state
            # new by receive number (one read hands its STATEs one time, Codex impl re-review 2), the boot first: a
            # new boot's MCU clock may start below the old one's (Codex impl re-review P2-1)
            track["last_rx"] += 1
            if st.boot_id != track["boot"]:
                return "boot"
            if st.mcu_time_us <= track["last_t"]:
                continue
            c = (st.wheel_count_left, st.wheel_count_right)
            why = None
            for w in (0, 1):
                step = wheel_count_delta(c[w], track["last_c"][w])
                track["travel"][w] += abs(step) * 2.0 * math.pi * self.params.radius_m[w] / self.params.counts_per_rev[w]
                if d is not None:
                    prog = wheel_count_delta(c[w], track["c0"][w]) * d
                    track["best"][w] = max(track["best"][w], prog)
                    if track["best"][w] - prog > ESCAPE_REVERSE_COUNTS:
                        why = why or "wheel_reverse"
            track["last_c"], track["last_t"] = c, st.mcu_time_us
            if d is not None and why is None:
                q = float(st.steering_rad)
                if not (math.isfinite(q) and abs(q) <= self.kin.straight_threshold_rad):
                    why = "steering"
            if why is not None:
                return why
        return None

    def _tail_step(self, now_ns: int, applied: float, rec: dict) -> None:
        """Design 4.3's record after an end: the travel from the escape's start to the stand, or to the general rule
        driving again (the hand-over), or for ESCAPE_SETTLE_S at most."""
        t = self._tail
        # a stand only from STATEs received after the end, on a valid fresh reading (Codex impl re-review P2-2)
        after = self._since(t["end_rx"])
        if self._follow(t) == "boot":
            event = "settle_lost"
        elif applied != 0.0:
            event = "handed_over"
        elif self.reading is not None and self.reading.speed.valid and counts_still(after, self.params):
            event = "settled"
        elif now_ns - t["end_ns"] > ESCAPE_SETTLE_S * 1e9:
            event = "settle_timeout"
        else:
            return
        self._tail = None
        self._log_escape(now_ns, event, offer_id=t["offer_id"], travel_m=[round(x, 5) for x in t["travel"]],
                         after_end_s=round((now_ns - t["end_ns"]) / 1e9, 3))

    def _drop_offer(self) -> None:
        self.offer, self._approved = None, None

    def offer_view(self) -> dict | None:
        """The state message's ``escape_offer`` (design 4.1)."""
        o = self.offer
        if o is None or self.escape is not None:
            return None
        return {k: o[k] for k in ("offer_id", "direction", "blocked", "reason")}

    def escape_view(self) -> dict | None:
        """The state message's ``escape``: the escape running."""
        e = self.escape
        if e is None:
            return None
        return {"offer_id": e["offer_id"], "direction": e["d"], "travel_m": [round(t, 4) for t in e["travel"]],
                "elapsed_s": round((e["last_ns"] - e["start_ns"]) / 1e9, 3), "budget_m": ESCAPE_DISTANCE_M,
                "time_s": ESCAPE_TIME_S}

    def approve_escape(self, msg: dict, now_mono: float) -> str | None:
        """The arbiter's ``escape_approve`` handler (design 4.2): the current offer, of its generations, once."""
        now_ns = int(now_mono * 1e9)
        why = None
        o = self.offer
        if self.escape is not None:
            why = "escape_active"
        elif o is None or msg["offer_id"] != o["offer_id"]:
            why = "escape_no_offer"
        elif msg["control_gen"] != o["control_gen"] or msg["arm_gen"] != o["arm_gen"]:
            why = "escape_stale"
        if why is not None:
            self._log_escape(now_ns, "refused", offer_id=msg["offer_id"], reason=why)
            return why
        self._approved = o["offer_id"]
        self._log_escape(now_ns, "approved", offer_id=o["offer_id"])
        return None

    def _offer_or_start(self, now_ns, reading, rec, limit_fn, requested, out_speed, commanded, cut) -> bool:
        """Design 4.1: an offer while the requested direction's own permit allows the output and only the unasked
        direction holds it, at a fresh stand with nothing nonzero in effect and the steering straight; an approval
        of the offer starts the escape (returns True). Never in a DEGRADE session (plan 2.3: open loop cannot tell
        its distance evidence is lost)."""
        a = self.arbiter
        if self.degrade:
            self._drop_offer()
            return False
        d = 0 if requested == 0.0 else (1 if requested > 0 else -1)
        ok = False
        if cut is not None and d != 0 and (out_speed > 0) == (d > 0):
            _al, why, hold, _drv, _uns = direction_limits(limit_fn, reading.speed, d, abs(out_speed), commanded)
            own, _w = limit_fn(d, abs(out_speed))
            q = reading.steering_rad
            ok = (hold and own >= abs(out_speed) and counts_still(self.samples, self.params) and a.stop_confirmed
                  and not self.port.older_nonzero_may_act(now_ns) and commanded == 0.0
                  and q is not None and abs(q) <= self.kin.straight_threshold_rad)
        if not ok:
            self._drop_offer()
            return False
        o = self.offer
        if o is None or (o["direction"], o["control_gen"], o["arm_gen"]) != (d, a.control_gen, a.arm_gen):
            self._approved = None
            o = self.offer = {"offer_id": next(self._offer_ids), "direction": d, "blocked": -d, "reason": why,
                              "control_gen": a.control_gen, "arm_gen": a.arm_gen}
            self._log_escape(now_ns, "offer", **{k: o[k] for k in ("offer_id", "direction", "blocked", "reason")})
        rec["escape_offer"] = o["offer_id"]
        if self._approved != o["offer_id"]:
            return False
        last = self.samples[-1].state
        self.escape = {"offer_id": o["offer_id"], "d": d, "q": float(reading.steering_rad), "start_ns": now_ns,
                       "last_ns": now_ns, "deadline_ns": now_ns + int(ESCAPE_TIME_S * 1e9),
                       "control_gen": a.control_gen, "arm_gen": a.arm_gen, "disconnects": self.host.disconnects,
                       "boot": last.boot_id, "c0": (last.wheel_count_left, last.wheel_count_right),
                       "last_c": (last.wheel_count_left, last.wheel_count_right), "last_t": last.mcu_time_us,
                       "last_rx": self.rx_count,
                       "best": [0, 0], "travel": [0.0, 0.0]}
        self._drop_offer()
        self.q_cmd, self.holding = self.escape["q"], True
        self._log_escape(now_ns, "start", offer_id=o["offer_id"], direction=d, steering_rad=self.escape["q"])
        return True

    def _escape_end(self, now_ns: int, reason: str, rec: dict, *, stop: bool) -> None:
        e = self.escape
        self.escape = None
        self._drop_offer()
        self.host.drop_drives(f"escape_{reason}")
        self._log_escape(now_ns, "end", offer_id=e["offer_id"], reason=reason, stop=stop,
                         travel_m=[round(t, 5) for t in e["travel"]],
                         elapsed_s=round((now_ns - e["start_ns"]) / 1e9, 3), steering_rad=e["q"])
        rec["escape_end"] = reason
        self._tail = {"offer_id": e["offer_id"], "boot": e["boot"], "last_c": e["last_c"], "last_t": e["last_t"],
                      "last_rx": e["last_rx"], "travel": list(e["travel"]), "end_ns": now_ns,
                      "end_rx": self.rx_count}
        if stop:
            if self.arbiter.mode != "STOPPED":
                self._stop(now_ns, f"escape:{reason}", rec)
            if self.phase in (ARMING, READY):
                self._disarm(now_ns, f"escape_{reason}", rec)

    def _escape_runs_out(self, now_ns: int, deadline_ns: int) -> bool:
        """Whether the escape's next DRIVE, cut at the escape's deadline, could leave the board without a command
        before a zero decided at the next decision reaches it (Codex host-clock impl r4 P2-1, r5 P2-2): the board
        counts the cut validity in MCU ms from the echo's acquisition (``valid_after_echo_ms`` on the newest STATE's
        receipt), so its earliest run-out on MONOTONIC is that acquisition's lower end plus the MCU length's lower
        bound; the next decision may come as late as a D5 stall (``ESCAPE_END_STALL_S``) or the last real gap. Then
        the time end comes now: its zero goes out while the last nonzero DRIVE still holds, instead of the board's own
        STOPPING stopping the session. The operator's command deadline and the lease cut every teleop DRIVE the same
        way, renewed each cycle (the general rule: a command not renewed lets the board stop); the video deadline is
        the video braking's own end."""
        if not self.samples:
            return True
        smp = self.samples[-1]
        d = self.delays.delay_s(smp)
        span = int(deadline_ns) - int(smp.host_ns)
        if d is None or span <= 0:
            return True
        cap = int(self.host.cfg.cap_ms)
        valid = min(cap, mcu_span_ms(span))
        if valid >= min(cap, mcu_span_ms(int(now_ns) + OUT_LIFE_NS - int(smp.host_ns))):
            # the decision's own life binds, not the escape's cut: the board holds this DRIVE as any teleop DRIVE
            # (Codex host-clock impl r6 P2-1) -- the escape's end is not what would run it out
            return False
        runout = int(smp.host_ns) - int(math.ceil(d * 1e9)) + mono_floor_ns(valid)
        wait_ns = int(max(self._decision_gap_s(), ESCAPE_END_STALL_S) * 1e9) + ESCAPE_END_ALLOWANCE_NS
        return runout < now_ns + wait_ns

    def _escape_lost(self, now_ns: int, rec: dict) -> bool:
        """Design 4.3: an operator STOP, a lease loss, a disarm, a generation change or a reconnect ends it at once."""
        a, e = self.arbiter, self.escape
        if self.video_brake is not None:
            # the escape's DRIVE ran out on the video deadline: the braking owns the end (Codex impl r2 P2-3)
            self._escape_end(now_ns, "video", rec, stop=False)
            return True
        if (self.phase == READY and self.host.ready and a.control_gen == e["control_gen"]
                and a.arm_gen == e["arm_gen"] and self.host.disconnects == e["disconnects"]):
            return False
        self._escape_end(now_ns, "generation", rec, stop=True)
        return True

    def _escape_watch(self, reading: EncoderReading) -> str | None:
        """Every STATE since the last cycle (``_follow``: travel, count reverse, steering); then the yaw and per-wheel
        overspeed on the reading (design 4.3)."""
        why = self._follow(self.escape, self.escape["d"])
        if why is not None:
            return why
        if reading.yaw_rate is not None and abs(reading.yaw_rate) > ESCAPE_YAW_RAD_S:
            return "yaw"
        if reading.wheel_mps is not None and max(abs(v) for v in reading.wheel_mps) > \
                ESCAPE_MPS + ESCAPE_WHEEL_MARGIN_MPS:
            return "wheel_overspeed"
        return None

    def _escape_output(self, now_ns, out, reading, rec, *, follow, active, requested) -> float:
        """Design 4.3: straight in the approved direction at ESCAPE_MPS at most, the requested direction's permit
        as usual; the immediate stops, then the normal ends (distance by the measured formula, time, permit)."""
        a, e = self.arbiter, self.escape
        e["last_ns"] = now_ns
        d = e["d"]
        rec["escape"] = {"offer_id": e["offer_id"], "deadline_ns": e["deadline_ns"]}
        why = None
        if not reading.speed.valid:
            why = "speed_invalid"
        elif a.teleop is None or not active or not a.teleop.get("deadman"):
            why = "deadman"
        elif requested == 0.0 or (1 if requested > 0 else -1) != d:
            why = "request"
        elif not follow:
            why = "policy"
        elif reading.steering_rad is None or abs(reading.steering_rad) > self.kin.straight_threshold_rad:
            why = "steering"
        else:
            why = self._escape_watch(reading)
        if why is not None:
            self._escape_end(now_ns, why, rec, stop=True)
            return 0.0
        q_cmd = [e["q"]]
        self.q_cmd, self.holding = e["q"], True
        speed = d * min(abs(float(out.speed_mps)), ESCAPE_MPS) if (out.speed_mps > 0) == (d > 0) else 0.0
        reach = escape_stop_reach_m(max(e["travel"]), reading, self.params, cycle_s=self._decision_gap_s())
        rec["escape"].update(travel_m=list(e["travel"]), reach_m=reach)
        end = None
        if now_ns >= e["deadline_ns"] or self._escape_runs_out(now_ns, e["deadline_ns"]):
            end = "time"
        elif reach >= ESCAPE_DISTANCE_M:
            end = "distance"
        elif speed == 0.0:
            end = "permit"  # the arbiter's own target went to zero (its permit) -- it was nonzero at the offer
        else:
            k = [k for k in (self.kin.held_curvature(q_cmd), self.kin.held_curvature((reading.steering_rad,)), 0.0)
                 if k is not None]
            curvs = bundle(min(k), max(k), a.config.teleop_limits.curvature_margin_inv_m)
            allowed, _w = self.floor_permit(curvs, d, abs(speed))
            if allowed < abs(speed):
                end = "permit"
        if end is not None:
            self._escape_end(now_ns, end, rec, stop=False)
            return self._submit(now_ns, 0.0, q_cmd, reading.steering_rad, False, rec)
        return self._submit(now_ns, speed, q_cmd, reading.steering_rad, True, rec, deadline_ns=e["deadline_ns"])


__all__ = ["START_GUIDANCE", "START_GUIDANCE_TEXT", "EncoderReading", "EncoderSpeedParams", "STANDING_MPS", "bench_safety", "command_cap_mps",
           "direction_limits", "encoder_speed", "enforce_real", "real_auto_refusal", "load_bridge_params", "real_teleop_limits", "TeleopBridge", "counts_still", "DelayBound", "output_direction_check", "ESCAPE_MPS", "ESCAPE_DISTANCE_M",
           "ESCAPE_TIME_S", "ESCAPE_BRAKE_MIN_MPS2", "escape_stop_reach_m"]
