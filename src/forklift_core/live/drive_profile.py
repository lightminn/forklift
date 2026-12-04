"""Open-loop drive profiles for the M1-M3 floor measurements (docs/design/2026-11-14-profile-drive-and-m-analysis.md 2,
G6).

A profile replaces only the operator's joystick: the runner rewrites the ``speed_ratio`` and ``curvature_ratio`` of each
``teleop`` message the console sends, and nothing else -- it never makes a message, so the deadman, the request
tokens, the lease, the command age, the arbiter, ``TeleopDrive``, the floor permit, the safety speed, the steering
slew and the MCU stop the truck as they do under the hand. What it asks for is a request; what was driven is in the
record (the bridge's applied command and the measured q), and a trial the gates reshaped is void.

Segments: ``presteer`` (speed 0 until the measured q sits at the target), ``hold`` (speed 0 for a time: the bias
windows), ``drive`` (a speed over an encoder distance with a curvature shape: constant, a sine merge, or a q step in
time). The encoder distance repeats the command; it is not the true distance.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field
from typing import NamedTuple

SCHEMA = "drive_profile/1"
PRESTEER_TOL_RAD = 0.02  # the measured q within this of the target ...
PRESTEER_SETTLE_S = 0.5  # ... for this long ends a presteer
PRESTEER_TIMEOUT_S = 5.0
STILL_START_S = 1.0  # a trial starts only after this long standing (encoder speed under the stop speed)
RAMP_SLACK_S = 0.1  # the speed check starts this long after the planned acceleration ends
OVERTIME_FACTOR = 1.5
OVERTIME_SLACK_S = 1.0
UNDER_REACH_TOL_RAD = 0.02
Q_STEP_SETTLE_S = 1.0  # after a q step's slew, this long at the new curvature before the segment may end


@dataclass(frozen=True)
class ProfileLimits:
    cap_mps: float  # the teleop command cap (forward and reverse)
    kappa_max: float  # the teleop curvature limit
    kappa_rate: float  # the teleop curvature rate (1/m/s)
    q_rate: float  # the host's steering slew on q (rad/s)
    accel_mps2: float
    q_of_kappa: Callable[[float], float]
    kappa_of_q: Callable[[float], float]
    max_total_s: float = 600.0


@dataclass(frozen=True)
class Segment:
    label: str
    kind: str  # presteer | hold | drive
    hold_s: float = 0.0
    speed_mps: float = 0.0
    distance_m: float = 0.0
    kappa: float = 0.0  # presteer target, or a drive's constant / starting curvature
    merge: tuple | None = None  # (peak, length)
    step: tuple | None = None  # (to_kappa, after_s)
    q_step_ramp_s: float | None = None
    at_max: bool = False  # a constant drive at the teleop curvature limit (under-reach is checked)

    @property
    def peak_kappa(self) -> float | None:
        return None if self.merge is None else self.merge[0]

    def kappa_at(self, s_m: float, t_s: float) -> float:
        """The requested curvature at encoder distance ``s_m`` and ``t_s`` after the drive began."""
        if self.merge is not None:
            peak, length = self.merge
            return peak * math.sin(2 * math.pi * min(max(s_m, 0.0), length) / length)
        if self.step is not None and t_s >= self.step[1]:
            return self.step[0]
        return self.kappa


@dataclass(frozen=True)
class Profile:
    name: str
    segments: tuple
    planned_s: float


def _kappa(value, lim: ProfileLimits, where: str) -> float:
    if value == "max":
        return lim.kappa_max
    if value == "-max":
        return -lim.kappa_max
    k = float(value)
    if not math.isfinite(k) or abs(k) > lim.kappa_max + 1e-12:
        raise ValueError(f"{where}: curvature {value} outside the teleop limit {lim.kappa_max} 1/m")
    return k


def _dq_dkappa(lim: ProfileLimits) -> float:
    """The largest |dq/dkappa| over the teleop range (numerical)."""
    n, k = 200, lim.kappa_max
    h = k / n
    return max(abs(lim.q_of_kappa(-k + (i + 1) * h) - lim.q_of_kappa(-k + i * h)) / h for i in range(2 * n))


def parse_profile(data: dict, lim: ProfileLimits) -> Profile:
    """Read and check a profile (design 2.1). Anything the gates would reshape is refused, so the command the record
    shows follows the profile when no gate intervenes."""
    if not isinstance(data, dict) or data.get("schema") != SCHEMA:
        raise ValueError(f"a profile needs schema {SCHEMA!r}")
    if data.get("load", "empty") != "empty":
        raise ValueError("only empty-truck profiles: loaded teleop is refused on the real truck (lead decision (a))")
    raw = data.get("segments")
    if not isinstance(raw, list) or not raw or not all(isinstance(r, dict) for r in raw):
        raise ValueError("a profile needs segments, each a mapping")
    try:
        return _parse_segments(data, raw, lim)
    except (TypeError, KeyError) as e:  # a missing or ill-typed field: one kind of refusal
        raise ValueError(f"malformed profile: {e!r}") from e


def _finite(value, where: str, what: str) -> float:
    v = float(value)
    if not math.isfinite(v):
        raise ValueError(f"{where}: {what} must be finite")
    return v


def _parse_segments(data: dict, raw: list, lim: ProfileLimits) -> Profile:
    dq = _dq_dkappa(lim)
    segs, current, planned = [], None, 0.0
    for i, r in enumerate(raw):
        label = str(r.get("label", f"seg{i}"))
        where = f"segment {i} ({label})"
        if "presteer_kappa_inv_m" in r or "presteer_q_rad" in r:
            k = (_kappa(r["presteer_kappa_inv_m"], lim, where) if "presteer_kappa_inv_m" in r
                 else _kappa(lim.kappa_of_q(float(r["presteer_q_rad"])), lim, where))
            segs.append(Segment(label, "presteer", kappa=k))
            current, planned = k, planned + PRESTEER_TIMEOUT_S
            continue
        if current is None:
            raise ValueError(f"{where}: a profile starts with a presteer (the standing q is not known)")
        if "hold_s" in r:
            h = _finite(r["hold_s"], where, "hold_s")
            if not h > 0:
                raise ValueError(f"{where}: hold_s must be positive")
            segs.append(Segment(label, "hold", hold_s=h, kappa=current))
            planned += h
            continue
        v = _finite(r.get("speed_mps", 0.0), where, "speed_mps")
        if not (math.isfinite(v) and 0.0 < abs(v) <= lim.cap_mps + 1e-12):
            raise ValueError(f"{where}: speed {v} m/s must be nonzero and within the teleop cap {lim.cap_mps:.3f}")
        merge = step = ramp = None
        at_max = False
        if "s_merge" in r:
            off = _finite(r["s_merge"]["offset_m"], where, "offset_m")
            length = _finite(r["s_merge"]["length_m"], where, "length_m")
            if not length > 0 or off == 0.0:
                raise ValueError(f"{where}: a merge needs length_m > 0 and a nonzero offset_m (its sign is the side)")
            peak = 2 * math.pi * off / length ** 2
            _kappa(abs(peak), lim, where)
            rate = abs(peak) * 2 * math.pi / length * abs(v)
            if rate > lim.kappa_rate + 1e-12:
                raise ValueError(f"{where}: curvature rate {rate:.3f} 1/m/s over the teleop rate {lim.kappa_rate}")
            if rate * dq > lim.q_rate + 1e-12:
                raise ValueError(f"{where}: q rate {rate * dq:.3f} rad/s over the steering slew {lim.q_rate}")
            d = float(r.get("distance_m", length))
            if abs(d - length) > 1e-9:
                raise ValueError(f"{where}: a merge's distance is its length")
            merge, k0 = (peak, length), 0.0
        else:
            k0 = (_kappa(r["kappa_inv_m"], lim, where) if "kappa_inv_m" in r
                  else _kappa(lim.kappa_of_q(float(r["q_rad"])), lim, where))
            at_max = r.get("kappa_inv_m") in ("max", "-max")
            d = _finite(r["distance_m"], where, "distance_m")
            if "q_step" in r:
                to = _kappa(lim.kappa_of_q(float(r["q_step"]["to_rad"])), lim, where)
                after = _finite(r["q_step"]["after_s"], where, "q_step after_s")
                if after < abs(v) / lim.accel_mps2 + 0.5:
                    raise ValueError(f"{where}: q_step after_s must leave the speed settled (>= ramp + 0.5 s)")
                step = (to, after)
                # the step is reshaped twice: TeleopDrive's curvature rate, then the host's q slew -- the longer wins
                ramp = max(abs(to - k0) / lim.kappa_rate, abs(lim.q_of_kappa(to) - lim.q_of_kappa(k0)) / lim.q_rate)
                # the step, its slew and a settled response must happen before the segment's distance runs out
                need_s = after + ramp + Q_STEP_SETTLE_S
                if d / abs(v) + abs(v) / (2 * lim.accel_mps2) < need_s:
                    raise ValueError(f"{where}: distance {d} m at {abs(v)} m/s ends before the q step settles "
                                     f"(needs about {need_s:.1f} s)")
        if not d > 0:
            raise ValueError(f"{where}: distance_m must be positive")
        if abs(k0 - current) > 1e-9:
            raise ValueError(f"{where}: curvature {k0} does not continue from {current} (add a presteer)")
        seg = Segment(label, "drive", speed_mps=v, distance_m=d, kappa=k0, merge=merge, step=step,
                      q_step_ramp_s=ramp, at_max=at_max)
        segs.append(seg)
        current = seg.kappa_at(d, math.inf)
        planned += d / abs(v) + abs(v) / lim.accel_mps2
    if planned > lim.max_total_s:
        raise ValueError(f"planned total {planned:.0f} s over {lim.max_total_s:.0f} s")
    return Profile(str(data.get("name", "")), tuple(segs), planned)


class Observation(NamedTuple):
    """One bridge cycle as the runner sees it, after the core decided (design 2: request vs what was driven)."""

    dt_s: float
    speed_valid: bool
    speed_mps: float  # the encoder's signed speed
    meas_q: float | None
    armed: bool
    mode: str
    target_mps: float  # the arbiter's output
    applied_mps: float  # what the bridge put on the port
    applied_q: float | None
    permit: tuple | None  # (limit, reason) of the arc bundle
    port: str | None
    direction_cut: object
    stop: object
    deadman: bool = False  # the deadman of the command the arbiter accepted (never a message it refused)
    policy: str | None = None  # the arbiter's policy reason
    # a DEGRADE session (teleop degraded parts, Codex impl review round 15 P1-1): a drive whose speed stays unmeasured
    # past the ramp has no distance to end on -- the trial is void instead of driven on to the overtime
    unmeasured_ends: bool = False


@dataclass
class ProfileRunner:
    profile: Profile
    limits: ProfileLimits
    tolerance_mps: float = 0.005
    state: str = "idle"  # idle | running | zeroing
    trial: int = 0
    result: str | None = None
    under_reached: list = field(default_factory=list)

    def __post_init__(self) -> None:
        self._marks: list = []
        self.zero_now = False  # the request just dropped to zero (an end, or a drive into a stand): apply it at once
        self._row_s: float | None = None
        self._reset()

    def _reset(self) -> None:
        self.i = 0
        self.seg_t = 0.0
        self.s_m = 0.0
        self.moving = False  # the drive segment has begun (the deadman was held)
        self.drive_t = 0.0
        self.unmeasured_t = 0.0  # the drive's time since its speed was last measured
        self.measured = False  # the trial's speed was measured once: the start's grace is over
        self.settle_t = 0.0
        self.reached = False
        self.req_mps = 0.0
        self.req_kappa = 0.0

    @property
    def segment(self) -> Segment | None:
        return self.profile.segments[self.i] if self.state == "running" else None

    def take_marks(self) -> list:
        out, self._marks = self._marks, []
        return out

    def _enter(self, host_ns: int) -> None:
        self.seg_t = self.s_m = self.drive_t = self.settle_t = self.unmeasured_t = 0.0
        self.moving = self.reached = False
        self._marks.append({"label": f"profile:{self.trial}:{self.segment.label}:start", "host_ns": host_ns})

    def start(self, now_ns: int, *, standstill_s: float, armed: bool) -> str | None:
        """None when a trial starts; else why not (busy, not_armed, not_still)."""
        if self.state != "idle":
            return "busy"
        if not armed:
            return "not_armed"
        if standstill_s < STILL_START_S:
            return "not_still"
        self.trial += 1
        self.result, self.under_reached = None, []
        self._reset()
        self.state = "running"
        self._enter(now_ns)
        return None

    def rewrite(self, msg: dict) -> dict:
        """The operator's teleop message with the profile's two ratios (idle: untouched; ended: zeros until the
        hold is let go). Never makes a message.

        The hold: the console has had no deadman button since 2026-12-04 and sends ``deadman`` for "a control is
        held", steering or the forks alone included. Under a profile steering or the forks held alone are not the
        hold: the accepted command the bridge reads carries ``deadman`` true only with a speed input (either sign)
        or with no steering and no forks (the rehearsal's stand-in holds with every ratio 0) (Codex no-deadman P2)."""
        if msg.get("t") != "teleop" or self.state == "idle":
            return msg
        hold = msg.get("deadman") is True and (msg.get("speed_ratio") != 0
                                               or (msg.get("curvature_ratio") == 0 and not msg.get("lift_dir")))
        if self.state == "zeroing":
            return {**msg, "deadman": hold, "speed_ratio": 0.0, "curvature_ratio": 0.0}
        return {**msg, "deadman": hold, "speed_ratio": self.req_mps / self.limits.cap_mps,
                "curvature_ratio": self.req_kappa / self.limits.kappa_max}

    def _presteer_check(self, q: float | None, target: float) -> bool:
        return q is not None and abs(q - self.limits.q_of_kappa(target)) <= PRESTEER_TOL_RAD

    def _end(self, result: str) -> None:
        self.result = result
        self.state = "zeroing"
        self.req_mps = self.req_kappa = 0.0
        self.zero_now = True

    def _next(self, host_ns: int) -> None:
        seg = self.segment
        self._row_s = self.s_m  # the row of this cycle shows where the finished segment ended
        if seg.kind == "drive" and seg.at_max and not self.reached:
            self.under_reached.append(seg.label)
        segs = self.profile.segments
        nxt = segs[self.i + 1] if self.i + 1 < len(segs) else None
        # a drive followed by a drive the same way keeps moving: no drop to zero, the deadman still held, and the
        # distance past the boundary carried into the next segment (an M3 merge then its continuation)
        cont = seg.kind == "drive" and nxt is not None and nxt.kind == "drive" and \
            (nxt.speed_mps > 0) == (seg.speed_mps > 0)
        carry = self.s_m - seg.distance_m if cont else 0.0
        if seg.kind == "drive" and not cont:
            # the next segment stands (or the drive reverses): the accepted command's speed goes to zero now, and so
            # does the request, so a message rewritten before the next cycle cannot raise it again
            self.zero_now = True
            self.req_mps = 0.0
        self.i += 1
        if self.i >= len(segs):
            self._end("done")
        else:
            self._enter(host_ns)
            if cont:
                self.moving, self.s_m = True, carry

    def step(self, now_ns: int, obs: Observation) -> dict | None:
        """Advance one bridge cycle; returns the profile row (None when idle)."""
        if self.state == "zeroing":
            self._row_s = None
            row = self._row(now_ns, obs, None)
            if not obs.deadman:
                self.state = "idle"
            return row
        if self.state != "running":
            return None
        seg, index = self.segment, self.i  # the row names this cycle's segment, even when the cycle ends it
        self._row_s = None
        if not obs.armed or obs.mode != "TELEOP":
            # the gate that disarmed (an operator STOP, a lease, command age or feedback loss) stays in the result
            self._end("void:disarmed" + (f":{obs.stop}" if obs.stop else ""))
            return self._row(now_ns, obs, seg, index)
        if obs.stop:
            self._end(f"void:stopped:{obs.stop}")
            return self._row(now_ns, obs, seg, index)
        self.seg_t += obs.dt_s
        if seg.kind == "presteer":
            self.req_mps, self.req_kappa = 0.0, seg.kappa
            self.settle_t = self.settle_t + obs.dt_s if self._presteer_check(obs.meas_q, seg.kappa) else 0.0
            if self.settle_t >= PRESTEER_SETTLE_S:
                self._next(now_ns)
            elif self.seg_t >= PRESTEER_TIMEOUT_S:
                self._end("void:presteer_timeout")
        elif seg.kind == "hold":
            self.req_mps, self.req_kappa = 0.0, seg.kappa
            if self.seg_t >= seg.hold_s:
                self._next(now_ns)
        else:
            self._drive(now_ns, obs, seg)
        return self._row(now_ns, obs, seg, index)

    def _drive(self, now_ns: int, obs: Observation, seg: Segment) -> None:
        lim = self.limits
        if not self.moving:
            self.req_mps, self.req_kappa = 0.0, seg.kappa_at(0.0, 0.0)
            if not obs.deadman:
                return  # waits in place for the deadman (design 2: a drive starts only while it is held)
            self.moving = True
        elif not obs.deadman:
            self._end("void:deadman")
            return
        sign = 1.0 if seg.speed_mps > 0 else -1.0
        if obs.speed_valid:
            self.s_m += obs.speed_mps * sign * obs.dt_s
        self.drive_t += obs.dt_s
        self.unmeasured_t = 0.0 if obs.speed_valid else self.unmeasured_t + obs.dt_s
        self.measured = self.measured or obs.speed_valid
        ramp_s = abs(seg.speed_mps) / lim.accel_mps2
        if obs.unmeasured_ends and not obs.speed_valid and (self.measured or self.unmeasured_t > ramp_s + RAMP_SLACK_S):
            # the grace is the start's, for the first counts only: once measured, an unmeasured cycle ends the trial
            # (Codex impl review round 16 P1-1)
            self._end("void:unmeasured")
            return
        if self.drive_t > ramp_s + RAMP_SLACK_S:
            expected = abs(seg.speed_mps)
            if abs(obs.applied_mps) < expected - self.tolerance_mps:
                why = obs.direction_cut or (obs.port if obs.port not in (None, "queued") else None) or (
                    obs.permit[1] if obs.permit else None) or "speed"
                self._end(f"void:limited:{why}")
                return
        if self.drive_t > (seg.distance_m / abs(seg.speed_mps) + ramp_s) * OVERTIME_FACTOR + OVERTIME_SLACK_S:
            self._end("void:overtime")
            return
        if seg.at_max and obs.meas_q is not None and \
                abs(obs.meas_q - lim.q_of_kappa(seg.kappa)) <= UNDER_REACH_TOL_RAD:
            self.reached = True
        if self.s_m >= seg.distance_m:
            self._next(now_ns)
            return
        self.req_mps, self.req_kappa = seg.speed_mps, seg.kappa_at(self.s_m, self.drive_t)

    def _row(self, now_ns: int, obs: Observation, seg: Segment | None, index: int | None = None) -> dict:
        """``index``: the segment the row is about (``seg``'s), not the one the cycle moved on to -- a label names
        one segment in every row (m_analysis.trials; arrival-day rehearsal defect D3)."""
        s_m = self.s_m if self._row_s is None else self._row_s
        return {"t": "profile", "host_ns": now_ns, "trial": self.trial, "state": self.state,
                "seg": self.i if index is None else index, "label": None if seg is None else seg.label, "s_m": s_m,
                "req_mps": self.req_mps, "req_kappa": self.req_kappa,
                "arb_mps": obs.target_mps, "arb_limit": None if obs.permit is None else list(obs.permit),
                "arb_policy": obs.policy, "deadman": obs.deadman,
                "drive_mps": obs.applied_mps, "drive_q": obs.applied_q, "port": obs.port,
                "direction_cut": obs.direction_cut, "meas_q": obs.meas_q, "result": self.result}
