"""K6: the real truck's drive conversion (docs/plans/2026-11-11-sim-to-real-bringup.md P0-6).

The real truck drives its two rear wheels and steers one mechanism angle q (mcu-link ``DRIVE``/``STATE``
``steering_rad``: the KTH7801 axis after the MCU's linear ``abs_axis`` calibration). This module owns
the two host-side maps the MCU does not:

- speed and path curvature about the rear axle -> rear wheel rates + q (``rear_drive_command``);
  a curvature the steering cannot reach is refused, not slowed (plan P0-6, Codex P2), and a wheel
  over its rate limit scales both wheels by the same factor so the curvature is kept;
- ``STATE`` wheel counts (32-bit modular, per *wheel* revolution after the gear) + q -> rear-axle
  pose (``RealOdometry``), ordered and gap-checked on the MCU clock.

q <-> curvature is a ``SteeringMap``: ``ideal_bicycle`` (q is the virtual centre-wheel angle,
provisional until S2) or a measured monotonic ``table``. Nominal chassis geometry comes from the
chassis model file; real-only values and their provenance from ``config/real/vehicle.yaml``.
"""

from __future__ import annotations

import hashlib
import json
import math
import struct
from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path

import numpy as np

from forklift_core.localization.wheel_odometry import advance_arc
from forklift_core.mcu_link.messages import wheel_count_delta
from forklift_core.plant.real_lift import LiftConfig, lift_from_mapping

SCHEMA = "real_vehicle/1"
CURVATURE_EDGE_TOL = 1e-9  # numerical noise at the reachable edge is normalised onto it, nothing more
FLOAT32_EDGE_ULPS = 2  # float32 steps at each end -- an edge angle sent or read as an mcu-link f32
_TOP = {"schema", "chassis_model", "wheel_counts", "wheel_radius", "steering_map", "wheel_rate_limit",
        "steering_control", "teleop_speed_limit", "encoder_jump_limit"}
_OPTIONAL = {"chassis_model", "lift", "wheel_duty_sign", "wheel_count_sign", "wheel_feedforward", "fork_spacing"}  # lift: absent or
# null is the provisional section (lift multi-turn plan 2.7); wheel_duty_sign: absent is (+1, +1) (teleop degraded parts
# plan 2.2); wheel_count_sign: absent is (+1, +1), the board's old fixed encoder sign (lead 2026-12-09);
# wheel_feedforward: absent is the old derived kff, 1 / (wheel_rate_limit x KFF_HEADROOM) (lead 2026-12-07)
KFF_HEADROOM = 1.25  # the old derivation's margin: what an absent wheel_feedforward still means
KFF_MAX = 1.0  # duty per wheel rad/s: a full duty at 1 rad/s is far past any wheel this truck has
KFF_MIN = 1e-3  # a full duty at 1000 rad/s; below it a C float header value may round to 0 (Codex kff P2-5)
FOLD_MARGIN_COUNTS = 16000  # the firmware's fold check takes 16383 (drive_config_valid); the gap is set under it
# The steering's backlash between the KTH (motor side) and the wheels: on the 2026-12-08 truck night the KTH turned 76
# counts (0.117 rad) at 0.15-0.2 duty with the wheels standing (lead; docs/plans/2026-12-09-steering-backlash-and-yaw.md).
# A wheel angle may sit this far from the measured q either way; a provisional bound until the backlash is measured
STEERING_BACKLASH_RAD = 0.117
ENC_GAP_MAX_US_CEIL = 20000  # the read-gap limit before the measured bound (plan 3.3), never raised by the derivation
_STEERING_CONTROL = ("steering_rate_rad_s", "creep_threshold_rad", "presteer_threshold_rad", "straight_threshold_rad",
                     "command_margin_rad")
# optional (2026-12-08 truck night, Codex P2): the teleop's own creep tolerance (absent: creep_threshold_rad) and the
# AUTO command curvature cap (absent: the steering map's command range) -- the manual steering reaches the mechanism
# ends while AUTO keeps the planner's and tracker's range
# teleop_curvature_rate_inv_m_s: how fast the teleop moves its curvature target (absent: TeleopLimits' 0.5)
_STEERING_CONTROL_OPTIONAL = ("teleop_creep_threshold_rad", "auto_curvature_inv_m", "teleop_curvature_rate_inv_m_s")
_PROV_KEYS = {"source", "measured", "until"}


def _positive(value, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a number")
    value = float(value)
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be finite and positive")
    return value


def _provenance(entry: dict, name: str) -> dict:
    prov = entry.get("provenance") if isinstance(entry, dict) else None
    if not isinstance(prov, dict) or set(prov) != _PROV_KEYS or not isinstance(prov["measured"], bool) \
            or not isinstance(prov["source"], str) or not prov["source"]:
        raise ValueError(f"{name} needs provenance with exactly {sorted(_PROV_KEYS)}")
    return dict(prov)


@dataclass(frozen=True)
class SteeringMap:
    """Mechanism angle q (rad) <-> rear-axle path curvature (1/m), both strictly increasing."""

    kind: str
    angles_rad: tuple[float, ...]
    curvatures_inv_m: tuple[float, ...]
    wheelbase_m: float  # used by ideal_bicycle only

    @property
    def angle_range(self) -> tuple[float, float]:
        return self.angles_rad[0], self.angles_rad[-1]

    @property
    def curvature_range(self) -> tuple[float, float]:
        return self.curvatures_inv_m[0], self.curvatures_inv_m[-1]

    def curvature_span(self, angles, margin_rad: float) -> tuple[float, float] | None:
        """(lowest, highest) curvature the steering can hold within ``margin_rad`` of the measured ``angles`` (the
        span clipped to the map's ends; the curvature is monotone, so the span's ends bound it). None when an angle
        is not finite or outside the map: the caller falls back to the whole map (2026-12-09, lead)."""
        qs = [float(a) for a in angles]
        if not qs or any(self.curvature(q) is None for q in qs):
            return None
        low, high = self.angle_range
        lo, hi = max(min(qs) - float(margin_rad), low), min(max(qs) + float(margin_rad), high)
        return float(self.curvature(lo)), float(self.curvature(hi))

    def curvature_bound(self, angles, margin_rad: float) -> float | None:
        """The largest |curvature| of ``curvature_span``; None as it is."""
        span = self.curvature_span(angles, margin_rad)
        return None if span is None else max(abs(span[0]), abs(span[1]))

    def max_curvature_change(self, width_rad: float, within: tuple[float, float] | None = None) -> float:
        """The largest curvature change over any ``width_rad`` of the map, or of the angles ``within`` (lo, hi):
        ``max_x k(x + w) - k(x)`` with x and x + w inside. A table is piecewise linear, so the largest sits where x or
        x + w is a point or an end; ideal_bicycle's tan is steepest at the ends, taken too."""
        low, high = self.angle_range
        if within is not None:
            low, high = max(low, float(within[0])), min(high, float(within[1]))
        if high <= low:
            return 0.0
        w = min(max(0.0, float(width_rad)), high - low)
        xs = {low, high - w, *(a for a in self.angles_rad if low <= a <= high - w),
              *(a - w for a in self.angles_rad if low <= a - w <= high - w)}
        return max(float(self.curvature(min(x + w, high))) - float(self.curvature(x)) for x in xs)

    @cached_property
    def _asked(self) -> dict:
        return {}

    def curvature(self, angle_rad: float) -> float | None:
        """None outside the map (non-finite or beyond its ends): no extrapolation. An angle that is
        outside only by the float32 rounding of an end (the wire and the firmware header are f32)
        reads as that end. Asked some eighty times a control cycle, mostly for the few angles of now: they are kept."""
        known = self._asked
        got = known.get(angle_rad, known)
        if got is known:
            if len(known) >= 4096:
                known.clear()
            got = known[angle_rad] = self._curvature(angle_rad)
        return got

    def _curvature(self, angle_rad: float) -> float | None:
        if not math.isfinite(angle_rad):
            return None
        low, high = self.angle_range
        if low - FLOAT32_EDGE_ULPS * float(np.spacing(np.float32(abs(low)))) <= angle_rad < low:
            angle_rad = low
        elif high < angle_rad <= high + FLOAT32_EDGE_ULPS * float(np.spacing(np.float32(abs(high)))):
            angle_rad = high
        if not low <= angle_rad <= high:
            return None
        if self.kind == "ideal_bicycle":
            return math.tan(angle_rad) / self.wheelbase_m
        return float(np.interp(angle_rad, self.angles_rad, self.curvatures_inv_m))

    def angle(self, curvature_inv_m: float) -> float | None:
        if not math.isfinite(curvature_inv_m) or not self.curvature_range[0] <= curvature_inv_m <= self.curvature_range[1]:
            return None
        if self.kind == "ideal_bicycle":
            return math.atan(self.wheelbase_m * curvature_inv_m)
        return float(np.interp(curvature_inv_m, self.curvatures_inv_m, self.angles_rad))


def _steering_map(entry: dict, wheelbase: float, track: float, wheel_limit: float) -> SteeringMap:
    kind = entry.get("kind") if isinstance(entry, dict) else None
    if kind == "ideal_bicycle":
        if set(entry) != {"kind", "provenance"}:
            raise ValueError("an ideal_bicycle steering map takes only kind and provenance")
        tangent = math.tan(wheel_limit)
        kmax = tangent / (wheelbase + tangent * track / 2)  # the inner wheel reaches the limit first
        qmax = math.atan(wheelbase * kmax)
        return SteeringMap(kind, (-qmax, qmax), (-kmax, kmax), wheelbase)
    if kind == "table":
        if set(entry) != {"kind", "points", "provenance"}:
            raise ValueError("a table steering map takes kind, points and provenance")
        try:
            pts = np.asarray(entry["points"], dtype=float)
        except (TypeError, ValueError) as exc:
            raise ValueError("steering map points must be [[q_rad, curvature_inv_m], ...]") from exc
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 2 or not np.isfinite(pts).all():
            raise ValueError("steering map points must be at least two finite [q_rad, curvature_inv_m] pairs")
        if np.any(np.diff(pts[:, 0]) <= 0) or np.any(np.diff(pts[:, 1]) <= 0):
            raise ValueError("steering map angles and curvatures must both be strictly increasing")
        if not (pts[0, 0] < 0 < pts[-1, 0] and pts[0, 1] < 0 < pts[-1, 1]):
            raise ValueError("a steering map must reach both sides of straight ahead")
        return SteeringMap(kind, tuple(pts[:, 0].tolist()), tuple(pts[:, 1].tolist()), wheelbase)
    raise ValueError(f"unknown steering map kind {kind!r}")


@dataclass(frozen=True)
class RealVehicleConfig:
    """Resolved real-vehicle values. Pairs are (left, right)."""

    wheelbase_m: float
    track_m: float
    wheel_radius_m: tuple[float, float]
    counts_per_wheel_rev: tuple[float, float]
    wheel_rate_limit_rad_s: float
    steering: SteeringMap
    provenance: dict
    calibration_id: str  # 16 hex digits of the resolved values; the firmware header carries the same
    steering_control: dict  # host-side q limits (4a' D1): not in the calibration id (the firmware does not read them)
    teleop_speed_limit_mps: float = 0.0  # teleop cap without SLAM, judged on encoder speed (truth audit 3a)
    enc_jump_rad_s: float = 0.0  # the firmware's wheel-encoder bound: jump, physical maximum (2026-12-02 bench)
    lift: LiftConfig = field(default_factory=lambda: lift_from_mapping(None))  # in the calibration id (plan 2.7)
    # the wheels' duty_sign (L, R), the firmware's and the teleop's polarity check's one source (teleop degraded parts
    # plan 2.2/2.8); in the calibration id only when it is not the old default (+1, +1), so ids made before it existed
    # stay what they were and a changed driving direction changes the id
    wheel_duty_sign: tuple[int, int] = (1, 1)
    # the wheel PI's feed-forward, duty per wheel rad/s (vehicle.yaml wheel_feedforward; lead 2026-12-07): the board's
    # kff and DEGRADE's open-loop duty (kff x the wheel target). None: absent, the old 1 / (wheel_rate_limit x 1.25)
    wheel_kff: float | None = None
    # the open-loop duty that still starts the wheels (wheel_feedforward.start_duty, lead 2026-12-07): DEGRADE's creep
    # never asks less; host only, not in the calibration id (the board does not read it). 0: none given
    wheel_start_duty: float = 0.0
    # the wheel encoders' count sign (L, R), the board's wheel_enc sign: a raw MT count times it is the vehicle's count
    # (+ forward). Every host reader sees the counts after it (STATE carries the board's signed count), so the host
    # polarity check compares the duty in the vehicle's direction (x wheel_duty_sign) with a count in the same one. In
    # the calibration id only when it is not (+1, +1), as wheel_duty_sign (lead 2026-12-09: L counted forward negative)
    wheel_count_sign: tuple[int, int] = (1, 1)
    # between the fork blades' middles, set by hand (m); host only, not in the calibration id. None: not stated
    fork_spacing_m: float | None = None

    @property
    def wheel_kff_duty_per_rad_s(self) -> float:
        if self.wheel_kff is not None:
            return self.wheel_kff
        return 1.0 / (self.wheel_rate_limit_rad_s * KFF_HEADROOM)

    def _kff_in_id(self) -> bool:
        """In the calibration id only when it differs from the old derived value: ids made before the field existed
        stay what they were, and a changed feed-forward (the board's output) changes the id."""
        derived = 1.0 / (self.wheel_rate_limit_rad_s * KFF_HEADROOM)
        # judged as the board's C float holds them: two values the header writes as different floats never share an
        # id (Codex kff P3)
        return self.wheel_kff is not None and struct.pack("<f", self.wheel_kff) != struct.pack("<f", derived)

    @property
    def command_curvature_range(self) -> tuple[float, float]:
        """The curvatures a command may ask for: the steering map's ends drawn in by ``command_margin_rad`` on q, so a
        target never sits on the joint limit the firmware latches STEER_OUT_OF_RANGE beyond (one KTH count past it,
        transport plan PR-a, ws1 job 24830). The map's own range stays the physical one the measurements read."""
        lo, hi = self.steering.angle_range
        m = float(self.steering_control["command_margin_rad"])
        return self.steering.curvature(lo + m), self.steering.curvature(hi - m)

    @property
    def auto_command_curvature_range(self) -> tuple[float, float]:
        """AUTO's command range: ``command_curvature_range`` within ``steering_control.auto_curvature_inv_m`` when
        given (the planner, the tracker and the autonomy assembly's check read this; teleop reads the map's own)."""
        lo, hi = self.command_curvature_range
        cap = self.steering_control.get("auto_curvature_inv_m")
        return (lo, hi) if cap is None else (max(lo, -float(cap)), min(hi, float(cap)))

    @property
    def enc_gap_max_us(self) -> int:
        """The longest wheel-read gap the firmware allows: the largest step at the encoder bound inside it stays
        within the fold check's margin (FOLD_MARGIN_COUNTS), in whole ms, at most ENC_GAP_MAX_US_CEIL."""
        per_s = self.enc_jump_rad_s * max(self.counts_per_wheel_rev) / (2 * math.pi)
        return min(ENC_GAP_MAX_US_CEIL, int(FOLD_MARGIN_COUNTS / per_s * 1000) * 1000)

    def resolved_values(self) -> dict:
        return {
            "schema": SCHEMA,
            "wheelbase_m": self.wheelbase_m,
            "track_m": self.track_m,
            "wheel_radius_m": list(self.wheel_radius_m),
            "counts_per_wheel_rev": list(self.counts_per_wheel_rev),
            "wheel_rate_limit_rad_s": self.wheel_rate_limit_rad_s,
            "enc_jump_rad_s": self.enc_jump_rad_s,
            "steering": {"kind": self.steering.kind, "angles_rad": list(self.steering.angles_rad),
                         "curvatures_inv_m": list(self.steering.curvatures_inv_m)},
            "lift": self.lift.section,
            **({} if self.wheel_duty_sign == (1, 1) else {"wheel_duty_sign": list(self.wheel_duty_sign)}),
            **({} if self.wheel_count_sign == (1, 1) else {"wheel_count_sign": list(self.wheel_count_sign)}),
            **({"wheel_kff_duty_per_rad_s": self.wheel_kff} if self._kff_in_id() else {}),
        }


def _calibration_id(values: dict) -> str:
    text = json.dumps(values, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(text.encode()).hexdigest()[:16]


def _counts(entry, side: str) -> float:
    if not isinstance(entry, dict):
        raise ValueError(f"wheel_counts.{side} must be a mapping")
    keys = set(entry) - {"provenance"}
    if keys == {"motor_counts_per_rev", "gear_ratio"}:
        return _positive(entry["motor_counts_per_rev"], "motor_counts_per_rev") * _positive(entry["gear_ratio"], "gear_ratio")
    if keys == {"counts_per_wheel_rev"}:
        return _positive(entry["counts_per_wheel_rev"], "counts_per_wheel_rev")
    raise ValueError(f"wheel_counts.{side} takes either motor_counts_per_rev + gear_ratio or counts_per_wheel_rev")


def real_vehicle_from_mapping(data: dict, chassis: dict) -> RealVehicleConfig:
    """From vehicle.yaml's content and the chassis model's parameters (its ``dimensions``/``assumptions``)."""
    if not isinstance(data, dict) or not set(data) <= _TOP | _OPTIONAL or not (_TOP - _OPTIONAL) <= set(data):
        raise ValueError(f"vehicle config must hold exactly {sorted(_TOP)} (chassis_model optional here) and "
                         "optionally lift")
    if data["schema"] != SCHEMA:
        raise ValueError(f"vehicle config schema must be {SCHEMA!r}")
    dims, assum = chassis["dimensions"], chassis["assumptions"]
    wheelbase = _positive(float(dims["front_axle_x_m"]) - float(dims["rear_axle_x_m"]), "wheelbase")
    track = _positive(dims["wheel_track_m"], "wheel_track_m")
    nominal_radius = _positive(dims["wheel_radius_m"], "wheel_radius_m")
    wheel_limit = _positive(assum["steering_limit_rad"], "steering_limit_rad")
    if wheel_limit >= math.pi / 2:
        raise ValueError("steering_limit_rad must be below pi/2")
    prov: dict = {}
    counts = []
    wc = data["wheel_counts"]
    if not isinstance(wc, dict) or set(wc) != {"left", "right"}:
        raise ValueError("wheel_counts must hold left and right")
    for side in ("left", "right"):
        counts.append(_counts(wc[side], side))
        prov[f"wheel_counts.{side}"] = _provenance(wc[side], f"wheel_counts.{side}")
    wr = data["wheel_radius"]
    if not isinstance(wr, dict) or set(wr) != {"left", "right", "provenance"}:
        raise ValueError("wheel_radius must hold left, right and provenance")
    radius = tuple(nominal_radius if wr[s] is None else _positive(wr[s], f"wheel_radius.{s}") for s in ("left", "right"))
    prov["wheel_radius"] = _provenance(wr, "wheel_radius")
    steering = _steering_map(data["steering_map"], wheelbase, track, wheel_limit)
    prov["steering_map"] = _provenance(data["steering_map"], "steering_map")
    rl = data["wheel_rate_limit"]
    if not isinstance(rl, dict) or set(rl) != {"rad_s", "provenance"}:
        raise ValueError("wheel_rate_limit must hold rad_s and provenance")
    rate = _positive(rl["rad_s"], "wheel_rate_limit.rad_s")
    prov["wheel_rate_limit"] = _provenance(rl, "wheel_rate_limit")
    sc = data["steering_control"]
    if not isinstance(sc, dict) or not {*_STEERING_CONTROL, "provenance"} <= set(sc) \
            or not set(sc) <= {*_STEERING_CONTROL, *_STEERING_CONTROL_OPTIONAL, "provenance", "play_compensation"}:
        raise ValueError(f"steering_control must hold {list(_STEERING_CONTROL)} and provenance "
                         f"(optional {list(_STEERING_CONTROL_OPTIONAL)})")
    control = {k: _positive(sc[k], f"steering_control.{k}") for k in (*_STEERING_CONTROL, *_STEERING_CONTROL_OPTIONAL)
               if k in sc}
    q_lo, q_hi = steering.angle_range
    q_straight = steering.angle(0.0)  # a table need not put straight ahead at q = 0 (Codex transport round 30 P2)
    margin = control["command_margin_rad"]
    if q_straight is None or not q_lo + margin < q_straight < q_hi - margin:
        raise ValueError("steering_control.command_margin_rad must leave both sides of straight ahead")
    prov["steering_control"] = _provenance(sc, "steering_control")
    if "play_compensation" in sc:
        if sc["play_compensation"] is None:  # a key left empty is an incomplete entry, not an absent one (D3)
            raise ValueError("steering_control.play_compensation is empty: remove the key or give the whole entry")
        # the fixed play compensation (docs/plans/2026-12-12-real-play-compensation.md D1): kept as written, read again
        # below against the finished map and AUTO range; absent is today's behaviour (no key at all)
        control["play_compensation"] = sc["play_compensation"]
    tl = data["teleop_speed_limit"]
    if not isinstance(tl, dict) or set(tl) != {"mps", "provenance"}:
        raise ValueError("teleop_speed_limit must hold mps and provenance")
    teleop = _positive(tl["mps"], "teleop_speed_limit.mps")
    prov["teleop_speed_limit"] = _provenance(tl, "teleop_speed_limit")
    ej = data["encoder_jump_limit"]
    if not isinstance(ej, dict) or set(ej) != {"left", "right"}:
        raise ValueError("encoder_jump_limit must hold left and right")
    sides = []
    for side in ("left", "right"):
        e = ej[side]
        if not isinstance(e, dict) or set(e) != {"rad_s", "provenance"}:
            raise ValueError(f"encoder_jump_limit.{side} must hold rad_s and provenance")
        sides.append(_positive(e["rad_s"], f"encoder_jump_limit.{side}.rad_s"))
        prov[f"encoder_jump_limit.{side}"] = _provenance(e, f"encoder_jump_limit.{side}")
    jump = max(sides)  # the firmware holds one bound for both wheels: the larger side
    measured = [prov[f"encoder_jump_limit.{s}"]["measured"] for s in ("left", "right")]
    # the user's decision 2026-12-02 (R takes L's: the same motor) carries the motor-shaft speed: rad_s x gear ratio
    # where both sides state theirs, else rad_s x counts per wheel revolution (the same encoder resolution assumed)
    gears = [wc[s]["gear_ratio"] if "gear_ratio" in wc[s] else None for s in ("left", "right")]
    scale = gears if None not in gears else counts
    rates = [r * float(k) for r, k in zip(sides, scale)]
    if measured[0] != measured[1] and not math.isclose(rates[0], rates[1], rel_tol=0.005):
        # so the S10 exception for the unmeasured side covers that copy and nothing else (Codex encoder-limit r2 P2-1,
        # r3, r4); 0.5 % allows rad_s rounded to 0.1
        raise ValueError("encoder_jump_limit: an unmeasured side must take the measured side's motor-shaft rate")
    if min(sides) <= rate:
        raise ValueError("encoder_jump_limit must be above wheel_rate_limit.rad_s (a commanded speed is no jump)")
    lift = lift_from_mapping(data.get("lift"))
    duty_sign = (1, 1)
    if "wheel_duty_sign" in data:
        ds = data["wheel_duty_sign"]
        if not isinstance(ds, dict) or set(ds) != {"left", "right", "provenance"}:
            raise ValueError("wheel_duty_sign must hold left, right and provenance")
        for side in ("left", "right"):
            if isinstance(ds[side], bool) or ds[side] not in (1, -1):
                raise ValueError(f"wheel_duty_sign.{side} must be 1 or -1")
        duty_sign = (int(ds["left"]), int(ds["right"]))
        prov["wheel_duty_sign"] = _provenance(ds, "wheel_duty_sign")
    count_sign = (1, 1)
    if "wheel_count_sign" in data:
        cs = data["wheel_count_sign"]  # per side with its own provenance: one side may be seen and the other not
        if not isinstance(cs, dict) or set(cs) != {"left", "right"}:
            raise ValueError("wheel_count_sign must hold left and right")
        signs = []
        for side in ("left", "right"):
            e = cs[side]
            if not isinstance(e, dict) or set(e) != {"value", "provenance"} or isinstance(e["value"], bool) \
                    or e["value"] not in (1, -1):
                raise ValueError(f"wheel_count_sign.{side} must hold value (1 or -1) and provenance")
            signs.append(int(e["value"]))
            prov[f"wheel_count_sign.{side}"] = _provenance(e, f"wheel_count_sign.{side}")
        count_sign = (signs[0], signs[1])
    kff, start_duty = None, 0.0
    if "wheel_feedforward" in data:
        ff = data["wheel_feedforward"]
        if not isinstance(ff, dict) or not {"duty_per_rad_s", "provenance"} <= set(ff) \
                or not set(ff) <= {"duty_per_rad_s", "start_duty", "provenance"}:
            raise ValueError("wheel_feedforward must hold duty_per_rad_s and provenance (start_duty optional)")
        kff = _positive(ff["duty_per_rad_s"], "wheel_feedforward.duty_per_rad_s")
        if not KFF_MIN <= kff <= KFF_MAX:
            raise ValueError(f"wheel_feedforward.duty_per_rad_s must be in [{KFF_MIN}, {KFF_MAX}]")
        if "start_duty" in ff:  # absent: no creep floor (Codex kff r2 P2-2)
            start_duty = _positive(ff["start_duty"], "wheel_feedforward.start_duty")
            if start_duty >= 1.0:
                raise ValueError("wheel_feedforward.start_duty must be below 1")
        prov["wheel_feedforward"] = _provenance(ff, "wheel_feedforward")
    spacing = None
    if "fork_spacing" in data:
        fs = data["fork_spacing"]
        if not isinstance(fs, dict) or set(fs) != {"m", "provenance"}:
            raise ValueError("fork_spacing must hold m and provenance")
        spacing = _positive(fs["m"], "fork_spacing.m")
        if not 0.055 <= spacing <= 0.38:  # the carriage's range (docs/validation/2026-09-23-chassis-intake.md 7)
            raise ValueError("fork_spacing.m must be in [0.055, 0.38]")
        prov["fork_spacing"] = _provenance(fs, "fork_spacing")
    partial = RealVehicleConfig(wheelbase, track, radius, tuple(counts), rate, steering, prov, "", control, teleop,
                                jump, lift, duty_sign, kff, start_duty, count_sign)
    if partial.enc_gap_max_us < 2000:
        raise ValueError("encoder_jump_limit.rad_s: the read-gap limit it gives is under 2 ms")
    if "play_compensation" in control:
        from forklift_core.plant.real_play import play_for_vehicle  # real_play imports this module

        play_for_vehicle(control["play_compensation"], partial)  # D3: an incomplete entry refuses the file
    return RealVehicleConfig(wheelbase, track, radius, tuple(counts), rate, steering, prov,
                             _calibration_id(partial.resolved_values()), control, teleop, jump, lift, duty_sign, kff,
                             start_duty, count_sign, spacing)


def chassis_path_from(path: str | Path, data) -> Path:
    """The chassis model ``data`` (vehicle.yaml already parsed) names, resolved relative to the file ``path`` really
    is (a link's target directory, as ``chassis_model_path``) -- for callers that parse the bytes they hashed (U3e-2)."""
    if not isinstance(data, dict) or not isinstance(data.get("chassis_model"), str):
        raise ValueError("vehicle config must name its chassis_model file")
    return (Path(path).resolve().parent / data["chassis_model"]).resolve()


def chassis_model_path(path: str | Path) -> Path:
    """The chassis model file a vehicle.yaml names, resolved relative to that file (absolute paths kept)."""
    import yaml

    path = Path(path).resolve()
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or not isinstance(data.get("chassis_model"), str):
        raise ValueError("vehicle config must name its chassis_model file")
    return (path.parent / data["chassis_model"]).resolve()


def load_real_vehicle(path: str | Path) -> RealVehicleConfig:
    """vehicle.yaml with its chassis model resolved relative to the file (any working directory)."""
    import yaml

    path = Path(path).resolve()
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    chassis = yaml.safe_load(chassis_model_path(path).read_text(encoding="utf-8"))
    return real_vehicle_from_mapping(data, chassis)


@dataclass(frozen=True)
class RearDrive:
    """What the MCU is asked for (mcu-link DRIVE wheels and steering) and what it means."""

    speed_mps: float  # applied rear-axle speed (after a common scale-down)
    curvature_inv_m: float
    left_wheel_rad_s: float
    right_wheel_rad_s: float
    steering_rad: float  # mechanism angle q
    speed_limited: bool


@dataclass(frozen=True)
class DriveRefusal:
    """The request cannot be driven as asked; the caller stops and asks the tracker/planner to replan."""

    reason: str
    requested_curvature_inv_m: float
    curvature_range: tuple[float, float]


def rear_drive_command(speed_mps: float, curvature_inv_m: float, cfg: RealVehicleConfig) -> RearDrive | DriveRefusal:
    """Rear-axle speed and curvature (+ = left when moving forward) -> rear wheel rates and q."""
    if not math.isfinite(speed_mps) or not math.isfinite(curvature_inv_m):
        raise ValueError("speed and curvature must be finite")
    low, high = cfg.steering.curvature_range
    kappa = curvature_inv_m
    if kappa > high:
        if kappa - high > CURVATURE_EDGE_TOL:
            return DriveRefusal("curvature_infeasible", curvature_inv_m, (low, high))
        kappa = high
    elif kappa < low:
        if low - kappa > CURVATURE_EDGE_TOL:
            return DriveRefusal("curvature_infeasible", curvature_inv_m, (low, high))
        kappa = low
    half = cfg.track_m / 2
    factors = ((1 - kappa * half) / cfg.wheel_radius_m[0], (1 + kappa * half) / cfg.wheel_radius_m[1])
    allowed = cfg.wheel_rate_limit_rad_s / max(abs(f) for f in factors)
    speed = min(max(speed_mps, -allowed), allowed)
    angle = cfg.steering.angle(kappa)
    assert angle is not None  # kappa is inside the map by construction
    return RearDrive(speed, kappa, speed * factors[0], speed * factors[1], angle, speed != speed_mps)


@dataclass(frozen=True)
class OdometryStep:
    pose: tuple[float, float, float]  # rear axle x, y (m), unwrapped yaw (rad) in the odometry frame
    integrated: bool  # this sample advanced the pose
    continuity_broken: bool  # motion was lost here (boot, invalid steering, gap): downstream must not trust continuity
    reason: str | None


class RealOdometry:
    """Rear-axle dead reckoning from mcu-link STATE samples, ordered on the MCU clock.

    Each interval advances the mean of the two wheels' rotation x effective radius along the arc of
    its end points' mean curvature (as ``integrate_wheel_odometry_increments``). A new ``boot_id``,
    a steering reading outside the map (or non-finite), or an MCU-clock gap over ``max_gap_s`` drops
    the reference: the counts moved meanwhile are not integrated and the step says continuity was
    broken. A valid sample that ends a gap or starts a new boot is itself the new reference (the
    next sample integrates from it); with ``carry_gaps`` (the operating run) a gap of the same boot is integrated instead, as one
    long interval of the counts the board went on keeping: the step is told as ``carried``, its size in ``carried``; after an invalid steering reading the next valid sample only
    re-references. The pose itself is never reset here.
    """

    def __init__(self, cfg: RealVehicleConfig, *, max_gap_s: float, initial_pose=(0.0, 0.0, 0.0), corrected=None,
                 carry_gaps: bool = False) -> None:
        """``corrected``: a ``CorrectedTurn`` (real odometry plan 2026-12-09 3.0; off by default). Given, each
        integrated interval is also queued there and ``corrected_pose`` turns with the gyro; ``pose`` -- the one every
        travel judgement reads -- is computed exactly as without it."""
        self.cfg = cfg
        self.max_gap_us = _positive(max_gap_s, "max_gap_s") * 1e6
        self.carry_gaps = bool(carry_gaps)
        self.carried: tuple[float, float] | None = None  # the newest gap carried: seconds, the wheel that rolled more (m)
        self.pose = tuple(float(v) for v in initial_pose)
        self._boot: int | None = None
        self._ref: tuple[int, int, int, float] | None = None  # time_us, left, right, curvature
        self._last_time_us: int | None = None
        self.corrected = corrected
        if corrected is not None:
            corrected.curvature = cfg.steering.curvature
        self._ref_q: float | None = None  # the reference's steering angle, for the corrected turn only
        self._ref_q_prev: float | None = None
        self._queued_before = 0
        self._last_distance, self._last_kappa = None, None

    @property
    def corrected_pose(self) -> tuple[float, float, float]:
        """The position estimate: the gyro-turned pose with a ``CorrectedTurn``, else ``pose`` itself."""
        return self.pose if self.corrected is None else self.corrected.pose()

    def _step(self, integrated: bool, broken: bool, reason: str | None) -> OdometryStep:
        return OdometryStep(self.pose, integrated, broken, reason)

    def update(self, mcu_time_us: int, boot_id: int, count_left: int, count_right: int,
               steering_rad: float, *, encoder_cut: bool = False, use_wheel: int | None = None,
               reference_only: bool = False, rx_ns: int | None = None, drive_zero: bool = False,
               lift_moving: bool = False) -> OdometryStep:
        """``encoder_cut``: the STATE reports a wheel's count continuity broken (mcu-link/2 fault bits 17, 22, 23,
        contract 3.3 host reading) -- the reference is dropped and nothing is integrated across it; the next sample
        without it re-references (Codex PR review P2).

        ``use_wheel`` (0 = L, 1 = R; teleop only, lead 2026-12-09): the distance from that wheel alone with the
        steering's curvature -- a rear wheel at y = +-track/2 rolls (1 -+ kappa track/2) of the rear axle's distance.
        The teleop bridge's scan permit asks for it when the other MT is missing; AUTO never does (its odometry stays
        the two wheels' mean).

        ``reference_only`` (teleop only): this sample is trusted but the interval before it is not (a wheel back after
        both were missing) -- nothing is integrated, the sample becomes the reference, as the first sample after a
        cut does (Codex odo r2 P2-2).

        ``rx_ns`` (host monotonic receipt), ``drive_zero`` (the drive command is zero) and ``lift_moving`` feed the
        corrected turn only; ``rx_ns`` is required when there is one."""
        if use_wheel not in (None, 0, 1):
            raise ValueError("use_wheel must be None, 0 (L) or 1 (R)")
        if self.corrected is not None and rx_ns is None:
            raise ValueError("the corrected turn needs each STATE's receipt time (rx_ns)")
        step = self._update(mcu_time_us, boot_id, count_left, count_right, steering_rad, encoder_cut, use_wheel,
                            reference_only)
        if self.corrected is not None:
            try:
                self._feed_corrected(step, mcu_time_us, steering_rad, use_wheel, rx_ns, drive_zero, lift_moving)
            except Exception as exc:  # the corrected pose never changes what the legacy update returns
                queued = self.corrected.queued_total
                try:
                    self.corrected.fault(exc, self._last_distance if step.integrated and queued == self._queued_before
                                         else None, self._last_kappa)
                except Exception:  # noqa: BLE001 -- even the fallback failing leaves the legacy step as it was
                    self.corrected.errors += 1
        return step

    def _feed_corrected(self, step, mcu_time_us, steering_rad, use_wheel, rx_ns, drive_zero, lift_moving) -> None:
        c = self.corrected
        self._queued_before = c.queued_total
        if step.reason == "boot_changed":
            c.note_break(True)
        c.observe(mcu_time_us, int(rx_ns))
        if step.integrated:
            dl, dr = self._last_wheels
            c.interval(mcu_t0_us=self._last_ref_time_us, mcu_t1_us=self._last_time_us, rx_ns=int(rx_ns),
                       distance=self._last_distance, kappa_mid=self._last_kappa, q0_end=self._ref_q_prev,
                       q1_end=float(steering_rad), wheel_l_m=dl if use_wheel is None else None,
                       wheel_r_m=dr if use_wheel is None else None, track_m=self.cfg.track_m, drive_zero=drive_zero,
                       lift_moving=lift_moving)
        else:
            if step.continuity_broken and step.reason != "boot_changed":
                c.note_break(False)
            valid = step.reason not in ("steering_invalid", "time_not_increasing") \
                and self.cfg.steering.curvature(steering_rad) is not None
            c.note_other(float(steering_rad) if valid else None, lift_moving)
        c.finalize(int(rx_ns))

    def _update(self, mcu_time_us, boot_id, count_left, count_right, steering_rad, encoder_cut, use_wheel,
                reference_only) -> OdometryStep:
        if boot_id != self._boot:
            first = self._boot is None
            self._boot, self._last_time_us, self._ref = boot_id, None, None
            kappa = self.cfg.steering.curvature(steering_rad)
            self._last_time_us = int(mcu_time_us)
            if kappa is not None and not encoder_cut:
                self._ref = (int(mcu_time_us), int(count_left), int(count_right), kappa)
                self._ref_q = float(steering_rad)
            if first:
                # a cut on the boot's first sample is no reference either (Codex C2a review P2)
                why = "encoder_continuity" if encoder_cut else None if kappa is not None else "steering_invalid"
                return self._step(False, why is not None, why)
            return self._step(False, True, "boot_changed")
        if self._last_time_us is not None and mcu_time_us <= self._last_time_us:
            return self._step(False, False, "time_not_increasing")
        self._last_time_us = int(mcu_time_us)
        if encoder_cut:
            self._ref = None
            return self._step(False, True, "encoder_continuity")
        kappa = self.cfg.steering.curvature(steering_rad)
        if kappa is None:
            self._ref = None
            return self._step(False, True, "steering_invalid")
        sample = (int(mcu_time_us), int(count_left), int(count_right), kappa)
        ref, self._ref = self._ref, sample
        self._ref_q_prev, self._ref_q = self._ref_q, float(steering_rad)
        if ref is None or reference_only:
            return self._step(False, False, "rereference")
        gap = sample[0] - ref[0] > self.max_gap_us
        if gap and not self.carry_gaps:
            return self._step(False, True, "gap")
        c = self.cfg
        rot_l = wheel_count_delta(sample[1], ref[1]) * 2 * math.pi / c.counts_per_wheel_rev[0]
        rot_r = wheel_count_delta(sample[2], ref[2]) * 2 * math.pi / c.counts_per_wheel_rev[1]
        k_mid = (ref[3] + kappa) / 2
        if use_wheel is None:
            distance = (rot_l * c.wheel_radius_m[0] + rot_r * c.wheel_radius_m[1]) / 2
        else:
            side = 1.0 if use_wheel == 0 else -1.0  # L at y = +track/2
            rot = rot_l if use_wheel == 0 else rot_r
            distance = rot * c.wheel_radius_m[use_wheel] / (1.0 - side * k_mid * c.track_m / 2)
        if self.corrected is not None:
            self._last_wheels = (rot_l * c.wheel_radius_m[0], rot_r * c.wheel_radius_m[1])
            self._last_ref_time_us, self._last_distance, self._last_kappa = ref[0], distance, k_mid
        self.pose = advance_arc(*self.pose, distance, k_mid)
        if gap:
            self.carried = ((sample[0] - ref[0]) / 1e6, max(abs(rot_l * c.wheel_radius_m[0]), abs(rot_r * c.wheel_radius_m[1])))
        return self._step(True, False, "carried" if gap else None)


__all__ = ["chassis_model_path", "DriveRefusal", "OdometryStep", "RealOdometry", "RealVehicleConfig", "RearDrive", "SteeringMap",
           "load_real_vehicle", "real_vehicle_from_mapping", "rear_drive_command"]
