"""Per-job lift plan from the pick and drop surface heights (docs/plans/2026-12-03-lift-height-surfaces.md 2.1-2.2).

Pure arithmetic: no mission state, no ports. Heights are support tops in metres above the floor; the floor is 0.
A floor job (0, 0) keeps today's constants exactly -- the caller keeps its existing branch for it, this plan only
records that it is one. Measured lift = command - sag; every raised-surface verdict is made on the measured lift,
and a command is the measured target plus the sag the plant needs to reach it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

GRAVITY_MPS2 = 9.81
RISE_MIN_M = 0.065  # the lifted verdict is a strict > 0.06; 5 mm more before a job is accepted
FLOOR_LIFT_TIME_S = 4.5  # the floor's lift/lower stage time, kept as a constant (the formula gives 4.503 s at 0.20)
VERDICT_SETTLE_S = 1.17  # raised lift/lower: the verdict opens this long after the ramp ends
STAGE_SLACK_S = 3.0  # raised stages: the limit past the nominal motion time
_EPS_M = 1e-9


class LiftPlanRefused(ValueError):
    """A job the lift cannot do: ``reason`` is the refusal word, ``detail`` says which surface and how far it goes."""

    def __init__(self, reason: str, detail: dict):
        super().__init__(f"{reason}: {detail}")
        self.reason = reason
        self.detail = dict(detail)


@dataclass(frozen=True)
class LiftGeometry:
    """The fork blade at lift 0 and the lift's travel. ``end_margin_m`` keeps an automatic target off the stroke end
    (separate from the manual lift limit)."""

    blade_bottom_m: float
    blade_top_m: float
    stroke_m: float
    end_margin_m: float


@dataclass(frozen=True)
class PocketBand:
    """The pallet's fork opening above its own underside: bottom-deck top ``floor_m`` and pocket ceiling ``ceiling_m``."""

    floor_m: float
    ceiling_m: float


@dataclass(frozen=True)
class SagModel:
    """The simulated lift drive's compliance: the carriage (with blades) and the drive stiffness."""

    carriage_kg: float
    stiffness_n_per_m: float


@dataclass(frozen=True)
class StageTiming:
    verdict_start_s: float
    verdict_limit_s: float
    motion_limit_s: float


@dataclass(frozen=True)
class LiftPlan:
    pick_m: float
    drop_m: float
    floor: bool
    pick_command_m: float
    drop_command_m: float
    carry_command_m: float
    carry_joint_m: float  # the loaded equilibrium joint height under carry_command_m (command - loaded sag)
    sag_empty_m: float
    sag_loaded_m: float
    rise_pick_m: float
    rise_drop_m: float
    contact_offset_m: float  # c - t0: the blade tops meet the pocket ceiling at lift = surface + this


def sag_m(load_kg: float, sag: SagModel | None) -> float:
    """The lift's static sag under ``load_kg`` on the forks; 0 without a model (the real truck holds position)."""
    if sag is None:
        return 0.0
    return (float(sag.carriage_kg) + float(load_kg)) * GRAVITY_MPS2 / float(sag.stiffness_n_per_m)


def stage_timing(delta_m: float, rate_mps: float) -> StageTiming:
    """Raised lift/lower stages: when the verdict opens and closes, and the stand-and-lift stages' motion limit."""
    if not (math.isfinite(rate_mps) and rate_mps > 0.0):
        raise ValueError(f"lift rate must be positive and finite, got {rate_mps!r}")
    motion = abs(float(delta_m)) / float(rate_mps)
    start = motion + VERDICT_SETTLE_S
    return StageTiming(verdict_start_s=start, verdict_limit_s=start + STAGE_SLACK_S, motion_limit_s=motion + STAGE_SLACK_S)


def plan_lift(
    pick_m: float,
    drop_m: float,
    *,
    geometry: LiftGeometry,
    band: PocketBand,
    load_kg: float,
    sag: SagModel | None,
    base_carry_m: float,
) -> LiftPlan:
    """The lift targets of one job, or :class:`LiftPlanRefused`.

    ``carry = max(L0, min(L_max - e, max(pick + L0, need(drop))))`` with ``need(d) = d + (c - t0) + sag(m) + 0.065``
    (commands); the rise over a surface ``s`` is ``carry - sag(m) - (s + c - t0)`` and must be at least 0.065 for
    both surfaces.
    """
    for name, value in (("pick", pick_m), ("drop", drop_m)):
        if not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0.0:
            raise LiftPlanRefused("surface_invalid", {"surface": name, "value_m": value})
    pick_m, drop_m = float(pick_m), float(drop_m)
    top_limit = float(geometry.stroke_m) - float(geometry.end_margin_m)
    s0, sm = sag_m(0.0, sag), sag_m(load_kg, sag)
    lift_to_ceiling = float(band.ceiling_m) - float(geometry.blade_top_m)  # c - t0
    if pick_m == 0.0 and drop_m == 0.0:
        rise0 = float(base_carry_m) - sm - lift_to_ceiling
        return LiftPlan(pick_m=0.0, drop_m=0.0, floor=True, pick_command_m=0.0, drop_command_m=0.0,
                        carry_command_m=float(base_carry_m), carry_joint_m=float(base_carry_m) - sm, sag_empty_m=s0, sag_loaded_m=sm,
                        rise_pick_m=rise0, rise_drop_m=rise0,
                        contact_offset_m=float(band.ceiling_m) - float(geometry.blade_top_m))
    pick_cmd = pick_m + s0 if pick_m > 0.0 else 0.0
    drop_cmd = drop_m + s0 if drop_m > 0.0 else 0.0
    for name, cmd in (("pick", pick_cmd), ("drop", drop_cmd)):
        if cmd > top_limit + _EPS_M:
            raise LiftPlanRefused("lift_target_exceeds_stroke",
                                  {"surface": name, "command_m": cmd, "limit_m": top_limit})
    need_drop = drop_m + lift_to_ceiling + sm + RISE_MIN_M
    carry = max(float(base_carry_m), min(top_limit, max(pick_m + float(base_carry_m), need_drop)))
    max_surface = top_limit - sm - lift_to_ceiling - RISE_MIN_M
    rises = {}
    for name, s in (("pick", pick_m), ("drop", drop_m)):
        rises[name] = carry - sm - (s + lift_to_ceiling)
        if rises[name] < RISE_MIN_M - _EPS_M:
            raise LiftPlanRefused("surface_too_high", {
                "surface": name, "surface_m": s, "rise_m": rises[name], "max_surface_m": max_surface,
                "load_kg": float(load_kg)})
    return LiftPlan(pick_m=pick_m, drop_m=drop_m, floor=False, pick_command_m=pick_cmd, drop_command_m=drop_cmd,
                    carry_command_m=carry, carry_joint_m=carry - sm, sag_empty_m=s0, sag_loaded_m=sm,
                    rise_pick_m=rises["pick"], rise_drop_m=rises["drop"],
                    contact_offset_m=float(band.ceiling_m) - float(geometry.blade_top_m))
