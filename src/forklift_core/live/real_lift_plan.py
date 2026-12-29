"""The real run's lift plan for a job whose pallet stands on a raised surface (17-a,
docs/plans/2026-12-08-real-raised-surface-17a.md 1.2-1.3).

A floor job (both surfaces 0) has no plan: the core keeps its floor path and nothing new is read. A raised pick put on
the floor gets the simulator's ``plan_lift`` targets with the real truck's blades, the board's lift limit as the
stroke, the bundled pallet's measured entry height as the pocket ceiling and no sag (the real lift holds position).
Refused: a target the lift cannot reach (``plan_lift``'s own refusals), a raised drop (17-a2) and a carry height above
the highest C11 hold row whose STATE reading followed the tape (the lead's 2026-12-08 decision: ``STATE.lift_m`` is a
single-turn reading of a gearing not yet measured, so a height is used only once a reading there was seen unwrapped).
Everything else is a warning and the job is tried.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field, replace

from forklift_core.live.timed_lift import OVER_M as HANG_M
from forklift_core.mission import lift_plan as LP
from forklift_core.plant.put_down import OVER_M

END_MARGIN_M = 0.01  # an automatic target keeps this far off the stroke's end (the simulator's e, raised_job)
READING_MATCH_M = 0.01  # a C11 row's STATE reading within this of its tape height: the reading followed the tape
BOARD_LIFT_RATE_MPS = 0.02  # the board's lift_rate_max (board_config.c; the lead's lift_rate <= 0.02 decision)


class RealLiftRefused(Exception):
    def __init__(self, reasons: list, detail: dict | None = None) -> None:
        super().__init__(", ".join(reasons))
        self.reasons, self.detail = list(reasons), dict(detail or {})


@dataclass(frozen=True)
class RealLift:
    plan: object = None  # LP.LiftPlan, None for a floor job
    record: dict | None = None  # the header row's lift_plan
    warnings: list = field(default_factory=list)
    blades_xy: tuple = ()  # base-frame (x0, x1, y0, y1) of each blade (insertion_geometry.read_fork_blades_m)


def tips_outside_face_m(base_xy, base_yaw: float, blades, pallet_xy, pallet_yaw: float, pallet_depth_m: float) -> float:
    """How far both blade tips are outside the pallet's entry face (the face on the truck's side), the nearer tip's
    distance: positive outside, negative inside (the simulator's ``raised_job.tips_outside_face_m``)."""
    c, s = math.cos(base_yaw), math.sin(base_yaw)
    pc, ps = math.cos(pallet_yaw), math.sin(pallet_yaw)

    def along(p):
        return (p[0] - pallet_xy[0]) * pc + (p[1] - pallet_xy[1]) * ps

    side = 1.0 if along(base_xy) >= 0.0 else -1.0
    out = [side * along((base_xy[0] + c * x1 - s * y, base_xy[1] + s * x1 + c * y)) - pallet_depth_m / 2
           for _x0, x1, y0, y1 in blades for y in (y0, y1)]
    return float(min(out)) if out else float("nan")


def proven_height_m(c11_lift) -> float | None:
    """The highest height a C11 hold row proves (m), or None: a row whose STATE reading followed the tape proves the
    lower of the two (Codex 17-a impl r1 P1-2: the target must lie under both the tape and the reading seen)."""
    rows = (c11_lift or {}).get("hold") if isinstance(c11_lift, dict) else None
    best = None
    for r in rows if isinstance(rows, list) else ():
        if not isinstance(r, dict):
            continue
        tape, read = r.get("raised_cm"), r.get("state_lift_m")
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in (tape, read)):
            continue
        if abs(float(read) - float(tape) / 100.0) <= READING_MATCH_M:
            best = max(best or 0.0, min(float(tape) / 100.0, float(read)))
    return best


# docs/plans/2026-12-17-raised-drop.md 0: a job put down on a raised surface; False refuses it, on the page and from the S10-A file
RAISED_DROP = True


def _at_the_top(pick_m, drop_m, offset_m, geometry, band, mass, base_carry_m, top_m, sure_m):
    """The plan of a drop carried with the forks at the very top; None: the ordinary one does. Its pick is as ever."""
    if top_m is None or not drop_m > 0.0 or drop_m + offset_m + LP.RISE_MIN_M <= sure_m + 1e-9:
        return None
    if drop_m > top_m - OVER_M + 1e-9:
        raise LP.LiftPlanRefused("surface_too_high", {"surface": "drop", "surface_m": drop_m, "max_surface_m": top_m - OVER_M})
    pick = LP.plan_lift(pick_m, 0.0, geometry=geometry, band=band, load_kg=mass, sag=None, base_carry_m=base_carry_m)
    return replace(pick, drop_m=drop_m, floor=False, drop_command_m=drop_m, carry_command_m=top_m, carry_joint_m=top_m,
                   rise_pick_m=top_m - pick_m - offset_m, rise_drop_m=top_m - drop_m - offset_m)


def plan_for(*, pick_m: float, drop_m: float, blades: tuple, travel_max_m: float, entry_height_m: float,
             base_carry_m: float, load_kg, lift_rate_mps: float, top_m: float | None = None,
             sure_m: float | None = None) -> RealLift:
    """``top_m``: the forks' very top on a truck whose lift goes by drive time, ``sure_m``: the highest it reckons to stay below that
    (docs/plans/2026-12-29-drop-height.md): a drop that needs them higher is carried at the top, which holds the motor.
    The plan and its warning; the C11 proof of the carry height is ``carry_refusal`` (the operating judgement's,
    where the record is read -- a HIL run's lift is the model's sensor, which does not wrap)."""
    if pick_m == 0.0 and drop_m == 0.0:
        return RealLift()
    if drop_m > 0.0 and not RAISED_DROP:
        raise RealLiftRefused(["lift_plan:raised_drop_real_later"], {"drop_m": drop_m})
    geometry = LP.LiftGeometry(blade_bottom_m=float(blades[0]), blade_top_m=float(blades[1]),
                               stroke_m=float(travel_max_m), end_margin_m=END_MARGIN_M)
    band = LP.PocketBand(floor_m=0.0, ceiling_m=float(entry_height_m))
    mass = float(load_kg) if isinstance(load_kg, (int, float)) and math.isfinite(load_kg) else 0.0
    try:
        plan = _at_the_top(pick_m, drop_m, float(entry_height_m) - float(blades[1]), geometry, band, mass, float(base_carry_m), top_m, sure_m)
        plan = plan or LP.plan_lift(pick_m, drop_m, geometry=geometry, band=band, load_kg=mass, sag=None,
                                    base_carry_m=float(base_carry_m))
    except LP.LiftPlanRefused as err:
        raise RealLiftRefused([f"lift_plan:{err.reason}"], getattr(err, "detail", None) or {}) from err
    if top_m is not None and plan.pick_m > 0.0:  # by drive time: between the pallet's lower boards and its deck, not right on those
        plan = replace(plan, pick_command_m=plan.pick_command_m + HANG_M)
    top = float(travel_max_m) - END_MARGIN_M
    if plan.carry_command_m > top + 1e-9 and plan.carry_command_m != top_m:  # base_carry above the automatic limit (Codex 17-a plan r1 P2-4)
        raise RealLiftRefused(["lift_plan:lift_target_exceeds_stroke"], {"carry_m": plan.carry_command_m,
                                                                          "limit_m": top})
    record = {"pick_m": plan.pick_m, "drop_m": plan.drop_m, "pick_command_m": plan.pick_command_m,
              "carry_command_m": plan.carry_command_m, "drop_command_m": plan.drop_command_m,
              "contact_offset_m": plan.contact_offset_m, "rise_pick_m": plan.rise_pick_m,
              "stroke_m": float(travel_max_m), "pocket_ceiling_m": float(entry_height_m), "blades_m": list(blades),
              "sag": None}
    unproven = [*(["d5_floor_based"] if plan.pick_m > 0.0 else []), "no_s9a_tip_test", "conveyor_sweep_assumed"]
    if not (isinstance(lift_rate_mps, (int, float)) and lift_rate_mps <= BOARD_LIFT_RATE_MPS + 1e-12):
        unproven.append("lift_rate_above_board")
    warning = {"kind": "raised_surface_real", "pick_m": plan.pick_m, "carry_command_m": plan.carry_command_m,
               **({"drop_m": plan.drop_m} if plan.drop_m > 0.0 else {}), "unproven": unproven}
    return RealLift(plan=plan, record=record, warnings=[warning])


@dataclass(frozen=True)
class LiftInputs:
    """What a pick height's plan is made of, read once at the run's start (map placement D9): the tick only reckons."""

    blades: tuple
    blades_xy: tuple
    travel_max_m: float
    entry_height_m: float
    base_carry_m: float
    lift_rate_mps: float | None = None
    load_kg: float | None = None
    measurements_sha256: str | None = None
    c11_lift: dict | None = None
    top_m: float | None = None  # ``plan_for``'s, of a lift that goes by drive time
    sure_m: float | None = None
    check_c11: bool = False  # the operating run's (a HIL run's lift is the model's sensor)

    def lift_for(self, pick_m: float, drop_m: float = 0.0) -> RealLift:
        """``RealLiftRefused`` on a height the lift cannot reach or, on an operating run, C11 has not proved."""
        out = plan_for(pick_m=float(pick_m), drop_m=float(drop_m), blades=self.blades, travel_max_m=self.travel_max_m,
                       entry_height_m=self.entry_height_m, base_carry_m=self.base_carry_m, load_kg=self.load_kg,
                       lift_rate_mps=self.lift_rate_mps, top_m=self.top_m, sure_m=self.sure_m)
        if out.plan is None:
            return out
        why = carry_refusal(out.plan, self.c11_lift) if self.check_c11 else []
        if why:
            raise RealLiftRefused(why, {"carry_m": out.plan.carry_command_m})
        out.record["measurements_sha256"] = self.measurements_sha256  # not C6-bound (plan 1.2, a limit)
        return replace(out, blades_xy=self.blades_xy)

    def rides_m(self, plan=None) -> float:
        """How high the carried pallet's underside rides, the floor job's without a ``plan``."""
        if plan is not None:
            return float(plan.carry_command_m - plan.sag_loaded_m - plan.contact_offset_m)
        return float(self.base_carry_m) - (float(self.entry_height_m) - float(self.blades[1]))

    def refusal(self, pick_m: float, drop_m: float = 0.0) -> str | None:
        try:
            self.lift_for(pick_m, drop_m)
        except RealLiftRefused as err:
            return err.reasons[0]
        return None

    def max_pick_m(self) -> float:
        """The highest pick surface ``lift_for`` takes, to the millimetre below; 0 when none above the floor is."""
        return self._highest(lambda m: self.refusal(m))

    def max_drop_m(self) -> float:
        """The same of the surface it is put on."""
        return self._highest(lambda m: self.refusal(0.0, m))

    def _highest(self, refusal) -> float:
        top = int(self.travel_max_m * 1000.0 + 1e-6)
        return next((mm / 1000.0 for mm in range(top, 0, -1) if refusal(mm / 1000.0) is None), 0.0)


def carry_refusal(plan, c11_lift) -> list:
    """The operating judgement's check (lead 2026-12-08): a raised plan's carry height covered by a C11 hold row whose
    STATE reading followed the tape; [] for a floor job."""
    if plan is None:
        return []
    proven = proven_height_m(c11_lift)
    if proven is None or plan.carry_command_m > proven + 1e-9:
        return ["precondition:C11:lift:carry_unproven"]
    return []


HINTS = {
    # lead 2026-12-08: the refusal comes before the console starts -- the precheck record and the run's end carry this
    "precondition:C11:lift:carry_unproven":
        "C11 lift.hold 에 0.245 m 줄자 행을 더한다: {raised_cm: 24.5, sag_cm_after_60s: <cm>, state_lift_m: <m>} "
        "(줄자와 STATE lift_m 을 같은 시점에, 둘 다 0.24 이상·차 0.01 m 안). 못 하면 site_layout 의 팔레트를 "
        "surface_m: 0 으로 두고 다시 등록해 바닥 작업으로 돌린다.",
}


def refusal_hints(reasons) -> list:
    """What to do about a refusal this module makes, one ``{reason, text}`` per known reason (others none)."""
    return [{"reason": r, "text": HINTS[r]} for r in reasons if r in HINTS]


__all__ = ["BOARD_LIFT_RATE_MPS", "HINTS", "LiftInputs", "RealLift", "RealLiftRefused", "carry_refusal", "plan_for",
           "proven_height_m", "refusal_hints", "tips_outside_face_m"]
