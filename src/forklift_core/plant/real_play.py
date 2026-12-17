"""The real truck's fixed steering play compensation (docs/plans/2026-12-12-real-play-compensation.md, approved by the
lead 2026-12-12 as option (B), default off).

The KTH sensor sits on the motor side of the steering; the wheels follow only once the play is taken up. The AUTO
curvature cap stays where it is (``steering_control.auto_curvature_inv_m``); on a listed condition the motor target
goes past the cap's angle by the measured half play on the side it pushes from, so the wheels land on the target.

- :func:`parse_play_compensation` reads ``steering_control.play_compensation`` (absent: None, today's behaviour) and
  refuses an incomplete entry (D3): halves above ``STEERING_BACKLASH_RAD / 2`` (the stop bounds assume it), a full
  play upper bound outside [the two halves, the backlash], provenance not measured, the hardware day's evidence (the
  per-side record, each side's error bound, the 4a cross-check complete and crossed, the lead's agreement) missing,
  or the cap's angle plus a half past the mechanism end minus the command margin.
- :class:`RealPlayModel` keeps the wheel-side estimate from the measured motor q (the wheel stays put until the motor
  has crossed the play), the contact side (unknown at the start, after a lost reading, after an off segment: known
  once the motor has turned one full play upper bound one way), the inverse with its per-side ceiling, the command
  side's wheel (the wheel speeds' curvature) and the per-segment gate (partial use, lead 2026-12-12).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD

CONDITIONS = ("unloaded_forward", "unloaded_reverse", "loaded_forward", "loaded_reverse")
_KEYS = {"mode", "half_up_rad", "half_down_rad", "full_play_upper_rad", "mechanism_end_rad", "conditions", "evidence",
         "provenance"}
_EVIDENCE = {"record", "e_up_rad", "e_down_rad", "cross_check", "lead_agreement"}
# The side changes only when the target passes the wheel estimate by more than this (the learner's SIDE_EPS_RAD: above
# the KTH's 1.5 mrad count); a presteer run reverses only when the motor comes back this far from its extreme.
SIDE_EPS_RAD = 0.005
# The standing presteer turns past one full play upper bound by this much: the KTH's centre-return stop error was 8-12
# mrad on the truck (docs/plans/2026-12-09-steering-backlash-and-yaw.md), so a run aimed at the bare bound may stop
# short of it and never fix the side (Codex PR-2a r1 P2).
PRESTEER_EXTRA_RAD = 0.020
# After settling in, the wheel estimate may pass the AUTO cap's angles by this much while driving (a few KTH counts of
# the motor's PI around its inverse target) before the core settles it in again; the outline check counts it in each
# side's error bound (Codex PR-2a r3 P1).
SETTLE_BAND_RAD = 0.005


def _finite(v, name: str, lo: float, hi: float) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
        raise ValueError(f"play_compensation.{name} must be a finite value in [{lo}, {hi}]")
    return float(v)


@dataclass(frozen=True)
class PlayCompensation:
    half_up_rad: float
    half_down_rad: float
    full_play_upper_rad: float
    mechanism_end_rad: float
    conditions: frozenset
    ceiling_rad: tuple[float, float]  # the motor target's range: the cap's angle plus the half on that side
    evidence: dict = field(default_factory=dict)
    provenance: dict = field(default_factory=dict)
    angle_range: tuple[float, float] = (-math.inf, math.inf)  # the steering map's: a reading outside it is no reading
    command_margin_rad: float = 0.0  # steering_control's: a presteer target stays this far inside the ends
    auto_angle_range: tuple[float, float] = (-math.inf, math.inf)  # the AUTO cap's angles: D1's e holds only inside

    @property
    def measured(self) -> bool:
        """False for the day's fallback value (nothing measured: the run warns at its start and goes on)."""
        return self.provenance.get("measured", True) is True


def unmeasured_error_rad(half_rad: float) -> float:
    """How wrong a half not measured may be: no play at all, or the widest the stop bounds assume."""
    return max(float(half_rad), STEERING_BACKLASH_RAD / 2.0 - float(half_rad))


def parse_play_compensation(entry, *, angle_range, auto_angle_range, command_margin_rad: float):
    """The entry, or None when absent. ``auto_angle_range``: the steering map's angles of the AUTO command range."""
    if entry is None:
        return None
    if not isinstance(entry, dict) or set(entry) != _KEYS:
        raise ValueError(f"play_compensation must hold exactly {sorted(_KEYS)}")
    if entry["mode"] != "fixed":
        raise ValueError("play_compensation.mode must be fixed (learn is not part of this plan)")
    half_cap = STEERING_BACKLASH_RAD / 2.0
    up = _finite(entry["half_up_rad"], "half_up_rad", 0.0, half_cap)
    down = _finite(entry["half_down_rad"], "half_down_rad", 0.0, half_cap)
    # at least two side bands: a smaller play cannot be told from the KTH's noise (and is not worth compensating)
    full = _finite(entry["full_play_upper_rad"], "full_play_upper_rad", max(up + down, 2 * SIDE_EPS_RAD),
                   STEERING_BACKLASH_RAD)
    end = _finite(entry["mechanism_end_rad"], "mechanism_end_rad", 0.0, math.pi / 2)
    conds = entry["conditions"]
    if not isinstance(conds, list) or not conds or not set(conds) <= set(CONDITIONS):
        raise ValueError(f"play_compensation.conditions must be a non-empty subset of {list(CONDITIONS)}")
    prov = entry["provenance"]
    if not isinstance(prov, dict) or set(prov) != {"source", "measured", "until"} or not isinstance(prov["measured"], bool) \
            or not isinstance(prov["source"], str) or not prov["source"]:
        raise ValueError("play_compensation.provenance must be measured: true or false, with a source")
    ev = entry["evidence"]
    if not isinstance(ev, dict) or set(ev) != _EVIDENCE:
        raise ValueError(f"play_compensation.evidence must hold exactly {sorted(_EVIDENCE)}")
    for k in ("record", "lead_agreement"):
        if not isinstance(ev[k], str) or not ev[k]:
            raise ValueError(f"play_compensation.evidence.{k} must name the record")
    for k in ("e_up_rad", "e_down_rad"):
        _finite(ev[k], f"evidence.{k}", 0.0, half_cap)
    cc = ev["cross_check"]
    # row 4a's own verdicts (tools/steer_play_learn_replay.problems): both sides complete, not at the cap, no metres
    # uncrossed or learned with the motor the other way, and the replay with row 4's play crossed (Codex PR-1a r1 P2)
    # a value not measured (the order sheet's fallback, lead 2026-12-17) has no such verdict and must not claim one
    if prov["measured"] is False:
        if cc is not None:
            raise ValueError("play_compensation.evidence.cross_check must be null for a value not measured")
        # it knows neither the sides apart, nor how wide the play is, nor that it is near the truth
        least = unmeasured_error_rad(up)
        if up != down or full != STEERING_BACKLASH_RAD or min(ev["e_up_rad"], ev["e_down_rad"]) < least:
            raise ValueError("play_compensation: a value not measured is one half both ways, the full play "
                             f"{STEERING_BACKLASH_RAD} and an error bound of at least {least:.4f} rad")
    elif not isinstance(cc, dict) or set(cc) != {"complete", "crossed", "at_cap", "uncrossed_m", "mismatch_m"} \
            or cc["complete"] is not True or cc["crossed"] is not True or cc["at_cap"] is not False \
            or any(isinstance(cc[k], bool) or not isinstance(cc[k], (int, float)) or cc[k] != 0
                   for k in ("uncrossed_m", "mismatch_m")):
        raise ValueError("play_compensation.evidence.cross_check must be row 4a's clean verdict: complete, crossed, "
                         "at_cap false, uncrossed_m 0, mismatch_m 0")
    m = float(command_margin_rad)
    lo_q, hi_q = angle_range
    a_lo, a_hi = auto_angle_range
    hi = a_hi + up
    lo = a_lo - down
    if hi > min(end, hi_q) - m or lo < max(-end, lo_q) + m:
        raise ValueError("play_compensation: the AUTO cap's angle plus a half passes the mechanism end minus the margin")
    return PlayCompensation(up, down, full, end, frozenset(conds), (lo, hi), dict(ev), dict(prov),
                            (float(angle_range[0]), float(angle_range[1])), m, (float(a_lo), float(a_hi)))


def play_for_vehicle(entry, cfg):
    """The entry read against a RealVehicleConfig: its steering map's angles, the angles of its AUTO command range and
    its command margin."""
    lo, hi = cfg.auto_command_curvature_range
    return parse_play_compensation(entry, angle_range=cfg.steering.angle_range,
                                   auto_angle_range=(cfg.steering.angle(lo), cfg.steering.angle(hi)),
                                   command_margin_rad=float(cfg.steering_control["command_margin_rad"]))


def condition_of(direction: int, loaded: bool) -> str:
    return f"{'loaded' if loaded else 'unloaded'}_{'forward' if direction > 0 else 'reverse'}"


class RealPlayModel:
    def __init__(self, comp: PlayCompensation) -> None:
        self.comp = comp
        self.active = False
        self.condition: str | None = None  # the segment the gate was last set for
        self.warnings: list[dict] = []
        self._warned: set[str] = set()
        self.lost()

    # --- contact side and wheel estimate ---------------------------------------------------------------------------
    def lost(self) -> None:
        """A reading lost (a STATE gap, a KTH sample missing, a reboot) or an off segment: the contact side unknown."""
        self.contact_known = False
        self.side = 0
        self._last_m: float | None = None  # a reading from before the loss never starts a presteer (Codex PR-1a r2)
        self._w: float | None = None
        self._run: tuple[float, int, float] | None = None  # (start, direction, extreme) of the one-way presteer run
        self._presteer: tuple[float, int] | None = None  # (anchor, direction) of the standing presteer's target
        self._settled = False  # after the side is fixed, the wheel has been inside the AUTO cap's angles once

    def measured(self, m: float) -> None:
        """One valid measured motor q."""
        m = float(m)
        self._last_m = m
        c = self.comp
        w = m if self._w is None else self._w
        self._w = min(max(w, m - c.half_up_rad), m + c.half_down_rad)  # pushed up, the wheel trails half_up below
        if self.contact_known:
            self.side = self._contact(m)
            return
        if self._run is None:
            self._run = (m, 0, m)
            return
        start, d, ext = self._run
        if d == 0:
            if abs(m - start) > SIDE_EPS_RAD:
                d = 1 if m > start else -1
                ext = m
        elif (m - ext) * d > 0:
            ext = m
        elif (ext - m) * d > SIDE_EPS_RAD:
            start, d, ext = ext, -d, m  # a reversal: the run starts again from its extreme
        self._run = (start, d, ext)
        if d != 0 and (ext - start) * d >= c.full_play_upper_rad - 1e-12:
            self.contact_known = True
            self.side = self._contact(m)

    def _contact(self, m: float) -> int:
        """The side the motor touches now by the wheel estimate: +1 pushed up, -1 pushed down, 0 inside the play."""
        c = self.comp
        if abs(self._w - (m - c.half_up_rad)) < 1e-9:
            return 1
        if abs(self._w - (m + c.half_down_rad)) < 1e-9:
            return -1
        return 0

    def wheel(self, m: float) -> float:
        """The wheel-side estimate (the motor q while nothing is known)."""
        return float(m) if self._w is None else self._w

    def valid(self, q: float) -> bool:
        """A reading the model may take: finite and within the steering map (outside it the odometry refuses the
        reading as steering_invalid; the wheel estimate must not hide that, Codex PR-1b r3 P2)."""
        q = float(q)
        lo, hi = self.comp.angle_range
        return math.isfinite(q) and lo <= q <= hi

    def odometry_angle(self, q: float) -> float:
        """The angle the odometry turns with: the wheel estimate while on with the contact side known and the reading
        valid, else q unchanged (so an invalid q still breaks the odometry as before)."""
        q = float(q)
        if self.active and self.contact_known and self.valid(q):
            return self.wheel(q)
        return q

    def wheel_range(self, m: float) -> tuple[float, float]:
        """Where the wheel may be for a measured motor q."""
        c = self.comp
        if self.contact_known:
            w = self.wheel(m)
            return w, w
        return float(m) - c.half_up_rad, float(m) + c.half_down_rad

    def presteer_started(self) -> bool:
        return self._presteer is not None

    def presteer_target(self, m: float) -> float | None:
        """While on with the contact side unknown: the motor target of the standing presteer (D2b, Codex plan reviews
        2-5): one full play upper bound plus two side bands one way from where the run started, so the run crosses
        the whole play and the side becomes known. Toward the centre when both ways have room inside the mechanism
        ends and the steering map minus the margin, else the way with more room (near the cap there is none toward
        the target). Kept from its start until the side is known or a reading is lost; None when off or known."""
        if not self.active or self.contact_known:
            self._presteer = None
            return None
        c = self.comp
        lo = max(-c.mechanism_end_rad, c.angle_range[0]) + c.command_margin_rad
        hi = min(c.mechanism_end_rad, c.angle_range[1]) - c.command_margin_rad
        need = c.full_play_upper_rad + PRESTEER_EXTRA_RAD
        if self._presteer is None:
            a = float(m) if self._run is None or self._run[1] != 0 else self._run[0]
            up, down = hi - a, a - lo
            if up >= need and down >= need:
                d = -1 if a > 0 else 1
            else:
                d = 1 if up >= down else -1
            self._presteer = (a, d)
        a, d = self._presteer
        if self._run is not None and self._run[1] == d:
            # the run counts from its own start: after a reversal it restarted, so the target moves with it (Codex
            # PR-2a r1 P2: a fixed target could be reached with the restarted run still short of the play)
            a = self._run[0] if d * (self._run[0] - a) > 0 else a
            self._presteer = (a, d)
        return min(max(a + d * need, lo), hi)

    def outside_auto(self, m: float) -> bool:
        """On with the contact side just fixed and the wheel estimate not yet inside the AUTO cap's angles: D1's error
        bound was verified only inside them, so the core turns the wheels in standing before driving (Codex PR-2a r1-r2
        P1). Exact bounds to settle; once inside, the wheel may pass them by SETTLE_BAND_RAD while driving (a few KTH
        counts of the inverse on the cap would otherwise stop the truck mid-path; the outline check counts the band),
        and beyond the band it settles in again (Codex PR-2a r3 P1)."""
        if not self.active or not self.contact_known:
            return False
        lo, hi = self.comp.auto_angle_range
        w = self.wheel(m)
        if self._settled:
            if lo - SETTLE_BAND_RAD <= w <= hi + SETTLE_BAND_RAD:
                return False
            self._settled = False  # past the band: settle in again (Codex PR-2a r3 P1)
        if lo <= w <= hi:
            self._settled = True
            return False
        return True

    def settle_target(self, target: float) -> float:
        """The wheel target while settling in: inside the AUTO angles by PRESTEER_EXTRA_RAD, so a motor stopping 8-12
        mrad short still brings the wheel inside (Codex PR-2a r2 P2)."""
        lo, hi = self.comp.auto_angle_range
        a, b = lo + PRESTEER_EXTRA_RAD, hi - PRESTEER_EXTRA_RAD
        if a > b:  # an AUTO range narrower than twice the extra: its middle (Codex PR-2a r3 P2)
            a = b = (lo + hi) / 2.0
        return min(max(float(target), a), b)

    # --- command ---------------------------------------------------------------------------------------------------
    def motor_target(self, target: float, m: float) -> float:
        """The motor target for a wheel-side steering target: unchanged while off or the contact side is unknown."""
        target = float(target)
        if not self.active or not self.contact_known:
            return target
        # nothing kept: a candidate never sent leaves the next one as it was (Codex PR-1a r2 P2) -- the side is the
        # target's against the wheel estimate, inside the band the side the motor touches now
        c = self.comp
        w = self.wheel(m)
        side = 1 if target > w + SIDE_EPS_RAD else -1 if target < w - SIDE_EPS_RAD else self.side
        if side == 0:
            # inside the band with the motor between the contacts: hold the motor where it is -- the wheel stays on
            # the target, and a jump to the bare target would read as a steering error and creep (Codex PR-1a r3 P2)
            out = float(m)
        else:
            out = target + (c.half_up_rad if side > 0 else -c.half_down_rad)
        lo, hi = c.ceiling_rad
        return min(max(out, lo), hi)

    def command_wheel(self, cmd: float) -> float:
        """The wheel a motor command holds (the wheel speeds' curvature): the measured wheel estimate carried through the
        play to the command. Nothing kept: a candidate command that is never sent leaves no trace (Codex PR-1a r1)."""
        c, cmd = self.comp, float(cmd)
        w = cmd if self._w is None else self._w
        return min(max(w, cmd - c.half_up_rad), cmd + c.half_down_rad)

    # --- partial use (lead 2026-12-12) -----------------------------------------------------------------------------
    def segment(self, *, direction: int, loaded: bool) -> bool:
        """A path segment's standing start: on when its condition was measured; an off segment warns once per
        condition, and an on segment after an off one starts with the contact side unknown."""
        cond = condition_of(direction, loaded)
        on = cond in self.comp.conditions
        if not on and cond not in self._warned:
            self._warned.add(cond)
            self.warnings.append({"warning": "play_compensation_off", "condition": cond})
        if on and not self.active:
            last = getattr(self, "_last_m", None)
            self.lost()
            if last is not None:
                self.measured(last)  # this tick's reading starts the presteer run (Codex PR-1a r1 P2)
        self.active = on
        self.condition = cond
        return on

    def record(self) -> dict:
        c = self.comp
        return {"half_up_rad": c.half_up_rad, "half_down_rad": c.half_down_rad,
                "full_play_upper_rad": c.full_play_upper_rad, "ceiling_rad": list(c.ceiling_rad),
                "conditions": sorted(c.conditions), "active": self.active, "contact_known": self.contact_known,
                "side": self.side, "warnings": list(self.warnings)}


def _outline_error_rad(comp: PlayCompensation) -> float:
    # each side's bound plus the band the wheel may pass the cap by after settling in (Codex PR-2a r3 P1)
    return max(float(comp.evidence["e_up_rad"]), float(comp.evidence["e_down_rad"])) + SETTLE_BAND_RAD


def play_outline_deviation_m(comp: PlayCompensation, steering, stopping, *, footprints, max_speed_mps: float) -> float:
    """D1 (Codex plan review 6 P1): each side's error bound ``e`` gives a curvature error ``dk`` (the steering map's
    steepest change over ``e``); over the stop distance ``s`` at the AUTO speed cap it moves the outline point at radius
    ``R`` from the rear axle (fork tips and the load included: the largest over ``footprints``) by
    ``(s^2 / 2 + R s) dk``."""
    dk = float(steering.max_curvature_change(_outline_error_rad(comp)))
    s = float(stopping.distance_m(float(max_speed_mps)))
    r = max(math.hypot(max(float(f.front_m), float(f.rear_m)), float(f.half_width_m)) for f in footprints)
    return (s * s / 2.0 + r * s) * dk


def play_outline_refusal(comp: PlayCompensation, steering, stopping, *, envelope_m: float, footprints,
                         max_speed_mps: float) -> str | None:
    """D1's outline margin: ``play_outline_deviation_m`` must stay within the permit's outline envelope. None: within;
    else the reason."""
    dev = play_outline_deviation_m(comp, steering, stopping, footprints=footprints, max_speed_mps=max_speed_mps)
    if dev > float(envelope_m) + 1e-12:
        return (f"play_compensation_outline:e={_outline_error_rad(comp):.4f}rad,dev={dev * 1000:.1f}mm>"
                f"{float(envelope_m) * 1000:.1f}mm")
    return None


__all__ = ["condition_of", "play_outline_deviation_m", "play_outline_refusal", "unmeasured_error_rad", "CONDITIONS", "PlayCompensation", "RealPlayModel", "parse_play_compensation", "play_for_vehicle"]
