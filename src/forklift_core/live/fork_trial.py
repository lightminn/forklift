"""The bundled pallet's fork fit trial (docs/design/2026-12-04-p8a2b-fork-trial-input.md 3; plan 3.12).

On the hardware day (row 10b) the real forks are the gauge: the pallet is pushed onto the fixed, homed forks to a
depth line drawn on the blades, then pushed sideways until it touches, on both 42 cm faces. What it gives, with no
per-depth or per-blade model:

- ``m``: the two blades' common lateral clearance -- the smallest of the eight sideways moves less 2 mm (ruler).
- ``d_c``: the trial centres the pallet on the middle of the two blades' outer faces, the operating path on the rear
  axle's centre line; ``m_eff = m - |d_c|`` is what the operating check may use.
- the verified depth: the depth line less the largest retreat while pushing sideways less 2 mm.
- the binding: the fork configuration and the lift height it was taken at.

``max_reach_m`` (both blades' deepest point: target + the error along the insertion + the outermost blade corner's
lateral distance x sin |yaw bound|) is the one function the depth line and the operating send gate both use.
No SDK, no ROS.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, field

RULER_M = 0.002          # the ruler reading taken off the smallest move and the verified depth
TRIAL_ROT_MAX_M = 0.002  # a side's front and back moves further apart than this: the pallet turned (push again)
RETREAT_MAX_M = 0.002    # the front face left the cross line by more than this: the depth changed (push again)
DEPTH_LINE_EXTRA_M = 0.004  # the depth line past the maximum reach: retreat (2 mm) + reading (2 mm)
FACES = ("A", "B")
KEYS = {"pallet_id", "depth_line_mm", "lift_height_m", "fork", "faces"}


class ForkTrialRefused(ValueError):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


@dataclass(frozen=True)
class FaceTrial:
    fit: str                   # in | stuck
    moves_m: tuple             # [left front, left back, right front, right back]
    retreat_m: tuple           # [left, right]


@dataclass(frozen=True)
class ForkTrial:
    pallet_id: str
    depth_line_m: float
    lift_height_m: float
    blades: tuple              # ((left y, width), (right y, width)) in base_link, metres
    top_m: float
    faces: dict = field(default_factory=dict)


@dataclass(frozen=True)
class FitResult:
    pallet_id: str
    m_m: float
    d_c_m: float
    m_eff_m: float
    usable_depth_m: float
    depth_line_m: float
    fork_sha12: str
    not_ready: list

    @property
    def ready(self) -> bool:
        return not self.not_ready


def _num(v, *, positive=False, nonneg=False) -> float:
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(v)
    if (positive and v <= 0) or (nonneg and v < 0):
        raise ValueError(v)
    return float(v)


def _list(v, n, **kw) -> tuple:
    if not isinstance(v, list) or len(v) != n:
        raise ValueError(v)
    return tuple(_num(x, **kw) for x in v)


def parse(raw) -> ForkTrial:
    """The measurement file's ``fork_trial.value``; every field required (``ForkTrialRefused`` names the first bad)."""
    if not isinstance(raw, dict) or set(raw) != KEYS:
        raise ForkTrialRefused("trial_invalid:keys", f"expected {sorted(KEYS)}")
    if not isinstance(raw["pallet_id"], str) or not raw["pallet_id"].strip():
        raise ForkTrialRefused("trial_invalid:pallet_id")
    try:
        depth_line = _num(raw["depth_line_mm"], positive=True) / 1000.0
        lift = _num(raw["lift_height_m"])
    except ValueError as e:
        raise ForkTrialRefused("trial_invalid:depth_line_or_lift", repr(e.args[0])) from None
    fork = raw["fork"]
    try:
        if not isinstance(fork, dict) or set(fork) != {"y_m", "width_m", "top_m"}:
            raise ValueError(fork)
        ys, ws, top = _list(fork["y_m"], 2), _list(fork["width_m"], 2, positive=True), _num(fork["top_m"], positive=True)
        if not ys[0] > ys[1]:
            raise ValueError("left blade first")
    except ValueError as e:
        raise ForkTrialRefused("trial_invalid:fork", repr(e.args[0])) from None
    faces = raw["faces"]
    if not isinstance(faces, dict) or set(faces) != set(FACES):
        raise ForkTrialRefused("trial_invalid:faces", "both 42 cm faces, A and B")
    out = {}
    for name in FACES:
        f = faces[name]
        if not isinstance(f, dict) or set(f) != {"fit", "moves_mm", "retreat_mm"}:
            raise ForkTrialRefused(f"trial_invalid:{name}:keys")
        if f["fit"] not in ("in", "stuck"):
            raise ForkTrialRefused(f"trial_invalid:{name}:fit", repr(f["fit"]))
        for key, n in (("moves_mm", 4), ("retreat_mm", 2)):
            try:
                _list(f[key], n, nonneg=True)
            except ValueError:
                raise ForkTrialRefused(f"trial_invalid:{name}:{key}", repr(f[key])) from None
        out[name] = FaceTrial(f["fit"], tuple(v / 1000.0 for v in f["moves_mm"]),
                              tuple(v / 1000.0 for v in f["retreat_mm"]))
    return ForkTrial(raw["pallet_id"].strip(), depth_line, lift, ((ys[0], ws[0]), (ys[1], ws[1])), top, out)


def fork_sha12(blades, top_m: float) -> str:
    """The fork configuration's fingerprint: blade positions and widths to 1 mm, the top to 0.5 mm."""
    canon = {"y_mm": [round(y * 1000) for y, _ in blades], "width_mm": [round(w * 1000) for _, w in blades],
             "top_half_mm": round(top_m * 2000)}
    return hashlib.sha256(json.dumps(canon, sort_keys=True).encode()).hexdigest()[:12]


def outer_corner_m(blades) -> float:
    """The largest lateral distance of the blades' four corners from the rear axle's centre line."""
    return max(abs(y + s * w / 2) for y, w in blades for s in (-1, 1))


def max_reach_m(target_m: float, *, along_error_m: float, yaw_max_deg: float, blades) -> float:
    """Both blades' deepest point into the pallet: the target, the error along the insertion and the outermost
    corner swung by the yaw bound."""
    return target_m + along_error_m + outer_corner_m(blades) * math.sin(math.radians(abs(yaw_max_deg)))


def depth_line_mm(reach_m: float) -> float:
    return (reach_m + DEPTH_LINE_EXTRA_M) * 1000.0


def trial_centre_shift_m(blades) -> float:
    """``d_c``: the middle of the two blades' outer faces (the trial's centre) from the rear axle's centre line."""
    (yl, wl), (yr, wr) = blades
    return ((yl + wl / 2) + (yr - wr / 2)) / 2


def judge(trial: ForkTrial, *, blades, top_m: float | None, lift_height_m: float | None, lift_tol_m: float | None,
          max_reach_m: float | None) -> FitResult:
    """The trial against the configuration in use now: ``blades`` / ``top_m`` (fork configuration; None = not
    measured, ``fork_unknown``), the operating entry ``lift_height_m`` with its tolerance (either None:
    ``lift_height_unknown``), and the operating ``max_reach_m`` (None: ``depth_unknown``)."""
    not_ready = []
    for name in FACES:
        f = trial.faces[name]
        for side, (front, back) in (("left", f.moves_m[0:2]), ("right", f.moves_m[2:4])):
            if abs(front - back) > TRIAL_ROT_MAX_M + 1e-12:
                not_ready.append(f"trial_rotated:{name}:{side}")
        if max(f.retreat_m) > RETREAT_MAX_M + 1e-12:
            not_ready.append(f"trial_retreat:{name}")
        if f.fit == "stuck":
            not_ready.append(f"stuck:{name}")
    m = min(v for f in trial.faces.values() for v in f.moves_m) - RULER_M
    d_c = trial_centre_shift_m(trial.blades)
    m_eff = m - abs(d_c)
    if m_eff <= 0:
        not_ready.append("m_eff_negative")
    usable = trial.depth_line_m - max(v for f in trial.faces.values() for v in f.retreat_m) - RULER_M
    if max_reach_m is None:
        not_ready.append("depth_unknown")
    elif max_reach_m > usable + 1e-12:
        not_ready.append("depth_short")
    sha = fork_sha12(trial.blades, trial.top_m)
    if blades is None or top_m is None:
        not_ready.append("fork_unknown")
    elif sha != fork_sha12(blades, top_m):
        not_ready.append("fork_changed")
    if lift_tol_m is None or lift_height_m is None:
        not_ready.append("lift_height_unknown")
    elif abs(trial.lift_height_m - lift_height_m) > lift_tol_m + 1e-12:
        not_ready.append("lift_height")
    return FitResult(trial.pallet_id, m, d_c, m_eff, usable, trial.depth_line_m, sha, not_ready)


def lateral_fits(result: FitResult, *, offset_m: float, yaw_deg: float, budget_m: float) -> bool:
    """The operating check: |lateral offset| + tan|yaw| x the depth line + the lateral error budget <= m_eff."""
    return (abs(offset_m) + math.tan(math.radians(abs(yaw_deg))) * result.depth_line_m + budget_m
            <= result.m_eff_m + 1e-12)


__all__ = ["FitResult", "ForkTrial", "ForkTrialRefused", "depth_line_mm", "fork_sha12", "judge", "lateral_fits",
           "max_reach_m", "outer_corner_m", "parse", "trial_centre_shift_m"]
