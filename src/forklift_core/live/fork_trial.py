"""The bundled pallet's fork fit trial (docs/design/2026-12-04-p8a2b-fork-trial-input.md 3; plan 3.12).

On the hardware day (row 10b) the real forks are the gauge: the pallet is pushed onto the fixed, homed forks to a
depth line drawn on the blades, then pushed sideways until it touches, on both 42 cm faces. What it gives, with no
per-depth or per-blade model:

- ``m``: the two blades' common lateral clearance -- the smallest of the eight sideways moves less 2 mm (ruler).
- ``d_c``: the trial centres the pallet on the middle of the two blades' outer faces, the operating path on the rear
  axle's centre line; ``m_eff = m - |d_c|`` is what the operating check may use.
- the verified depth: the depth line less the largest retreat while pushing sideways less 2 mm.
- the binding: the fork configuration and the lift height it was taken at. A fork configuration in use that differs
  from the trial's has the largest growth of the four blade edges towards the wall each faces taken off ``m_eff``
  (computed from the coordinates, not the rounded fingerprint); more than 2 mm, or a top more than 1 mm higher, is
  another configuration (``fork_changed``).

``max_reach_m`` (both blades' deepest point: target + the error along the insertion + the outermost blade corner's
lateral distance x sin |yaw bound|) is the one function the depth line and the operating send gate both use.
``lateral_fits`` takes the blades' lateral offset **at the pallet's front-face plane** (where the tips enter); its yaw
term covers only the rotation over the depth inside the pallet. A pose known elsewhere (the rear axle) is carried to
that plane first (``offset_at_face_m``). Yaws are judged below ``YAW_MAX_DEG``.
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
FORK_DRIFT_MAX_M = 0.002   # a blade edge further out than in the trial by more than this: another configuration
TOP_SHIFT_MAX_M = 0.001    # a blade top higher or lower than in the trial by more than this: another configuration
                           # (higher meets the ceiling, lower the walls and ribs lower down -- Codex round 2 P1-1)
YAW_MAX_DEG = 45.0         # yaws judged below this (tan and sin monotonic; real ones are a few degrees)
FACES = ("A", "B")
KEYS = {"pallet_id", "depth_line_mm", "lift_height_m", "fork", "faces"}


class ForkTrialRefused(ValueError):
    def __init__(self, code: str, detail: str = ""):
        super().__init__(f"{code}: {detail}" if detail else code)
        self.code, self.detail = code, detail


@dataclass(frozen=True)
class FaceTrial:
    fit: str                   # in | stuck
    moves_m: tuple | None      # [left front, left back, right front, right back]; None only for a stuck face
    retreat_m: tuple | None    # [left, right]; None only for a stuck face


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
    m_m: float | None          # None when a face was stuck before its moves were taken
    d_c_m: float
    m_eff_m: float | None
    usable_depth_m: float | None
    depth_line_m: float
    fork_sha12: str
    not_ready: list
    fork_growth_m: float = 0.0  # taken off m_eff: the largest edge growth of the forks in use against the trial's
    basis: str = "trial"        # "trial" (judge) | "nominal" (nominal_result: the forks against the pocket walls)
    walls_provenance: str | None = None  # nominal only: "measured" | "estimate"
    fork_provenance: str | None = None   # nominal only: "measured" (row 6b) | "nominal" (NOMINAL_REAL_FORK)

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
        checked_blades(list(zip(ys, ws, strict=True)))  # the left blade first, the two apart (round 3 P3)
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
        vals = {}
        for key, n in (("moves_mm", 4), ("retreat_mm", 2)):
            if f[key] is None and f["fit"] == "stuck":  # stopped at the stuck face: nothing more taken
                vals[key] = None
                continue
            try:
                vals[key] = tuple(v / 1000.0 for v in _list(f[key], n, nonneg=True))
            except ValueError:
                raise ForkTrialRefused(f"trial_invalid:{name}:{key}", repr(f[key])) from None
        out[name] = FaceTrial(f["fit"], vals["moves_mm"], vals["retreat_mm"])
    return ForkTrial(raw["pallet_id"].strip(), depth_line, lift, ((ys[0], ws[0]), (ys[1], ws[1])), top, out)


def fork_sha12(blades, top_m: float) -> str:
    """The fork configuration's fingerprint: blade positions and widths to 1 mm, the top to 0.5 mm."""
    canon = {"y_mm": [round(y * 1000) for y, _ in blades], "width_mm": [round(w * 1000) for _, w in blades],
             "top_half_mm": round(top_m * 2000)}
    return hashlib.sha256(json.dumps(canon, sort_keys=True).encode()).hexdigest()[:12]


def _yaw(yaw_deg: float) -> float:
    if isinstance(yaw_deg, bool) or not isinstance(yaw_deg, (int, float)) or not math.isfinite(yaw_deg) or not abs(
            yaw_deg) < YAW_MAX_DEG:
        raise ValueError(f"yaw must be finite and under {YAW_MAX_DEG} deg, got {yaw_deg!r}")
    return math.radians(abs(yaw_deg))


def checked_blades(blades) -> list:
    """``blades`` as [(left y, width), (right y, width)]: finite, positive widths, the left blade (+y) first and the
    two apart. Anything else is a caller error (``ValueError``) -- max() keeps a finite value it saw and skips a NaN
    after it, so an unchecked NaN blade would read as a valid configuration (Codex round 2 P1-2)."""
    try:
        (yl, wl), (yr, wr) = blades
        yl, wl, yr, wr = (_num(v) for v in (yl, wl, yr, wr))
    except (TypeError, ValueError) as e:
        raise ValueError(f"blades: expected [(left y_m, width_m), (right y_m, width_m)], got {blades!r}") from e
    if not (wl > 0 and wr > 0):
        raise ValueError(f"blades: widths must be positive, got {blades!r}")
    if not yl - wl / 2 > yr + wr / 2:
        raise ValueError(f"blades: the left blade (+y) comes first and the two do not overlap, got {blades!r}")
    return [(yl, wl), (yr, wr)]


def fork_growth_m(trial_blades, blades) -> float:
    """The largest growth of the four blade edges of ``blades`` against ``trial_blades`` towards the wall each faces:
    the left blade's +y (outer) and -y (middle leg) edges, the right blade's +y (middle leg) and -y (outer) edges. 0
    when every edge stays or moves away from its wall."""
    (tyl, twl), (tyr, twr) = checked_blades(trial_blades)
    (yl, wl), (yr, wr) = checked_blades(blades)
    growth = ((yl + wl / 2) - (tyl + twl / 2), (tyl - twl / 2) - (yl - wl / 2),
              (yr + wr / 2) - (tyr + twr / 2), (tyr - twr / 2) - (yr - wr / 2))
    return max(0.0, *growth)


def outer_corner_m(blades) -> float:
    """The largest lateral distance of the blades' four corners from the rear axle's centre line."""
    return max(abs(y + s * w / 2) for y, w in checked_blades(blades) for s in (-1, 1))


def max_reach_m(target_m: float, *, along_error_m: float, yaw_max_deg: float, blades,
                lateral_offset_m: float) -> float:
    """Both blades' deepest point into the pallet along its axis: the target, the error along the insertion, the
    outermost corner swung by the yaw bound, and the lateral offset off the pallet's centre line turned into depth by
    the same yaw (Codex round 5 P1 -- the lateral gate lets an offset up to m_eff through). Required: a caller that
    leaves the offset out would draw the reach short. P5b passes |its offset at the front-face plane| plus the lateral
    error budget still open (or the approved whole bound), the range the model tool judged (round 6 P3) -- the
    absolute value first: a signed offset of -20 mm plus a 15 mm budget is a 35 mm bound, not 5 (round 7 P2-2)."""
    return (target_m + along_error_m
            + (outer_corner_m(blades) + abs(_num(lateral_offset_m))) * math.sin(_yaw(yaw_max_deg)))


def depth_line_mm(reach_m: float) -> float:
    return (reach_m + DEPTH_LINE_EXTRA_M) * 1000.0


def trial_centre_shift_m(blades) -> float:
    """``d_c``: the middle of the two blades' outer faces (the trial's centre) from the rear axle's centre line."""
    (yl, wl), (yr, wr) = checked_blades(blades)
    return ((yl + wl / 2) + (yr - wr / 2)) / 2


def _opt(name: str, v, *, nonneg: bool = False) -> float | None:
    if v is None:
        return None
    try:
        return _num(v, nonneg=nonneg)
    except ValueError:
        raise ValueError(f"{name}: expected a finite{' non-negative' if nonneg else ''} number, got {v!r}") from None


def judge(trial: ForkTrial, *, blades, top_m: float | None, lift_height_m: float | None, lift_tol_m: float | None,
          max_reach_m: float | None, required_line_m: float | None, forward_limit_m: float | None) -> FitResult:
    """The trial against the configuration in use now: ``blades`` / ``top_m`` (fork configuration; None = not
    measured, ``fork_unknown``), the operating entry ``lift_height_m`` with its tolerance (either None:
    ``lift_height_unknown``), and the operating ``max_reach_m`` (None: ``depth_unknown``). The trial's recorded line
    is held to the line today's prior bounds draw (``required_line_m``: shorter is ``depth_line_short``) and to the
    forward limit (``forward_limit_m``: past it, ``depth_line_unreachable``); either None is ``depth_line_unknown``
    -- P5b asks ``lateral_fits`` alone, so these belong here (Codex round 3 P2-1). The trial's lift height is held
    by the blades' real height (top + lift) when the fork configuration is known (round 3 P2-3). A value given that
    is not a finite number (or a negative tolerance or reach) is a caller error (``ValueError``), never a pass."""
    lift_height_m = _opt("lift_height_m", lift_height_m)
    lift_tol_m = _opt("lift_tol_m", lift_tol_m, nonneg=True)
    max_reach_m = _opt("max_reach_m", max_reach_m, nonneg=True)
    required_line_m = _opt("required_line_m", required_line_m, nonneg=True)
    forward_limit_m = _opt("forward_limit_m", forward_limit_m, nonneg=True)
    if top_m is not None:
        top_m = _num(top_m, positive=True)
    if blades is not None:
        blades = checked_blades(blades)
    not_ready = []
    for name in FACES:
        f = trial.faces[name]
        if f.moves_m is not None:
            for side, (front, back) in (("left", f.moves_m[0:2]), ("right", f.moves_m[2:4])):
                if abs(front - back) > TRIAL_ROT_MAX_M + 1e-12:
                    not_ready.append(f"trial_rotated:{name}:{side}")
        if f.retreat_m is not None and max(f.retreat_m) > RETREAT_MAX_M + 1e-12:
            not_ready.append(f"trial_retreat:{name}")
        if f.fit == "stuck":
            not_ready.append(f"stuck:{name}")
    d_c = trial_centre_shift_m(trial.blades)
    sha = fork_sha12(trial.blades, trial.top_m)
    growth = 0.0
    if blades is None or top_m is None:
        not_ready.append("fork_unknown")
    else:
        growth = fork_growth_m(trial.blades, blades)
        if growth > FORK_DRIFT_MAX_M + 1e-12 or abs(top_m - trial.top_m) > TOP_SHIFT_MAX_M + 1e-12:
            not_ready.append("fork_changed")
    # a stuck face leaves no clearance even with its numbers written (Codex round 2 P2-3)
    complete = all(f.fit != "stuck" and f.moves_m is not None and f.retreat_m is not None
                   for f in trial.faces.values())
    m = m_eff = usable = None
    if complete:
        m = min(v for f in trial.faces.values() for v in f.moves_m) - RULER_M
        m_eff = m - abs(d_c) - growth
        if m_eff <= 0:
            not_ready.append("m_eff_negative")
        usable = trial.depth_line_m - max(v for f in trial.faces.values() for v in f.retreat_m) - RULER_M
    if max_reach_m is None:
        not_ready.append("depth_unknown")
    elif usable is not None and max_reach_m > usable + 1e-12:
        not_ready.append("depth_short")
    if required_line_m is None or forward_limit_m is None:
        not_ready.append("depth_line_unknown")
    else:
        if trial.depth_line_m < required_line_m - 1e-9:
            not_ready.append("depth_line_short")
        if trial.depth_line_m > forward_limit_m + 1e-9:
            not_ready.append("depth_line_unreachable")
    if lift_tol_m is None or lift_height_m is None:
        not_ready.append("lift_height_unknown")
    else:
        # the blades' real height: a top change and a lift change that each pass may add up (round 3 P2-3)
        now = lift_height_m + (0.0 if top_m is None else top_m)
        then = trial.lift_height_m + (0.0 if top_m is None else trial.top_m)
        if abs(now - then) > lift_tol_m + 1e-12:
            not_ready.append("lift_height")
    return FitResult(trial.pallet_id, m, d_c, m_eff, usable, trial.depth_line_m, sha, not_ready, growth)


WALL_PROVENANCES = ("measured", "estimate")
FORK_PROVENANCES = ("measured", "nominal")
# The real truck's fork configuration until row 6b is taped (lead 2026-12-06): blades ((y, width) left first, base_link)
# and the blade top. The team sets the forks to it on the hardware day.
NOMINAL_REAL_FORK = {
    "blades": ((0.095, 0.055), (-0.095, 0.055)),
    "top_m": 0.0525,
    "source": ("the fork trial design's example configuration (docs/design/2026-12-04-p8a2b-fork-trial-input.md), for "
               "the bundled pallet's 42 face (leg centres 19 cm apart); blade width 55 mm and top 52.5 mm from the "
               "measured chassis (dls08_measured); the real forks are adjusted by hand, centre spacing 55-380 mm "
               "(docs/validation/2026-09-23-chassis-intake.md 7) -- dls08_measured's 0.3725 m is the Isaac EPAL 6 "
               "setting, not the real truck's"),
}


def estimated_walls_m(width_m: float, spacing_m: float, leg_m: float) -> list:
    """The 42 face's pocket walls while item 11 (a) is not taped (lead 2026-12-06, user decision (b)): three legs,
    centres ``spacing_m`` apart and ``leg_m`` wide (the widest taped width), centred on a deck ``width_m`` wide, as
    [left pocket left, left pocket right, right pocket left, right pocket right] from the deck's left edge. The model
    tool's ``estimated_walls_cm`` and the live setup (10b-3a-ii) both take it from here."""
    c = float(width_m) / 2
    spacing, leg = float(spacing_m), float(leg_m)
    return [c - spacing + leg / 2, c - leg / 2, c + leg / 2, c + spacing - leg / 2]


def nominal_corridor_m(walls_m, *, deck_width_m: float, row_grid) -> list:
    """The pocket corridor the blades can rely on without a trial, as four walls from the deck's left edge: the
    intersection of the front row's walls as given, the same walls mirrored (recognition does not tell the two 42
    faces apart, so a measured face may be the far one -- Codex walls round 1 P1-2) and the leg grid of the rows behind
    (``row_grid`` = (leg centre spacing, widest taped leg width), centred on the front row's middle leg, in both
    orientations -- round 2 P1). The grid assumes the rows are aligned; a row shifted against it is the fork trial's to
    find (the run without a trial is ``fork_trial_nominal``)."""
    w, width = list(walls_m), float(deck_width_m)
    mirror = [width - v for v in reversed(w)]
    spacing, leg = (float(v) for v in row_grid)

    def grid(c):
        return [c - spacing + leg / 2, c - leg / 2, c + leg / 2, c + spacing - leg / 2]

    c = (w[1] + w[2]) / 2
    sets = (w, mirror, grid(c), grid(width - c))
    return [max(x[0] for x in sets), min(x[1] for x in sets), max(x[2] for x in sets), min(x[3] for x in sets)]


def nominal_result(walls_m, *, deck_width_m: float, blades, reach_m: float, walls_provenance: str,
                   fork_provenance: str, row_grid) -> FitResult:
    """The fit while no trial is taken (lead 2026-12-06; user decision 2026-12-05): the blades in use against the 42
    face's pocket corridor (``nominal_corridor_m`` of ``walls_m``: [left pocket left, left pocket right, right pocket
    left, right pocket right] from the deck's left outer edge seen facing the face, increasing), the deck centred on
    the pallet's centre line. ``m_eff`` is the smallest of the four blade-to-wall gaps with the truck on that line, so
    ``lateral_fits`` takes the offset off the pallet's centre line; ``reach_m`` (the insertion's maximum reach) stands
    in for the depth line in its yaw term. A gap at or below zero is ``m_eff_negative`` -- the forks are set for
    another pallet, a physical judgement on the measured legs that refuses whatever the walls' provenance.
    ``fork_provenance``: "measured" (row 6b) or "nominal" (``NOMINAL_REAL_FORK``, warned). Without a trial the run is
    always ``fork_trial_nominal`` (0.06 m/s): only the trial covers the full depth of both faces. Inputs it cannot
    judge raise."""
    if fork_provenance not in FORK_PROVENANCES:
        raise ValueError(f"fork_provenance must be one of {FORK_PROVENANCES}, got {fork_provenance!r}")
    if walls_provenance not in WALL_PROVENANCES:
        raise ValueError(f"walls_provenance must be one of {WALL_PROVENANCES}, got {walls_provenance!r}")
    width = _num(deck_width_m, positive=True)
    reach = _num(reach_m, positive=True)
    try:
        walls = [_num(v, nonneg=True) for v in walls_m]
    except (TypeError, ValueError) as e:
        raise ValueError(f"walls_m: expected four finite positions, got {walls_m!r}") from e
    if len(walls) != 4 or not all(a < b for a, b in zip(walls, walls[1:], strict=False)) or walls[3] > width:
        raise ValueError(f"walls_m: four increasing positions inside the {width} m deck, got {walls_m!r}")
    try:
        grid = (_num(row_grid[0], positive=True), _num(row_grid[1], positive=True))
    except (TypeError, ValueError, IndexError) as e:
        raise ValueError(f"row_grid: expected (leg spacing, leg width) in metres, got {row_grid!r}") from e
    (yl, wl), (yr, wr) = checked_blades(blades)
    y = [width / 2 - w for w in nominal_corridor_m(walls, deck_width_m=width, row_grid=grid)]  # +y left
    gaps = ((yl - wl / 2) - y[1], y[0] - (yl + wl / 2), (yr - wr / 2) - y[3], y[2] - (yr + wr / 2))
    m = min(gaps)
    not_ready = [] if m > 0 else ["m_eff_negative"]
    return FitResult("nominal", m, 0.0, m, None, reach, fork_sha12([(yl, wl), (yr, wr)], 0.0), not_ready,
                     basis="nominal", walls_provenance=walls_provenance, fork_provenance=fork_provenance)


def fit_warnings(result: FitResult) -> list:
    """The warnings a fit carries into the run's record (the insert then capped at 0.06 m/s): ``fork_trial_nominal``
    without a trial, ``fork_fit_estimated`` when the pocket walls are estimates, ``fork_config_unmeasured`` when the
    blades are ``NOMINAL_REAL_FORK``."""
    if result.basis != "nominal":
        return []
    return (["fork_trial_nominal"] + (["fork_fit_estimated"] if result.walls_provenance == "estimate" else [])
            + (["fork_config_unmeasured"] if result.fork_provenance == "nominal" else []))


def offset_at_face_m(offset_m: float, *, yaw_deg: float, reference_to_face_m: float) -> float:
    """A lateral offset known at a reference point (the rear axle) carried forward to the pallet's front-face plane:
    ``offset + tan(yaw) x distance`` (signed: yaw counter-clockwise, y left)."""
    _yaw(yaw_deg)
    return float(offset_m) + math.tan(math.radians(yaw_deg)) * float(reference_to_face_m)


def lateral_fits(result: FitResult, *, offset_m: float, yaw_deg: float, budget_m: float) -> bool:
    """The operating check: |lateral offset at the front-face plane| + tan|yaw| x the depth line + the lateral error
    budget <= m_eff. Anything it cannot judge -- a yaw outside the range, a value that is not finite, a negative
    budget, a trial that is not ready (stuck, fork_unknown, fork_changed, ...) or has no m_eff -- is False, never a
    pass: P5b's gate asks this one function (Codex round 2 P2-3)."""
    try:
        yaw = _yaw(yaw_deg)
        offset, budget = _num(offset_m), _num(budget_m, nonneg=True)
    except ValueError:
        return False
    if not result.ready or result.m_eff_m is None:
        return False
    return abs(offset) + math.tan(yaw) * result.depth_line_m + budget <= result.m_eff_m + 1e-12


def insert_gap_m(result: FitResult, *, offset_m: float, yaw_rad: float, depth_m: float | None = None,
                 budget_m: float = 0.0) -> float | None:
    """The room ``lateral_fits`` leaves: m_eff - |offset at the face| - tan|yaw| x the depth (the fit's depth line
    unless given) - the budget, in metres; negative: a blade meets its wall. None when the fit is not ready or has no
    m_eff (the C fit's ``gap_m`` and the hardware day's look, plan 2026-12-21 2.3 and 4.1)."""
    if not result.ready or result.m_eff_m is None:
        return None
    depth = float(result.depth_line_m if depth_m is None else depth_m)
    return float(result.m_eff_m) - abs(float(offset_m)) - math.tan(abs(float(yaw_rad))) * depth - float(budget_m)


__all__ = ["FitResult", "ForkTrial", "ForkTrialRefused", "WALL_PROVENANCES", "YAW_MAX_DEG", "checked_blades", "depth_line_mm",
           "FORK_PROVENANCES", "NOMINAL_REAL_FORK", "estimated_walls_m", "fit_warnings", "fork_growth_m", "fork_sha12", "insert_gap_m", "judge", "lateral_fits", "max_reach_m", "nominal_corridor_m", "nominal_result",
           "offset_at_face_m", "outer_corner_m", "parse",
           "trial_centre_shift_m"]
