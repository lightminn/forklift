#!/usr/bin/env python3
"""The bundled toy pallet's measurements -> its shape, S10-A values, insertion depth and margin budgets (P8a,
docs/plans/2026-12-03-real-full-pipeline.md 3.12).

Reads the team's measurement file (``config/real/bundled_pallet_measurements.yaml``: cm and kg, every item
``{value, source}``) and gives, in one go:

- ``spec``: every dimension in metres with its provenance -- ``measured`` (the file has it, with a source),
  ``derived`` (the file has it with a source starting ``derived``: computed from measured values under a stated
  assumption, such as symmetry, or judged from a photo -- not taped itself), ``estimate`` (the photo reading of the
  2026-10-27 plan 5.1, used only where nothing is measured) or ``unmeasured``.
- ``s10a_pallet``: ``depth_m`` / ``width_m`` for ``config/real/s10a.yaml``. That file takes measured values only, so
  they stay withheld until the deck outline is measured.
- ``entry``: fork spacing (the leg spacing of the entry face) and the insertion depth rule
  ``min(depth x 0.6, carriage limit - 16 mm)`` with the carriage limit read from the measured chassis model.
- ``vertical``: whether the blades pass under the lowest ceiling with 5 mm to spare
  (``fork_fit.VERTICAL_MARGIN_M``): the entry height, or the lowest pocket ceiling (``pocket_ceiling_cm``, sheet
  item 11 (b)) if lower, taken over the whole depth; the blade top is the measured one (``--blade-top-m``, the fork
  configuration) or the model's 52.5 mm, labelled. The floor is the pallet's bottom, so lifting does not help.
- ``lateral``: the blades' common lateral clearance. With the fork trial (``fork_trial``, sheet item 12, row 10b --
  the real forks pushed into both 42 cm faces to a depth line, then sideways until they touch) it is ``m_eff``
  (``forklift_core.live.fork_trial.judge``: the smallest of the eight moves less 2 mm, less the trial's reference
  shift), bound to the fork configuration and lift height it was taken at; without it, on the 42 face, the walls'
  corridor C inserts on (``fork_trial.nominal_result``: the front row's walls, measured or estimated, their mirror and
  the tape leg grid), labelled ``walls``; on the 30 face the face gap (leg spacing - widest leg), ``face_only``. Also whether the recognition's ``fork_fit`` (66 mm required) would
  refuse it -- reported, never changed. ``front_row_walls_cm`` (item 11 (a)) gives the middle leg's width when it is
  not measured itself.
- ``depth_line``: the depth line to draw on the blades for the trial -- the blades' maximum reach (target + the
  error along the insertion + the outermost blade corner x sin of the yaw bound) + 4 mm -- from prior bounds
  (``--along-error-prior-m``, ``--yaw-prior-deg``); ``stale`` once the measured errors pass them (draw it again).
- ``budget``: the placement tolerance left for the operator's tape placement once the measured errors are taken
  out, in the operating check's form: clearance - SLAM lateral - tracking lateral - lever x tan(heading + placement
  yaw), the lever being the trial's depth line (the insertion or the reach without a trial). The errors come from the
  hardware day (row 12b, the empty test line); without them the budget names what is missing. This is the input to
  decision D7 (the lead reports it to the user before anything is set); ``real_case_a.PLACE_TOL_M`` is not touched
  here.
- ``longitudinal``: the insertion target against the error along the insertion (stop + SLAM along + the tape
  placement along the insertion): the target less it must still reach the lift minimum (depth / 2, the
  longitudinal proxy of a centred load -- provisional until M6's support tests), and the target plus it must stay
  inside the forward limit (the carriage limit, and the blade tips inside the pallet's depth). Without a placement
  figure (``--place-along-m``) it gives the placement tolerance along the insertion that is left, a D7 input.
- ``structure``: whether the bottom-deck ``structure`` check could read the two side faces (each not closed along
  its depth; every leg row three whole 1 cm bins at the worst offset). A conservative bin-count precheck only
  (``scope: bins_only``): the real reading also needs open gaps, a unique arrangement and height marks. The check
  is off and refused on the real truck today.
- ``ready`` / ``not_ready``: whether the entry shape (entry height, outline), the front row walls, the lowest
  ceiling, a fork trial that holds for the forks and lift in use (``fork_trial <reason>`` otherwise), the blades and
  their top, the budget, the longitudinal check and a fresh depth line are all measured and feasible -- what a
  submission would need (plan 3.12 P5b refuses otherwise). The trial covers the 42 cm faces only: a 30 face entry
  is ``face_30_untried``.

  python tools/bundled_pallet_model.py [--measurements FILE] [--entry-face 42|30]
      [--slam-lateral-m M --tracking-lateral-m M --heading-deg D --stop-error-m M --slam-along-m M]
      [--place-yaw-deg D] [--place-along-m M]
      [--blade-y-m LEFT RIGHT --blade-width-m LEFT RIGHT] [--blade-top-m M]
      [--lift-height-m M --lift-tol-m M] [--along-error-prior-m M --yaw-prior-deg D]
      [--write-spec OUT.yaml] [--json OUT.json]
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path

import yaml

from forklift_core.live import fork_trial as ft

REPO = Path(__file__).resolve().parents[1]
DEFAULT_MEASUREMENTS = REPO / "config/real/bundled_pallet_measurements.yaml"
CHASSIS_URDF = REPO / "sim/models/dls08_measured/forklift.urdf"

# Photo readings (docs/validation/2026-09-23-chassis-intake.md 176, plan 2026-10-27 5.1): used only for an item the
# file leaves null, and always labelled "estimate".
ESTIMATES_CM = {"entry_height_cm": 6.5, "overall_height_cm": 8.5, "deck_thickness_cm": 2.0,
                "deck_outline_cm": [42.0, 30.0]}
INTAKE_PHOTO = "docs/validation/assets/2026-09-23-chassis-intake/01_chassis_and_pallet.jpg"
_OUTLINE_BASIS = ("photo-scale reading of the 2026-09-23 chassis intake (docs/validation/2026-09-23-chassis-intake.md "
                  "7, 'approx.')")
# Where each estimate comes from; an estimate gives way to the measured value when the team fills the item.
ESTIMATE_BASIS = {
    "entry_height_m": {"basis": _OUTLINE_BASIS, "photos": [INTAKE_PHOTO]},
    "overall_height_m": {"basis": _OUTLINE_BASIS, "photos": [INTAKE_PHOTO]},
    "deck_thickness_m": {"basis": _OUTLINE_BASIS, "photos": [INTAKE_PHOTO]},
    "deck_outline_m": {"basis": _OUTLINE_BASIS, "photos": [INTAKE_PHOTO]},
    "front_row_walls_m": {
        "basis": ("computed, not read: the 42 face's legs as taped on 2026-10-16 (leg_spacing_cm, leg_width_top_cm -- "
                  "the widest, the conservative side for the blades) centred on the deck width in use (deck_outline_cm,"
                  " measured or the photo estimate); the intake photo shows the three legs under the deck symmetric "
                  "but does not resolve centimetres (lead 2026-12-06, user decision (b))"),
        "photos": [INTAKE_PHOTO]},
}


def estimated_walls_cm(width_cm: float, spacing_cm: float, top_cm: float) -> list:
    """Item 11 (a)'s stand-in: the 42 face's three legs (centres ``spacing_cm`` apart, ``top_cm`` wide) centred on a
    deck ``width_cm`` wide, as [left pocket left, left pocket right, right pocket left, right pocket right] from the
    deck's left edge. Recomputed from the width in use, so a measured deck never leaves walls on the old outline
    (Codex walls round 1 P1-1)."""
    return ft.estimated_walls_m(width_cm, spacing_cm, top_cm)  # the live setup's own (10b-3a-ii); any unit
FACES = ("face_42", "face_30")
FACE_KEYS = ("leg_width_top_cm", "leg_width_bottom_cm", "leg_width_mid_cm", "leg_spacing_cm", "leg_setback_cm")
TOP_KEYS = (*FACES, "entry_height_cm", "overall_height_cm", "deck_thickness_cm", "deck_outline_cm", "skirt",
            "mass_kg", "photos", "side_faces", "front_row_walls_cm", "pocket_ceiling_cm", "fork_trial")
SIDE_STATES = ("open", "closed")
SIDE_KEYS = ("face_42_a", "face_42_b", "face_30_a", "face_30_b")  # the four faces, the two of each size apart
# bottom_deck_evidence: the row profile's bin (BottomDeckParams.bin_m) and the run a row needs (_row_runs, 3 bins)
STRUCTURE_BIN_M = 0.01
STRUCTURE_MIN_ROW_BINS = 3
# [centre, left end, right end] seen facing that face; face_42 is measured on both of its faces, marked A and B on
# the pallet (measurement sheet item 1): six values are A then B, three are A alone; the 30 face may give [centre]
SETBACK_COUNT = {"face_42": (3, 6), "face_30": (1, 3)}
ERROR_KEYS = ("slam_lateral_m", "tracking_lateral_m", "heading_deg")  # the lateral budget's terms
STOP_KEY = "stop_m"  # the stop error along the insertion (row 12b)
START_KEYS = ("slam_heading_deg",)  # the start check's own: the SLAM's heading error under the tracker's yaw
ALONG_KEYS = (STOP_KEY, "slam_along_m")  # the errors along the insertion, the placement's own apart

# fork_fit.ForkSetup defaults (the measured chassis' blades) and its vertical margin / provisional lateral need
BLADE_WIDTH_M = 0.055
BLADE_THICKNESS_M = 0.025
BLADE_LOWEST_CENTRE_M = 0.040
VERTICAL_MARGIN_M = 0.005
FORK_FIT_M_REQ_M = 0.066
INSERTION_RESERVE_M = 0.016
INSERTION_DEPTH_FRACTION = 0.6
# real_case_a's current case-A tolerances, for comparison only
CURRENT = {"place_tol_m": 0.10, "place_tol_deg": 5.0, "corridor_half_m": 0.10}


DERIVED_PREFIX = "derived"  # a source starting with it: computed from measured values, not taped itself


def _prov(item: dict) -> str:
    """``derived`` for a source starting with DERIVED_PREFIX (lead 2026-12-07: values computed from the tape under a
    symmetry assumption are told apart from the tape), ``measured`` otherwise."""
    return "derived" if str(item["source"]).strip().lower().startswith(DERIVED_PREFIX) else "measured"


def _positive(name: str, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name}: expected a positive number, got {value!r}")
    return float(value)


def _item(name: str, item, *, numbers: int | tuple | None = None) -> dict:
    """Validate one ``{value, source}`` item. ``numbers``: None = one positive number, n = a list of n of them (a
    tuple: any of those lengths), 0 = any value (kept as given)."""
    if not isinstance(item, dict) or set(item) != {"value", "source"}:
        raise ValueError(f"{name}: expected {{value, source}}, got {item!r}")
    value, source = item["value"], item["source"]
    if value is None:
        return {"value": None, "source": source}
    if not isinstance(source, str) or not source.strip():
        raise ValueError(f"{name}: a measured value needs a source")
    if numbers is None:
        value = _positive(name, value)
    elif numbers != 0:
        lengths = numbers if isinstance(numbers, tuple) else (numbers,)
        if not isinstance(value, list) or len(value) not in lengths:
            raise ValueError(f"{name}: expected a list of {' or '.join(map(str, lengths))} numbers, got {value!r}")
        value = [_positive(name, v) for v in value]
    return {"value": value, "source": source}


def validate(raw: dict) -> dict:
    """The measurement file checked: no unknown key, every value positive with a source when present."""
    if not isinstance(raw, dict):
        raise ValueError("measurements: expected a mapping")
    if "pocket_sections" in raw:
        raise ValueError("pocket_sections: replaced by front_row_walls_cm, pocket_ceiling_cm and fork_trial "
                         "(measurement sheet items 11-12, P8a-2b)")
    unknown = sorted(set(raw) - set(TOP_KEYS))
    missing = sorted(set(TOP_KEYS) - set(raw))
    if unknown or missing:
        raise ValueError(f"measurements: unknown keys {unknown}, missing keys {missing}")
    out = {}
    for face in FACES:
        body = raw[face]
        if not isinstance(body, dict) or set(body) != set(FACE_KEYS):
            raise ValueError(f"{face}: unknown or missing keys (expected {list(FACE_KEYS)})")
        out[face] = {k: _item(f"{face}.{k}", body[k], numbers=SETBACK_COUNT[face] if k == "leg_setback_cm" else None)
                     for k in FACE_KEYS}
        for k in ("leg_width_top_cm", "leg_spacing_cm"):
            if out[face][k]["value"] is None:
                raise ValueError(f"{face}.{k}: measured on 2026-10-16 and needed; it cannot be null")
    for k in ("entry_height_cm", "overall_height_cm", "deck_thickness_cm", "mass_kg"):
        out[k] = _item(k, raw[k])
    out["deck_outline_cm"] = _item("deck_outline_cm", raw["deck_outline_cm"], numbers=2)
    out["skirt"] = _item("skirt", raw["skirt"], numbers=0)
    out["photos"] = _item("photos", raw["photos"], numbers=0)
    out["side_faces"] = _item("side_faces", raw["side_faces"], numbers=0)
    sides = out["side_faces"]["value"]
    if sides is not None and (not isinstance(sides, dict) or set(sides) != set(SIDE_KEYS)
                              or not set(sides.values()) <= set(SIDE_STATES)):
        raise ValueError(f"side_faces: expected {list(SIDE_KEYS)} each one of {SIDE_STATES}, got {sides!r}")
    out["front_row_walls_cm"] = _item("front_row_walls_cm", raw["front_row_walls_cm"], numbers=4)
    walls = out["front_row_walls_cm"]["value"]
    if walls is not None and not all(a < b for a, b in zip(walls, walls[1:], strict=False)):
        raise ValueError(f"front_row_walls_cm: [left pocket left, left pocket right, right pocket left, right pocket "
                         f"right] from the deck's left edge, increasing; got {walls!r}")
    ceiling = raw["pocket_ceiling_cm"]
    if isinstance(ceiling, dict) and isinstance(ceiling.get("value"), list) and len(ceiling["value"]) == 2 \
            and ceiling["value"][1] == 0 and not isinstance(ceiling["value"][1], bool):
        # [lowest ceiling, 0]: the lowest ceiling is the front rim itself, at the face (user 2026-12-07: the ribs sit
        # shallower than the front edge)
        head = _item("pocket_ceiling_cm", {**ceiling, "value": ceiling["value"][:1]}, numbers=1)
        out["pocket_ceiling_cm"] = {**head, "value": [head["value"][0], 0.0]}
    else:
        out["pocket_ceiling_cm"] = _item("pocket_ceiling_cm", ceiling, numbers=2)
    out["fork_trial"] = _item("fork_trial", raw["fork_trial"], numbers=0)
    if out["fork_trial"]["value"] is not None:
        try:
            out["fork_trial"]["trial"] = ft.parse(out["fork_trial"]["value"])
        except ft.ForkTrialRefused as e:
            raise ValueError(f"fork_trial: {e}") from None
    return out


def min_whole_bins(width_m: float, bin_m: float = STRUCTURE_BIN_M) -> int:
    """The fewest whole profile bins a solid stretch ``width_m`` long covers at the worst offset against the bin
    grid: k - 1 for a whole multiple k of the bin, floor(width / bin) - 1 otherwise. Conservative: the check also
    takes a bin cut by an edge when 70 % of its points are on the face, and a row may hold one unknown bin."""
    k = width_m / bin_m
    whole = round(k)
    n = whole - 1 if abs(k - whole) < 1e-9 else math.floor(k) - 1
    return max(0, n)


def structure_precheck(spec: dict, side_states, entry_face: str) -> dict:
    """Would the bottom-deck ``structure`` check (both side faces must show the block rows) read this pallet? A
    geometric precheck from the measurements, not a render: neither of the two side faces (perpendicular to the
    entry face) may be closed along its depth (``closed_face``), and each leg row should cover three whole 1 cm bins
    at the worst offset (a conservative stand-in for ``_row_runs``' run of three). Reported only; nothing here changes
    the check, and a pass is about the bin count only."""
    side = "30" if entry_face == "42" else "42"
    face = spec[f"face_{side}"]
    widths = [face[k]["value"] for k in ("leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m")
              if face[k]["value"] is not None]
    narrowest = min(widths)  # the block band spans most of the leg height: its narrowest width counts
    bins = min_whole_bins(narrowest)
    risks = [] if bins >= STRUCTURE_MIN_ROW_BINS else ["rows_unresolvable_worst_case"]
    names = [f"face_{side}_a", f"face_{side}_b"]
    closed = [] if side_states is None else [n for n in names if side_states[n] == "closed"]
    if side_states is None:
        verdict = "unmeasured"
    elif closed:
        verdict = "closed_face"
    else:
        verdict = risks[0] if risks else "bins_ok"
    # The REAL assembly refuses bottom_deck_check (live/real_autonomy.py 489), and the permit compares the record's
    # shape with epal6 | t11_06 while PalletSpec has no bundled form (plan 2026-10-27 5.1): the check reads this
    # pallet only in Isaac or a future recognition path.
    return {"side_face": side, "side_faces": names, "closed": closed, "row_width_m": narrowest,
            "min_whole_bins": bins, "risks": risks, "verdict": verdict, "scope": "bins_only",
            "applies_on_real": False, "shape_supported": False}


def _metres(m: dict, key: str) -> dict:
    """{value in m, provenance} of a top-level cm item, the estimate standing in for a null."""
    value = m[key]["value"]
    if value is not None:
        prov = _prov(m[key])
    elif key in ESTIMATES_CM:
        value, prov = ESTIMATES_CM[key], "estimate"
    else:
        return {"value": None, "provenance": "unmeasured"}
    conv = [round(v / 100.0, 6) for v in value] if isinstance(value, list) else round(value / 100.0, 6)
    return {"value": conv, "provenance": prov}


def _face_metres(m: dict, face: str) -> dict:
    out = {}
    for k in FACE_KEYS:
        value = m[face][k]["value"]
        name = k.replace("_cm", "_m")
        if value is None:
            out[name] = {"value": None, "provenance": "unmeasured"}
        else:
            conv = [round(v / 100.0, 6) for v in value] if isinstance(value, list) else round(value / 100.0, 6)
            out[name] = {"value": conv, "provenance": _prov(m[face][k])}
    return out


def _insertion_geometry():
    name = "insertion_geometry"
    module = sys.modules.get(name)
    if module is None:
        spec = importlib.util.spec_from_file_location(name, REPO / "sim/isaac/insertion_geometry.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    return module


def carriage_limit_m(urdf: Path = CHASSIS_URDF) -> float:
    """The measured chassis model's carriage limit (``sim/isaac/insertion_geometry.read_carriage_limit_m``)."""
    return float(_insertion_geometry().read_carriage_limit_m(urdf))


def axle_to_tip_m(urdf: Path = CHASSIS_URDF) -> float:
    """The measured chassis model's rear axle to blade tip distance (``read_chassis_reference_m``)."""
    return float(_insertion_geometry().read_chassis_reference_m(urdf)[0])


# the approach tracker's arrival tolerance: the mission core builds every non-observe tracker with
# position_tolerance_m 0.008 (mission/core.py, the tracker settings) and inserts from the pose it counts as arrived,
# so the insertion may start that much short of the approach pose (Codex P8a-2b round 9 P2)
APPROACH_ARRIVE_M = 0.008
# and its yaw tolerance for the approach (0.03 rad is the return home's, 0.05 the observe's)
APPROACH_ARRIVE_YAW_RAD = 0.02


def approach_gap_m() -> float:
    """The tip's standoff before the face where the insertion straight starts (the mission geometry's default,
    ``SyntheticMissionGeometry.approach_gap_m``)."""
    import dataclasses

    from forklift_core.planning.pallet_mission import SyntheticMissionGeometry
    return float(next(f.default for f in dataclasses.fields(SyntheticMissionGeometry) if f.name == "approach_gap_m"))


def make_spec(raw: dict) -> dict:
    """The pallet in metres, each value with its provenance (measured / derived / estimate / unmeasured)."""
    m = validate(raw)
    spec = {"face_42": _face_metres(m, "face_42"), "face_30": _face_metres(m, "face_30")}
    walls = m["front_row_walls_cm"]["value"]
    if walls is not None and spec["face_42"]["leg_width_mid_m"]["value"] is None:
        # the middle leg between the two pockets: right pocket's left wall - left pocket's right wall
        spec["face_42"]["leg_width_mid_m"] = {"value": round((walls[2] - walls[1]) / 100.0, 6),
                                              "provenance": _prov(m["front_row_walls_cm"]),
                                              "from": "front_row_walls"}
    for k in ("entry_height_cm", "overall_height_cm", "deck_thickness_cm", "deck_outline_cm", "front_row_walls_cm"):
        spec[k.replace("_cm", "_m")] = _metres(m, k)
    if walls is None:
        est = estimated_walls_cm(spec["deck_outline_m"]["value"][0] * 100.0, m["face_42"]["leg_spacing_cm"]["value"],
                                 widest_leg_cm(m))
        spec["front_row_walls_m"] = {"value": [round(v / 100.0, 6) for v in est], "provenance": "estimate"}
    spec["estimate_basis"] = {k: v for k, v in ESTIMATE_BASIS.items() if spec[k]["provenance"] == "estimate"}
    spec["mass_kg"] = ({"value": m["mass_kg"]["value"], "provenance": _prov(m["mass_kg"])} if m["mass_kg"]["value"]
                       is not None else {"value": None, "provenance": "unmeasured"})
    spec["skirt"] = {"value": m["skirt"]["value"],
                     "provenance": _prov(m["skirt"]) if m["skirt"]["value"] is not None else "unmeasured"}
    return spec


def widest_leg_cm(m: dict) -> float:
    """The 42 face's widest taped leg width (top, bottom, mid where measured): the blades' band spans most of the leg
    height (Codex walls round 2 P1)."""
    return max(m["face_42"][k]["value"] for k in ("leg_width_top_cm", "leg_width_bottom_cm", "leg_width_mid_cm")
               if m["face_42"][k]["value"] is not None)


def widest_leg_m(spec: dict) -> float:
    """The spec's widest 42 face leg width, a mid width derived from measured walls included (Codex walls round 3
    P2-3)."""
    return max(spec["face_42"][k]["value"] for k in ("leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m")
               if spec["face_42"][k]["value"] is not None)


def walls_fit(spec: dict, m: dict, blades, fork_provenance: str, *, reach_m: float):
    """``fork_trial.nominal_result`` on the spec's 42 face walls (measured or estimated) and the tape leg grid."""
    walls = spec["front_row_walls_m"]
    return ft.nominal_result(walls["value"], deck_width_m=spec["deck_outline_m"]["value"][0], blades=blades,
                             # derived walls are not taped: the fit stays an estimate (fork_fit_estimated)
                             reach_m=reach_m,
                             walls_provenance="measured" if walls["provenance"] == "measured" else "estimate",
                             fork_provenance=fork_provenance,
                             row_grid=(m["face_42"]["leg_spacing_cm"]["value"] / 100.0, widest_leg_m(spec)))


def _angle(name: str, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or abs(value) >= 90:
        raise ValueError(f"{name}: expected a finite angle under 90 deg, got {value!r}")
    return float(value)


def _face_lateral(face: dict, blades) -> dict:
    """Each blade's clearance on both sides at the face: the opening is the leg spacing less the widest leg, centred
    on each pocket (the stand-in until the fork trial)."""
    spacing = face["leg_spacing_m"]["value"]
    widest = max(face[k]["value"] for k in ("leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m")
                 if face[k]["value"] is not None)
    gap = spacing - widest
    pockets = {"left": (spacing / 2 - gap / 2, spacing / 2 + gap / 2),
               "right": (-spacing / 2 - gap / 2, -spacing / 2 + gap / 2)}
    per_blade = []
    limiting, worst = None, math.inf
    for (y, w), key in zip(blades, ("left", "right"), strict=True):
        lo, hi = pockets[key]
        sides = [(y - w / 2) - lo, hi - (y + w / 2)]
        per_blade.append([round(v, 6) for v in sides])
        for value, side in zip(sides, ("-y", "+y"), strict=True):
            if value < worst - 1e-12:
                worst, limiting = value, {"blade": key, "side": side}
    return {"opening_gap_m": round(gap, 6), "per_blade_m": per_blade, "clearance_per_side_m": round(worst, 6),
            "limiting": limiting}


def _nonneg(name: str, value) -> float | None:
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0:
        raise ValueError(f"{name}: expected a non-negative number, got {value!r}")
    return float(value)


def build(raw: dict, *, entry_face: str = "42", errors: dict | None = None,
          place_yaw_deg: float = CURRENT["place_tol_deg"], blades: list | None = None,
          carriage_limit: float | None = None, blade_top_m: float | None = None,
          place_along_m: float | None = None, lift_height_m: float | None = None, lift_tol_m: float | None = None,
          along_prior_m: float | None = None, yaw_prior_deg: float | None = None,
          axle_to_tip: float | None = None, error_reference: str = "fork_tip",
          approach_gap: float | None = None, approach_arrive: float = APPROACH_ARRIVE_M,
          place_lateral_m: float | None = None) -> dict:
    """Everything the module docstring lists, from the raw measurement mapping. Pure apart from reading the chassis
    model when ``carriage_limit`` is not given. ``blades``: the measured [(left y_m, width_m), (right y_m, width_m)]
    in base_link (y left, the truck centre line on the pallet's), from the fork configuration; without them the
    entry face's leg spacing is assumed, symmetric, and labelled so. ``lift_height_m`` / ``lift_tol_m``: the
    operating entry lift and its tolerance the trial's lift height is held against; ``along_prior_m`` /
    ``yaw_prior_deg``: the prior bounds the depth line is drawn from; ``axle_to_tip``: the rear axle to blade tip
    distance (read from the chassis model when not given); ``approach_gap``: the tips' standoff before the face where
    the insertion straight starts (the mission geometry's default when not given); ``approach_arrive``: how far
    short of the approach pose the tracker counts as arrived (``APPROACH_ARRIVE_M``); ``place_lateral_m``: the
    placement lateral tolerance D7 adopts (the start check is bound to it; without it, to what the budget left);
    ``error_reference``: where ``stop_m`` and
    ``tracking_lateral_m`` were measured -- ``fork_tip`` (row 12b's external reference at the truck centre line's
    point on the tip plane, on the real SLAM: the yaw's pull-back and the SLAM's own errors already in them, so
    ``slam_along_m`` / ``slam_lateral_m`` are not added again) or ``rear_axle`` (residuals: the SLAM errors are
    added, and the tips come back by L (1 - cos yaw) more)."""
    if error_reference not in ("fork_tip", "rear_axle"):
        raise ValueError("error_reference must be 'fork_tip' or 'rear_axle'")
    if entry_face not in ("42", "30"):
        raise ValueError("entry_face must be '42' or '30'")
    m = validate(raw)
    spec = make_spec(raw)
    measured_complete = all(v["provenance"] == "measured" for k, v in spec.items()
                            if not k.startswith("face_") and k != "estimate_basis") and all(
        v["provenance"] == "measured" for f in FACES for v in spec[f].values())

    outline = spec["deck_outline_m"]
    if outline["provenance"] == "measured":
        s10a = {"depth_m": outline["value"][1] if entry_face == "42" else outline["value"][0],
                "width_m": outline["value"][0] if entry_face == "42" else outline["value"][1]}
    else:
        s10a = {"depth_m": None, "width_m": None,
                "withheld": "deck_outline_cm unmeasured (s10a.yaml takes measured values only)"}

    face = spec[f"face_{entry_face}"]
    depth_m = outline["value"][1] if entry_face == "42" else outline["value"][0]
    limit = carriage_limit_m() if carriage_limit is None else float(carriage_limit)
    insertion = min(depth_m * INSERTION_DEPTH_FRACTION, limit - INSERTION_RESERVE_M)
    entry = {"face": entry_face, "fork_spacing_m": face["leg_spacing_m"]["value"],
             "pallet_depth_m": depth_m, "pallet_depth_provenance": outline["provenance"],
             "carriage_limit_m": limit, "insertion_reserve_m": INSERTION_RESERVE_M,
             "insertion_depth_m": round(insertion, 6)}

    errors = dict(errors or {})
    unknown = sorted(set(errors) - {*ERROR_KEYS, *ALONG_KEYS, *START_KEYS})
    if unknown:
        raise ValueError(f"errors: unknown keys {unknown}")
    place_yaw_deg = _angle("place_yaw_deg", place_yaw_deg)
    heading = errors.get("heading_deg")
    if heading is not None:
        _angle("heading_deg", heading)
    if errors.get("slam_heading_deg") is not None:
        _angle("slam_heading_deg", errors["slam_heading_deg"])
    place_lateral_m = _nonneg("place_lateral_m", place_lateral_m)
    for k in ("slam_lateral_m", "tracking_lateral_m", *ALONG_KEYS):
        _nonneg(f"errors.{k}", errors.get(k))
    place_along_m = _nonneg("place_along_m", place_along_m)
    lift_height_m, lift_tol_m = _nonneg("lift_height_m", lift_height_m), _nonneg("lift_tol_m", lift_tol_m)
    along_prior_m = _nonneg("along_prior_m", along_prior_m)
    if yaw_prior_deg is not None:
        yaw_prior_deg = abs(_angle("yaw_prior_deg", yaw_prior_deg))
    stop = errors.get(STOP_KEY)
    # a stop error measured at the tips against an external reference on the real SLAM (row 12b) already holds
    # the SLAM's own along error: added once (Codex round 4 P2-3); a rear-axle stop residual takes it apart
    along_keys = (STOP_KEY,) if error_reference == "fork_tip" else ALONG_KEYS
    along_missing = [k for k in along_keys if errors.get(k) is None]
    # the same for the lateral: an external tip lateral holds the SLAM's lateral (round 5 P2)
    lateral_keys = ("tracking_lateral_m",) if error_reference == "fork_tip" else ("slam_lateral_m", "tracking_lateral_m")

    spacing = face["leg_spacing_m"]["value"]
    if blades is None:
        blades_prov = "assumed"
        # the 42 face: the real truck's nominal configuration C inserts with (Codex walls round 2 P3); the 30 face
        # keeps blades matched to its leg spacing
        blades = ([tuple(b) for b in ft.NOMINAL_REAL_FORK["blades"]] if entry_face == "42"
                  else [(spacing / 2, BLADE_WIDTH_M), (-spacing / 2, BLADE_WIDTH_M)])
    else:
        blades_prov = "measured"
        if len(blades) != 2 or not all(len(b) == 2 for b in blades):
            raise ValueError("blades: expected [(left y_m, width_m), (right y_m, width_m)]")
        blades = [(float(y), _positive("blade width_m", w)) for y, w in blades]
        if not blades[0][0] > blades[1][0]:
            raise ValueError("blades: the left blade (+y) comes first")
    corner = ft.outer_corner_m(blades)

    # the yaw bound the blades swing through: the heading error plus the placement's yaw (judged below 45 deg: tan
    # and sin are monotonic there, and a sum past 90 would turn the yaw term into clearance)
    yaw_meas = None if heading is None else abs(heading) + abs(place_yaw_deg)
    if yaw_meas is not None and not yaw_meas < ft.YAW_MAX_DEG:
        raise ValueError(f"heading_deg + place_yaw_deg = {yaw_meas} deg; judged below {ft.YAW_MAX_DEG} deg")

    max_forward = min(limit, depth_m)  # the carriage against the face, the blade tips inside the pallet
    min_lift = depth_m / 2  # the longitudinal proxy of a centred load (provisional until M6's support tests)
    # the largest lateral offset the gate can let through: with a trial its m_eff taken without the fork growth (an
    # upper bound of it -- lateral_fits holds |offset| + budget within m_eff, Codex round 6 P3), the face gap's
    # clearance before one; the line to draw uses the same bound, so it grows after a trial if m_eff does (round 6 P2)
    face_gap = _face_lateral(face, blades)
    trial = m["fork_trial"].get("trial")
    pre_fit = None if trial is None or entry_face != "42" else ft.judge(
        trial, blades=None, top_m=None, lift_height_m=None, lift_tol_m=None, max_reach_m=None, required_line_m=None,
        forward_limit_m=None)
    # without a usable trial the 42 face's bound is the corridor fit C inserts on (Codex walls round 2 P2-1)
    nominal = None
    if pre_fit is not None and pre_fit.m_eff_m is not None:
        lat_bound = max(pre_fit.m_eff_m, 0.0)
    elif entry_face == "42":
        # only when the trial gives no clearance: a wall reading the corridor cannot take never blocks a usable trial
        # (Codex walls round 3 P2-2)
        nominal = walls_fit(spec, m, blades, "measured" if blades_prov == "measured" else "nominal",
                            reach_m=max(insertion, 1e-6))
        lat_bound = max(nominal.m_eff_m, 0.0)
    else:
        lat_bound = max(face_gap["clearance_per_side_m"], 0.0)
    axle_l = axle_to_tip_m() if axle_to_tip is None else _nonneg("axle_to_tip", axle_to_tip)
    # the insertion's start: the approach gap and the approach tracker's arrival tolerance short of it (round 9 P2)
    gap0 = ((approach_gap_m() if approach_gap is None else _nonneg("approach_gap", approach_gap))
            + _nonneg("approach_arrive", approach_arrive))
    longitudinal = {"target_m": round(insertion, 6), "min_before_lift_m": round(min_lift, 6),
                    "min_before_lift_basis": "depth/2 proxy, provisional", "max_forward_m": round(max_forward, 6),
                    "stop_m": stop, "slam_along_m": errors.get("slam_along_m"), "place_along_m": place_along_m}
    lon_missing = along_missing + (["heading_deg"] if heading is None else [])
    along_total = None
    err = None
    if lon_missing:
        longitudinal.update(feasible=None, missing=lon_missing)
    else:
        # the tips' error along the insertion: stop + SLAM + the tape placement (given, or the tolerance left for it);
        # the yaw swings the outermost corner that much deeper on one blade and shallower on the other
        err = sum(errors[k] for k in along_keys) + (place_along_m or 0.0)
        swing = corner * math.sin(math.radians(yaw_meas))
        # a pose yawed about the rear axle also brings tips that far ahead back by L (1 - cos yaw) (Codex round 2
        # P2-1); only the shallow side takes it -- the forward limit is the more conservative without it
        # counted once: a stop measured at the tips already holds it (Codex round 3 P2-2)
        shorten = 0.0 if error_reference == "fork_tip" else axle_l * (1.0 - math.cos(math.radians(yaw_meas)))
        # along the pallet's own axis: the tip plane's depth projected by the angle between truck and pallet
        # (the placement yaw adds to what row 12b saw, round 4 P2-1); the swing is about the stop's measuring point
        # on the truck's centre line at the tip plane (round 4 P2-2: corners measured from that line)
        reach_axis = (insertion - err) * math.cos(math.radians(yaw_meas))
        # a lateral offset the gate lets through (up to the clearance) turns into depth by the same yaw, deeper on
        # one side, shallower on the other (round 5 P1)
        couple = lat_bound * math.sin(math.radians(yaw_meas))
        short = (reach_axis - swing - shorten - couple) - min_lift
        past = max_forward - (insertion + err + swing + couple)
        margin = min(short, past)
        longitudinal.update(error_m=round(err, 6), yaw_swing_m=round(swing, 6),
                            axle_yaw_shortening_m=round(shorten, 6), axle_to_tip_m=axle_l,
                            error_reference=error_reference, slam_along_in_stop=error_reference == "fork_tip",
                            lateral_bound_m=round(lat_bound, 6), lateral_depth_coupling_m=round(couple, 6),
                            stop_margin_m=round(margin, 6))
        if short < -1e-9:
            longitudinal.update(feasible=False, reason="short_of_lift_minimum")
        elif past < -1e-9:
            longitudinal.update(feasible=False, reason="past_forward_limit")
        else:
            longitudinal["feasible"] = True
            if place_along_m is None:
                longitudinal["place_along_tol_m"] = round(max(margin, 0.0), 6)
            along_total = err + (max(margin, 0.0) if place_along_m is None else 0.0)
    # whenever its inputs are known, a predicted support shortfall included: the lateral check's lever does not
    # depend on the support verdict (Codex walls round 3 P2-1)
    reach_along = along_total if along_total is not None else err
    op_reach = (None if reach_along is None
                else ft.max_reach_m(insertion, along_error_m=reach_along, yaw_max_deg=yaw_meas, blades=blades,
                                    lateral_offset_m=lat_bound))

    entry_h = spec["entry_height_m"]
    pocket_ceiling = m["pocket_ceiling_cm"]["value"]
    ceiling = entry_h["value"] if pocket_ceiling is None else min(entry_h["value"], pocket_ceiling[0] / 100.0)
    if blade_top_m is None:
        blade_top, top_prov = BLADE_LOWEST_CENTRE_M + BLADE_THICKNESS_M / 2, "model"
    else:
        blade_top, top_prov = _positive("blade_top_m", blade_top_m), "measured"
    # the blade top is taken at the homed bottom (the fork configuration); in use it rides the entry lift and its
    # tolerance, so the ceiling is held against the highest top that range allows
    lift = (lift_height_m or 0.0) + (lift_tol_m or 0.0)
    top_in_use = blade_top + lift
    clearance_v = ceiling - top_in_use
    vertical = {"entry_height_m": entry_h["value"], "provenance": entry_h["provenance"], "ceiling_m": ceiling,
                "pocket_ceiling_depth_m": None if pocket_ceiling is None else round(pocket_ceiling[1] / 100.0, 6),
                "blade_top_m": blade_top, "blade_top_provenance": top_prov, "lift_m": round(lift, 6),
                "lift_known": lift_height_m is not None and lift_tol_m is not None,
                "operating_top_m": round(top_in_use, 6),
                "ceiling_clearance_m": round(clearance_v, 6), "margin_m": VERTICAL_MARGIN_M,
                "fits": clearance_v >= VERTICAL_MARGIN_M - 1e-12}
    if not vertical["fits"]:
        vertical["reason"] = "entry_too_low"

    depth_line = {"along_error_prior_m": along_prior_m, "yaw_prior_deg": yaw_prior_deg,
                  "outer_corner_m": round(corner, 6), "lateral_bound_m": round(lat_bound, 6)}
    prior_missing = [k for k, v in (("along_error_prior_m", along_prior_m), ("yaw_prior_deg", yaw_prior_deg))
                     if v is None]
    if prior_missing:
        depth_line.update(max_reach_m=None, depth_line_mm=None, depth_line_raw_mm=None, missing=prior_missing,
                          stale=None, unreachable=None)
    else:
        prior_reach = ft.max_reach_m(insertion, along_error_m=along_prior_m, yaw_max_deg=yaw_prior_deg, blades=blades,
                                     lateral_offset_m=lat_bound)
        raw_mm = ft.depth_line_mm(prior_reach)
        # drawn at the next whole millimetre: a line drawn short would refuse its own exact bound
        depth_line.update(max_reach_m=round(prior_reach, 6), depth_line_raw_mm=round(raw_mm, 3),
                          depth_line_mm=float(math.ceil(raw_mm - 1e-9)),
                          unreachable=math.ceil(raw_mm - 1e-9) / 1000.0 > max_forward + 1e-9)
        # the same along error as the operating reach, a predicted support shortfall included (Codex walls round 4)
        depth_line["stale"] = (None if reach_along is None or yaw_meas is None
                               else reach_along > along_prior_m + 1e-9 or yaw_meas > yaw_prior_deg + 1e-9)

    fit = None
    if trial is not None and entry_face == "42":
        fit = ft.judge(trial, blades=blades if blades_prov == "measured" else None,
                       top_m=blade_top if top_prov == "measured" else None, lift_height_m=lift_height_m,
                       lift_tol_m=lift_tol_m, max_reach_m=op_reach,
                       required_line_m=None if depth_line["depth_line_mm"] is None else depth_line["depth_line_mm"] / 1000.0,
                       forward_limit_m=max_forward)

    def r6(v):
        return None if v is None else round(v, 6)

    trial_report = None if fit is None else {
        "pallet_id": fit.pallet_id, "m_m": r6(fit.m_m), "d_c_m": r6(fit.d_c_m), "m_eff_m": r6(fit.m_eff_m),
        "fork_growth_m": r6(fit.fork_growth_m), "usable_depth_m": r6(fit.usable_depth_m),
        "depth_line_m": fit.depth_line_m, "fork_sha12": fit.fork_sha12, "max_reach_m": r6(op_reach),
        "not_ready": list(fit.not_ready)}
    if fit is not None and fit.m_eff_m is not None:
        clearance = fit.m_eff_m  # raw: the budget is computed on it, only the report is rounded
        lateral = {"source": "fork_trial", "clearance_per_side_m": r6(clearance), "fork_trial": trial_report,
                   "face_gap": face_gap}
    elif entry_face == "42":
        # the no-trial fit the C insertion asks (fork_trial.nominal_result) on the same walls (Codex walls round 1 P2)
        if nominal is None:
            nominal = walls_fit(spec, m, blades, "measured" if blades_prov == "measured" else "nominal",
                                reach_m=max(insertion, 1e-6))
        clearance = nominal.m_eff_m
        lateral = {"source": "walls", "clearance_per_side_m": r6(clearance),
                   "walls_provenance": spec["front_row_walls_m"]["provenance"],
                   "warnings": ft.fit_warnings(nominal), "face_gap": face_gap, "fork_trial": trial_report}
    else:
        clearance = face_gap["clearance_per_side_m"]
        lateral = {"source": "face_only", **face_gap, "fork_trial": trial_report}
    lateral.update(blades_m=[list(b) for b in blades], blades_provenance=blades_prov,
                   fork_fit_m_req_m=FORK_FIT_M_REQ_M, fork_fit_refuses=clearance < FORK_FIT_M_REQ_M)

    missing = [k for k in (*lateral_keys, "heading_deg") if errors.get(k) is None]
    # the point the errors are measured at sits off the front-face plane by the insertion and its error along it
    # (round 7 P2-1): without that error the distance is not bounded
    face_err = along_total if along_total is not None else err
    if face_err is None:
        missing += [k for k in along_missing if k not in missing]
    # the lever: the depth inside the pallet past the front-face plane the lateral errors are taken at
    if lateral["source"] == "fork_trial":
        lever = fit.depth_line_m
    elif lateral["source"] == "walls" and op_reach is not None:
        lever = op_reach  # the reach lateral_fits takes as its lever without a trial (Codex walls round 2 P2-2)
    else:
        lever = insertion if along_total is None else insertion + along_total
    budget = {"place_yaw_tol_deg": place_yaw_deg, "current": dict(CURRENT), "errors": errors,
              "clearance_source": lateral["source"], "lever_m": round(lever, 6),
              "reference": "front-face plane (the lateral errors and the placement offset are the blades' there)",
              "slam_lateral_in_tracking": error_reference == "fork_tip"}
    if missing:
        budget.update(place_lateral_tol_m=None, missing=missing, feasible=None)
    else:
        # the operating check's form (fork_trial.lateral_fits): |offset| + tan|yaw| x lever + budget <= clearance
        # the errors are measured at a point off the front-face plane the gate reads offsets at: the tips stopped
        # at the insertion depth inside it (fork_tip) or the rear axle behind it; carried there by the yaw (round 6
        # P1, as offset_at_face_m does for P5b's own pose). The distance takes the error along the insertion the
        # far way: tips stopped past the target, an axle stopped short of it (round 7 P2-1)
        # and over the whole gated insertion (round 8 P2): the gate holds on every send from the approach pose,
        # the tips the approach gap in front of the face and the axle that much farther behind it
        # the along error moves the start with the face as it moves the stop (round 10 P2-2): a face farther than
        # registered is farther from the approach pose too
        to_face_d = (max(insertion, gap0) if error_reference == "fork_tip" else axle_l + gap0) + face_err
        terms = {**{k: errors[k] for k in lateral_keys},
                 "to_face_m": to_face_d * math.tan(math.radians(yaw_meas)),
                 "yaw_m": lever * math.tan(math.radians(yaw_meas))}
        left = clearance - sum(terms.values())
        budget["terms_m"] = {k: round(v, 6) for k, v in terms.items()}
        budget["to_face_distance_m"] = round(to_face_d, 6)
        if left > 0:
            budget.update(place_lateral_tol_m=left, feasible=True)
        else:
            budget.update(place_lateral_tol_m=None, feasible=False, shortfall_m=-left)
        if place_lateral_m is not None:
            budget["place_lateral_adopted_m"] = place_lateral_m
            if budget["feasible"] and place_lateral_m > left:
                budget.update(feasible=False, reason="place_lateral_over_budget", shortfall_m=place_lateral_m - left)
        # the insertion's start (round 10 P2-1): the tracker counts a pose within its tolerances as arrived and P5b's
        # first insertion send judges that actual pose with lateral_fits; report the arrival yaw the budget leaves
        # there -- the rear axle, SLAM lateral plus the tracker's position tolerance, axle + start gap + along error
        # from the face -- so a tolerance that alone would not pass shows before the run (information, not ready)
        d_start = axle_l + gap0 + face_err
        start = {"distance_m": round(d_start, 6), "tracker_position_tol_m": APPROACH_ARRIVE_M,
                 "tracker_yaw_tol_rad": APPROACH_ARRIVE_YAW_RAD}
        # bound to the adopted placement lateral when D7 gives one (round 11 P2-2); the placement yaw either way
        # (P2-1); the tracker's yaw is the SLAM's estimate, so the SLAM heading error comes off too (P2-3)
        place_lat = place_lateral_m if place_lateral_m is not None else max(left, 0.0)
        start["place_lateral_basis"] = "adopted" if place_lateral_m is not None else "budget_left"
        start_missing = [k for k in ("slam_lateral_m", "slam_heading_deg") if errors.get(k) is None]
        if start_missing:
            start["missing"] = start_missing
        else:
            room = clearance - errors["slam_lateral_m"] - APPROACH_ARRIVE_M - place_lat
            yaw_room = (math.atan(room / (d_start + lever)) - math.radians(abs(place_yaw_deg))
                        - math.radians(abs(errors["slam_heading_deg"])) if room > 0 else None)
            start.update(arrival_yaw_room_rad=None if yaw_room is None else round(yaw_room, 6),
                         tracker_tolerance_fits=yaw_room is not None and yaw_room >= APPROACH_ARRIVE_YAW_RAD)
        budget["start_check"] = start
    structure = structure_precheck(spec, m["side_faces"]["value"], entry_face)
    not_ready = [f"{k} {spec[k]['provenance']}" for k in ("entry_height_m", "deck_outline_m")
                 if spec[k]["provenance"] != "measured"]
    for k in ("front_row_walls_cm", "pocket_ceiling_cm"):
        if m[k]["value"] is None:
            not_ready.append(f"{k} {'estimate' if k == 'front_row_walls_cm' else 'unmeasured'}")
        elif _prov(m[k]) == "derived":
            not_ready.append(f"{k} derived")
    if entry_face == "30":
        not_ready.append("face_30_untried")
    elif trial is None:
        not_ready.append("fork_trial missing")
    if blades_prov != "measured":
        not_ready.append("blades assumed")
    if top_prov != "measured":
        not_ready.append("blade_top model")
    if not vertical["fits"]:
        not_ready.append("vertical entry_too_low")
    if budget["feasible"] is None:
        not_ready.append("budget missing " + ", ".join(budget["missing"]))
    elif budget["feasible"] is False:
        not_ready.append("budget infeasible")
    if longitudinal["feasible"] is None:
        not_ready.append("longitudinal missing " + ", ".join(longitudinal["missing"]))
    elif longitudinal["feasible"] is False:
        not_ready.append("longitudinal " + longitudinal["reason"])
    if fit is not None:
        not_ready += [f"fork_trial {r}" for r in fit.not_ready]
    if depth_line.get("missing"):
        not_ready.append("depth_line missing " + ", ".join(depth_line["missing"]))
    if depth_line["unreachable"]:
        not_ready.append("depth_line_unreachable")
    if depth_line["stale"]:
        not_ready.append("depth_line_stale")
    return {"spec": spec, "measured_complete": measured_complete, "s10a_pallet": s10a, "entry": entry,
            "vertical": vertical, "lateral": lateral, "depth_line": depth_line, "budget": budget,
            "longitudinal": longitudinal, "structure": structure,
            "ready": not not_ready,
            "not_ready": not_ready}


def spec_document(result: dict) -> dict:
    """The shape file (``config/pallet_spec_bundled.yaml`` on the hardware day): the spec with its provenance."""
    note = ("bundled toy pallet; every value carries its provenance (measured / derived / estimate / unmeasured). "
            "A derived value is computed from measured ones under the assumption its source states; an estimate "
            "is not a measured specification; estimate_basis says where each one comes from.")
    return {"kind": "bundled_toy", "note": note, **result["spec"]}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--measurements", type=Path, default=DEFAULT_MEASUREMENTS)
    ap.add_argument("--entry-face", choices=("42", "30"), default="42")
    ap.add_argument("--slam-lateral-m", type=float)
    ap.add_argument("--tracking-lateral-m", type=float)
    ap.add_argument("--heading-deg", type=float)
    ap.add_argument("--stop-error-m", type=float, help="the stop error along the insertion (row 12b)")
    ap.add_argument("--error-reference", choices=("fork_tip", "rear_axle"), default="fork_tip",
                    help="where the stop and tracking lateral errors were measured (row 12b: at the tip plane, "
                         "SLAM included)")
    ap.add_argument("--slam-along-m", type=float, help="the SLAM error along the insertion (row 12b)")
    ap.add_argument("--place-along-m", type=float, help="the tape placement tolerance along the insertion")
    ap.add_argument("--place-lateral-m", type=float, help="the placement lateral tolerance D7 adopts")
    ap.add_argument("--slam-heading-deg", type=float, help="the SLAM's heading error (the start check)")
    ap.add_argument("--blade-top-m", type=float, help="the measured blade top above the floor (fork configuration)")
    ap.add_argument("--place-yaw-deg", type=float, default=CURRENT["place_tol_deg"])
    ap.add_argument("--blade-y-m", type=float, nargs=2, metavar=("LEFT", "RIGHT"))
    ap.add_argument("--blade-width-m", type=float, nargs=2, metavar=("LEFT", "RIGHT"))
    ap.add_argument("--lift-height-m", type=float, help="the operating entry lift height (the trial is held to it)")
    ap.add_argument("--lift-tol-m", type=float, help="its tolerance (the lift connection's, P5 / L3)")
    ap.add_argument("--along-error-prior-m", type=float, help="the depth line's prior bound along the insertion")
    ap.add_argument("--yaw-prior-deg", type=float, help="the depth line's prior yaw bound")
    ap.add_argument("--write-spec", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    errors = {"slam_lateral_m": a.slam_lateral_m, "tracking_lateral_m": a.tracking_lateral_m,
              "heading_deg": a.heading_deg, STOP_KEY: a.stop_error_m, "slam_along_m": a.slam_along_m,
              "slam_heading_deg": a.slam_heading_deg}
    if (a.blade_y_m is None) != (a.blade_width_m is None):
        ap.error("--blade-y-m and --blade-width-m go together")
    blades = None if a.blade_y_m is None else list(zip(a.blade_y_m, a.blade_width_m, strict=True))
    result = build(yaml.safe_load(a.measurements.read_text()), entry_face=a.entry_face,
                   errors={k: v for k, v in errors.items() if v is not None}, place_yaw_deg=a.place_yaw_deg,
                   blades=blades, blade_top_m=a.blade_top_m, place_along_m=a.place_along_m,
                   place_lateral_m=a.place_lateral_m,
                   lift_height_m=a.lift_height_m, lift_tol_m=a.lift_tol_m, along_prior_m=a.along_error_prior_m,
                   yaw_prior_deg=a.yaw_prior_deg, error_reference=a.error_reference)
    text = json.dumps(result, indent=1, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n")
    if a.write_spec:
        a.write_spec.write_text(yaml.safe_dump(spec_document(result), sort_keys=False, allow_unicode=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
