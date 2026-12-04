#!/usr/bin/env python3
"""The bundled toy pallet's measurements -> its shape, S10-A values, insertion depth and margin budgets (P8a,
docs/plans/2026-12-03-real-full-pipeline.md 3.12).

Reads the team's measurement file (``config/real/bundled_pallet_measurements.yaml``: cm and kg, every item
``{value, source}``) and gives, in one go:

- ``spec``: every dimension in metres with its provenance -- ``measured`` (the file has it, with a source),
  ``estimate`` (the photo reading of the 2026-10-27 plan 5.1, used only where nothing is measured) or ``unmeasured``.
- ``s10a_pallet``: ``depth_m`` / ``width_m`` for ``config/real/s10a.yaml``. That file takes measured values only, so
  they stay withheld until the deck outline is measured.
- ``entry``: fork spacing (the leg spacing of the entry face) and the insertion depth rule
  ``min(depth x 0.6, carriage limit - 16 mm)`` with the carriage limit read from the measured chassis model.
- ``vertical``: whether the blades pass under the lowest ceiling they reach (the entry height, or a lower
  ``ceiling_cm`` of a pocket section the tips pass) with 5 mm to spare (``fork_fit.VERTICAL_MARGIN_M``); a section
  past the face without its ceiling leaves the fit unknown (``fits`` None); the blade top
  is the measured one (``--blade-top-m``, the fork configuration) or the model's 52.5 mm, labelled. The floor is the
  pallet's bottom, so lifting does not help.
- ``lateral``: each blade's clearance on both sides inside its pocket, from its measured position and width (the
  fork configuration; assumed symmetric at the leg spacing until measured). With the caliper sections of the pockets
  (``pocket_sections``: depth from the face, lateral bounds per pocket) the smallest over every section the blade
  tips pass, up to and including the first at or past the reach (insertion + the error along the insertion + the
  placement along it, the whole pallet depth while those are unknown). The bounds are taken as straight between
  sections, so the sections must start at the face, reach past the tips and lie at most 10 cm apart, or the
  clearance is unknown; without sections the face gap (spacing - widest leg), labelled ``face_only``. Also whether the recognition's ``fork_fit`` (66 mm
  required) would refuse it -- reported, never changed.
- ``budget``: the placement tolerance left for the operator's tape placement once the measured errors are taken
  out: clearance - SLAM lateral - tracking lateral - reach tan(heading) - reach tan(placement yaw). The errors come
  from the hardware day (row 12b, the empty test line); without them the budget names what is missing. This is the
  input to decision D7 (the lead reports it to the user before anything is set); ``real_case_a.PLACE_TOL_M`` is not
  touched here.
- ``longitudinal``: the insertion target against the error along the insertion (stop + SLAM along + the tape
  placement along the insertion): the target less it must still reach the lift minimum (depth / 2, the
  longitudinal proxy of a centred load -- provisional until M6's support tests), and the target plus it must stay
  inside the forward limit (the carriage limit, and the blade tips inside the pallet's depth). Without a placement
  figure (``--place-along-m``) it gives the placement tolerance along the insertion that is left, a D7 input.
- ``structure``: whether the bottom-deck ``structure`` check could read the two side faces (each not closed along
  its depth; every leg row three whole 1 cm bins at the worst offset). A conservative bin-count precheck only
  (``scope: bins_only``): the real reading also needs open gaps, a unique arrangement and height marks. The check
  is off and refused on the real truck today.
- ``ready`` / ``not_ready``: whether the entry shape (entry height, outline), the pocket sections, the blades and
  their top, the budget and the longitudinal check are all measured and feasible -- what a submission would need
  (plan 3.12 P5b refuses otherwise).

  python tools/bundled_pallet_model.py [--measurements FILE] [--entry-face 42|30]
      [--slam-lateral-m M --tracking-lateral-m M --heading-deg D --stop-error-m M --slam-along-m M]
      [--place-yaw-deg D] [--place-along-m M]
      [--blade-y-m LEFT RIGHT --blade-width-m LEFT RIGHT] [--blade-top-m M]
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

REPO = Path(__file__).resolve().parents[1]
DEFAULT_MEASUREMENTS = REPO / "config/real/bundled_pallet_measurements.yaml"
CHASSIS_URDF = REPO / "sim/models/dls08_measured/forklift.urdf"

# Photo readings (docs/validation/2026-09-23-chassis-intake.md 176, plan 2026-10-27 5.1): used only for an item the
# file leaves null, and always labelled "estimate".
ESTIMATES_CM = {"entry_height_cm": 6.5, "overall_height_cm": 8.5, "deck_thickness_cm": 2.0,
                "deck_outline_cm": [42.0, 30.0]}
FACES = ("face_42", "face_30")
FACE_KEYS = ("leg_width_top_cm", "leg_width_bottom_cm", "leg_width_mid_cm", "leg_spacing_cm", "leg_setback_cm")
TOP_KEYS = (*FACES, "entry_height_cm", "overall_height_cm", "deck_thickness_cm", "deck_outline_cm", "skirt",
            "mass_kg", "photos", "side_faces", "pocket_sections")
SIDE_STATES = ("open", "closed")
SIDE_KEYS = ("face_42_a", "face_42_b", "face_30_a", "face_30_b")  # the four faces, the two of each size apart
SECTION_KEYS = {"depth_cm", "left_cm", "right_cm"}
# bottom_deck_evidence: the row profile's bin (BottomDeckParams.bin_m) and the run a row needs (_row_runs, 3 bins)
STRUCTURE_BIN_M = 0.01
STRUCTURE_MIN_ROW_BINS = 3
# [centre, left end, right end] seen facing that face; face_42 is measured on both of its faces, marked A and B on
# the pallet (measurement sheet item 1): six values are A then B, three are A alone; the 30 face may give [centre]
SETBACK_COUNT = {"face_42": (3, 6), "face_30": (1, 3)}
ERROR_KEYS = ("slam_lateral_m", "tracking_lateral_m", "heading_deg")  # the lateral budget's terms
STOP_KEY = "stop_m"  # the stop error along the insertion (row 12b)
ALONG_KEYS = (STOP_KEY, "slam_along_m")  # the errors along the insertion, the placement's own apart

# fork_fit.ForkSetup defaults (the measured chassis' blades) and its vertical margin / provisional lateral need
BLADE_WIDTH_M = 0.055
BLADE_THICKNESS_M = 0.025
BLADE_LOWEST_CENTRE_M = 0.040
VERTICAL_MARGIN_M = 0.005
FORK_FIT_M_REQ_M = 0.066
SECTION_FACE_M = 0.01  # a section this close to the face stands for the entry
SECTION_BACK_M = 0.02  # a section this close to the pallet's back stands for the back (the caliper cannot sit on it)
SECTION_GAP_MAX_M = 0.10  # sections farther apart than this leave the stretch between them unmeasured
INSERTION_RESERVE_M = 0.016
INSERTION_DEPTH_FRACTION = 0.6
# real_case_a's current case-A tolerances, for comparison only
CURRENT = {"place_tol_m": 0.10, "place_tol_deg": 5.0, "corridor_half_m": 0.10}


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
    out["pocket_sections"] = _item("pocket_sections", raw["pocket_sections"], numbers=0)
    _check_sections(out["pocket_sections"]["value"])
    return out


def _check_sections(value) -> None:
    if value is None:
        return
    if not isinstance(value, dict) or set(value) != {"face_42", "face_30"}:
        raise ValueError("pocket_sections: expected {face_42, face_30}, each a list of sections or null")
    for face, sections in value.items():
        if sections is None:
            continue
        if not isinstance(sections, list) or not sections:
            raise ValueError(f"pocket_sections.{face}: expected a non-empty list or null")
        for sec in sections:
            if not isinstance(sec, dict) or not SECTION_KEYS <= set(sec) <= SECTION_KEYS | {"ceiling_cm"}:
                raise ValueError(f"pocket_sections.{face}: a section is {sorted(SECTION_KEYS)} [+ ceiling_cm]")
            d = sec["depth_cm"]
            if isinstance(d, bool) or not isinstance(d, (int, float)) or not math.isfinite(d) or d < 0:
                raise ValueError(f"pocket_sections.{face}: depth_cm must be >= 0")
            for k in ("left_cm", "right_cm"):
                b = sec[k]
                if (not isinstance(b, list) or len(b) != 2 or any(isinstance(v, bool) or not isinstance(v, (int, float))
                                                                  or not math.isfinite(v) for v in b) or b[0] >= b[1]):
                    raise ValueError(f"pocket_sections.{face}.{k}: expected [low, high] cm, low < high")
            if not sec["left_cm"][0] > sec["right_cm"][1]:
                raise ValueError(f"pocket_sections.{face}: the left pocket (+y) must lie left of the right one")
            if "ceiling_cm" in sec:
                _positive(f"pocket_sections.{face}.ceiling_cm", sec["ceiling_cm"])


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
        prov = "measured"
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
            out[name] = {"value": conv, "provenance": "measured"}
    return out


def carriage_limit_m(urdf: Path = CHASSIS_URDF) -> float:
    """The measured chassis model's carriage limit (``sim/isaac/insertion_geometry.read_carriage_limit_m``)."""
    name = "insertion_geometry"
    module = sys.modules.get(name)
    if module is None:
        spec = importlib.util.spec_from_file_location(name, REPO / "sim/isaac/insertion_geometry.py")
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    return float(module.read_carriage_limit_m(urdf))


def make_spec(raw: dict) -> dict:
    """The pallet in metres, each value with its provenance (measured / estimate / unmeasured)."""
    m = validate(raw)
    spec = {"face_42": _face_metres(m, "face_42"), "face_30": _face_metres(m, "face_30")}
    for k in ("entry_height_cm", "overall_height_cm", "deck_thickness_cm", "deck_outline_cm"):
        spec[k.replace("_cm", "_m")] = _metres(m, k)
    spec["mass_kg"] = ({"value": m["mass_kg"]["value"], "provenance": "measured"} if m["mass_kg"]["value"]
                       is not None else {"value": None, "provenance": "unmeasured"})
    spec["skirt"] = {"value": m["skirt"]["value"],
                     "provenance": "measured" if m["skirt"]["value"] is not None else "unmeasured"}
    return spec


def _angle(name: str, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or abs(value) >= 90:
        raise ValueError(f"{name}: expected a finite angle under 90 deg, got {value!r}")
    return float(value)


def _span(sections, reach: float, depth_m: float) -> list:
    """The measured sections the blade tips pass, in depth order: every one up to and including the first at or
    past ``reach`` (a section within SECTION_BACK_M of the back stands for the back). The pocket bounds and ceiling
    are taken as straight between two sections, so their worst over the stretch is at one of its ends."""
    span = []
    for sec in sorted(sections, key=lambda x: x["depth_cm"]):
        span.append(sec)
        if sec["depth_cm"] / 100.0 >= reach - 1e-9:
            break
    return span  # none at or past the reach: all of them (the last stands for the back if close enough to it)


def _lateral(face: dict, sections, blades, reach: float, depth_m: float) -> dict:
    """Each blade's clearance on both sides in its pocket: over the sections the tips pass (``_span``) when
    measured, else at the face (spacing - widest leg). Measured sections must span the reach -- one at the entry
    (within SECTION_FACE_M), one at or past the reach, none more than SECTION_GAP_MAX_M apart -- or the clearance is
    unknown (``covered`` false): what lies between is not measured."""
    spacing = face["leg_spacing_m"]["value"]
    if sections is None:
        widest = max(face[k]["value"] for k in ("leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m")
                     if face[k]["value"] is not None)
        gap = spacing - widest
        pockets = [{"depth_m": 0.0, "left": (spacing / 2 - gap / 2, spacing / 2 + gap / 2),
                    "right": (-spacing / 2 - gap / 2, -spacing / 2 + gap / 2)}]
        mode = "face_only"
    else:
        span = _span(sections, reach, depth_m)
        pockets = [{"depth_m": sec["depth_cm"] / 100.0,
                    "left": tuple(v / 100.0 for v in sec["left_cm"]), "right": tuple(v / 100.0 for v in sec["right_cm"])}
                   for sec in span]
        mode = "measured"
        depths = [sec["depth_cm"] / 100.0 for sec in span]
        deepest = depths[-1]
        gaps = [b - a for a, b in zip(depths[:-1], depths[1:], strict=True)]
        cover = {"entry": depths[0] <= SECTION_FACE_M + 1e-9,
                 "deepest_m": round(deepest, 6),
                 "max_gap_m": round(max(gaps, default=0.0), 6),
                 "past_reach": deepest >= reach - 1e-9 or deepest >= depth_m - SECTION_BACK_M - 1e-9}
        cover["covered"] = (cover["entry"] and cover["past_reach"]
                            and cover["max_gap_m"] <= SECTION_GAP_MAX_M + 1e-9)
        if not cover["covered"]:
            return {"sections": mode, "reach_m": round(reach, 6), "coverage": cover, "per_blade_m": None,
                    "clearance_per_side_m": None, "limiting": None}
    per_blade = [[math.inf, math.inf], [math.inf, math.inf]]
    limiting, worst = None, math.inf
    for pocket in pockets:
        for i, ((y, w), key) in enumerate(zip(blades, ("left", "right"), strict=True)):
            lo, hi = pocket[key]
            for j, (value, side) in enumerate((((y - w / 2) - lo, "-y"), (hi - (y + w / 2), "+y"))):
                per_blade[i][j] = min(per_blade[i][j], value)
                if value < worst - 1e-12:
                    worst, limiting = value, {"blade": key, "side": side, "depth_m": round(pocket["depth_m"], 6)}
    out = {"sections": mode, "reach_m": round(reach, 6),
           "per_blade_m": [[round(v, 6) for v in p] for p in per_blade],
           "clearance_per_side_m": round(worst, 6), "limiting": limiting}
    if mode == "measured":
        out["coverage"] = cover
    if mode == "face_only":
        out["opening_gap_m"] = round(spacing - max(face[k]["value"] for k in ("leg_width_top_m", "leg_width_bottom_m",
                                                                            "leg_width_mid_m")
                                                   if face[k]["value"] is not None), 6)
    return out


def build(raw: dict, *, entry_face: str = "42", errors: dict | None = None,
          place_yaw_deg: float = CURRENT["place_tol_deg"], blades: list | None = None,
          carriage_limit: float | None = None, blade_top_m: float | None = None,
          place_along_m: float | None = None) -> dict:
    """Everything the module docstring lists, from the raw measurement mapping. Pure apart from reading the chassis
    model when ``carriage_limit`` is not given. ``blades``: the measured [(left y_m, width_m), (right y_m, width_m)]
    in base_link (y left, the truck centre line on the pallet's), from the fork configuration; without them the
    entry face's leg spacing is assumed, symmetric, and labelled so."""
    if entry_face not in ("42", "30"):
        raise ValueError("entry_face must be '42' or '30'")
    m = validate(raw)
    spec = make_spec(raw)
    measured_complete = all(v["provenance"] == "measured" for k, v in spec.items() if not k.startswith("face_")) and all(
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
    unknown = sorted(set(errors) - {*ERROR_KEYS, *ALONG_KEYS})
    if unknown:
        raise ValueError(f"errors: unknown keys {unknown}")
    place_yaw_deg = _angle("place_yaw_deg", place_yaw_deg)
    if errors.get("heading_deg") is not None:
        _angle("heading_deg", errors["heading_deg"])
    for k in ("slam_lateral_m", "tracking_lateral_m", *ALONG_KEYS):
        v = errors.get(k)
        if v is not None and (isinstance(v, bool) or not math.isfinite(v) or v < 0):
            raise ValueError(f"errors.{k}: expected a non-negative number")
    if place_along_m is not None and (isinstance(place_along_m, bool) or not math.isfinite(place_along_m)
                                      or place_along_m < 0):
        raise ValueError("place_along_m: expected a non-negative number")
    stop = errors.get(STOP_KEY)
    along_missing = [k for k in ALONG_KEYS if errors.get(k) is None]

    max_forward = min(limit, depth_m)  # the carriage against the face, the blade tips inside the pallet
    min_lift = depth_m / 2  # the longitudinal proxy of a centred load (provisional until M6's support tests)
    longitudinal = {"target_m": round(insertion, 6), "min_before_lift_m": round(min_lift, 6),
                    "min_before_lift_basis": "depth/2 proxy, provisional", "max_forward_m": round(max_forward, 6),
                    "stop_m": stop, "slam_along_m": errors.get("slam_along_m"), "place_along_m": place_along_m}
    reach = max_forward
    if along_missing:
        longitudinal.update(feasible=None, missing=along_missing)
    else:
        # the tips' error along the insertion: stop + SLAM + the tape placement (given, or the tolerance left for it)
        err = sum(errors[k] for k in ALONG_KEYS) + (place_along_m or 0.0)
        short, past = (insertion - err) - min_lift, max_forward - (insertion + err)
        margin = min(short, past)
        longitudinal.update(error_m=round(err, 6), stop_margin_m=round(margin, 6))
        if short < -1e-9:
            longitudinal.update(feasible=False, reason="short_of_lift_minimum")
        elif past < -1e-9:
            longitudinal.update(feasible=False, reason="past_forward_limit")
        else:
            longitudinal["feasible"] = True
            if place_along_m is None:
                longitudinal["place_along_tol_m"] = round(max(margin, 0.0), 6)
            reach = insertion + err + (max(margin, 0.0) if place_along_m is None else 0.0)

    sections = (m["pocket_sections"]["value"] or {}).get(f"face_{entry_face}")
    entry_h = spec["entry_height_m"]
    span = _span(sections, reach, depth_m) if sections else []
    ceilings = [sec["ceiling_cm"] / 100.0 for sec in span if "ceiling_cm" in sec]
    # a section past the face without its ceiling leaves the stretch around it unknown (Codex plan r12 5)
    no_ceiling = [round(sec["depth_cm"] / 100.0, 6) for sec in span
                  if "ceiling_cm" not in sec and sec["depth_cm"] / 100.0 > SECTION_FACE_M + 1e-9]
    ceiling = min([entry_h["value"], *ceilings])
    if blade_top_m is None:
        blade_top, top_prov = BLADE_LOWEST_CENTRE_M + BLADE_THICKNESS_M / 2, "model"
    else:
        blade_top, top_prov = _positive("blade_top_m", blade_top_m), "measured"
    clearance_v = ceiling - blade_top
    vertical = {"entry_height_m": entry_h["value"], "provenance": entry_h["provenance"], "ceiling_m": ceiling,
                "blade_top_m": blade_top, "blade_top_provenance": top_prov,
                "ceiling_clearance_m": round(clearance_v, 6), "margin_m": VERTICAL_MARGIN_M,
                "fits": clearance_v >= VERTICAL_MARGIN_M - 1e-12}
    if no_ceiling:
        vertical.update(fits=None, ceiling_unmeasured_at_m=no_ceiling)
    elif not vertical["fits"]:
        vertical["reason"] = "entry_too_low"

    spacing = face["leg_spacing_m"]["value"]
    if blades is None:
        blades_prov = "assumed"
        blades = [(spacing / 2, BLADE_WIDTH_M), (-spacing / 2, BLADE_WIDTH_M)]
    else:
        blades_prov = "measured"
        if len(blades) != 2 or not all(len(b) == 2 for b in blades):
            raise ValueError("blades: expected [(left y_m, width_m), (right y_m, width_m)]")
        blades = [(float(y), _positive("blade width_m", w)) for y, w in blades]
        if not blades[0][0] > blades[1][0]:
            raise ValueError("blades: the left blade (+y) comes first")
    lateral = _lateral(face, sections, blades, reach, depth_m)
    clearance = lateral["clearance_per_side_m"]
    lateral.update(blades_m=[list(b) for b in blades], blades_provenance=blades_prov,
                   fork_fit_m_req_m=FORK_FIT_M_REQ_M,
                   fork_fit_refuses=None if clearance is None else clearance < FORK_FIT_M_REQ_M)

    missing = [k for k in ERROR_KEYS if errors.get(k) is None]
    if clearance is None:
        missing.append("clearance (pocket_sections do not span the reach)")
    budget = {"place_yaw_tol_deg": place_yaw_deg, "current": dict(CURRENT), "errors": errors}
    if missing:
        budget.update(place_lateral_tol_m=None, missing=missing, feasible=None)
    else:
        lever = insertion if along_missing else reach
        terms = {"slam_lateral_m": errors["slam_lateral_m"], "tracking_lateral_m": errors["tracking_lateral_m"],
                 "heading_m": lever * math.tan(math.radians(abs(errors["heading_deg"]))),
                 "place_yaw_m": lever * math.tan(math.radians(abs(place_yaw_deg)))}
        left = clearance - sum(terms.values())
        budget["terms_m"] = {k: round(v, 6) for k, v in terms.items()}
        if left > 0:
            budget.update(place_lateral_tol_m=left, feasible=True)
        else:
            budget.update(place_lateral_tol_m=None, feasible=False, shortfall_m=-left)
    structure = structure_precheck(spec, m["side_faces"]["value"], entry_face)
    not_ready = [f"{k} {spec[k]['provenance']}" for k in ("entry_height_m", "deck_outline_m")
                 if spec[k]["provenance"] != "measured"]
    if sections is None:
        not_ready.append("pocket_sections unmeasured")
    elif lateral["clearance_per_side_m"] is None:
        not_ready.append("pocket_sections do not span the reach")
    if blades_prov != "measured":
        not_ready.append("blades assumed")
    if top_prov != "measured":
        not_ready.append("blade_top model")
    if vertical["fits"] is None:
        not_ready.append("vertical ceiling unmeasured")
    elif not vertical["fits"]:
        not_ready.append("vertical entry_too_low")
    if budget["feasible"] is None:
        not_ready.append("budget missing " + ", ".join(budget["missing"]))
    elif budget["feasible"] is False:
        not_ready.append("budget infeasible")
    if longitudinal["feasible"] is None:
        not_ready.append("longitudinal missing " + ", ".join(longitudinal["missing"]))
    elif longitudinal["feasible"] is False:
        not_ready.append("longitudinal " + longitudinal["reason"])
    return {"spec": spec, "measured_complete": measured_complete, "s10a_pallet": s10a, "entry": entry,
            "vertical": vertical, "lateral": lateral, "budget": budget, "longitudinal": longitudinal,
            "structure": structure,
            "ready": not not_ready,
            "not_ready": not_ready}


def spec_document(result: dict) -> dict:
    """The shape file (``config/pallet_spec_bundled.yaml`` on the hardware day): the spec with its provenance."""
    note = ("bundled toy pallet; every value carries its provenance (measured / estimate / unmeasured). An estimate "
            "is a photo reading and is not a measured specification.")
    return {"kind": "bundled_toy", "note": note, **result["spec"]}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--measurements", type=Path, default=DEFAULT_MEASUREMENTS)
    ap.add_argument("--entry-face", choices=("42", "30"), default="42")
    ap.add_argument("--slam-lateral-m", type=float)
    ap.add_argument("--tracking-lateral-m", type=float)
    ap.add_argument("--heading-deg", type=float)
    ap.add_argument("--stop-error-m", type=float, help="the stop error along the insertion (row 12b)")
    ap.add_argument("--slam-along-m", type=float, help="the SLAM error along the insertion (row 12b)")
    ap.add_argument("--place-along-m", type=float, help="the tape placement tolerance along the insertion")
    ap.add_argument("--blade-top-m", type=float, help="the measured blade top above the floor (fork configuration)")
    ap.add_argument("--place-yaw-deg", type=float, default=CURRENT["place_tol_deg"])
    ap.add_argument("--blade-y-m", type=float, nargs=2, metavar=("LEFT", "RIGHT"))
    ap.add_argument("--blade-width-m", type=float, nargs=2, metavar=("LEFT", "RIGHT"))
    ap.add_argument("--write-spec", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    errors = {"slam_lateral_m": a.slam_lateral_m, "tracking_lateral_m": a.tracking_lateral_m,
              "heading_deg": a.heading_deg, STOP_KEY: a.stop_error_m, "slam_along_m": a.slam_along_m}
    if (a.blade_y_m is None) != (a.blade_width_m is None):
        ap.error("--blade-y-m and --blade-width-m go together")
    blades = None if a.blade_y_m is None else list(zip(a.blade_y_m, a.blade_width_m, strict=True))
    result = build(yaml.safe_load(a.measurements.read_text()), entry_face=a.entry_face,
                   errors={k: v for k, v in errors.items() if v is not None}, place_yaw_deg=a.place_yaw_deg,
                   blades=blades, blade_top_m=a.blade_top_m, place_along_m=a.place_along_m)
    text = json.dumps(result, indent=1, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n")
    if a.write_spec:
        a.write_spec.write_text(yaml.safe_dump(spec_document(result), sort_keys=False, allow_unicode=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
