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
- ``vertical``: whether the blades (lowest centre 40 mm, 25 mm thick) pass under the deck with 5 mm to spare
  (``fork_fit.VERTICAL_MARGIN_M``); the floor is the pallet's bottom, so lifting does not help.
- ``lateral``: the opening between legs (the widest measured leg width), each blade's clearance on both sides from
  its measured position and width (the fork configuration; assumed symmetric at the leg spacing until measured), the
  smaller of all of them, and whether the recognition's ``fork_fit`` (66 mm required) would refuse it -- reported,
  never changed.
- ``budget``: the placement tolerance left for the operator's tape placement once the measured errors are taken
  out: clearance - SLAM lateral - tracking lateral - depth tan(heading) - depth tan(placement yaw). The errors come
  from the hardware day (S10 runs); without them the budget names what is missing. This is the input to decision D7
  (the lead reports it to the user before anything is set); ``real_case_a.PLACE_TOL_M`` is not touched here.
- ``structure``: whether the bottom-deck ``structure`` check could read the side faces (not closed along their
  depth; every leg row three whole 1 cm bins). A precheck from the measurements, reported only; the check is off
  and refused on the real truck today.
- ``ready`` / ``not_ready``: whether the entry shape (entry height, outline), the blades and the budget are all
  measured and feasible -- what a submission would need (plan 3.12 P5b refuses otherwise).

  python tools/bundled_pallet_model.py [--measurements FILE] [--entry-face 42|30]
      [--slam-lateral-m M --tracking-lateral-m M --heading-deg D] [--place-yaw-deg D]
      [--blade-y-m LEFT RIGHT --blade-width-m LEFT RIGHT]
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
            "mass_kg", "photos", "side_faces")
SIDE_STATES = ("open", "closed")
# bottom_deck_evidence: the row profile's bin (BottomDeckParams.bin_m) and the run a row needs (_row_runs, 3 bins)
STRUCTURE_BIN_M = 0.01
STRUCTURE_MIN_ROW_BINS = 3
SETBACK_COUNT = {"face_42": 3, "face_30": 1}
ERROR_KEYS = ("slam_lateral_m", "tracking_lateral_m", "heading_deg")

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


def _positive(name: str, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name}: expected a positive number, got {value!r}")
    return float(value)


def _item(name: str, item, *, numbers: int | None = None) -> dict:
    """Validate one ``{value, source}`` item. ``numbers``: None = one positive number, n = a list of n of them,
    0 = any value (kept as given)."""
    if not isinstance(item, dict) or set(item) != {"value", "source"}:
        raise ValueError(f"{name}: expected {{value, source}}, got {item!r}")
    value, source = item["value"], item["source"]
    if value is None:
        return {"value": None, "source": source}
    if not isinstance(source, str) or not source.strip():
        raise ValueError(f"{name}: a measured value needs a source")
    if numbers is None:
        value = _positive(name, value)
    elif numbers > 0:
        if not isinstance(value, list) or len(value) != numbers:
            raise ValueError(f"{name}: expected a list of {numbers} numbers, got {value!r}")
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
    if sides is not None and (not isinstance(sides, dict) or set(sides) != {"face_30", "face_42"}
                              or not set(sides.values()) <= set(SIDE_STATES)):
        raise ValueError(f"side_faces: expected {{face_30, face_42}} each one of {SIDE_STATES}, got {sides!r}")
    return out


def min_whole_bins(width_m: float, bin_m: float = STRUCTURE_BIN_M, steps: int = 1000) -> int:
    """The fewest whole profile bins a solid stretch ``width_m`` long covers over every offset against the bin grid
    (a bin cut by an edge holds points on and behind the face and reads unknown, so only whole bins count)."""
    counts = []
    for k in range(steps):
        start = bin_m * k / steps
        counts.append(math.floor((start + width_m) / bin_m + 1e-9) - math.ceil(start / bin_m - 1e-9))
    return max(0, min(counts))


def structure_precheck(spec: dict, side_states, entry_face: str) -> dict:
    """Would the bottom-deck ``structure`` check (both side faces must show the block rows) read this pallet? A
    geometric precheck from the measurements, not a render: the side face (perpendicular to the entry face) must
    not be closed along its depth (``closed_face``), and each leg row must cover three whole 1 cm bins whatever its
    offset (``_row_runs``). Reported only; nothing here changes the check."""
    side = "30" if entry_face == "42" else "42"
    face = spec[f"face_{side}"]
    widths = [face[k]["value"] for k in ("leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m")
              if face[k]["value"] is not None]
    narrowest = min(widths)  # the block band spans most of the leg height: its narrowest width counts
    bins = min_whole_bins(narrowest)
    risks = [] if bins >= STRUCTURE_MIN_ROW_BINS else ["rows_unresolvable_worst_case"]
    state = None if side_states is None else side_states[f"face_{side}"]
    if state is None:
        verdict = "unmeasured"
    elif state == "closed":
        verdict = "closed_face"
    else:
        verdict = risks[0] if risks else "geometry_ok"
    # The REAL assembly refuses bottom_deck_check (live/real_autonomy.py 489), and the permit compares the record's
    # shape with epal6 | t11_06 while PalletSpec has no bundled form (plan 2026-10-27 5.1): the check reads this
    # pallet only in Isaac or a future recognition path.
    return {"side_face": side, "side_state": state, "row_width_m": narrowest, "min_whole_bins": bins,
            "risks": risks, "verdict": verdict, "applies_on_real": False, "shape_supported": False}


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


def build(raw: dict, *, entry_face: str = "42", errors: dict | None = None,
          place_yaw_deg: float = CURRENT["place_tol_deg"], blades: list | None = None,
          carriage_limit: float | None = None) -> dict:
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

    blade_top = BLADE_LOWEST_CENTRE_M + BLADE_THICKNESS_M / 2
    entry_h = spec["entry_height_m"]
    clearance_v = entry_h["value"] - blade_top
    vertical = {"entry_height_m": entry_h["value"], "provenance": entry_h["provenance"], "blade_top_m": blade_top,
                "ceiling_clearance_m": round(clearance_v, 6), "margin_m": VERTICAL_MARGIN_M,
                "fits": clearance_v >= VERTICAL_MARGIN_M - 1e-12}
    if not vertical["fits"]:
        vertical["reason"] = "entry_too_low"

    widths = [(face[k]["value"], k) for k in ("leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m")
              if face[k]["value"] is not None]
    widest, widest_key = max(widths)
    spacing = face["leg_spacing_m"]["value"]
    gap = spacing - widest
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
    per_blade = []
    for (y, w), centre in zip(blades, (spacing / 2, -spacing / 2), strict=True):
        lo, hi = centre - gap / 2, centre + gap / 2
        per_blade.append([round((y - w / 2) - lo, 6), round(hi - (y + w / 2), 6)])  # toward -y, toward +y
    clearance = min(min(p) for p in per_blade)
    lateral = {"opening_gap_m": round(gap, 6), "widest_leg_m": widest, "widest_leg_item": widest_key,
               "blades_m": [list(b) for b in blades], "blades_provenance": blades_prov,
               "per_blade_m": per_blade, "clearance_per_side_m": round(clearance, 6),
               "fork_fit_m_req_m": FORK_FIT_M_REQ_M, "fork_fit_refuses": clearance < FORK_FIT_M_REQ_M}

    errors = dict(errors or {})
    unknown = sorted(set(errors) - set(ERROR_KEYS))
    if unknown:
        raise ValueError(f"errors: unknown keys {unknown}")
    missing = [k for k in ERROR_KEYS if errors.get(k) is None]
    budget = {"place_yaw_tol_deg": float(place_yaw_deg), "current": dict(CURRENT), "errors": errors}
    if missing:
        budget.update(place_lateral_tol_m=None, missing=missing, feasible=None)
    else:
        for k in ("slam_lateral_m", "tracking_lateral_m"):
            if not math.isfinite(errors[k]) or errors[k] < 0:
                raise ValueError(f"errors.{k}: expected a non-negative number")
        terms = {"slam_lateral_m": errors["slam_lateral_m"], "tracking_lateral_m": errors["tracking_lateral_m"],
                 "heading_m": insertion * math.tan(math.radians(abs(errors["heading_deg"]))),
                 "place_yaw_m": insertion * math.tan(math.radians(abs(place_yaw_deg)))}
        left = clearance - sum(terms.values())
        budget["terms_m"] = {k: round(v, 6) for k, v in terms.items()}
        if left > 0:
            budget.update(place_lateral_tol_m=left, feasible=True)
        else:
            budget.update(place_lateral_tol_m=None, feasible=False, shortfall_m=-left)
    structure = structure_precheck(spec, m["side_faces"]["value"], entry_face)
    not_ready = [f"{k} {spec[k]['provenance']}" for k in ("entry_height_m", "deck_outline_m")
                 if spec[k]["provenance"] != "measured"]
    if blades_prov != "measured":
        not_ready.append("blades assumed")
    if not vertical["fits"]:
        not_ready.append("vertical entry_too_low")
    if budget["feasible"] is None:
        not_ready.append("budget missing " + ", ".join(budget["missing"]))
    elif budget["feasible"] is False:
        not_ready.append("budget infeasible")
    return {"spec": spec, "measured_complete": measured_complete, "s10a_pallet": s10a, "entry": entry,
            "vertical": vertical, "lateral": lateral, "budget": budget, "structure": structure,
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
    ap.add_argument("--place-yaw-deg", type=float, default=CURRENT["place_tol_deg"])
    ap.add_argument("--blade-y-m", type=float, nargs=2, metavar=("LEFT", "RIGHT"))
    ap.add_argument("--blade-width-m", type=float, nargs=2, metavar=("LEFT", "RIGHT"))
    ap.add_argument("--write-spec", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args(argv)
    errors = {"slam_lateral_m": a.slam_lateral_m, "tracking_lateral_m": a.tracking_lateral_m,
              "heading_deg": a.heading_deg}
    if (a.blade_y_m is None) != (a.blade_width_m is None):
        ap.error("--blade-y-m and --blade-width-m go together")
    blades = None if a.blade_y_m is None else list(zip(a.blade_y_m, a.blade_width_m, strict=True))
    result = build(yaml.safe_load(a.measurements.read_text()), entry_face=a.entry_face,
                   errors={k: v for k, v in errors.items() if v is not None}, place_yaw_deg=a.place_yaw_deg,
                   blades=blades)
    text = json.dumps(result, indent=1, ensure_ascii=False)
    print(text)
    if a.json:
        a.json.write_text(text + "\n")
    if a.write_spec:
        a.write_spec.write_text(yaml.safe_dump(spec_document(result), sort_keys=False, allow_unicode=True))
    return 0


if __name__ == "__main__":
    sys.exit(main())
