# src/forklift_core/perception/bundled_pallet.py
"""The chassis's bundled black toy pallet as its own format (design docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md 2).

``PalletSpec`` cannot hold it: its outer legs need not touch the deck edge, its legs stand back from the deck's front
edge (10-20 mm, E4), and it has neither bottom boards nor stringers. So it is a separate frozen dataclass that never
goes into ``face_layout`` / ``spec_boxes`` / ``fork_fit`` (they refuse it by type).

Pallet frame as ``pallet_model``: x along the depth (forks travel +x through the x face at x = -depth/2, "face a"; the
opposite 42 cm face at x = +depth/2 is "face b"), y across the 42 cm width (left of face a = +y), z up from the floor.
The deck is one flat plate on a 3 x 3 grid of tapered legs. Setbacks are listed per face as [centre, left end, right
end] as seen standing in front of that face (face a: left = +y; face b: left = -y).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import yaml

from forklift_core.perception.pallet_geometry import PalletBox

NAME = "bundled"
PROVENANCES = ("measured", "derived", "estimate", "unmeasured")
# provenances recognition may register on: "derived" = computed from the tape under a stated assumption (symmetry),
# lead 2026-12-07 (the user: what follows from the measured values is filled in from them)
REGISTRABLE_PROVENANCES = ("measured", "derived")
# Fields recognition judges with: an estimate among them leaves every candidate provisional (not registrable).
RECOGNITION_FIELDS = ("deck_width_m", "deck_depth_m", "deck_thickness_m", "entry_height_m", "column_spacing_m",
                      "column_width_top_m", "column_width_bottom_m", "setback_a_m", "setback_b_m")
EDGE_TOL_M = 0.005  # an outer leg may stand this far past the deck edge (tape readings of the two disagree)
# The 30 cm face's legs end +-13.75 cm against a +-15 cm deck (docs/validation/2026-11-07 dimensions.txt), which is the
# setback seen from a 42 cm face; E4 read 10-18 mm. Used only while no setback is measured, labelled "estimate".
SETBACK_ESTIMATE_M = 0.0125


def _pos(name: str, value) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name}: expected a positive finite number, got {value!r}")
    return float(value)


def _three(name: str, value, *, nonneg: bool = False) -> tuple:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{name}: expected three values [centre, left end, right end], got {value!r}")
    out = []
    for i, v in enumerate(value):
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or v < 0 or (
                not nonneg and v == 0):
            raise ValueError(f"{name}[{i}]: expected a finite number >= 0, got {v!r}")
        out.append(float(v))
    return tuple(out)


@dataclass(frozen=True)
class BundledPalletSpec:
    deck_width_m: float          # along y: the 42 cm faces' width
    deck_depth_m: float          # along x: the 30 cm faces' width
    deck_thickness_m: float
    entry_height_m: float        # floor to the deck's underside, in the middle of a 42 cm face opening
    column_spacing_m: float      # leg centre to leg centre seen from a 42 cm face (three legs: -s, 0, +s)
    column_width_top_m: float    # a leg's width seen from a 42 cm face, under the deck / at the floor
    column_width_bottom_m: float
    row_spacing_m: float         # leg centre to leg centre seen from a 30 cm face
    row_width_top_m: float       # a leg's width seen from a 30 cm face (its depth along x)
    row_width_bottom_m: float
    setback_a_m: tuple           # face a legs' front behind the deck edge, [centre, left end, right end]
    setback_b_m: tuple           # face b, the same order seen from face b
    provenance: dict = field(default_factory=dict)  # field name -> measured / derived / estimate / unmeasured
    name: str = NAME

    def __post_init__(self) -> None:
        for k in ("deck_width_m", "deck_depth_m", "deck_thickness_m", "entry_height_m", "column_spacing_m",
                  "column_width_top_m", "column_width_bottom_m", "row_spacing_m", "row_width_top_m",
                  "row_width_bottom_m"):
            object.__setattr__(self, k, _pos(k, getattr(self, k)))
        for k in ("setback_a_m", "setback_b_m"):
            object.__setattr__(self, k, _three(k, getattr(self, k), nonneg=True))
        object.__setattr__(self, "provenance", dict(self.provenance))
        for k, v in self.provenance.items():
            if v not in PROVENANCES:
                raise ValueError(f"provenance[{k}] must be one of {PROVENANCES}, got {v!r}")
        cw = max(self.column_width_top_m, self.column_width_bottom_m)
        if self.column_spacing_m <= cw:
            raise ValueError("legs seen from a 42 cm face overlap (spacing <= width)")
        if self.column_spacing_m + cw / 2 > self.deck_width_m / 2 + EDGE_TOL_M:
            raise ValueError("outer legs stand past the 42 cm deck edge")
        rw = max(self.row_width_top_m, self.row_width_bottom_m)
        if self.row_spacing_m <= rw:
            raise ValueError("legs seen from a 30 cm face overlap (spacing <= width)")
        for face, sb in (("a", self.setback_a_m), ("b", self.setback_b_m)):
            if max(sb) + rw > self.deck_depth_m / 2 - rw / 2:
                raise ValueError(f"face {face} setbacks put the front legs into the middle row")

    @property
    def overall_height_m(self) -> float:
        return self.entry_height_m + self.deck_thickness_m

    @property
    def column_width_mid_m(self) -> float:
        return (self.column_width_top_m + self.column_width_bottom_m) / 2

    @property
    def provisional(self) -> tuple:
        """The recognition fields neither measured nor derived from measurements (an empty tuple: candidates may be
        registered)."""
        return tuple(k for k in RECOGNITION_FIELDS
                     if self.provenance.get(k, "unmeasured") not in REGISTRABLE_PROVENANCES)

    def column_centres_y(self) -> tuple:
        return (-self.column_spacing_m, 0.0, self.column_spacing_m)

    def setback_by_column(self, face: str) -> tuple:
        """Setbacks in column order (y = -s, 0, +s) for face ``a`` or ``b``."""
        if face == "a":  # left = +y
            c, left, right = self.setback_a_m
        elif face == "b":  # left = -y
            c, right, left = self.setback_b_m
        else:
            raise ValueError(f"face must be 'a' or 'b', got {face!r}")
        return (right, c, left)

    def to_json(self) -> dict:
        out = {k: getattr(self, k) for k in (
            "name", "deck_width_m", "deck_depth_m", "deck_thickness_m", "entry_height_m", "column_spacing_m",
            "column_width_top_m", "column_width_bottom_m", "row_spacing_m", "row_width_top_m", "row_width_bottom_m")}
        out["setback_a_m"] = list(self.setback_a_m)
        out["setback_b_m"] = list(self.setback_b_m)
        out["provenance"] = dict(sorted(self.provenance.items()))
        return out


@dataclass(frozen=True)
class BundledFaceLayout:
    """A 42 cm face seen along +x: legs as members, the two gaps between them as the fork openings."""
    width_m: float
    depth_m: float
    members: tuple       # (lo, hi) in u (left = +u, as face_layout), legs at their mid-height width
    openings: tuple
    band: tuple          # (0, entry height): the legs' band; the deck band is above it


def face_layout_bundled(spec: BundledPalletSpec) -> BundledFaceLayout:
    if not isinstance(spec, BundledPalletSpec):
        raise TypeError("face_layout_bundled takes a BundledPalletSpec")
    w = spec.column_width_mid_m
    members = tuple((y - w / 2, y + w / 2) for y in spec.column_centres_y())
    openings = tuple((a[1], b[0]) for a, b in zip(members, members[1:]))
    return BundledFaceLayout(spec.deck_width_m, spec.deck_depth_m, members, openings, (0.0, spec.entry_height_m))


def bundled_boxes(spec: BundledPalletSpec) -> list[PalletBox]:
    """One deck plate and nine legs (mid-height widths), the front and back rows set back per leg; no bottom."""
    if not isinstance(spec, BundledPalletSpec):
        raise TypeError("bundled_boxes takes a BundledPalletSpec")
    s = spec
    boxes = [PalletBox("top_deck", (s.deck_depth_m, s.deck_width_m, s.deck_thickness_m),
                       (0.0, 0.0, s.entry_height_m + s.deck_thickness_m / 2))]
    cw, rw = s.column_width_mid_m, (s.row_width_top_m + s.row_width_bottom_m) / 2
    half = s.deck_depth_m / 2
    sb_a, sb_b = s.setback_by_column("a"), s.setback_by_column("b")
    for yi, y in enumerate(s.column_centres_y()):
        rows = (-half + sb_a[yi] + rw / 2, 0.0, half - sb_b[yi] - rw / 2)
        for xi, x in enumerate(rows):
            boxes.append(PalletBox(f"leg_x{xi}_y{yi}", (rw, cw, s.entry_height_m), (x, y, s.entry_height_m / 2)))
    return boxes


def spec_from_model(model: dict, *, setback_b=None) -> BundledPalletSpec:
    """From ``tools/bundled_pallet_model.make_spec``'s output ({value, provenance} per item, metres). ``setback_b`` is
    the second 42 cm face's {value, provenance} (the measurement list's item 1 on the opposite face); absent, face a's
    stands in as an estimate. A setback absent on both faces is the labelled estimate."""
    f42, f30 = model["face_42"], model["face_30"]
    prov: dict = {}

    def take(item: dict, name: str):
        if item["value"] is None:
            raise ValueError(f"{name}: unmeasured and no estimate")
        prov[name] = item["provenance"]
        return item["value"]

    width, depth = take(model["deck_outline_m"], "deck_width_m")
    prov["deck_depth_m"] = prov["deck_width_m"]
    sb_a_item = f42["leg_setback_m"]
    if sb_a_item["value"] is not None and len(sb_a_item["value"]) == 6:
        # item 1 on both 42 faces (measurement sheet 006e2b1e): [A centre, left, right, B centre, left, right]
        if setback_b is not None:
            raise ValueError("face_42.leg_setback_m holds face b already")
        setback_b = {"value": list(sb_a_item["value"][3:]), "provenance": sb_a_item["provenance"]}
        sb_a_item = {**sb_a_item, "value": list(sb_a_item["value"][:3])}
    if sb_a_item["value"] is None:
        sb_a, prov["setback_a_m"] = (SETBACK_ESTIMATE_M,) * 3, "estimate"
    else:
        sb_a, prov["setback_a_m"] = tuple(sb_a_item["value"]), sb_a_item["provenance"]
    if setback_b is None or setback_b["value"] is None:
        sb_b, prov["setback_b_m"] = sb_a, "estimate"
    else:
        sb_b, prov["setback_b_m"] = tuple(setback_b["value"]), setback_b["provenance"]
    return BundledPalletSpec(
        deck_width_m=width, deck_depth_m=depth,
        deck_thickness_m=take(model["deck_thickness_m"], "deck_thickness_m"),
        entry_height_m=take(model["entry_height_m"], "entry_height_m"),
        column_spacing_m=take(f42["leg_spacing_m"], "column_spacing_m"),
        column_width_top_m=take(f42["leg_width_top_m"], "column_width_top_m"),
        column_width_bottom_m=take(f42["leg_width_bottom_m"], "column_width_bottom_m"),
        row_spacing_m=take(f30["leg_spacing_m"], "row_spacing_m"),
        row_width_top_m=take(f30["leg_width_top_m"], "row_width_top_m"),
        row_width_bottom_m=take(f30["leg_width_bottom_m"], "row_width_bottom_m"),
        setback_a_m=sb_a, setback_b_m=sb_b, provenance=prov)


def load_bundled_spec(path) -> BundledPalletSpec:
    """``config/pallet_spec_bundled.yaml`` (written by ``tools/bundled_spec.py``)."""
    with open(path) as fh:
        raw = yaml.safe_load(fh)
    if not isinstance(raw, dict) or raw.get("name") != NAME:
        raise ValueError(f"{path}: not a bundled pallet spec")
    raw = dict(raw)
    raw.pop("name")
    raw.pop("setback_b_source", None)
    stated = raw.pop("provisional", None)
    spec = BundledPalletSpec(**raw)
    if stated is not None and tuple(stated) != spec.provisional:
        raise ValueError(f"{path}: provisional {stated} disagrees with the provenance ({list(spec.provisional)})")
    return spec


__all__ = ["BundledFaceLayout", "BundledPalletSpec", "NAME", "RECOGNITION_FIELDS", "bundled_boxes",
           "face_layout_bundled", "load_bundled_spec", "spec_from_model"]
