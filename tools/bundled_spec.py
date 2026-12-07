#!/usr/bin/env python3
"""The bundled toy pallet's recognition shape file (design docs/design/2026-12-03-p8b-synthetic-bundled-recognition.md 2).

Reads the team's measurement file (``config/real/bundled_pallet_measurements.yaml``, through
``tools/bundled_pallet_model.make_spec``) and writes ``config/pallet_spec_bundled.yaml``: a ``BundledPalletSpec`` with
every field's provenance. Item 1 (the legs' setback behind the deck's front edge) is measured on both 42 cm faces
(measurement sheet, lead 2026-12-03: ``[A centre, A left, A right, B centre, B left, B right]``, left / right seen
facing that face): six values in ``face_42.leg_setback_cm`` give face a and face b; three give face a only, and face
b may then be given here (``--setback-b-cm``). A field that is
not measured is the labelled estimate; while any recognition field is (``provisional`` in the output), the bundled
path does not register candidates.

  python tools/bundled_spec.py [--measurements FILE] [--setback-b-cm CENTRE LEFT RIGHT --setback-b-source TEXT]
      [--out config/pallet_spec_bundled.yaml]
"""

from __future__ import annotations

import argparse
import copy
import json
import sys
from pathlib import Path

import yaml

from forklift_core.perception.bundled_pallet import BundledPalletSpec, spec_from_model
from tools.bundled_pallet_model import DEFAULT_MEASUREMENTS, _prov, make_spec

REPO = Path(__file__).resolve().parents[1]
DEFAULT_OUT = REPO / "config/pallet_spec_bundled.yaml"


def build(raw: dict, *, setback_b_cm=None, setback_b_source: str | None = None) -> BundledPalletSpec:
    if (setback_b_cm is None) != (setback_b_source is None):
        raise ValueError("--setback-b-cm and --setback-b-source go together")
    item = (raw.get("face_42") or {}).get("leg_setback_cm") or {}
    value = item.get("value")
    if isinstance(value, list) and len(value) == 6:
        # both faces in the file: tools/bundled_pallet_model reads three, so it gets face A's
        if setback_b_cm is not None:
            raise ValueError("face b's setbacks are in the measurement file already")
        raw = copy.deepcopy(raw)
        raw["face_42"]["leg_setback_cm"] = {**item, "value": value[:3]}
        setback_b_cm, setback_b_source = value[3:], item.get("source")
        if not setback_b_source:
            raise ValueError("face_42.leg_setback_cm: six values without a source")
    setback_b = None
    if setback_b_cm is not None:
        if len(setback_b_cm) != 3:
            raise ValueError("--setback-b-cm: [centre, left end, right end] seen from face b")
        # a "derived ..." source (one reading taken for all by symmetry) stays derived on face b too
        setback_b = {"value": [v / 100.0 for v in setback_b_cm],
                     "provenance": _prov({"source": setback_b_source})}
    return spec_from_model(make_spec(raw), setback_b=setback_b)


def document(spec: BundledPalletSpec) -> dict:
    return {**spec.to_json(), "provisional": list(spec.provisional)}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--measurements", type=Path, default=DEFAULT_MEASUREMENTS)
    ap.add_argument("--setback-b-cm", type=float, nargs=3, metavar=("CENTRE", "LEFT", "RIGHT"))
    ap.add_argument("--setback-b-source", help="who measured face b's setbacks, when")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT)
    a = ap.parse_args(argv)
    try:
        spec = build(yaml.safe_load(a.measurements.read_text()), setback_b_cm=a.setback_b_cm,
                     setback_b_source=a.setback_b_source)
    except ValueError as exc:
        ap.error(str(exc))
    doc = document(spec)
    if a.setback_b_source:
        doc["setback_b_source"] = a.setback_b_source
    a.out.write_text(yaml.safe_dump(doc, sort_keys=False, allow_unicode=True))
    print(json.dumps(doc, indent=1, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    sys.exit(main())
