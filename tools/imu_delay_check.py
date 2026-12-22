#!/usr/bin/env python3
"""The IMU delay check on an operating run's record (design 2.3, 5b-2 plan step 6).

An engineering basis for the IMU delay bound (``imu.yaml timing.basis``) is withdrawn before the next run when the
run's own diagnostic delay spread passed half the bound. This reads the record's ``imu_delay_diag`` rows and prints
one verdict:

- ``exceeded``: a row says the spread passed half the bound, or the bound broke (``clock_mismatch``) -- set
  ``basis: null`` before the next run and tell the lead
  (under ``basis: stand`` only a broken bound says so: that bound was chosen with the spread known, and the remedy is
  another ``real_calibrate.py imu-stand``);
- ``not_exceeded``: the final row and every periodic row stayed within it;
- ``undecidable``: the record cannot tell -- no ``end`` row, its ``record_incomplete`` set, no final diag row, no judged
  sample, or a row that cannot be read.

It is the withdrawal input only: an approval's basis is the pre-arming procedure in the design, never this check.

usage: imu_delay_check.py <run.jsonl>     exit 0 not_exceeded, 1 exceeded, 2 undecidable
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

EXIT = {"not_exceeded": 0, "exceeded": 1, "undecidable": 2}


def check(path) -> dict:
    """``{"verdict", "why", "final"}``: the verdict, the reason when undecidable, the final diag row."""
    try:
        lines = Path(path).read_text(encoding="utf-8").splitlines()
    except (OSError, UnicodeDecodeError):
        return {"verdict": "undecidable", "why": "unreadable_record", "final": None}
    rows = []
    for line in lines:
        if not line.strip():
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            return {"verdict": "undecidable", "why": "unreadable_row", "final": None}
    ends = [r for r in rows if isinstance(r, dict) and r.get("t") == "end"]
    diags = [r for r in rows if isinstance(r, dict) and r.get("t") == "imu_delay_diag"]
    finals = [r for r in diags if r.get("final") is True]
    final = finals[-1] if finals else None
    if not ends:
        return {"verdict": "undecidable", "why": "no_end_row", "final": final}
    if ends[-1].get("record_incomplete"):
        return {"verdict": "undecidable", "why": "record_incomplete", "final": final}
    if final is None:
        return {"verdict": "undecidable", "why": "no_final_diag", "final": None}
    if any(r.get("exceeded") is True for r in diags):
        return {"verdict": "exceeded", "why": None, "final": final}
    # a verdict is a bool or None and a count an int, by type: 1 == True and "unknown" is truthy (Codex 5b-2b r2 P3)
    n = final.get("n")
    if any(not (r.get("exceeded") is None or isinstance(r.get("exceeded"), bool)) for r in diags) \
            or not (n is None or (isinstance(n, int) and not isinstance(n, bool) and n >= 0)):
        return {"verdict": "undecidable", "why": "malformed_diag", "final": final}  # Codex 5b-2b rounds 1-2 P3
    if final.get("exceeded") is None or not n:
        return {"verdict": "undecidable", "why": "no_judged_sample", "final": final}
    if final.get("exceeded") is not False:
        return {"verdict": "undecidable", "why": "malformed_diag", "final": final}
    return {"verdict": "not_exceeded", "why": None, "final": final}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("record", type=Path, help="the operating run's run.jsonl")
    args = ap.parse_args(argv)
    out = check(args.record)
    print(json.dumps(out, indent=2), flush=True)
    return EXIT[out["verdict"]]


if __name__ == "__main__":
    sys.exit(main())
