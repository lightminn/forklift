#!/usr/bin/env python3
"""B3 (docs/plans/2026-12-11-real-insert-depth-observe.md): run the insert-depth check again from one real insertion's
npz (``<run folder>/insert_depth/<run>_<serial>.npz``), or match its during-lift scan against ``P0`` offline
(``--during-lift <run>_<serial>_lift.npz``: that scan as the end scan, its pose as the end and the arrival). Prints the
verdict and numbers as JSON; ``--compare ROW.json`` exits 1 when a number differs from the recorded row (time fields
aside)."""

from __future__ import annotations

import argparse
import json
import math
import sys

from forklift_core.live.insert_depth_real import rerun

TIME_FIELDS = {"cpu_s", "wall_s"}


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("npz")
    ap.add_argument("--during-lift", default=None)
    ap.add_argument("--compare", default=None, help="the recorded insert_depth_real row (JSON)")
    a = ap.parse_args(argv)
    out = rerun(a.npz, during_lift=a.during_lift)
    print(json.dumps(out, indent=1, default=float))
    if a.compare is None:
        return 0
    with open(a.compare) as f:
        row = json.load(f)
    bad = []
    for k, v in out.items():
        if k in TIME_FIELDS or k not in row:
            continue
        w = row[k]
        same = (math.isclose(float(v), float(w), rel_tol=0, abs_tol=1e-12)
                if isinstance(v, float) and isinstance(w, (int, float)) else v == w)
        if not same:
            bad.append(k)
    print("SAME" if not bad else f"DIFFERS: {', '.join(bad)}")
    return 0 if not bad else 1


if __name__ == "__main__":
    sys.exit(main())
