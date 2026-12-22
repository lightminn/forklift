#!/usr/bin/env python3
"""The table the console page's [팔레트 찍기] and ``tools/hwday/pallet_go.py go`` share: for some ``--pallet X Y YAW``
the goal and the pallet's box ``pallet_go.marked()`` makes of them, with the lengths it makes them of (the look's own
setup: the registered spec, the nominal mount, the chassis model). console/web/test/goto.test.mjs holds the page's
arithmetic (console/web/js/goto.js) to the table and tests/unit/tools/test_pallet_mark_cases.py holds the table to
``marked()``, so either side drifting fails a test.

  python tools/pallet_mark_cases.py    write tests/fixtures/pallet_mark/cases.json again (then set goto.js's PALLET to it)
"""

import inspect
import json
import sys
from pathlib import Path
from types import SimpleNamespace

REPO = Path(__file__).resolve().parents[1]
for p in (REPO / "src", REPO / "tools" / "hwday"):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

TABLE = REPO / "tests" / "fixtures" / "pallet_mark" / "cases.json"
TRUCK = (
    1.29,
    0.17,
    0.36,
)  # before, behind the rear axle and half the width, m: pallet_go.Go's footprint (tested)
PALLETS = (  # as the page writes them: cm, a tenth of a degree
    (0.0, 0.0, 0.0),
    (3.6, -1.2, 0.0),
    (3.6, -1.2, 90.0),
    (-2.05, 4.4, -90.0),
    (1.0, 2.0, 180.0),
    (1.0, 2.0, -180.0),
    (-0.75, -3.33, 37.5),
    (12.34, 0.07, -142.3),
    (5.01, 5.99, 0.1),
)


def table() -> dict:
    import pallet_go as pg

    from forklift_core.survey import goto as gt
    from forklift_core.survey import pallet_align as pa

    shape = pg.shape_of(pg.pl.setup(REPO), pa)
    clearance = inspect.signature(gt.goto_planner).parameters["clearance_m"].default
    cases = []
    for pallet in PALLETS:
        goal, box = pg.marked(SimpleNamespace(pallet=pallet), shape)
        cases.append({"pallet": list(pallet), "goal": list(goal), "box": box})
    return {
        "made_by": "tools/pallet_mark_cases.py: pallet_go.marked() (m, rad; pallet: m, m, deg)",
        "before_m": pg.BEFORE_M,
        "axle_lens_m": shape.axle_lens,
        "depth_m": shape.depth,
        "width_m": shape.width,
        "truck_m": list(TRUCK),
        "spot_margin_m": clearance + gt.SNAP_EXTRA_M,
        "cases": cases,
    }


if __name__ == "__main__":
    TABLE.write_text(json.dumps(table(), indent=1) + "\n", encoding="utf-8")
    print(f"wrote {TABLE.relative_to(REPO)}")
