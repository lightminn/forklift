"""The company's aisle (scenario 1) at the truck's own scale, the whole round of tools/hwday/pallet_round.py on the mock truck: a pallet
taken out of a rack's bay and put into the next one over the block opposite, the truck turning a quarter each time in an aisle hardly
longer than itself (docs/plans/2026-12-27-scaled-aisle-trailer.md). The rack's back wall and the blocks opposite stand at the
LiDAR's height, the truck begins in the aisle, along it.

``SCALE`` by the truck's length (0.521: the aisle 1.98 m, 1.77 m between the blocks) and by its width (0.557: 2.12 m). One round is
15-30 minutes: name one case a job."""
import json
import math
import os

import numpy as np
import pytest
import test_goto_drive_hil as hil
from test_goto_drive_hil import mcu_model, run  # noqa: F401
from test_pallet_go_map_hil import BACK_M, on
from test_pallet_round_hil import BEND, DROPS, judge, round_

DEPTH, BEHIND = 0.295, 0.35  # the pallet's, and from it to the rack's back wall: the loaded truck stands 0.10 m into that, and the wall is seen 0.20 m thicker


def place(scale: float, opposite: str, wide: float | None = None):
    """(walls, blocks, zone, the pallet's face, the drop's) with the start at 0, 0 in the middle of the aisle, x along it."""
    w, block, gap = 3.8 * scale if wide is None else wide, 3.4 * scale, 3.4 * scale
    deep, period, y = 1.2, block + gap, w / 2  # the blocks' depth is cut: nothing of them behind their first metre counts
    x0, x1 = -3.0, 10.0
    first = 2.6 if opposite == "block" else 2.6 + period / 2
    blocks = [(max(x0, c - block / 2), min(x1, c + block / 2), -y - deep, -y) for c in (2.6 + k * period for k in range(-2, 4))
              if c + block / 2 > x0 and c - block / 2 < x1]
    back = y + DEPTH + BEHIND
    walls = [(x0, x1, back, back + 0.4), (x0, x1, -y - deep - 0.4, -y - deep), (x1, x1 + 0.4, -y - deep, back), (x0 - 0.4, x0, -y - deep, back)]
    faces = [(x, y, math.pi / 2) for x in (first, first + period)]
    return walls, blocks, [x0 + 0.05, x1 - 0.05, -y - deep + 0.05, back - 0.05], *faces, w


CASES = {  # scale, what is opposite, the turn the wheels do not tell, the camera's seed, another width of the aisle
    "block-1.98": (0.521, "block", 0.0, 81, None),
    "block-2.12": (0.557, "block", 0.0, 82, None),
    "gap-1.98": (0.521, "gap", 0.0, 83, None),
    "block-1.98-bend": (0.521, "block", BEND, 84, None),
    "block-3.50": (0.521, "block", 0.0, 85, 3.5),
}

ASIDE = {"true": (0.0, 0.0, 0.0), "left": (0.0, 0.03, math.radians(3.0)), "right": (0.0, -0.03, math.radians(-3.0))}  # the place marked, off the pallet's own


@pytest.mark.slow
@pytest.mark.parametrize("aside", ASIDE)
@pytest.mark.parametrize("name", CASES)
def test_the_aisles_round(run, tmp_path, name, aside, monkeypatch):  # noqa: F811
    scale, opposite, bend, seed, wide = CASES[name]
    walls, blocks, zone, face, drop, w = place(scale, opposite, wide)
    monkeypatch.setattr(hil.bscan_t, "WALLS", walls)
    monkeypatch.setitem(DROPS, name, (drop[0], drop[1], 90.0))
    x, y, yaw = on(face, (-BACK_M, 0.0, 0.0))
    a, cam, ev = round_(run, tmp_path, ((x, y, math.degrees(yaw)), (*ASIDE[aside][:2], math.degrees(ASIDE[aside][2])), bend, None, name),
                        calls=(("start", f"--aisle={w:.2f}"),), seed=seed + 100 * list(ASIDE).index(aside), zone=zone, room=blocks, kept_blocks=blocks,
                        time_s=float(os.environ.get("AISLE_TIME_S", "3000")))
    path = np.array([q for _, q in a["truth_path"]], float)
    t = [t for t, _ in a["truth_path"]]
    print("AISLE", json.dumps({"case": name, "aside": aside, "aisle_m": round(w, 2), "whole_s": round(sum(s for _, s, _ in ev["tries"])),
                               "stages": [(n, round(s), c) for n, s, c in ev["tries"]], "put_off": ev["put_off"], "home_off": ev["home_off"],
                               "driven_m": round(float(np.hypot(*np.diff(path[:, :2], axis=0).T).sum()), 1), "truth_s": round(t[-1] - t[0]),
                               "end": path[-1].round(3).tolist(), "why": ev["why"]}, ensure_ascii=False), flush=True)
    judge(a, cam, ev)
