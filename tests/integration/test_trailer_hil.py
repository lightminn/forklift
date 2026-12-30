"""The company's trailer (scenario 5) at the truck's own scale: a pallet taken out of its row and put on the floor before the door, and
one from the floor put into the row, over the map and straight in along the wall (docs/plans/2026-12-27-scaled-aisle-trailer.md). The
two columns stand gathered to the middle, the rows outside of the one asked are empty already. The trailer's walls stand at the
LiDAR's height."""
import json
import math
import os

import numpy as np
import pytest
import test_goto_drive_hil as hil
from test_goto_drive_hil import mcu_model, run  # noqa: F401
from test_pallet_go_map_hil import BACK_M, on
from test_pallet_round_hil import DROPS, judge, round_

DOOR, LONG, COLUMN = 4.0, 5.5 * 0.521, 0.245  # x of the door, the trailer's length, the columns' middle lines off the trailer's
DEPTH, GAP, END = 0.295, 0.10, 0.30  # the pallet's, between two rows, from the inner one to the trailer's end (nearer than 0.2 its place is moved)
WALLS = [(-3.4, 8.4, 2.8, 3.2), (-3.4, 8.4, -3.2, -2.8), (8.0, 8.4, -2.8, 2.8), (-3.4, -3.0, -2.8, 2.8)]
ZONE = [-2.95, 7.95, -2.75, 2.75]
FLOOR = (2.0, -1.4, -90.0)  # the place before the door: the face (m, m, deg)
ROWS = {"inner": 0, "middle": 1, "outer": 2}
CASES = [f"{way}-{row}-{wide}" for wide in ("1.35", "1.45") for row in ROWS for way in ("out", "in")]
MIDDLE = [f"{way}-middle-{wide}" for wide in ("1.15", "1.25", "1.35", "1.45") for way in ("out", "in")]

ASIDE = {"true": (0.0, 0.0, 0.0), "left": (0.0, 0.03, math.radians(3.0)), "right": (0.0, -0.03, math.radians(-3.0))}  # the place marked, off the pallet's own


@pytest.mark.slow
@pytest.mark.parametrize("aside", ASIDE)
@pytest.mark.parametrize("name", CASES)
def test_a_row_of_the_trailer(run, tmp_path, name, aside, monkeypatch):  # noqa: F811
    _, row, wide = name.split("-")
    trailer_round(run, tmp_path, name, aside, monkeypatch, float(wide) / 2, LONG, (DOOR + LONG - END - DEPTH - ROWS[row] * (DEPTH + GAP), COLUMN, 0.0),
                  90 + CASES.index(name) + 100 * list(ASIDE).index(aside))


@pytest.mark.slow
@pytest.mark.parametrize("aside", ASIDE)
@pytest.mark.parametrize("name", MIDDLE)
def test_the_one_place_of_a_short_trailer(run, tmp_path, name, aside, monkeypatch):  # noqa: F811
    """The trailer built for the truck on 2026-12-30: 1.2 m long, 1.15 m wide inside, the pallet in the middle with its face half a
    metre in."""
    _, _, wide = name.split("-")
    trailer_round(run, tmp_path, name, aside, monkeypatch, float(wide) / 2, 1.2, (DOOR + 0.5, 0.0, 0.0),
                  490 + MIDDLE.index(name) + 100 * list(ASIDE).index(aside))


def trailer_round(run, tmp_path, name, aside, monkeypatch, half, long_, inside, seed, sides="both"):  # noqa: F811
    way, t, end, column = name.split("-")[0], 0.1, DOOR + long_, inside[1]
    walls = {"left": (DOOR, end + t, half, half + t), "right": (DOOR, end + t, -half - t, -half)}
    trailer = [*walls.values(), (end, end + t, -half, half)]
    outside = (*FLOOR[:2], math.radians(FLOOR[2]))
    face, drop = (inside, outside) if way == "out" else (outside, inside)
    beside = [f"{half - column:.3f}", f"{half + column:.3f}"]
    monkeypatch.setattr(hil.bscan_t, "WALLS", WALLS)
    mapped = hil.write_bundle

    def write_bundle(folder):  # a wall the map does not have still stands there, for the LiDAR and for the truck
        with monkeypatch.context() as mp:
            mp.setattr(hil, "BLOCKS", [b for b in hil.BLOCKS if sides == "both" or b == walls[sides] or b not in walls.values()])
            return mapped(folder)

    monkeypatch.setattr(hil, "write_bundle", write_bundle)
    monkeypatch.setitem(DROPS, name, (*drop[:2], math.degrees(drop[2])))
    x, y, yaw = on(face, (-BACK_M, 0.0, 0.0))
    a, cam, ev = round_(run, tmp_path, ((x, y, math.degrees(yaw)), (*ASIDE[aside][:2], math.degrees(ASIDE[aside][2])), 0.0, None, name),
                        calls=(("start", "--beside" if way == "out" else "--drop-beside", *beside),), seed=seed, zone=ZONE,
                        room=trailer, kept_blocks=trailer, time_s=float(os.environ.get("AISLE_TIME_S", "3000")))
    path = np.array([q for _, q in a["truth_path"]], float)
    went = np.hypot(*np.diff(path[:, :2], axis=0).T)  # the rear axle's; inside: past the door, twice in and out at the least
    print("TRAILER", json.dumps({"case": name, "aside": aside, "whole_s": round(sum(s for _, s, _ in ev["tries"])), "stages": [(n, round(s), c) for n, s, c in ev["tries"]],
                                 "put_off": ev["put_off"], "home_off": ev["home_off"], "room_loaded": ev["room_loaded"],
                                 "driven_m": round(float(went.sum()), 1), "inside_m": round(float(went[path[1:, 0] > DOOR].sum()), 1), "end": path[-1].round(3).tolist(),
                                 "why": ev["why"]}, ensure_ascii=False), flush=True)
    judge(a, cam, ev)
    if way == "in":  # nearer than the next row's pallet, and than the one beside it
        assert abs(ev["put_off"][0]) < GAP - 0.02 and abs(ev["put_off"][1]) < 0.06, ev
    return a, ev


@pytest.mark.slow
@pytest.mark.parametrize("wall", ["left", "right"])
@pytest.mark.parametrize("aside", ASIDE)
@pytest.mark.parametrize("name", ["out-inner-1.45", "out-outer-1.35"])
def test_a_row_out_of_the_trailer_with_one_side_wall_on_the_map(run, tmp_path, name, aside, wall, monkeypatch):  # noqa: F811
    """The angle of the place is taken from the walls beside it (``goto.along_walls``): from one where the map has not the other."""
    _, row, wide = name.split("-")
    a, ev = trailer_round(run, tmp_path, name, aside, monkeypatch, float(wide) / 2, LONG, (DOOR + LONG - END - DEPTH - ROWS[row] * (DEPTH + GAP), COLUMN, 0.0),
                  700 + CASES.index(name) + 100 * list(ASIDE).index(aside) + 50 * (wall == "right"), sides=wall)
    assert ("옆벽에 맞춰" in a["page"]["out"]) == (aside != "true")
    assert max(s for stage, s, _ in ev["tries"] if stage == "goto") < 200.0, ev  # it stood at the door for 6 to 8 minutes; 50-83 s a goto as a rule


@pytest.mark.slow
def test_a_row_put_in_with_the_map_unseen_too_long_goes_out_to_it_and_in_again(run, tmp_path, monkeypatch):  # noqa: F811
    monkeypatch.setattr(hil, "CLIENT", hil.REPO / "tests" / "integration" / "goto_long_unseen.py")
    test_a_row_of_the_trailer(run, tmp_path, "in-inner-1.45", "true", monkeypatch)
    legs = [leg for g in json.loads(next((tmp_path / "a").rglob("goto_drive.json")).read_text())["goto"]["goals"] for leg in g["legs"]]
    print("OUT", [(leg["end"], leg["out"]) for leg in legs], flush=True)
    assert any(leg["out"] for leg in legs), legs
