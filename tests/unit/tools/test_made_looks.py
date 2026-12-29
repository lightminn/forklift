"""tools/made_looks.py: a recorded look with the pallet turned, moved aside, hidden or full of holes."""
import json
import math
import sys
import types
from pathlib import Path

import numpy as np
import pytest

from forklift_core.perception.bundled_pallet import bundled_boxes
from tools import made_looks as ml
from tools import scene_rig as R

OLD = (0.95, 0.0, 0.0)
CAM = R.Camera(xyz_m=(0.0, 0.0, 0.40), tilt_rad=0.25)


@pytest.fixture(scope="module")
def spec():
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "perception"))
    from test_bundled_layered_front import _spec

    return _spec()


def _look(spec, at, n=3, noise=0.0):
    boxes = R.place([R.Box(b.centre_m, b.size_m) for b in bundled_boxes(spec)], x_m=at[0], y_m=at[1], yaw_rad=at[2])
    return [R.render(boxes, camera=CAM, noise_k=noise, noise_seed=s, min_range_m=0.28) for s in range(n)]


@pytest.mark.parametrize("new", [(0.95, 0.0, 0.0), (0.95, 0.0, math.radians(20)), (0.95, 0.15, math.radians(-10))])
def test_a_moved_pallet_measures_as_one_standing_there_would(spec, new):
    scenes = _look(spec, OLD)
    z, says = ml.moved_look([s.depth_m for s in scenes], ml.camera_of(scenes[0]), spec, OLD, new)
    want = np.asarray(_look(spec, new, 1)[0].depth_m).ravel()
    on = ml.drawn(ml.camera_of(scenes[0]), ml.camera_of(scenes[0]).rays(), ml.boxes_of(spec), new)[1] >= 0
    e = np.abs(z[0].ravel() - want)[on]
    assert np.nanpercentile(e, 95) < 0.004 and np.isnan(e).mean() < 0.02 and 0.0 <= says["made"] < 0.35


def test_what_a_pixel_measured_wrong_goes_with_the_pallet(spec):
    scenes = _look(spec, OLD)
    cam = ml.camera_of(scenes[0])
    top = ml.drawn(cam, cam.rays(), ml.boxes_of(spec), OLD)[1] == 0
    z = np.array([s.depth_m for s in scenes])
    z.reshape(3, -1)[:, top] -= 0.02
    new = (0.95, 0.1, math.radians(15))
    got = ml.surfaces(ml.moved_look(z, cam, spec, OLD, new)[0], cam, spec, new)
    assert got["top"]["median"] == pytest.approx(-20.0, abs=1.0) and abs(got["ground"]["median"]) < 1.0


def test_a_thing_hides_what_is_behind_it_and_the_holes_are_the_looks_own(spec):
    scenes = _look(spec, OLD)
    z, cam = np.array([s.depth_m for s in scenes]), ml.camera_of(scenes[0])
    hid = {n: ml.with_thing(z, cam, spec, OLD, n)[1] for n in ("foot at an opening", "foot 4 cm beside", "large box at half")}
    assert hid["foot 4 cm beside"] == 0.0 < hid["foot at an opening"] < hid["large box at half"]
    full, none = ml.with_holes(z, cam, spec, OLD, 1)
    assert none == 0.0 and np.array_equal(full, z, equal_nan=True)  # no hole in the wall, none on the pallet
    z[:, 60:100, 200:280] = np.nan
    once, thrice = ml.with_holes(z, cam, spec, OLD, 1)[1], ml.with_holes(z, cam, spec, OLD, 3)[1]
    assert 0.0 < once < thrice


def _res(status="c_result", look_for=None, face=(1.0, 0.0, 0.0), relook=False):
    c = types.SimpleNamespace(face_odom=face, votes=15, flags=(), blocked=0)
    return types.SimpleNamespace(status=status, candidates=(c,) if status == "c_result" else (), look_for=look_for, relook=relook)


def test_what_a_look_came_to():
    at = (1.0, 0.0, 0.0)
    assert [ml.answered(_res(look_for=k), at)["came"] for k in (None, "place", "openings", "blocked")] == ["read", "again", "blocked", "blocked"]
    assert ml.answered(_res("c_ambiguous", relook=True), at)["came"] == "none" and ml.answered(_res("c_unresolved"), at)["came"] == "person"
    far = ml.answered(_res(face=(1.0, 0.04, 0.0)), at)
    assert ml.wrong(far) and far["off"] == pytest.approx([0.0, 40.0, 0.0]) and not ml.wrong(ml.answered(_res(), at))


def test_the_table_leaves_out_the_mostly_drawn_and_tells_a_wrong_place(tmp_path, capsys):
    row = {"run": "r", "look": 1, "lens": 0.7, "turn": 10.0, "aside": 0.1, "map": "right", "made": 0.1, "thing": "", "hidden": 0.0, "came": "read",
           "off": [1.0, 2.0, 0.1]}
    rows = [row, row | {"made": 0.6}, row | {"turn": -10.0, "off": [0.0, 50.0, 0.0]}, row | {"thing": "foot", "came": "none", "hidden": 0.25}]
    p = tmp_path / "m.jsonl"
    p.write_text("\n".join(json.dumps(r) for r in rows))
    ml.main(["table", str(p)])
    out = capsys.readouterr().out
    assert "4 looks, 3 with" in out and "| 10 | 2 / 0 / 0 / 0 / 0 (1 read WRONG) |" in out and "| foot | 25% | 0 / 0 / 0 / 1 / 0 |" in out and "wrong: 1" in out
