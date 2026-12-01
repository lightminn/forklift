"""The change arm's scene copy (docs/plans/2026-11-30-slam-localization-accuracy.md 2.1): boxes as colliding walls,
inside the planner's bounds also as props, the rest kept, and the copy still a session the runner's loader reads."""

import hashlib
import json
import sys
from pathlib import Path

import pytest

from tools import slam_scene_variant as sv

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "sim" / "isaac"))
import scene_file  # noqa: E402


def _session():
    zone = {"x_min_m": 0.5, "x_max_m": 1.0, "y_min_m": -0.25, "y_max_m": 0.25, "yaw_centre_rad": 0.0, "yaw_half_rad": 0.2}
    return {
        "format": "riibotics_isaac_session_v1", "name": "line_m", "pallet": "epal6",
        "start_rear": {"x_m": -2.9, "y_m": 0.0, "yaw_rad": 0.0},
        "bounds": {"x_min_m": -4.9, "x_max_m": 4.6, "y_min_m": -10.5, "y_max_m": 1.6},
        "static_props": [{"asset": {"uri": "riibotics:slot_marker", "length_m": 0.9, "width_m": 0.03, "height_m": 1.3},
                          "rectangle": {"x_m": 3.8, "y_m": -7.4, "length_m": 0.9, "width_m": 0.03, "yaw_rad": 0.0}}],
        "pallets": [{"pallet_id": "P-1", "nominal": {"x_m": 0.8, "y_m": 0.0, "yaw_rad": 0.0},
                     "truth": {"x_m": 0.8, "y_m": 0.0, "yaw_rad": 0.0}, "zone": zone,
                     "observation_waypoints": [[-1.0, 0.0, 0.0]]}],
        "destinations": [{"destination_id": "D-1", "x_m": 3.0, "y_m": -8.9, "yaw_rad": 0.0}],
        "sequence": [["P-1", "D-1"]],
        "visuals": [{"kind": "wall", "x_m": 3.8, "y_m": -7.4, "length_m": 0.9, "width_m": 0.03, "yaw_rad": 0.0,
                     "height_m": 1.3, "colour": [0.5, 0.5, 0.5]}],
        "views": {}, "source": {"placement": "x"},
    }


BOXES = [{"x_m": 0.0, "y_m": 5.0, "length_m": 0.6, "width_m": 0.6, "height_m": 1.5, "yaw_rad": 0.0},  # outside
         {"x_m": -2.5, "y_m": -6.0, "length_m": 0.6, "width_m": 0.6, "height_m": 1.5, "yaw_rad": 0.0}]  # inside


def test_boxes_become_walls_and_inside_ones_props_too(tmp_path):
    original = _session()
    out = sv.variant(original, BOXES, "abc")
    walls = [v for v in out["visuals"] if v["kind"] == "wall"]
    assert len(walls) == 3 and walls[-1]["height_m"] == 1.5 and walls[-1]["x_m"] == -2.5
    assert len(out["static_props"]) == 2 and out["static_props"][-1]["rectangle"]["y_m"] == -6.0
    assert out["name"] == "line_m" and out["source"]["variant"]["original_sha256"] == "abc"
    for key in ("pallets", "destinations", "sequence", "start_rear", "bounds", "format", "pallet"):
        assert out[key] == original[key]
    assert original["visuals"][0] == out["visuals"][0] and len(original["visuals"]) == 1  # the input is not touched
    path = tmp_path / "line_m_session.json"
    path.write_text(json.dumps(out))
    loaded = scene_file.load_session(path)
    assert sum(v.kind == "wall" for v in loaded.visuals) == 3 and len(loaded.static_props) == 2


def test_low_or_turned_boxes_are_refused():
    with pytest.raises(ValueError):
        sv.variant(_session(), [{**BOXES[0], "height_m": 1.1}], "abc")
    with pytest.raises(ValueError):
        sv.variant(_session(), [{**BOXES[0], "yaw_rad": 0.3}], "abc")


def test_cli_writes_the_copy_with_the_originals_hash(tmp_path):
    src = tmp_path / "in.json"
    src.write_bytes(json.dumps(_session()).encode())
    boxes = tmp_path / "boxes.json"
    boxes.write_text(json.dumps({"boxes": BOXES}))
    dst = tmp_path / "o" / "line_m_session.json"
    dst.parent.mkdir()
    assert sv.main([str(src), str(boxes), str(dst)]) == 0
    assert json.loads(dst.read_text())["source"]["variant"]["original_sha256"] == hashlib.sha256(src.read_bytes()).hexdigest()
