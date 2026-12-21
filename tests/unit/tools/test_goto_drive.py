"""tools/goto_drive.py's own parts (drive-to-spot plan D1, D2, D7): the belief carried by the rear encoders and the
drive_map/1 file's checks. The client end to end is tests/integration/test_goto_drive_hil.py."""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import goto_drive as gd  # noqa: E402


def _state(x, y, yaw, restarts=0, driven=0.0):
    return {"odom_wheel": {"x_m": x, "y_m": y, "yaw_rad": yaw, "stamp_s": 1.0, "restarts": restarts,
                           "driven_m": driven}}


def test_the_belief_carries_the_match_by_the_encoders_and_drops_on_a_restart():
    b = gd.Belief()
    s0 = _state(1.0, 0.0, math.pi / 2)
    assert b.pose(s0) is None
    assert b.set((5.0, 2.0, 0.0), s0)
    assert b.pose(s0) == pytest.approx((5.0, 2.0, 0.0))
    # the encoders moved 1 m along their own heading (+y in their frame): +x in the map
    s1 = _state(1.0, 1.0, math.pi / 2, driven=1.0)
    assert b.pose(s1) == pytest.approx((6.0, 2.0, 0.0))
    b.track(s0)
    b.track(s1)
    assert b.path_m == pytest.approx(1.0)
    # a restart (one encoder dropped): no belief until the next match; the path after it still counts from there
    s2 = _state(0.0, 0.0, 0.0, restarts=1, driven=0.0)
    assert b.pose(s2) is None and b.last == pytest.approx((6.0, 2.0, 0.0))
    b.track(s2)
    b.track(_state(0.3, 0.0, 0.0, restarts=1, driven=0.3))
    assert b.path_m == pytest.approx(1.3)


def _write(tmp_path, **over):
    meta = {"format": "drive_map/1", "bundle": "b", "map_id": "m", "zone": [-1, 4, -1, 3],
            "start_pose": [0.34, 0.0, 0.0], **over}
    p = tmp_path / "drive_map.json"
    p.write_text(json.dumps(meta))
    return p


def test_a_drive_map_resolves_its_bundle_beside_it_and_checks_its_fields(tmp_path):
    meta = gd.read_drive_map(_write(tmp_path))
    assert meta["bundle"] == str(tmp_path / "b") and meta["start_pose"] == (0.34, 0.0, 0.0)
    assert "end_pose" not in meta
    for bad in ({"format": "x"}, {"zone": [0, 0, 0, 1]}, {"zone": [0, 1, 2, 1]}, {"start_pose": [0, 0]},
                {"start_pose": [0, 0, float("nan")]},
                {"map_id": 3}, {"end_pose": "here"}):
        with pytest.raises(ValueError):
            gd.read_drive_map(_write(tmp_path, **bad))


def test_the_child_refuses_to_start_without_its_token(tmp_path, monkeypatch, capsys):
    monkeypatch.delenv(gd.TOKEN_ENV, raising=False)
    code = gd.main(["--port", "1", "--drive-map", str(_write(tmp_path)), "--report", str(tmp_path / "r.json")])
    assert code == 2 and gd.TOKEN_ENV in capsys.readouterr().err
