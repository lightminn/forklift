"""The re-measured rolls into config/real/steer_link.yaml (tools/steer_link_table.py)."""

import json
import math

import pytest

from forklift_core.plant import steer_link as sl
from tools import steer_link_table as t

BASE = 0.66


def fit(path, wheel, scatter=0.0):
    """Ten rolls: each angle from either side; ``wheel(q deg, side)`` deg."""
    rows = []
    for k, q in enumerate((-15.0, -9.0, 0.0, 9.0, 15.0)):
        for side in ("below", "above"):
            w = wheel(q, side) + scatter * (1 if side == "below" else -1) * (k % 2)
            rows.append({"q_rad": math.radians(q + 0.3), "approach": side, "ds_centre_m": 2.0,
                         "kappa_inv_m": math.tan(math.radians(w)) / BASE})
    rows += [{"q_rad": 0.0, "approach": "stood", "ds_centre_m": 2.0, "kappa_inv_m": 9.0},
             {"q_rad": 0.0, "approach": "above", "ds_centre_m": 0.01, "kappa_inv_m": 9.0}]
    path.write_text(json.dumps({"segments": rows}))
    return path


def test_a_loose_link_comes_back_as_its_two_branches(tmp_path, capsys):
    out = tmp_path / "steer_link.yaml"
    f = fit(tmp_path / "fit.json", lambda q, side: 0.6 * q + (-1.0 if side == "below" else 1.0))
    assert t.main([str(f), "--label", "수리 후 12-23", "--write", str(out)]) == 0
    link = sl.load(out)
    assert link.label == "수리 후 12-23"
    for q in (-12.0, 0.0, 12.0):
        for k, off in ((0, -1.0), (1, 1.0)):
            # the rolls' own motor angle is 0.3 deg on, and kappa goes through the vehicle's steering map
            assert math.degrees(link.branch(k, math.radians(q + 0.3))) == pytest.approx(0.6 * q + off, abs=0.15)
    assert "rigid` fits" not in capsys.readouterr().out
    assert not list(tmp_path.glob("*.new"))


def test_a_repaired_link_with_scatter_loads_and_says_rigid_fits(tmp_path, capsys):
    out = tmp_path / "steer_link.yaml"
    f = fit(tmp_path / "fit.json", lambda q, side: q, scatter=0.3)  # up above down at two angles
    assert t.main([str(f), "--label", "after", "--write", str(out)]) == 0
    sl.load(out)
    assert "rigid` fits" in capsys.readouterr().out


def test_too_few_angles_write_nothing(tmp_path):
    out = tmp_path / "steer_link.yaml"
    f = fit(tmp_path / "fit.json", lambda q, side: q)
    doc = json.loads(f.read_text())
    doc["segments"] = [r for r in doc["segments"] if r["approach"] == "above" or r["q_rad"] > 0.2]
    f.write_text(json.dumps(doc))
    assert t.main([str(f), "--label", "x", "--write", str(out)]) == 1
    assert not out.exists()


def test_end_slopes_that_cross_far_out_meet_at_the_mechanisms_end(tmp_path):
    """The 2026-12-21 rolls did (without one angle from the left): the loader refuses a table whose branches cross."""
    out = tmp_path / "steer_link.yaml"
    f = fit(tmp_path / "fit.json", lambda q, side: (0.7 if side == "below" else 0.5) * q + (-2.0 if side == "below" else 2.0))
    assert t.main([str(f), "--label", "x", "--write", str(out)]) == 0
    link = sl.load(out)
    assert math.degrees(link.measured_q["up"][1]) == pytest.approx(15.3, abs=0.01)
