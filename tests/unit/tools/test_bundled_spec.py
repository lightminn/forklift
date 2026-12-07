"""tools/bundled_spec.py: the measurement file -> config/pallet_spec_bundled.yaml (design 2)."""
import pytest
import yaml

from forklift_core.perception.bundled_pallet import load_bundled_spec
from tools import bundled_spec as bs
from tools.bundled_pallet_model import DEFAULT_MEASUREMENTS


def test_todays_file_round_trips_and_derived_setbacks_open_registration(tmp_path):
    out = tmp_path / "spec.yaml"
    assert bs.main(["--out", str(out)]) == 0
    doc = yaml.safe_load(out.read_text())
    assert doc["name"] == "bundled"
    spec = load_bundled_spec(out)
    assert spec.provisional == tuple(doc["provisional"])
    # 2026-12-07: the setbacks are derived (one reading, symmetry) -- registrable, labelled apart from the tape
    if spec.provenance["setback_a_m"] == "derived":
        assert "setback_a_m" not in spec.provisional


def test_an_estimate_still_leaves_the_spec_provisional():
    raw = yaml.safe_load(DEFAULT_MEASUREMENTS.read_text())
    raw["face_42"]["leg_setback_cm"] = {"value": None, "source": None}
    spec = bs.build(raw)
    assert spec.provenance["setback_a_m"] == "estimate" and "setback_a_m" in spec.provisional


def test_face_b_setbacks_are_measured_only_with_their_source():
    raw = yaml.safe_load(DEFAULT_MEASUREMENTS.read_text())
    raw["face_42"]["leg_setback_cm"] = {"value": [1.4, 1.4, 1.4], "source": "team"}  # face a alone
    spec = bs.build(raw, setback_b_cm=[1.3, 1.5, 1.1], setback_b_source="team, hardware day")
    assert spec.setback_b_m == pytest.approx((0.013, 0.015, 0.011))
    assert spec.provenance["setback_b_m"] == "measured"
    with pytest.raises(ValueError):
        bs.build(raw, setback_b_cm=[1.3, 1.5, 1.1])
    with pytest.raises(ValueError):
        bs.build(raw, setback_b_cm=[1.3, 1.5], setback_b_source="x")


def test_a_tampered_provisional_list_is_refused(tmp_path):
    out = tmp_path / "spec.yaml"
    bs.main(["--out", str(out)])
    doc = yaml.safe_load(out.read_text())
    doc["provisional"] = ["deck_width_m"]
    out.write_text(yaml.safe_dump(doc))
    with pytest.raises(ValueError, match="provisional"):
        load_bundled_spec(out)


def test_six_setbacks_in_the_file_give_both_faces():
    raw = yaml.safe_load(DEFAULT_MEASUREMENTS.read_text())
    raw["face_42"]["leg_setback_cm"] = {"value": [1.4, 1.2, 1.6, 1.3, 1.5, 1.1], "source": "team, caliper"}
    spec = bs.build(raw)
    assert spec.setback_a_m == pytest.approx((0.014, 0.012, 0.016))
    assert spec.setback_b_m == pytest.approx((0.013, 0.015, 0.011))
    assert spec.provenance["setback_a_m"] == spec.provenance["setback_b_m"] == "measured"
    derived = {**raw, "face_42": {**raw["face_42"], "leg_setback_cm": {"value": [1.4] * 6, "source": "derived: one"}}}
    d = bs.build(derived)
    assert d.provenance["setback_a_m"] == d.provenance["setback_b_m"] == "derived" and d.provisional == ()
    with pytest.raises(ValueError, match="already"):
        bs.build(raw, setback_b_cm=[1.0, 1.0, 1.0], setback_b_source="x")
