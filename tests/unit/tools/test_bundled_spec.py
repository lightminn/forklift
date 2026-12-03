"""tools/bundled_spec.py: the measurement file -> config/pallet_spec_bundled.yaml (design 2)."""
import pytest
import yaml

from forklift_core.perception.bundled_pallet import load_bundled_spec
from tools import bundled_spec as bs
from tools.bundled_pallet_model import DEFAULT_MEASUREMENTS


def test_todays_file_is_provisional_and_round_trips(tmp_path):
    out = tmp_path / "spec.yaml"
    assert bs.main(["--out", str(out)]) == 0
    doc = yaml.safe_load(out.read_text())
    assert doc["name"] == "bundled" and "setback_a_m" in doc["provisional"]
    assert load_bundled_spec(out).provisional == tuple(doc["provisional"])


def test_face_b_setbacks_are_measured_only_with_their_source():
    raw = yaml.safe_load(DEFAULT_MEASUREMENTS.read_text())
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
    doc["provisional"] = []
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
    with pytest.raises(ValueError, match="already"):
        bs.build(raw, setback_b_cm=[1.0, 1.0, 1.0], setback_b_source="x")
