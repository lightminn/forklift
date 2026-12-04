import copy
import json

import pytest

from forklift_core.perception import bundled_pallet as bp
from forklift_core.perception.fork_fit import fork_fit
from forklift_core.perception.pallet_model import face_layout, spec_boxes


def _model(**over):
    """tools/bundled_pallet_model.make_spec's shape with the 2026-10-16 tape values."""
    m = {
        "face_42": {"leg_width_top_m": {"value": 0.045, "provenance": "measured"},
                    "leg_width_bottom_m": {"value": 0.040, "provenance": "measured"},
                    "leg_width_mid_m": {"value": None, "provenance": "unmeasured"},
                    "leg_spacing_m": {"value": 0.19, "provenance": "measured"},
                    "leg_setback_m": {"value": None, "provenance": "unmeasured"}},
        "face_30": {"leg_width_top_m": {"value": 0.035, "provenance": "measured"},
                    "leg_width_bottom_m": {"value": 0.030, "provenance": "measured"},
                    "leg_width_mid_m": {"value": None, "provenance": "unmeasured"},
                    "leg_spacing_m": {"value": 0.12, "provenance": "measured"},
                    "leg_setback_m": {"value": None, "provenance": "unmeasured"}},
        "entry_height_m": {"value": 0.065, "provenance": "estimate"},
        "overall_height_m": {"value": 0.085, "provenance": "estimate"},
        "deck_thickness_m": {"value": 0.02, "provenance": "estimate"},
        "deck_outline_m": {"value": [0.42, 0.30], "provenance": "estimate"},
    }
    for k, v in over.items():
        m[k] = v
    return m


def _measured_model():
    m = _model()
    for k in ("entry_height_m", "deck_thickness_m", "deck_outline_m"):
        m[k]["provenance"] = "measured"
    m["face_42"]["leg_setback_m"] = {"value": [0.014, 0.012, 0.016], "provenance": "measured"}
    return m


def test_estimates_leave_the_spec_provisional():
    spec = bp.spec_from_model(_model())
    assert spec.setback_a_m == (bp.SETBACK_ESTIMATE_M,) * 3
    assert spec.provenance["setback_a_m"] == "estimate" and spec.provenance["setback_b_m"] == "estimate"
    assert set(spec.provisional) >= {"deck_width_m", "entry_height_m", "setback_a_m", "setback_b_m"}
    assert spec.overall_height_m == pytest.approx(0.085)


def test_both_faces_measured_clears_provisional():
    sb_b = {"value": [0.013, 0.015, 0.011], "provenance": "measured"}
    spec = bp.spec_from_model(_measured_model(), setback_b=sb_b)
    assert spec.provisional == ()
    # one face measured only: the other is an estimate copy, still provisional
    one = bp.spec_from_model(_measured_model())
    assert one.provisional == ("setback_b_m",) and one.setback_b_m == one.setback_a_m


def test_setbacks_in_column_order_per_face():
    spec = bp.spec_from_model(_measured_model(), setback_b={"value": [0.013, 0.015, 0.011], "provenance": "measured"})
    # face a: [centre, left(+y), right(-y)] -> column order (-y, 0, +y)
    assert spec.setback_by_column("a") == (0.016, 0.014, 0.012)
    # face b seen from +x: left is -y
    assert spec.setback_by_column("b") == (0.015, 0.013, 0.011)
    with pytest.raises(ValueError):
        spec.setback_by_column("c")


def test_boxes_set_back_and_bottomless():
    spec = bp.spec_from_model(_measured_model(), setback_b={"value": [0.013, 0.015, 0.011], "provenance": "measured"})
    boxes = {b.name: b for b in bp.bundled_boxes(spec)}
    assert len(boxes) == 10 and "top_deck" in boxes
    assert not any("bottom" in n or "stringer" in n for n in boxes)
    rw = (0.035 + 0.030) / 2
    # face a (x = -0.15), column y = +0.19 is its left end: setback 0.012
    left_front = boxes["leg_x0_y2"]
    assert left_front.centre_m[0] - rw / 2 == pytest.approx(-0.15 + 0.012)
    assert left_front.centre_m[1] == pytest.approx(0.19)
    # face b (x = +0.15), column y = -0.19 is its left end: setback 0.015
    assert boxes["leg_x2_y0"].centre_m[0] + rw / 2 == pytest.approx(0.15 - 0.015)
    assert boxes["top_deck"].centre_m[2] == pytest.approx(0.065 + 0.01)
    for name, b in boxes.items():
        if name.startswith("leg"):
            assert b.size_m[2] == pytest.approx(0.065) and b.centre_m[2] == pytest.approx(0.0325)


def test_layout_two_openings_between_legs():
    lay = bp.face_layout_bundled(bp.spec_from_model(_model()))
    assert len(lay.members) == 3 and len(lay.openings) == 2
    assert lay.openings[0] == pytest.approx((-0.19 + 0.02125, -0.02125))
    assert lay.band == (0.0, 0.065)


def test_rejected_by_the_known_shape_functions():
    spec = bp.spec_from_model(_model())
    with pytest.raises((TypeError, AttributeError)):
        face_layout(spec, "x")
    with pytest.raises((TypeError, AttributeError)):
        spec_boxes(spec)
    with pytest.raises((TypeError, AttributeError)):
        fork_fit(spec, "x", None, None)
    with pytest.raises(TypeError):
        bp.face_layout_bundled(object())


@pytest.mark.parametrize("change, message", [
    (lambda m: m["face_42"].__setitem__("leg_spacing_m", {"value": 0.04, "provenance": "measured"}), "overlap"),
    (lambda m: m["face_42"].__setitem__("leg_spacing_m", {"value": 0.20, "provenance": "measured"}), "deck edge"),
    (lambda m: m["face_42"].__setitem__("leg_setback_m", {"value": [0.1, 0.0, 0.0], "provenance": "measured"}),
     "middle row"),
    (lambda m: m["face_42"].__setitem__("leg_setback_m", {"value": [0.01, -0.01, 0.0], "provenance": "measured"}),
     ">= 0"),
    (lambda m: m.__setitem__("entry_height_m", {"value": None, "provenance": "unmeasured"}), "unmeasured"),
])
def test_invalid_shapes_are_refused(change, message):
    m = copy.deepcopy(_model())
    change(m)
    with pytest.raises(ValueError, match=message):
        bp.spec_from_model(m)


def test_yaml_round_trip(tmp_path):
    import yaml
    spec = bp.spec_from_model(_measured_model(), setback_b={"value": [0.013, 0.015, 0.011], "provenance": "measured"})
    path = tmp_path / "spec.yaml"
    path.write_text(yaml.safe_dump(spec.to_json()))
    back = bp.load_bundled_spec(path)
    assert back == spec
    assert json.loads(json.dumps(back.to_json())) == spec.to_json()
    path.write_text(yaml.safe_dump({**spec.to_json(), "name": "epal6"}))
    with pytest.raises(ValueError):
        bp.load_bundled_spec(path)


def test_six_setbacks_in_the_model_give_both_faces():
    model = _measured_model()
    model["face_42"]["leg_setback_m"] = {"value": [0.014, 0.012, 0.016, 0.013, 0.015, 0.011], "provenance": "measured"}
    spec = bp.spec_from_model(model)
    assert spec.setback_a_m == (0.014, 0.012, 0.016) and spec.setback_b_m == (0.013, 0.015, 0.011)
    assert spec.provenance["setback_b_m"] == "measured"
    with pytest.raises(ValueError, match="face b already"):
        bp.spec_from_model(model, setback_b={"value": [0.01] * 3, "provenance": "measured"})
