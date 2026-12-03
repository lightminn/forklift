import math

import pytest
import yaml

from tools import bundled_pallet_model as B

TEMPLATE = B.REPO / "config/real/bundled_pallet_measurements.yaml"


def template() -> dict:
    return yaml.safe_load(TEMPLATE.read_text())


def measured(**over) -> dict:
    """The template with the hardware-day items filled (values in cm / kg, as the team sends them)."""
    m = template()
    src = "test fixture"
    m["entry_height_cm"] = {"value": 6.2, "source": src}
    m["overall_height_cm"] = {"value": 8.6, "source": src}
    m["deck_thickness_cm"] = {"value": 2.4, "source": src}
    m["deck_outline_cm"] = {"value": [42.0, 30.0], "source": src}
    m["mass_kg"] = {"value": 0.9, "source": src}
    m["face_42"]["leg_width_mid_cm"] = {"value": 4.6, "source": src}
    m["face_42"]["leg_setback_cm"] = {"value": [1.2, 1.5, 1.1], "source": src}
    for key, value in over.items():
        m[key] = {"value": value, "source": src}
    return m


def test_template_holds_the_2026_10_16_tape_values_and_nulls_for_the_rest():
    m = template()
    assert m["face_42"]["leg_width_top_cm"] == {"value": 4.5, "source": "measured 2026-10-16 tape"}
    assert m["face_42"]["leg_width_bottom_cm"]["value"] == 4.0
    assert m["face_42"]["leg_spacing_cm"]["value"] == 19.0
    assert m["face_30"]["leg_width_top_cm"]["value"] == 3.5
    assert m["face_30"]["leg_spacing_cm"]["value"] == 12.0
    for key in ("entry_height_cm", "overall_height_cm", "deck_thickness_cm", "deck_outline_cm", "mass_kg"):
        assert m[key]["value"] is None, key
    assert m["face_42"]["leg_setback_cm"]["value"] is None


def test_estimates_stand_in_for_unmeasured_items_and_say_so():
    out = B.build(template())
    spec = out["spec"]
    assert spec["entry_height_m"] == {"value": 0.065, "provenance": "estimate"}
    assert spec["overall_height_m"]["provenance"] == "estimate"
    assert spec["deck_outline_m"] == {"value": [0.42, 0.30], "provenance": "estimate"}
    assert spec["face_42"]["leg_spacing_m"] == {"value": 0.19, "provenance": "measured"}
    assert spec["mass_kg"] == {"value": None, "provenance": "unmeasured"}
    assert spec["face_42"]["leg_setback_m"] == {"value": None, "provenance": "unmeasured"}
    assert out["measured_complete"] is False


def test_s10a_values_are_withheld_until_the_outline_is_measured():
    est = B.build(template())
    assert est["s10a_pallet"] == {"depth_m": None, "width_m": None,
                                  "withheld": "deck_outline_cm unmeasured (s10a.yaml takes measured values only)"}
    got = B.build(measured())["s10a_pallet"]
    assert got == {"depth_m": 0.30, "width_m": 0.42}


def test_entry_on_the_42_face_spaces_the_forks_0_19_and_inserts_by_the_depth_rule():
    out = B.build(measured())
    face = out["entry"]
    assert face["face"] == "42"
    assert face["fork_spacing_m"] == pytest.approx(0.19)
    # min(0.30 x 0.6, 0.346 - 0.016) = 0.18
    assert face["insertion_depth_m"] == pytest.approx(0.18)
    assert face["carriage_limit_m"] == pytest.approx(0.346)


def test_entry_on_the_30_face_uses_the_42_depth():
    face = B.build(measured(), entry_face="30")["entry"]
    assert face["fork_spacing_m"] == pytest.approx(0.12)
    # min(0.42 x 0.6, 0.330) = 0.252
    assert face["insertion_depth_m"] == pytest.approx(0.252)


def test_per_side_clearance_takes_the_widest_measured_leg():
    # 42 face: gap 190 - 46 (mid-height 4.6 is the widest) = 144 mm; (144 - 55) / 2 = 44.5 mm
    out = B.build(measured())
    assert out["lateral"]["opening_gap_m"] == pytest.approx(0.144)
    assert out["lateral"]["clearance_per_side_m"] == pytest.approx(0.0445)
    # template: widest is the 4.5 cm top width -> (145 - 55) / 2 = 45 mm
    assert B.build(template())["lateral"]["clearance_per_side_m"] == pytest.approx(0.045)
    # 30 face: (120 - 35 - 55) / 2 = 15 mm
    assert B.build(template(), entry_face="30")["lateral"]["clearance_per_side_m"] == pytest.approx(0.015)


def test_the_recognition_fork_fit_still_refuses_it_and_the_tool_reports_that_without_changing_it():
    lat = B.build(measured())["lateral"]
    assert lat["fork_fit_m_req_m"] == pytest.approx(0.066)
    assert lat["fork_fit_refuses"] is True


def test_vertical_fit_under_the_deck():
    # blade top 0.040 + 0.025 / 2 = 0.0525 m, margin 5 mm -> needs entry >= 0.0575 m
    v = B.build(measured())["vertical"]
    assert v["blade_top_m"] == pytest.approx(0.0525)
    assert v["ceiling_clearance_m"] == pytest.approx(0.062 - 0.0525)
    assert v["fits"] is True
    low = B.build(measured(entry_height_cm=5.6))["vertical"]
    assert low["fits"] is False
    assert low["reason"] == "entry_too_low"


def test_budget_gives_the_placement_tolerance_left_after_the_measured_errors():
    errors = {"slam_lateral_m": 0.010, "tracking_lateral_m": 0.010, "heading_deg": 1.0}
    budget = B.build(measured(), errors=errors, place_yaw_deg=2.0)["budget"]
    # 44.5 - 10 - 10 - 180 tan 1deg (3.142) - 180 tan 2deg (6.286) = 15.07 mm
    assert budget["place_lateral_tol_m"] == pytest.approx(0.0445 - 0.020 - 0.18 * math.tan(math.radians(1.0))
                                                          - 0.18 * math.tan(math.radians(2.0)), abs=1e-9)
    assert budget["place_lateral_tol_m"] == pytest.approx(0.01507, abs=5e-5)
    assert budget["place_yaw_tol_deg"] == 2.0
    assert budget["current"] == {"place_tol_m": 0.10, "place_tol_deg": 5.0, "corridor_half_m": 0.10}
    assert budget["feasible"] is True


def test_budget_without_measured_errors_names_what_is_missing():
    budget = B.build(measured())["budget"]
    assert budget["place_lateral_tol_m"] is None
    assert budget["missing"] == ["slam_lateral_m", "tracking_lateral_m", "heading_deg"]
    assert budget["feasible"] is None


def test_budget_that_leaves_nothing_is_infeasible_not_negative_tolerance():
    errors = {"slam_lateral_m": 0.030, "tracking_lateral_m": 0.020, "heading_deg": 1.0}
    budget = B.build(measured(), errors=errors, place_yaw_deg=5.0)["budget"]
    assert budget["feasible"] is False
    assert budget["place_lateral_tol_m"] is None
    assert budget["shortfall_m"] > 0


def test_unknown_keys_and_bad_values_are_refused():
    m = template()
    m["leg_colour"] = {"value": "black", "source": "eye"}
    with pytest.raises(ValueError, match="unknown"):
        B.build(m)
    m = template()
    m["entry_height_cm"] = {"value": -1.0, "source": "x"}
    with pytest.raises(ValueError, match="entry_height_cm"):
        B.build(m)
    m = template()
    m["face_42"]["leg_setback_cm"] = {"value": [1.0, 2.0], "source": "x"}
    with pytest.raises(ValueError, match="leg_setback_cm"):
        B.build(m)


def test_a_measured_value_needs_a_source():
    m = measured()
    m["entry_height_cm"]["source"] = None
    with pytest.raises(ValueError, match="source"):
        B.build(m)


def test_spec_file_carries_provenance(tmp_path):
    out = tmp_path / "pallet_spec_bundled.yaml"
    assert B.main(["--measurements", str(TEMPLATE), "--write-spec", str(out), "--json", str(tmp_path / "r.json")]) == 0
    spec = yaml.safe_load(out.read_text())
    assert spec["kind"] == "bundled_toy"
    assert spec["entry_height_m"]["provenance"] == "estimate"
    assert "estimate" in spec["note"]


def test_template_asks_for_the_side_face_shape():
    assert template()["side_faces"] == {"value": None, "source": None}


def test_structure_check_does_not_apply_on_the_real_truck_today():
    s = B.build(template())["structure"]
    assert s["applies_on_real"] is False
    assert s["shape_supported"] is False
    assert s["side_face"] == "30"  # entering the 42 face, the 30 cm faces are the sides


def test_structure_precheck_on_the_30_face_legs_cannot_guarantee_three_solid_bins():
    # side face legs 3.0 (bottom) - 3.5 (top) cm in 1 cm bins: a 3.0 cm leg may cover only 2 whole bins
    s = B.build(template())["structure"]
    assert s["row_width_m"] == pytest.approx(0.030)
    assert s["min_whole_bins"] == 2
    assert s["verdict"] == "unmeasured"  # side shape not yet measured
    assert "rows_unresolvable_worst_case" in s["risks"]


def test_a_closed_side_face_reads_closed_face():
    m = measured(side_faces={"face_30": "closed", "face_42": "open"})
    assert B.build(m)["structure"]["verdict"] == "closed_face"


def test_open_side_faces_with_wide_legs_pass_the_geometric_precheck():
    m = measured(side_faces={"face_30": "open", "face_42": "open"})
    s = B.build(m, entry_face="30")["structure"]  # entering the 30 face: the 42 face (legs 4.0-4.6 cm) is the side
    assert s["side_face"] == "42"
    assert s["min_whole_bins"] == 3
    assert s["verdict"] == "geometry_ok"
    s42 = B.build(m)["structure"]
    assert s42["verdict"] == "rows_unresolvable_worst_case"


def test_side_face_values_are_checked():
    with pytest.raises(ValueError, match="side_faces"):
        B.build(measured(side_faces={"face_30": "half"}))


def test_measured_blades_use_the_smaller_clearance_of_the_two():
    # openings centred at +-0.095 m, gap 0.144 m (widest leg 4.6 cm): left [0.023, 0.167], right [-0.167, -0.023]
    lat = B.build(measured(), blades=[(0.097, 0.055), (-0.094, 0.058)])["lateral"]
    # left blade [0.0695, 0.1245] -> 0.0465 inboard / 0.0425 outboard
    # right blade [-0.123, -0.065] -> 0.044 outboard / 0.042 inboard
    assert lat["per_blade_m"] == [pytest.approx([0.0465, 0.0425]), pytest.approx([0.044, 0.042])]
    assert lat["clearance_per_side_m"] == pytest.approx(0.042)
    assert lat["blades_provenance"] == "measured"


def test_without_measured_blades_the_symmetric_spacing_is_assumed_and_labelled():
    lat = B.build(measured())["lateral"]
    assert lat["blades_provenance"] == "assumed"
    assert lat["per_blade_m"] == [pytest.approx([0.0445, 0.0445]), pytest.approx([0.0445, 0.0445])]


def test_a_blade_outside_its_opening_leaves_no_budget():
    blades = [(0.150, 0.055), (-0.095, 0.055)]
    assert B.build(measured(), blades=blades)["lateral"]["clearance_per_side_m"] < 0
    zero = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.0}
    budget = B.build(measured(), blades=blades, errors=zero, place_yaw_deg=0.0)["budget"]
    assert budget["feasible"] is False


def test_ready_needs_the_entry_shape_measured_blades_measured_and_a_budget():
    errors = {"slam_lateral_m": 0.010, "tracking_lateral_m": 0.010, "heading_deg": 1.0}
    blades = [(0.095, 0.055), (-0.095, 0.055)]
    est = B.build(template(), blades=blades, errors=errors, place_yaw_deg=2.0)
    assert est["ready"] is False
    assert "entry_height_m estimate" in est["not_ready"]
    assumed = B.build(measured(), errors=errors, place_yaw_deg=2.0)
    assert assumed["not_ready"] == ["blades assumed"]
    no_budget = B.build(measured(), blades=blades)
    assert no_budget["not_ready"] == ["budget missing slam_lateral_m, tracking_lateral_m, heading_deg"]
    ok = B.build(measured(), blades=blades, errors=errors, place_yaw_deg=2.0)
    assert ok["ready"] is True and ok["not_ready"] == []
