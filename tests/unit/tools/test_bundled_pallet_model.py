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
    # caliper sections of the two 42-face pockets along the depth (cm from the face, lateral bounds from the centre
    # line, + left; at most 10 cm apart, each past the face with its ceiling): the front one as the face gap (widest
    # leg 4.6), narrower 2 mm on the right at 15 cm
    m["pocket_sections"] = {"value": {"face_42": [
        {"depth_cm": 0.0, "left_cm": [2.3, 16.7], "right_cm": [-16.7, -2.3]},
        {"depth_cm": 8.0, "left_cm": [2.3, 16.7], "right_cm": [-16.7, -2.3], "ceiling_cm": 6.2},
        {"depth_cm": 15.0, "left_cm": [2.3, 16.7], "right_cm": [-16.5, -2.3], "ceiling_cm": 6.2},
        {"depth_cm": 20.0, "left_cm": [2.3, 16.7], "right_cm": [-16.7, -2.3], "ceiling_cm": 6.2},
        {"depth_cm": 28.0, "left_cm": [2.3, 16.7], "right_cm": [-16.7, -2.3], "ceiling_cm": 6.2}], "face_30": None},
        "source": src}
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
    # 42 face: gap 190 - 46 (mid-height 4.6 is the widest) = 144 mm; (144 - 55) / 2 = 44.5 mm (face only, no sections)
    m = measured()
    m["pocket_sections"] = {"value": None, "source": None}
    out = B.build(m)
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
    # 42.5 (the right pocket's 15 cm section) - 10 - 10 - 180 tan 1deg (3.142) - 180 tan 2deg (6.286) = 13.07 mm
    assert budget["place_lateral_tol_m"] == pytest.approx(0.0425 - 0.020 - 0.18 * math.tan(math.radians(1.0))
                                                          - 0.18 * math.tan(math.radians(2.0)), abs=1e-9)
    assert budget["place_lateral_tol_m"] == pytest.approx(0.01307, abs=5e-5)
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
    for bad in ([1.0, 2.0], [1.0, 2.0, 3.0, 4.0], [1.0] * 5, [1.0] * 7):
        m["face_42"]["leg_setback_cm"] = {"value": bad, "source": "x"}
        with pytest.raises(ValueError, match="leg_setback_cm"):
            B.build(m)


def test_face_42_setbacks_take_both_faces_in_one_item():
    """Measurement sheet item 1 (006e2b1e): [A centre, left, right, B centre, left, right], one source; the six reach
    make_spec's face_42.leg_setback_m as given (the recognition's spec_from_model splits a / b); three are face A."""
    m = measured()
    six = [1.2, 1.5, 1.1, 1.3, 1.0, 1.4]
    m["face_42"]["leg_setback_cm"] = {"value": six, "source": "caliper 2026-12-10"}
    assert B.validate(m)["face_42"]["leg_setback_cm"]["value"] == six
    item = B.make_spec(m)["face_42"]["leg_setback_m"]
    assert item == {"value": [0.012, 0.015, 0.011, 0.013, 0.01, 0.014], "provenance": "measured"}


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
    assert template()["pocket_sections"] == {"value": None, "source": None}


OPEN4 = {"face_42_a": "open", "face_42_b": "open", "face_30_a": "open", "face_30_b": "open"}


def test_structure_check_does_not_apply_on_the_real_truck_today():
    s = B.build(template())["structure"]
    assert s["applies_on_real"] is False
    assert s["shape_supported"] is False
    assert s["side_faces"] == ["face_30_a", "face_30_b"]  # entering a 42 face, the two 30 cm faces are the sides
    assert s["scope"] == "bins_only"  # the real reading also needs open gaps, a unique arrangement and height marks


def test_structure_precheck_on_the_30_face_legs_cannot_guarantee_three_solid_bins():
    # side face legs 3.0 (bottom) - 3.5 (top) cm in 1 cm bins: a 3.0 cm leg may cover only 2 whole bins
    s = B.build(template())["structure"]
    assert s["row_width_m"] == pytest.approx(0.030)
    assert s["min_whole_bins"] == 2
    assert s["verdict"] == "unmeasured"  # side shape not yet measured
    assert "rows_unresolvable_worst_case" in s["risks"]


@pytest.mark.parametrize(("width", "bins"), [(0.030, 2), (0.0399999, 2), (0.040, 3), (0.045, 3), (0.035, 2),
                                             (0.0095, 0), (0.010, 0), (0.0100001, 0), (0.0200001, 1)])
def test_whole_bins_is_the_exact_worst_case(width, bins):
    assert B.min_whole_bins(width) == bins


def test_one_closed_side_face_reads_closed_face():
    m = measured(side_faces={**OPEN4, "face_30_b": "closed"})
    s = B.build(m)["structure"]
    assert s["verdict"] == "closed_face" and s["closed"] == ["face_30_b"]
    assert B.build(m, entry_face="30")["structure"]["verdict"] != "closed_face"  # then the 42 faces are the sides


def test_open_side_faces_with_wide_legs_pass_the_geometric_precheck():
    m = measured(side_faces=OPEN4)
    s = B.build(m, entry_face="30")["structure"]  # entering the 30 face: the 42 faces (legs 4.0-4.6 cm) are the sides
    assert s["side_faces"] == ["face_42_a", "face_42_b"]
    assert s["min_whole_bins"] == 3
    assert s["verdict"] == "bins_ok"
    assert B.build(m)["structure"]["verdict"] == "rows_unresolvable_worst_case"


@pytest.mark.parametrize("bad", [{"face_30": "open", "face_42": "open"}, {**OPEN4, "face_30_a": "half"}])
def test_side_face_values_are_checked(bad):
    with pytest.raises(ValueError, match="side_faces"):
        B.build(measured(side_faces=bad))


SECTIONS_BLADES = [(0.095, 0.055), (-0.095, 0.055)]


def test_measured_blades_use_the_smaller_clearance_of_the_two():
    # face-only (no sections): openings centred at +-0.095 m, gap 0.144 m: left [0.023, 0.167], right [-0.167, -0.023]
    m = measured()
    m["pocket_sections"] = {"value": None, "source": None}
    lat = B.build(m, blades=[(0.097, 0.055), (-0.094, 0.058)])["lateral"]
    # left blade [0.0695, 0.1245] -> 0.0465 inboard / 0.0425 outboard
    # right blade [-0.123, -0.065] -> 0.044 outboard / 0.042 inboard
    assert lat["per_blade_m"] == [pytest.approx([0.0465, 0.0425]), pytest.approx([0.044, 0.042])]
    assert lat["clearance_per_side_m"] == pytest.approx(0.042)
    assert lat["blades_provenance"] == "measured" and lat["sections"] == "face_only"


def test_a_pocket_narrowing_inside_the_depth_sets_the_clearance():
    # the right pocket is 2 mm narrower at 15 cm: reached at insertion 0.18 m, so the right blade's outboard side
    # (-0.1225 against -0.165) has 0.0425, not the face's 0.0445
    lat = B.build(measured(), blades=SECTIONS_BLADES)["lateral"]
    assert lat["sections"] == "measured"
    assert lat["clearance_per_side_m"] == pytest.approx(0.0425)
    assert lat["limiting"] == {"blade": "right", "side": "-y", "depth_m": pytest.approx(0.15)}


def test_sections_beyond_the_one_closing_the_reach_do_not_count():
    # reach 0.20 (insertion 0.18 + stop 0.02 + SLAM 0, placement along the insertion left out: stop and SLAM only
    # known) -- the 20 cm section closes it; straight boundaries between sections, so the 28 cm one is past the tips
    m = measured()
    m["pocket_sections"]["value"]["face_42"][4]["right_cm"] = [-12.0, -2.3]  # very narrow at 28 cm
    out = B.build(m, blades=SECTIONS_BLADES, errors={"stop_m": 0.02})
    assert out["longitudinal"]["feasible"] is None  # slam_along_m missing: the reach is the forward limit
    # the reach is then the forward limit (the back): the narrow 28 cm section counts, the right blade outside it
    assert out["lateral"]["clearance_per_side_m"] == pytest.approx(-0.0025)
    lat = B.build(m, blades=SECTIONS_BLADES, errors={"stop_m": 0.02, "slam_along_m": 0.0},
                  place_along_m=0.0)["lateral"]
    assert lat["reach_m"] == pytest.approx(0.20)
    assert lat["clearance_per_side_m"] == pytest.approx(0.0425)
    # the section closing the reach counts: narrow at 20 cm is reached
    m["pocket_sections"]["value"]["face_42"][3]["right_cm"] = [-16.0, -2.3]
    lat = B.build(m, blades=SECTIONS_BLADES, errors={"stop_m": 0.02, "slam_along_m": 0.0},
                  place_along_m=0.0)["lateral"]
    assert lat["clearance_per_side_m"] == pytest.approx(0.0375)


def test_a_measured_section_near_the_back_is_not_skipped_for_the_one_before_it():
    # the reach unknown (the back, 0.30): the 28 cm section stands for the back only when it is the last one; a
    # narrower 29 cm section measured after it counts (Codex P8a r4 P3)
    m = measured()
    m["pocket_sections"]["value"]["face_42"].append(
        {"depth_cm": 29.0, "left_cm": [2.3, 16.7], "right_cm": [-15.0, -2.3], "ceiling_cm": 5.0})
    out = B.build(m, blades=SECTIONS_BLADES)
    assert out["lateral"]["clearance_per_side_m"] == pytest.approx(0.0275)  # right blade -0.1225 vs -0.15 at 29 cm
    assert out["vertical"]["ceiling_m"] == pytest.approx(0.05)


def test_the_30_face_takes_one_or_three_setbacks():
    m = measured()
    m["face_30"]["leg_setback_cm"] = {"value": [1.0, 1.2, 0.9], "source": "caliper"}
    assert B.validate(m)["face_30"]["leg_setback_cm"]["value"] == [1.0, 1.2, 0.9]
    m["face_30"]["leg_setback_cm"] = {"value": [1.0], "source": "caliper"}
    assert B.validate(m)["face_30"]["leg_setback_cm"]["value"] == [1.0]
    m["face_30"]["leg_setback_cm"] = {"value": [1.0, 1.2], "source": "caliper"}
    with pytest.raises(ValueError, match="1 or 3"):
        B.validate(m)


def test_sections_too_far_apart_leave_the_clearance_unknown():
    # what lies between two sections is taken as straight; more than 10 cm apart is not measured (Codex plan r12 5)
    m = measured()
    del m["pocket_sections"]["value"]["face_42"][1]  # 0 -> 15 cm
    out = B.build(m, blades=SECTIONS_BLADES)
    assert out["lateral"]["coverage"]["max_gap_m"] == pytest.approx(0.15)
    assert out["lateral"]["coverage"]["covered"] is False and out["lateral"]["clearance_per_side_m"] is None
    assert "pocket_sections do not span the reach" in out["not_ready"]


def test_a_section_without_its_ceiling_leaves_the_vertical_fit_unknown():
    m = measured()
    del m["pocket_sections"]["value"]["face_42"][2]["ceiling_cm"]
    out = B.build(m, blades=SECTIONS_BLADES)
    assert out["vertical"]["fits"] is None and out["vertical"]["ceiling_unmeasured_at_m"] == [pytest.approx(0.15)]
    assert "vertical ceiling unmeasured" in out["not_ready"]


def test_sections_that_do_not_span_the_reach_leave_the_clearance_unknown():
    # only one section, deeper than the face: nothing is known about the entry (Codex P8a r2 P2-1)
    m = measured()
    m["pocket_sections"]["value"]["face_42"] = [{"depth_cm": 25.0, "left_cm": [2.3, 16.7], "right_cm": [-16.7, -2.3]}]
    out = B.build(m, blades=SECTIONS_BLADES, errors={"stop_m": 0.01, "slam_lateral_m": 0.0,
                                                     "tracking_lateral_m": 0.0, "heading_deg": 0.0})
    lat = out["lateral"]
    assert lat["clearance_per_side_m"] is None and lat["coverage"]["entry"] is False
    assert lat["fork_fit_refuses"] is None
    assert out["budget"]["feasible"] is None and out["ready"] is False
    assert "pocket_sections do not span the reach" in out["not_ready"]
    # an entry section but the deepest one short of the reach (stop unknown: the whole depth) is not enough either
    m["pocket_sections"]["value"]["face_42"] = [
        {"depth_cm": 0.0, "left_cm": [2.3, 16.7], "right_cm": [-16.7, -2.3]},
        {"depth_cm": 15.0, "left_cm": [2.3, 16.7], "right_cm": [-16.7, -2.3]}]
    lat = B.build(m, blades=SECTIONS_BLADES)["lateral"]
    assert lat["coverage"] == {"entry": True, "deepest_m": 0.15, "max_gap_m": 0.15, "past_reach": False,
                               "covered": False}
    # with the stop error known the reach is 0.18 + 0.01 = 0.19, still past the 15 cm section
    assert B.build(m, blades=SECTIONS_BLADES, errors={"stop_m": 0.01})["lateral"]["clearance_per_side_m"] is None
    # a section 2 cm from the back stands for the back
    assert B.build(measured(), blades=SECTIONS_BLADES)["lateral"]["coverage"]["covered"] is True


def test_without_measured_blades_the_symmetric_spacing_is_assumed_and_labelled():
    lat = B.build(measured())["lateral"]
    assert lat["blades_provenance"] == "assumed"


def test_a_blade_outside_its_opening_leaves_no_budget():
    blades = [(0.150, 0.055), (-0.095, 0.055)]
    assert B.build(measured(), blades=blades)["lateral"]["clearance_per_side_m"] < 0
    zero = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.0, "stop_m": 0.0}
    budget = B.build(measured(), blades=blades, errors=zero, place_yaw_deg=0.0)["budget"]
    assert budget["feasible"] is False


@pytest.mark.parametrize("key", ["heading_deg", "place_yaw_deg"])
@pytest.mark.parametrize("bad", [100.0, -90.0, float("nan"), float("inf")])
def test_angles_must_be_finite_and_under_90_degrees(key, bad):
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.0, "stop_m": 0.0}
    kwargs = {"place_yaw_deg": 0.0}
    if key == "heading_deg":
        errors["heading_deg"] = bad
    else:
        kwargs["place_yaw_deg"] = bad
    with pytest.raises(ValueError, match="deg"):
        B.build(measured(), blades=SECTIONS_BLADES, errors=errors, **kwargs)


def test_the_errors_along_the_insertion_must_fit_between_the_lift_minimum_and_the_forward_limit():
    # 42 entry: depth 0.30, target 0.18; lift only past depth / 2 = 0.15 (the proxy); forward limit min(0.346, 0.30).
    # The error along the insertion is stop + SLAM along + the placement along the insertion (Codex plan r12 5)
    lon = B.build(measured(), errors={"stop_m": 0.02, "slam_along_m": 0.01}, place_along_m=0.0)["longitudinal"]
    assert lon["target_m"] == pytest.approx(0.18)
    assert lon["min_before_lift_m"] == pytest.approx(0.15) and lon["max_forward_m"] == pytest.approx(0.30)
    assert lon["error_m"] == pytest.approx(0.03)
    assert lon["feasible"] is True and lon["stop_margin_m"] == pytest.approx(0.0)
    short = B.build(measured(), errors={"stop_m": 0.02, "slam_along_m": 0.011}, place_along_m=0.0)["longitudinal"]
    assert short["feasible"] is False and short["reason"] == "short_of_lift_minimum"
    placed = B.build(measured(), errors={"stop_m": 0.02, "slam_along_m": 0.0}, place_along_m=0.011)["longitudinal"]
    assert placed["feasible"] is False and placed["reason"] == "short_of_lift_minimum"
    # without a placement figure the tool gives the placement tolerance along the insertion that is left
    left = B.build(measured(), errors={"stop_m": 0.01, "slam_along_m": 0.005})["longitudinal"]
    assert left["place_along_tol_m"] == pytest.approx(0.015) and left["feasible"] is True
    assert B.build(measured())["longitudinal"]["missing"] == ["stop_m", "slam_along_m"]


def test_a_measured_blade_top_replaces_the_model_value():
    v = B.build(measured(), blade_top_m=0.058)["vertical"]
    assert v["blade_top_m"] == pytest.approx(0.058) and v["blade_top_provenance"] == "measured"
    assert v["fits"] is False  # entry 6.2 cm - 5.8 cm = 4 mm < 5 mm


def test_a_section_ceiling_lower_than_the_entry_height_counts():
    m = measured()
    m["pocket_sections"]["value"]["face_42"][1]["ceiling_cm"] = 5.6  # a rib under the deck at 15 cm
    v = B.build(m)["vertical"]
    assert v["ceiling_m"] == pytest.approx(0.056) and v["fits"] is False


def test_ready_needs_the_entry_shape_sections_blades_blade_top_and_a_budget():
    errors = {"slam_lateral_m": 0.010, "tracking_lateral_m": 0.010, "heading_deg": 1.0, "stop_m": 0.01,
              "slam_along_m": 0.0}
    est = B.build(template(), blades=SECTIONS_BLADES, errors=errors, place_yaw_deg=2.0, blade_top_m=0.0525)
    assert est["ready"] is False
    assert "entry_height_m estimate" in est["not_ready"] and "pocket_sections unmeasured" in est["not_ready"]
    assumed = B.build(measured(), errors=errors, place_yaw_deg=2.0)
    assert assumed["not_ready"] == ["blades assumed", "blade_top model"]
    no_budget = B.build(measured(), blades=SECTIONS_BLADES, blade_top_m=0.0525)
    assert no_budget["not_ready"] == ["budget missing slam_lateral_m, tracking_lateral_m, heading_deg",
                                      "longitudinal missing stop_m, slam_along_m"]
    ok = B.build(measured(), blades=SECTIONS_BLADES, errors=errors, place_yaw_deg=2.0, blade_top_m=0.0525)
    assert ok["ready"] is True and ok["not_ready"] == []
