import math

import pytest
import yaml

from tools import bundled_pallet_model as B

TEMPLATE = B.REPO / "config/real/bundled_pallet_measurements.yaml"


BASELINE_SOURCE = "measured 2026-10-16 tape"


def _blank(node):
    """Every {value, source} item not from the 2026-10-16 tape set back to unmeasured."""
    if isinstance(node, dict) and set(node) == {"value", "source"}:
        return node if node["source"] == BASELINE_SOURCE else {"value": None, "source": None}
    return {k: _blank(v) for k, v in node.items()} if isinstance(node, dict) else node


def template() -> dict:
    """The measurement file as of the 2026-10-16 tape (later readings blanked), so the estimate paths stay tested
    whatever the team has filled in since."""
    return _blank(yaml.safe_load(TEMPLATE.read_text()))


def trial_value(**over) -> dict:
    """A fork trial (sheet item 12, row 10b): blades at +-0.095 m, 55 mm wide, top 52.5 mm; the smallest move 44.5 mm."""
    t = {"pallet_id": "P1", "depth_line_mm": 223.0, "lift_height_m": 0.0,
         "fork": {"y_m": [0.095, -0.095], "width_m": [0.055, 0.055], "top_m": 0.0525},
         "faces": {"A": {"fit": "in", "moves_mm": [44.5, 45.0, 44.5, 45.0], "retreat_mm": [0.5, 0.5]},
                   "B": {"fit": "in", "moves_mm": [44.5, 44.5, 45.0, 45.0], "retreat_mm": [0.5, 0.5]}}}
    t.update(over)
    return t


def measured(**over) -> dict:
    """The template with the hardware-day items filled (values in cm / kg, as the team sends them)."""
    m = template()
    src = "test fixture"
    m["entry_height_cm"] = {"value": 6.2, "source": src}
    m["overall_height_cm"] = {"value": 8.6, "source": src}
    m["deck_thickness_cm"] = {"value": 2.4, "source": src}
    m["deck_outline_cm"] = {"value": [42.0, 30.0], "source": src}
    m["mass_kg"] = {"value": 0.9, "source": src}
    m["face_42"]["leg_setback_cm"] = {"value": [1.2, 1.5, 1.1], "source": src}
    # item 11 (a): the 42 face's pocket walls from the deck's left outer edge -- pockets 14.4 cm wide, the middle leg
    # 4.6 cm (the mid width the tool computes), centres 19 cm apart; (b) the lowest ceiling and where it is
    m["front_row_walls_cm"] = {"value": [4.3, 18.7, 23.3, 37.7], "source": src}
    m["pocket_ceiling_cm"] = {"value": [6.2, 15.0], "source": src}
    m["fork_trial"] = {"value": trial_value(), "source": src}
    for key, value in over.items():
        m[key] = {"value": value, "source": src}
    return m


def test_the_file_holds_the_2026_12_07_readings_and_the_values_derived_from_them():
    m = yaml.safe_load(TEMPLATE.read_text())
    assert m["deck_outline_cm"]["value"] == [45.5, 29.5]
    assert m["entry_height_cm"]["value"] == 6.5 and m["deck_thickness_cm"]["value"] == 2.0
    assert m["overall_height_cm"]["value"] == 8.5 and m["overall_height_cm"]["source"].startswith("derived")
    spec = B.make_spec(m)
    assert spec["deck_outline_m"] == {"value": [0.455, 0.295], "provenance": "measured"}
    # the one setback reading taken for all six by symmetry, the walls from the tape legs: derived, not measured
    assert spec["face_42"]["leg_setback_m"] == {"value": [0.014] * 6, "provenance": "derived"}
    assert spec["front_row_walls_m"]["provenance"] == "derived"
    assert spec["face_42"]["leg_width_mid_m"]["provenance"] == "derived"
    assert spec["overall_height_m"]["provenance"] == "derived"
    assert "pocket_ceiling_cm derived" in B.build(m)["not_ready"]
    # the walls agree with the derived mid width
    w = m["front_row_walls_cm"]["value"]
    assert w[2] - w[1] == pytest.approx(m["face_42"]["leg_width_mid_cm"]["value"])
    assert w[1] + w[2] == pytest.approx(m["deck_outline_cm"]["value"][0])


def test_a_derived_source_is_told_apart_and_keeps_the_report_not_ready():
    m = measured()
    m["front_row_walls_cm"]["source"] = "derived: symmetry"
    m["fork_trial"] = {"value": None, "source": None}  # the walls' corridor reports its provenance without a trial
    out = B.build(m)
    assert out["spec"]["front_row_walls_m"]["provenance"] == "derived"
    assert out["measured_complete"] is False
    assert "front_row_walls_cm derived" in out["not_ready"]
    # derived walls are not taped: C's fit stays an estimate
    assert out["lateral"]["walls_provenance"] == "derived"


def test_the_pocket_ceiling_may_be_the_front_rim_at_depth_zero():
    m = measured(pocket_ceiling_cm=[6.2, 0.0])
    out = B.build(m)
    assert out["vertical"]["pocket_ceiling_depth_m"] == 0.0 and out["vertical"]["ceiling_m"] == pytest.approx(0.062)
    for bad in ([6.2, -1.0], [0.0, 0.0], [6.2, None], [6.2, False]):
        with pytest.raises(ValueError):
            B.validate(measured(pocket_ceiling_cm=bad))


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
    # 42 face: gap 190 - 46 (mid width 4.6 from the walls is the widest) = 144 mm; (144 - 55) / 2 = 44.5 mm (no trial:
    # the walls' corridor gives the same 44.5 mm, the face gap kept beside it)
    out = B.build(measured(fork_trial=None))
    assert out["lateral"]["face_gap"]["opening_gap_m"] == pytest.approx(0.144)
    assert out["lateral"]["clearance_per_side_m"] == pytest.approx(0.0445)
    # template: widest is the 4.5 cm top width -> (145 - 55) / 2 = 45 mm
    assert B.build(template())["lateral"]["clearance_per_side_m"] == pytest.approx(0.045)
    # 30 face: (120 - 35 - 55) / 2 = 15 mm
    assert B.build(template(), entry_face="30")["lateral"]["clearance_per_side_m"] == pytest.approx(0.015)


def test_the_recognition_fork_fit_still_refuses_it_and_the_tool_reports_that_without_changing_it():
    lat = B.build(measured(), **OP)["lateral"]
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


def test_budget_without_a_trial_takes_the_face_gap_over_the_insertion():
    # the tracking lateral measured at the tips holds the SLAM's (row 12b; Codex P8a-2b round 5 P2): 20 mm total
    errors = {"slam_lateral_m": 0.010, "tracking_lateral_m": 0.020, "heading_deg": 1.0, "stop_m": 0.01}
    out = B.build(measured(fork_trial=None), errors=errors, place_yaw_deg=2.0, place_along_m=0.0)
    budget = out["budget"]
    assert out["longitudinal"]["feasible"] is True
    # walls 44.5 - 20 - the tips' 190 mm (180 + the 10 mm stop error) to the face x tan(1 + 2 deg) (round 6 P1,
    # round 7 P2-1) - the maximum reach x tan(1 + 2 deg): the lever C's no-trial fit takes (Codex walls round 2 P2-2),
    # 190 mm + (the outer blade corner 122.5 mm + the 44.5 mm bound) x sin 3 deg
    reach = 0.19 + (0.1225 + 0.0445) * math.sin(math.radians(3.0))
    tan3 = math.tan(math.radians(3.0))
    assert budget["place_lateral_tol_m"] == pytest.approx(0.0445 - 0.020 - 0.19 * tan3 - reach * tan3)
    assert budget["clearance_source"] == "walls" and budget["lever_m"] == pytest.approx(reach)
    assert budget["place_yaw_tol_deg"] == 2.0
    assert budget["current"] == {"place_tol_m": 0.10, "place_tol_deg": 5.0, "corridor_half_m": 0.10}
    assert budget["feasible"] is True


def test_budget_without_measured_errors_names_what_is_missing():
    budget = B.build(measured())["budget"]
    assert budget["place_lateral_tol_m"] is None
    # the distance to the front-face plane needs the error along the insertion too (round 7 P2-1)
    assert budget["missing"] == ["tracking_lateral_m", "heading_deg", "stop_m"]
    rear = B.build(measured(), error_reference="rear_axle")["budget"]
    assert rear["missing"] == ["slam_lateral_m", "tracking_lateral_m", "heading_deg", "stop_m", "slam_along_m"]
    assert budget["feasible"] is None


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
    src = tmp_path / "m.yaml"
    src.write_text(yaml.safe_dump(template()))
    assert B.main(["--measurements", str(src), "--write-spec", str(out), "--json", str(tmp_path / "r.json")]) == 0
    spec = yaml.safe_load(out.read_text())
    assert spec["kind"] == "bundled_toy"
    assert spec["entry_height_m"]["provenance"] == "estimate"
    assert "estimate" in spec["note"]


def test_template_asks_for_the_side_face_shape_the_walls_the_ceiling_and_the_trial():
    for key in ("side_faces", "front_row_walls_cm", "pocket_ceiling_cm", "fork_trial"):
        assert template()[key] == {"value": None, "source": None}, key
    assert "pocket_sections" not in template()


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


def test_measured_blades_use_the_smaller_clearance_of_the_two():
    # face-only (no sections): openings centred at +-0.095 m, gap 0.144 m: left [0.023, 0.167], right [-0.167, -0.023]
    lat = B.build(measured(fork_trial=None), blades=[(0.097, 0.055), (-0.094, 0.058)])["lateral"]
    # left blade [0.0695, 0.1245] -> 0.0465 inboard / 0.0425 outboard
    # right blade [-0.123, -0.065] -> 0.044 outboard / 0.042 inboard
    assert lat["face_gap"]["per_blade_m"] == [pytest.approx([0.0465, 0.0425]), pytest.approx([0.044, 0.042])]
    assert lat["clearance_per_side_m"] == pytest.approx(0.042)
    assert lat["blades_provenance"] == "measured" and lat["source"] == "walls"


def test_the_30_face_takes_one_or_three_setbacks():
    m = measured()
    m["face_30"]["leg_setback_cm"] = {"value": [1.0, 1.2, 0.9], "source": "caliper"}
    assert B.validate(m)["face_30"]["leg_setback_cm"]["value"] == [1.0, 1.2, 0.9]
    m["face_30"]["leg_setback_cm"] = {"value": [1.0], "source": "caliper"}
    assert B.validate(m)["face_30"]["leg_setback_cm"]["value"] == [1.0]
    m["face_30"]["leg_setback_cm"] = {"value": [1.0, 1.2], "source": "caliper"}
    with pytest.raises(ValueError, match="1 or 3"):
        B.validate(m)


def test_without_measured_blades_the_symmetric_spacing_is_assumed_and_labelled():
    lat = B.build(measured())["lateral"]
    assert lat["blades_provenance"] == "assumed"


def test_a_blade_outside_its_opening_leaves_no_budget():
    blades = [(0.150, 0.055), (-0.095, 0.055)]
    assert B.build(measured(fork_trial=None), blades=blades)["lateral"]["clearance_per_side_m"] < 0
    zero = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.0, "stop_m": 0.0}
    budget = B.build(measured(fork_trial=None), blades=blades, errors=zero, place_yaw_deg=0.0)["budget"]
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
        B.build(measured(), blades=BLADES, errors=errors, **kwargs)


STILL = {"heading_deg": 0.0}


def test_the_errors_along_the_insertion_must_fit_between_the_lift_minimum_and_the_forward_limit():
    # 42 entry: depth 0.30, target 0.18; lift only past depth / 2 = 0.15 (the proxy); forward limit min(0.346, 0.30).
    # The error along the insertion is stop + SLAM along + the placement along the insertion (Codex plan r12 5); no
    # yaw here (STILL), so the blade corners do not swing. A rear-axle stop residual takes the SLAM error apart (a
    # stop measured at the tips holds it, Codex P8a-2b round 4 P2-3)
    rear = {"error_reference": "rear_axle", "axle_to_tip": 1.29}
    lon = B.build(measured(), errors={"stop_m": 0.02, "slam_along_m": 0.01, **STILL}, place_along_m=0.0, place_yaw_deg=0.0, **rear)["longitudinal"]
    assert lon["target_m"] == pytest.approx(0.18)
    assert lon["min_before_lift_m"] == pytest.approx(0.15) and lon["max_forward_m"] == pytest.approx(0.30)
    assert lon["error_m"] == pytest.approx(0.03)
    assert lon["feasible"] is True and lon["stop_margin_m"] == pytest.approx(0.0)
    short = B.build(measured(), errors={"stop_m": 0.02, "slam_along_m": 0.011, **STILL}, place_along_m=0.0,
                    place_yaw_deg=0.0, **rear)["longitudinal"]
    assert short["feasible"] is False and short["reason"] == "short_of_lift_minimum"
    placed = B.build(measured(), errors={"stop_m": 0.02, "slam_along_m": 0.0, **STILL}, place_along_m=0.011,
                     place_yaw_deg=0.0, **rear)["longitudinal"]
    assert placed["feasible"] is False and placed["reason"] == "short_of_lift_minimum"
    # without a placement figure the tool gives the placement tolerance along the insertion that is left
    left = B.build(measured(), errors={"stop_m": 0.01, "slam_along_m": 0.005, **STILL}, place_yaw_deg=0.0, **rear)["longitudinal"]
    assert left["place_along_tol_m"] == pytest.approx(0.015) and left["feasible"] is True
    # the yaw swings the blade corners along the insertion too: without the heading it is not judged
    assert B.build(measured(), **rear)["longitudinal"]["missing"] == ["stop_m", "slam_along_m", "heading_deg"]
    assert B.build(measured())["longitudinal"]["missing"] == ["stop_m", "heading_deg"]


def test_a_measured_blade_top_replaces_the_model_value():
    v = B.build(measured(), blade_top_m=0.058)["vertical"]
    assert v["blade_top_m"] == pytest.approx(0.058) and v["blade_top_provenance"] == "measured"
    assert v["fits"] is False  # entry 6.2 cm - 5.8 cm = 4 mm < 5 mm


# --- P8a-2b: the front row walls, the lowest ceiling and the fork trial (docs/design/2026-12-04-p8a2b-...) -------------
BLADES = [(0.095, 0.055), (-0.095, 0.055)]
TOP = 0.0525
# the operating configuration: the measured forks, the entry lift and its tolerance, and the prior bounds the depth
# line was drawn from (row 10b)
OP = {"blades": BLADES, "blade_top_m": TOP, "lift_height_m": 0.0, "lift_tol_m": 0.003, "along_prior_m": 0.03,
      "yaw_prior_deg": 3.0}
ERR = {"slam_lateral_m": 0.010, "tracking_lateral_m": 0.020, "heading_deg": 1.0, "stop_m": 0.01, "slam_along_m": 0.0}


def test_the_old_pocket_sections_key_is_refused_and_names_its_replacement():
    m = measured()
    m["pocket_sections"] = {"value": None, "source": None}
    with pytest.raises(ValueError, match="front_row_walls_cm"):
        B.validate(m)


@pytest.mark.parametrize("walls", [[4.3, 23.3, 18.7, 37.7], [4.3, 18.7, 23.3], [4.3, 4.3, 23.3, 37.7]])
def test_the_front_row_walls_are_four_increasing_positions(walls):
    with pytest.raises(ValueError, match="front_row_walls_cm"):
        B.validate(measured(front_row_walls_cm=walls))


def test_the_mid_leg_width_comes_from_the_walls_when_not_measured_itself():
    spec = B.make_spec(measured())
    assert spec["face_42"]["leg_width_mid_m"] == {"value": pytest.approx(0.046), "provenance": "measured",
                                                  "from": "front_row_walls"}
    m = measured()
    m["face_42"]["leg_width_mid_cm"] = {"value": 4.4, "source": "caliper"}  # measured itself: kept
    assert B.make_spec(m)["face_42"]["leg_width_mid_m"] == {"value": 0.044, "provenance": "measured"}
    assert B.make_spec(template())["face_42"]["leg_width_mid_m"]["provenance"] == "unmeasured"


def test_the_lowest_pocket_ceiling_counts_over_the_whole_depth():
    v = B.build(measured(pocket_ceiling_cm=[5.6, 15.0]), **OP)["vertical"]
    assert v["ceiling_m"] == pytest.approx(0.056) and v["fits"] is False and v["reason"] == "entry_too_low"
    # a reading above the entry height: the lower of the two is used, nothing refused
    v = B.build(measured(pocket_ceiling_cm=[7.0, 15.0]), **OP)["vertical"]
    assert v["ceiling_m"] == pytest.approx(0.062) and v["fits"] is True
    assert v["pocket_ceiling_depth_m"] == pytest.approx(0.15)


def test_the_fork_trial_sets_the_clearance():
    lat = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **OP)["lateral"]
    assert lat["source"] == "fork_trial"
    # the smallest of eight moves (44.5 mm) less the ruler's 2 mm; symmetric blades, so m_eff = m
    assert lat["clearance_per_side_m"] == pytest.approx(0.0425)
    fit = lat["fork_trial"]
    assert fit["m_m"] == pytest.approx(0.0425) and fit["d_c_m"] == pytest.approx(0.0)
    assert fit["usable_depth_m"] == pytest.approx(0.223 - 0.0005 - 0.002)
    assert fit["pallet_id"] == "P1" and len(fit["fork_sha12"]) == 12 and fit["not_ready"] == []


def test_without_a_trial_the_walls_stand_in_and_say_so():
    lat = B.build(measured(fork_trial=None), **OP)["lateral"]
    assert lat["source"] == "walls" and lat["fork_trial"] is None
    assert lat["walls_provenance"] == "measured" and lat["warnings"] == ["fork_trial_nominal"]
    est = B.build(template(), **OP)["lateral"]
    assert est["walls_provenance"] == "estimate" and est["warnings"] == ["fork_trial_nominal", "fork_fit_estimated"]
    assert B.build(template(), entry_face="30", **OP)["lateral"]["source"] == "face_only"


def test_a_malformed_fork_trial_is_refused():
    t = trial_value()
    del t["faces"]["B"]
    with pytest.raises(ValueError, match="fork_trial"):
        B.validate(measured(fork_trial=t))


def test_the_depth_line_from_the_prior_bounds():
    d = B.build(measured(), **OP)["depth_line"]
    # target 0.18 + along prior 0.03 + (the outermost corner 0.1225 + the face gap's clearance, the largest lateral
    # offset the gate lets through before a trial -- Codex P8a-2b round 5 P1) x sin 3 deg, + 4 mm, drawn at the next
    # whole millimetre (rounded up: a line drawn short would refuse its own exact bound, Codex r1 P3)
    raw = 220.411 + 1000 * d["lateral_bound_m"] * math.sin(math.radians(3.0))
    # with a trial, its m_eff (42.5 mm) bounds the offset the gate lets through (Codex P8a-2b round 6 P3)
    assert d["lateral_bound_m"] == pytest.approx(0.0425) and d["depth_line_raw_mm"] == pytest.approx(raw, abs=1e-3)
    assert d["depth_line_mm"] == math.ceil(raw)
    assert d["along_error_prior_m"] == 0.03 and d["yaw_prior_deg"] == 3.0
    none = B.build(measured(), **{**OP, "along_prior_m": None})["depth_line"]
    assert none["depth_line_mm"] is None and none["missing"] == ["along_error_prior_m"]


def test_errors_past_the_prior_bounds_make_the_depth_line_stale():
    out = B.build(measured(), errors={**ERR, "heading_deg": 2.0}, place_yaw_deg=2.0, **OP)  # 4 deg > the 3 deg prior
    assert out["depth_line"]["stale"] is True and "depth_line_stale" in out["not_ready"]
    ok = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **OP)
    assert ok["depth_line"]["stale"] is False


@pytest.mark.parametrize(("change", "reason"), [
    (lambda t: t["faces"]["A"].update(fit="stuck"), "fork_trial stuck:A"),
    (lambda t: t.update(lift_height_m=0.02), "fork_trial lift_height"),
    (lambda t: t["fork"].update(y_m=[0.100, -0.095]), "fork_trial fork_changed"),
    (lambda t: t.update(depth_line_mm=210.0), "fork_trial depth_short"),
])
def test_a_trial_that_does_not_hold_names_why(change, reason):
    t = trial_value()
    change(t)
    out = B.build(measured(fork_trial=t), errors=ERR, place_yaw_deg=2.0, **OP)
    assert reason in out["not_ready"] and out["ready"] is False


def test_entering_the_30_face_is_untried():
    out = B.build(measured(), entry_face="30", errors=ERR, place_yaw_deg=2.0, **OP)
    assert "face_30_untried" in out["not_ready"]


def test_budget_uses_m_eff_and_the_trial_depth_line():
    out = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **OP)
    budget, lon = out["budget"], out["longitudinal"]
    # the tips stand the insertion plus its error -- the stop and the placement tolerance left -- inside the face
    # (round 7 P2-1)
    tip = 0.18 + lon["error_m"] + lon["place_along_tol_m"]
    # m_eff 42.5 - 20 (the tip lateral) - (180 mm to the face + 223 mm) x tan(1 + 2 deg) (the operating check's form)
    assert budget["place_lateral_tol_m"] == pytest.approx(0.0425 - 0.020 - (tip + 0.223) * math.tan(math.radians(3.0)),
                                                          abs=1e-7)
    assert budget["lever_m"] == pytest.approx(0.223) and budget["clearance_source"] == "fork_trial"
    assert budget["feasible"] is True


def test_budget_that_leaves_nothing_is_infeasible_not_negative_tolerance():
    errors = {**ERR, "tracking_lateral_m": 0.050}
    budget = B.build(measured(), errors=errors, place_yaw_deg=2.0, **OP)["budget"]
    assert budget["feasible"] is False and budget["place_lateral_tol_m"] is None and budget["shortfall_m"] > 0


def test_ready_needs_the_entry_shape_walls_ceiling_a_holding_trial_and_a_budget():
    est = B.build(template(), errors=ERR, place_yaw_deg=2.0, **OP)
    assert est["ready"] is False
    for item in ("entry_height_m estimate", "front_row_walls_cm estimate", "pocket_ceiling_cm unmeasured",
                 "fork_trial missing"):
        assert item in est["not_ready"], item
    assumed = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **{**OP, "blades": None, "blade_top_m": None})
    assert "blades assumed" in assumed["not_ready"] and "blade_top model" in assumed["not_ready"]
    assert "fork_trial fork_unknown" in assumed["not_ready"]
    no_budget = B.build(measured(), **OP)
    assert no_budget["not_ready"] == ["budget missing tracking_lateral_m, heading_deg, stop_m",
                                      "longitudinal missing stop_m, heading_deg",
                                      "fork_trial depth_unknown"]
    ok = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **OP)
    assert ok["ready"] is True and ok["not_ready"] == []


def test_the_recognitions_spec_keys_are_unchanged():
    """The real-recognition session's spec_from_model reads these; P8a-2b only adds a 'from' to a computed mid width."""
    spec = B.make_spec(measured())
    for face in ("face_42", "face_30"):
        assert set(spec[face]) == {"leg_width_top_m", "leg_width_bottom_m", "leg_width_mid_m", "leg_spacing_m",
                                   "leg_setback_m"}
    for key in ("deck_outline_m", "deck_thickness_m", "entry_height_m"):
        assert set(spec[key]) == {"value", "provenance"}



# --- Codex P8a-2b round 1 ---------------------------------------------------------------------------------------------
def test_a_combined_yaw_out_of_range_is_refused():
    """P1-2: heading 89 + placement 89 passed each angle check; tan of their 178 deg sum is negative."""
    with pytest.raises(ValueError, match="heading_deg"):
        B.build(measured(), errors={**ERR, "heading_deg": 40.0}, place_yaw_deg=10.0, **OP)


def test_without_the_prior_bounds_it_is_not_ready():
    """P2-1: the depth line the trial was drawn to is unchecked without the prior bounds."""
    out = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **{**OP, "along_prior_m": None, "yaw_prior_deg": None})
    assert out["ready"] is False and "depth_line missing along_error_prior_m, yaw_prior_deg" in out["not_ready"]


def test_a_depth_line_past_the_forward_limit_cannot_be_drawn():
    """P2-1: an along prior of 160 mm puts the line at 350 mm, past the pallet's 300 mm depth (the forward limit)."""
    out = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **{**OP, "along_prior_m": 0.16})
    assert out["depth_line"]["unreachable"] is True and "depth_line_unreachable" in out["not_ready"]


def test_the_ceiling_is_held_against_the_highest_top_the_lift_range_allows():
    """P2-2: blade top 52.5 mm at the homed bottom, entry lift 6 mm +- 6 mm: 64.5 mm against a 58 mm ceiling."""
    out = B.build(measured(pocket_ceiling_cm=[5.8, 15.0]), errors=ERR, place_yaw_deg=2.0,
                  **{**OP, "lift_height_m": 0.006, "lift_tol_m": 0.006})
    v = out["vertical"]
    assert v["operating_top_m"] == pytest.approx(0.0645) and v["fits"] is False
    assert "vertical entry_too_low" in out["not_ready"]


def test_the_shallowest_blade_under_the_yaw_must_reach_the_lift_minimum():
    """P2-3: target 180, along error 30, so the centre is at exactly 150 = depth/2; 1 deg swings the shallow corner
    0.1225 x sin 1 deg = 2.1 mm shallower."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 1.0, "stop_m": 0.03, "slam_along_m": 0.0}
    lon = B.build(measured(), errors=errors, place_yaw_deg=0.0, place_along_m=0.0, **OP)["longitudinal"]
    assert lon["feasible"] is False and lon["reason"] == "short_of_lift_minimum"
    lon0 = B.build(measured(), errors={**errors, "heading_deg": 0.0}, place_yaw_deg=0.0, place_along_m=0.0,
                   **OP)["longitudinal"]
    assert lon0["feasible"] is True


def test_the_reported_tolerance_passes_the_operating_check_it_came_from():
    """P2-4: computed on the raw m_eff (42.5006 mm), not one rounded up to 42.501 mm."""
    t = trial_value()
    for f in ("A", "B"):
        t["faces"][f]["moves_mm"] = [44.5006, 44.6, 44.6, 44.6] if f == "A" else [44.6, 44.6, 44.6, 44.6]
    out = B.build(measured(fork_trial=t), errors=ERR, place_yaw_deg=2.0, **OP)
    tol = out["budget"]["place_lateral_tol_m"]
    from forklift_core.live import fork_trial as ft

    fit = ft.judge(ft.parse(t), blades=BLADES, top_m=TOP, lift_height_m=0.0, lift_tol_m=0.003, max_reach_m=0.2,
                   required_line_m=0.223, forward_limit_m=0.3)
    assert ft.lateral_fits(fit, offset_m=tol, yaw_deg=ERR["heading_deg"] + 2.0, budget_m=ERR["tracking_lateral_m"])


def test_a_trial_stuck_before_its_moves_reads_and_is_not_ready():
    """P2-5: the sheet stops at a stuck face; the model tool reports it rather than refusing the file."""
    t = trial_value()
    t["faces"]["A"] = {"fit": "stuck", "moves_mm": None, "retreat_mm": None}
    out = B.build(measured(fork_trial=t), errors=ERR, place_yaw_deg=2.0, **OP)
    assert "fork_trial stuck:A" in out["not_ready"] and out["lateral"]["source"] == "walls"
    assert out["lateral"]["fork_trial"]["m_eff_m"] is None


def test_the_budget_takes_m_eff_with_the_trial_centre_off():
    """P3: a right blade 60 mm wide puts the trial centre 5 mm right (d_c -5 mm): m 12, m_eff 7 mm."""
    blades = [(0.095, 0.040), (-0.095, 0.060)]
    t = trial_value(fork={"y_m": [0.095, -0.095], "width_m": [0.040, 0.060], "top_m": TOP},
                    faces={f: {"fit": "in", "moves_mm": [14.0] * 4, "retreat_mm": [0.5, 0.5]} for f in "AB"})
    errors = {**ERR, "slam_lateral_m": 0.001, "tracking_lateral_m": 0.001, "heading_deg": 0.1}
    out = B.build(measured(fork_trial=t), errors=errors, place_yaw_deg=0.1, **{**OP, "blades": blades})
    budget, lon = out["budget"], out["longitudinal"]
    tip = 0.18 + lon["error_m"] + lon["place_along_tol_m"]
    assert budget["place_lateral_tol_m"] == pytest.approx(0.007 - 0.001 - (tip + 0.223) * math.tan(math.radians(0.2)),
                                                          abs=1e-7)


def test_the_yawed_axle_carries_the_blade_tips_shallower_before_the_lift():
    """Codex P8a-2b round 2 P2-1: a pose yawed 3 deg about the rear axle brings tips 1.29 m ahead back by
    1.29 x (1 - cos 3 deg) = 1.77 mm; with the centre 1.6 mm above depth/2 after the corner swing it falls short."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 3.0, "slam_along_m": 0.0}
    corner = 0.095 + 0.055 / 2
    y = math.radians(3.0)
    swing = corner * math.sin(y)
    couple = 0.0425 * math.sin(y)  # the trial's m_eff turned into depth (round 5 P1, round 6 P3)
    # leaves 1.6 mm above the lift minimum without the axle term
    stop = 0.180 - (0.150 + 0.0016 + swing + couple) / math.cos(y)
    out = B.build(measured(), errors={**errors, "stop_m": stop}, place_yaw_deg=0.0, place_along_m=0.0,
                  axle_to_tip=1.29, error_reference="rear_axle", **OP)
    lon = out["longitudinal"]
    assert lon["axle_yaw_shortening_m"] == pytest.approx(1.29 * (1 - math.cos(math.radians(3.0))), abs=1e-6)
    assert lon["feasible"] is False and lon["reason"] == "short_of_lift_minimum"
    near = B.build(measured(), errors={**errors, "stop_m": stop}, place_yaw_deg=0.0, place_along_m=0.0,
                   axle_to_tip=0.0, error_reference="rear_axle", **OP)["longitudinal"]
    assert near["feasible"] is True
    # row 12b measures the stop at the blade tips (external reference): the yaw's pull-back is already in it
    tip = B.build(measured(), errors={**errors, "stop_m": stop}, place_yaw_deg=0.0, place_along_m=0.0,
                  axle_to_tip=1.29, **OP)["longitudinal"]
    assert tip["error_reference"] == "fork_tip" and tip["axle_yaw_shortening_m"] == 0.0 and tip["feasible"] is True


def test_a_trial_drawn_shorter_than_todays_line_is_not_ready():
    """Codex P8a-2b round 2 P2-2: the yaw prior raised from 3 to 4 deg asks for a longer line than the 221 mm the
    trial was drawn to; the old trial no longer verifies that depth."""
    out = B.build(measured(), errors=ERR, place_yaw_deg=2.0, **{**OP, "yaw_prior_deg": 4.0})
    assert out["depth_line"]["depth_line_mm"] > 221.0
    assert "fork_trial depth_line_short" in out["not_ready"]


def test_a_trial_line_past_the_forward_limit_is_not_ready():
    """Codex P8a-2b round 2 P2-2: a recorded line of 351 mm lies past the 300 mm the blades can reach in this
    pallet; such a trial was not drawn on this pallet and fork."""
    out = B.build(measured(fork_trial=trial_value(depth_line_mm=351.0)), errors=ERR, place_yaw_deg=2.0, **OP)
    assert "fork_trial depth_line_unreachable" in out["not_ready"]


def test_the_pallets_placement_yaw_projects_the_tips_onto_its_own_axis():
    """Codex P8a-2b round 4 P2-1: truck yaw 0, the pallet yawed 5 deg on its tape, target 180, stop 19 mm: along the
    pallet's axis the shallow corner is 161 cos 5 - 122.5 sin 5 = 149.71 mm, under the 150 mm minimum."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.0, "stop_m": 0.019,
              "slam_along_m": 0.0}
    lon = B.build(measured(), errors=errors, place_yaw_deg=5.0, place_along_m=0.0, **OP)["longitudinal"]
    assert lon["feasible"] is False and lon["reason"] == "short_of_lift_minimum"


def test_a_stop_error_measured_at_the_tips_already_holds_the_slam_error():
    """Codex P8a-2b round 4 P2-3: row 12b runs on the real SLAM and measures the tips against an external reference:
    24 mm there already holds the SLAM's 7 mm, so it is not added again; a rear-axle stop residual is."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.0, "stop_m": 0.024,
              "slam_along_m": 0.007}
    tip = B.build(measured(), errors=errors, place_yaw_deg=0.0, place_along_m=0.0, **OP)["longitudinal"]
    assert tip["feasible"] is True and tip["error_m"] == pytest.approx(0.024) and tip["slam_along_in_stop"] is True
    axle = B.build(measured(), errors=errors, place_yaw_deg=0.0, place_along_m=0.0, axle_to_tip=0.0,
                   error_reference="rear_axle", **OP)["longitudinal"]
    assert axle["feasible"] is False and axle["error_m"] == pytest.approx(0.031)
    no_slam = B.build(measured(), errors={k: v for k, v in errors.items() if k != "slam_along_m"},
                      place_yaw_deg=0.0, place_along_m=0.0, **OP)["longitudinal"]
    assert no_slam["feasible"] is True


def _m_eff_trial():
    t = trial_value()
    for f in ("A", "B"):
        t["faces"][f]["moves_mm"] = [44.5] * 4  # m 42.5 mm, symmetric forks: m_eff 42.5 mm
    return t


def test_a_lateral_offset_the_gate_allows_turns_into_depth_through_the_yaw():
    """Codex P8a-2b round 5 P1: the lateral gate lets an offset up to m_eff through; with the placement yaw that
    offset moves the blade corners along the pallet's axis by offset x sin(yaw), deeper on one side and shallower on
    the other -- both depth bounds and the operating reach carry it."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.0, "stop_m": 0.010}
    out = B.build(measured(fork_trial=_m_eff_trial()), errors=errors, place_yaw_deg=3.0, place_along_m=0.0, **OP)
    lon = out["longitudinal"]
    y = math.radians(3.0)
    # the trial's m_eff (42.5 mm): the gate holds |offset| + budget within it (round 6 P3; the face gap only without one)
    lat = 0.0425
    assert lon["lateral_bound_m"] == pytest.approx(lat)
    assert lon["lateral_depth_coupling_m"] == pytest.approx(lat * math.sin(y), abs=1e-6)
    corner = 0.095 + 0.055 / 2
    short = (0.180 - 0.010) * math.cos(y) - corner * math.sin(y) - lat * math.sin(y) - 0.150
    past = 0.300 - (0.180 + 0.010 + corner * math.sin(y) + lat * math.sin(y))
    assert lon["stop_margin_m"] == pytest.approx(min(short, past), abs=1e-6)
    reach = out["lateral"]["fork_trial"]["max_reach_m"]
    assert reach == pytest.approx(0.180 + 0.010 + (corner + lat) * math.sin(y), abs=1e-6)


def test_a_lateral_error_measured_at_the_tips_already_holds_the_slam_error():
    """Codex P8a-2b round 5 P2: row 12b's external lateral at the tips (30 mm) holds the run's SLAM lateral (15 mm):
    taken once, m_eff 42.5 mm leaves 12.5 mm for the placement; a tracking residual takes the SLAM apart."""
    errors = {"slam_lateral_m": 0.015, "tracking_lateral_m": 0.030, "heading_deg": 0.0, "stop_m": 0.010}
    tip = B.build(measured(fork_trial=_m_eff_trial()), errors=errors, place_yaw_deg=0.0, place_along_m=0.0, **OP)
    assert tip["budget"]["feasible"] is True
    assert tip["budget"]["place_lateral_tol_m"] == pytest.approx(0.0125)
    assert tip["budget"]["slam_lateral_in_tracking"] is True
    axle = B.build(measured(fork_trial=_m_eff_trial()), errors={**errors, "slam_along_m": 0.0}, place_yaw_deg=0.0,
                   place_along_m=0.0, error_reference="rear_axle", axle_to_tip=0.0, **OP)
    assert axle["budget"]["feasible"] is False
    no_slam = B.build(measured(fork_trial=_m_eff_trial()), errors={k: v for k, v in errors.items()
                                                                   if k != "slam_lateral_m"},
                      place_yaw_deg=0.0, place_along_m=0.0, **OP)
    assert no_slam["budget"]["feasible"] is True


def _trial_with_m(moves_mm, depth_line_mm=223.0):
    t = trial_value(depth_line_mm=depth_line_mm)
    for f in ("A", "B"):
        t["faces"][f]["moves_mm"] = [moves_mm] * 4
    return t


def test_the_lateral_budget_carries_the_measured_point_to_the_front_face_plane():
    """Codex P8a-2b round 6 P1: the gate reads offsets at the pallet's front-face plane. A rear-axle error 1.11 m
    behind that plane, yawed 1 deg, is 19.4 mm off there -- more than an m_eff of 12 mm -- and a tip error taken
    180 mm inside, yawed 2 deg, is 6.3 mm off at the face."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 1.0, "stop_m": 0.0,
              "slam_along_m": 0.0}
    axle = B.build(measured(fork_trial=_trial_with_m(14.0)), errors=errors, place_yaw_deg=0.0, place_along_m=0.0,
                   axle_to_tip=1.29, error_reference="rear_axle", **OP)["budget"]
    assert axle["terms_m"]["to_face_m"] == pytest.approx(1.398 * math.tan(math.radians(1.0)), abs=1e-6)
    assert axle["feasible"] is False
    tip = B.build(measured(fork_trial=_trial_with_m(14.0)), errors={**errors, "heading_deg": 2.0},
                  place_yaw_deg=0.0, place_along_m=0.0, **OP)["budget"]
    assert tip["terms_m"]["to_face_m"] == pytest.approx(0.18 * math.tan(math.radians(2.0)), abs=1e-6)


def test_after_the_trial_the_line_is_drawn_with_the_lateral_bound_in_use():
    """Codex P8a-2b round 6 P2: a trial m_eff of 52 mm (more than the 44.5 mm face gap) lets a larger offset through,
    so the line to redraw grows with it; a trial drawn at the face gap's line is short."""
    out = B.build(measured(fork_trial=_trial_with_m(54.0, depth_line_mm=221.0)), errors=ERR, place_yaw_deg=2.0, **OP)
    d = out["depth_line"]
    assert d["lateral_bound_m"] == pytest.approx(0.052)
    raw = 220.411 + 1000 * 0.052 * math.sin(math.radians(3.0))
    assert d["depth_line_raw_mm"] == pytest.approx(raw, abs=1e-3) and d["depth_line_mm"] == math.ceil(raw)
    assert "fork_trial depth_line_short" in out["not_ready"]


def test_the_distance_to_the_front_face_takes_the_error_along_the_insertion():
    """Codex P8a-2b round 7 P2-1: tips that stop 20 mm past the 180 mm target are 200 mm inside the face, so a 3 deg
    yaw carries their lateral 200 mm x tan 3 deg there, not 180; a rear axle that stopped 20 mm short is 20 mm
    further behind it."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 3.0, "stop_m": 0.02,
              "slam_along_m": 0.0}
    tip = B.build(measured(fork_trial=_trial_with_m(14.0)), errors=errors, place_yaw_deg=0.0, place_along_m=0.0,
                  **OP)["budget"]
    assert tip["terms_m"]["to_face_m"] == pytest.approx(0.20 * math.tan(math.radians(3.0)), abs=1e-6)
    axle = B.build(measured(fork_trial=_trial_with_m(14.0)), errors=errors, place_yaw_deg=0.0, place_along_m=0.0,
                   axle_to_tip=1.29, error_reference="rear_axle", **OP)["budget"]
    # the axle starts the insertion 1.29 + 0.10 m (the approach gap) behind the face and the gate holds on every
    # insertion send from there (round 8 P2): the farther of that and the stop's 1.13 m
    # ... and the 20 mm along error on the start too: a face that far off moves the start with it (round 10 P2-2)
    assert axle["terms_m"]["to_face_m"] == pytest.approx((1.29 + 0.10 + 0.008 + 0.02) * math.tan(math.radians(3.0)),
                                                          abs=1e-6)


def test_the_distance_to_the_front_face_covers_the_whole_gated_insertion():
    """Codex P8a-2b round 8 P2: the insertion gate holds on every send from the approach pose, where the axle stands
    axle-to-tip + the approach gap behind the face. With 0.5 deg and m_eff 12 mm the rear-axle budget taken at the
    stop's 1.11 m was ready while the insertion's start was not."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.5, "stop_m": 0.0,
              "slam_along_m": 0.0}
    out = B.build(measured(fork_trial=_trial_with_m(14.0)), errors=errors, place_yaw_deg=0.0, place_along_m=0.0,
                  axle_to_tip=1.29, error_reference="rear_axle", **OP)
    b = out["budget"]
    assert b["to_face_distance_m"] == pytest.approx(1.398)
    assert b["feasible"] is False
    # tips: the farther of the stop inside the face and a start gap in front of it (given here larger than 180 mm)
    tip = B.build(measured(fork_trial=_trial_with_m(14.0)), errors=errors, place_yaw_deg=0.0, place_along_m=0.0,
                  approach_gap=0.30, **OP)["budget"]
    assert tip["to_face_distance_m"] == pytest.approx(0.308)
    with pytest.raises(ValueError):
        B.build(measured(), approach_gap=-0.1)


def test_the_insertion_start_takes_the_approach_arrival_tolerance():
    """Codex P8a-2b round 9 P2: the approach tracker counts a pose 8 mm short as arrived and the mission inserts from
    there, so the axle may start 1.398 m behind the face. At 0.5 deg an m_eff of 14.1 mm holds the nominal 1.39 m
    (14.08 mm) but not the 1.398 m start (14.15 mm)."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.5, "stop_m": 0.0,
              "slam_along_m": 0.0}
    kw = dict(errors=errors, place_yaw_deg=0.0, place_along_m=0.0, axle_to_tip=1.29, error_reference="rear_axle",
              **OP)
    out = B.build(measured(fork_trial=_trial_with_m(16.1)), **kw)
    assert out["lateral"]["clearance_per_side_m"] == pytest.approx(0.0141)
    assert out["budget"]["feasible"] is False
    assert B.build(measured(fork_trial=_trial_with_m(16.1)), approach_arrive=0.0, **kw)["budget"]["feasible"] is True
    with pytest.raises(ValueError):
        B.build(measured(), approach_arrive=-0.001)


def test_the_arrival_tolerance_is_the_mission_cores_tracker_tolerance():
    """APPROACH_ARRIVE_M copies the mission core's non-observe tracker tolerance; a change there must show here."""
    import forklift_core.mission.core as core

    with open(core.__file__, encoding="utf-8") as f:
        src = f.read()
    assert f'0.03 if name == "observe" else {B.APPROACH_ARRIVE_M}' in " ".join(src.split())


def test_the_insertion_start_moves_with_the_placement_along_the_insertion():
    """Codex P8a-2b round 10 P2-2: a face 20 mm farther than registered puts the start 20 mm farther from it too.
    At 0.5 deg an m_eff of 14.2 mm holds the 1.398 m start (14.15 mm) but not the 1.418 m one (14.32 mm)."""
    errors = {"slam_lateral_m": 0.0, "tracking_lateral_m": 0.0, "heading_deg": 0.5, "stop_m": 0.0,
              "slam_along_m": 0.0}
    kw = dict(errors=errors, place_yaw_deg=0.0, axle_to_tip=1.29, error_reference="rear_axle", **OP)
    far = B.build(measured(fork_trial=_trial_with_m(16.2)), place_along_m=0.02, **kw)["budget"]
    assert far["to_face_distance_m"] == pytest.approx(1.418) and far["feasible"] is False
    assert B.build(measured(fork_trial=_trial_with_m(16.2)), place_along_m=0.0, **kw)["budget"]["feasible"] is True


def test_the_start_check_reports_whether_the_trackers_arrival_tolerance_fits():
    """Codex P8a-2b round 10 P2-1: the approach tracker counts a pose within 8 mm and 0.02 rad as arrived; P5b's
    first insertion send judges that actual pose with lateral_fits. The tool reports the arrival yaw the budget leaves
    there, so the team sees before the run whether the tracker's tolerance alone would pass. The tracker's yaw is the
    SLAM's estimate, so its heading error comes off the room too (round 11 P2-3)."""
    errors = {"slam_lateral_m": 0.002, "tracking_lateral_m": 0.0, "heading_deg": 0.5, "stop_m": 0.0,
              "slam_along_m": 0.0, "slam_heading_deg": 0.1}
    out = B.build(measured(fork_trial=_trial_with_m(54.0, depth_line_mm=221.0)), errors=errors, place_yaw_deg=0.0,
                  place_along_m=0.0, axle_to_tip=1.29, error_reference="rear_axle", **OP)
    b = out["budget"]
    sc = b["start_check"]
    assert sc["tracker_position_tol_m"] == 0.008 and sc["tracker_yaw_tol_rad"] == 0.02
    d = 1.29 + 0.10 + 0.008
    room = 0.052 - 0.002 - 0.008 - b["place_lateral_tol_m"]
    lever = b["lever_m"]
    assert sc["distance_m"] == pytest.approx(d) and sc["place_lateral_basis"] == "budget_left"
    assert sc["arrival_yaw_room_rad"] == pytest.approx(math.atan(room / (d + lever)) - math.radians(0.1), abs=1e-6)
    assert sc["tracker_tolerance_fits"] is (sc["arrival_yaw_room_rad"] >= 0.02)
    for drop in ("slam_lateral_m", "slam_heading_deg"):
        no = B.build(measured(fork_trial=_trial_with_m(54.0, depth_line_mm=221.0)),
                     errors={k: v for k, v in errors.items() if k != drop}, place_yaw_deg=0.0,
                     place_along_m=0.0, **OP)["budget"]
        assert no["start_check"]["missing"] == [drop]


def test_the_start_check_takes_the_placement_yaw_either_way():
    """Codex P8a-2b round 11 P2-1: a placement yaw of -1 deg narrows the arrival room as +1 deg does."""
    errors = {"slam_lateral_m": 0.002, "tracking_lateral_m": 0.0, "heading_deg": 0.2, "stop_m": 0.0,
              "slam_along_m": 0.0, "slam_heading_deg": 0.0}
    kw = dict(errors=errors, place_along_m=0.0, place_lateral_m=0.002, **OP)
    t = _trial_with_m(54.0, depth_line_mm=230.0)
    plus = B.build(measured(fork_trial=t), place_yaw_deg=1.0, **kw)["budget"]["start_check"]
    minus = B.build(measured(fork_trial=t), place_yaw_deg=-1.0, **kw)["budget"]["start_check"]
    assert minus["arrival_yaw_room_rad"] == pytest.approx(plus["arrival_yaw_room_rad"])


def test_an_adopted_placement_lateral_binds_the_start_room():
    """Codex P8a-2b round 11 P2-2: D7 adopts a placement lateral tolerance; the start room is computed with that
    value, not with whatever the budget left, and an adopted value over what is left is infeasible."""
    errors = {"slam_lateral_m": 0.002, "tracking_lateral_m": 0.0, "heading_deg": 0.2, "stop_m": 0.0,
              "slam_along_m": 0.0, "slam_heading_deg": 0.0}
    t = _trial_with_m(54.0, depth_line_mm=230.0)
    kw = dict(errors=errors, place_yaw_deg=0.0, place_along_m=0.0, **OP)
    free = B.build(measured(fork_trial=t), **kw)["budget"]
    adopted = B.build(measured(fork_trial=t), place_lateral_m=0.005, **kw)["budget"]
    assert adopted["start_check"]["place_lateral_basis"] == "adopted"
    assert adopted["place_lateral_adopted_m"] == 0.005 and adopted["feasible"] is True
    d, lever = adopted["start_check"]["distance_m"], adopted["lever_m"]
    room = 0.052 - 0.002 - 0.008 - 0.005
    assert adopted["start_check"]["arrival_yaw_room_rad"] == pytest.approx(math.atan(room / (d + lever)), abs=1e-6)
    over = B.build(measured(fork_trial=t), place_lateral_m=free["place_lateral_tol_m"] + 0.001, **kw)["budget"]
    assert over["feasible"] is False and over["reason"] == "place_lateral_over_budget"
    with pytest.raises(ValueError):
        B.build(measured(), place_lateral_m=-0.001)


def test_the_arrival_yaw_tolerance_is_the_mission_cores_approach_tracker_tolerance():
    import forklift_core.mission.core as core

    with open(core.__file__, encoding="utf-8") as f:
        src = " ".join(f.read().split())
    assert f'else 0.03 if name == "return_home" else {B.APPROACH_ARRIVE_YAW_RAD}' in src


# --- pocket walls estimate (lead 2026-12-06, user decision (b)) -------------------------------------------------------
INTAKE_PHOTO = "docs/validation/assets/2026-09-23-chassis-intake/01_chassis_and_pallet.jpg"


def test_the_front_row_walls_stand_in_as_an_estimate_with_its_basis_and_photo():
    """Until the team tapes item 11 (a), the walls are the 2026-10-16 tape legs (19 cm apart, 4.5 cm at the top, the
    widest) centred on the photo outline's 42 cm: [4.25, 18.75, 23.25, 37.75] cm from the deck's left edge."""
    spec = B.make_spec(template())
    assert spec["front_row_walls_m"] == {"value": pytest.approx([0.0425, 0.1875, 0.2325, 0.3775]),
                                         "provenance": "estimate"}
    basis = spec["estimate_basis"]["front_row_walls_m"]
    assert INTAKE_PHOTO in basis["photos"] and (B.REPO / INTAKE_PHOTO).is_file()
    assert "2026-10-16" in basis["basis"] and "centred" in basis["basis"] and "not read" in basis["basis"]
    # the estimate does not make up a measured mid leg
    assert spec["face_42"]["leg_width_mid_m"]["provenance"] == "unmeasured"


def test_the_estimated_walls_follow_the_deck_width_in_use():
    """Codex walls round 1 P1-1: a measured deck (42.5 cm) moves the estimated walls with it, the legs staying
    centred, so the blades' gaps do not shift."""
    m = template()
    m["deck_outline_cm"] = {"value": [42.5, 30.0], "source": "tape"}
    spec = B.make_spec(m)
    assert spec["front_row_walls_m"] == {"value": pytest.approx([0.045, 0.19, 0.235, 0.38]), "provenance": "estimate"}
    assert B.build(m)["lateral"]["clearance_per_side_m"] == pytest.approx(0.045)


def test_measured_walls_replace_the_estimate_and_drop_its_basis():
    spec = B.make_spec(measured())
    assert spec["front_row_walls_m"] == {"value": pytest.approx([0.043, 0.187, 0.233, 0.377]),
                                         "provenance": "measured"}
    assert "front_row_walls_m" not in spec["estimate_basis"]


def test_every_estimate_names_its_basis_and_photos():
    spec = B.make_spec(template())
    estimated = {k for k, v in spec.items() if isinstance(v, dict) and v.get("provenance") == "estimate"}
    assert estimated == set(spec["estimate_basis"])
    for k in estimated:
        assert spec["estimate_basis"][k]["photos"], k
        for p in spec["estimate_basis"][k]["photos"]:
            assert (B.REPO / p).is_file(), p


def test_estimated_walls_are_reported_not_ready_as_an_estimate_and_the_ceiling_stays_unmeasured():
    est = B.build(template(), errors=ERR, place_yaw_deg=2.0, **OP)
    assert "front_row_walls_cm estimate" in est["not_ready"]
    assert "front_row_walls_cm unmeasured" not in est["not_ready"]
    assert "pocket_ceiling_cm unmeasured" in est["not_ready"]


# --- Codex walls round 2 ---------------------------------------------------------------------------------------------
def test_a_wider_taped_mid_width_narrows_the_estimated_walls_and_the_corridor():
    """P1: a 5.5 cm mid-height width (item 6) is the widest: the estimated walls and the grid both take it."""
    m = template()
    m["face_42"]["leg_width_mid_cm"] = {"value": 5.5, "source": "tape"}
    spec = B.make_spec(m)
    assert spec["front_row_walls_m"]["value"] == pytest.approx([0.0475, 0.1825, 0.2375, 0.3725])
    # blades +-0.095, 55 mm: left [0.0675, 0.1225] against the pocket y [0.0275, 0.1625] -> 40 mm a side
    assert B.build(m)["lateral"]["clearance_per_side_m"] == pytest.approx(0.040)


def test_the_reachs_lateral_bound_is_the_corridor_without_a_trial():
    """P2-1: the bound the reach and the depth line take is the same corridor clearance the report gives."""
    m = measured(fork_trial=None)
    m["front_row_walls_cm"] = {"value": [3.3, 17.7, 22.3, 36.7], "source": "tape"}  # 10 mm left: 35 mm with mirror
    out = B.build(m, **OP)
    clear = out["lateral"]["clearance_per_side_m"]
    assert out["depth_line"]["lateral_bound_m"] == pytest.approx(clear)


def test_the_42_faces_assumed_blades_are_the_real_trucks_nominal_ones():
    """P3: a taped leg spacing other than 19 cm does not move the assumed blades."""
    m = template()
    m["face_42"]["leg_spacing_cm"] = {"value": 19.5, "source": "tape"}
    lat = B.build(m)["lateral"]
    assert lat["blades_m"] == [[0.095, 0.055], [-0.095, 0.055]] and lat["blades_provenance"] == "assumed"
    assert "fork_config_unmeasured" in lat["warnings"]


# --- Codex walls round 3 ---------------------------------------------------------------------------------------------
def test_the_reach_and_the_lever_hold_when_support_is_predicted_short():
    """P2-1: a support shortfall (30 mm stop error) still gives the maximum reach as the budget's lever."""
    errors = {"slam_lateral_m": 0.005, "tracking_lateral_m": 0.005, "heading_deg": 1.0, "stop_m": 0.03,
              "slam_along_m": 0.0}
    out = B.build(measured(fork_trial=None), errors=errors, place_yaw_deg=2.0, place_along_m=0.0)
    assert out["longitudinal"]["feasible"] is False
    assert out["budget"]["lever_m"] > 0.18 + 0.03


def test_a_wall_reading_the_corridor_cannot_take_does_not_block_a_usable_trial():
    """P2-2: walls past the deck edge raise only where the nominal fit is needed."""
    m = measured()
    m["front_row_walls_cm"] = {"value": [4.3, 18.7, 23.3, 42.1], "source": "tape"}
    assert B.build(m, **OP)["lateral"]["source"] == "fork_trial"


def test_the_grid_takes_a_mid_width_derived_from_measured_walls():
    """P2-3: walls with a 5.5 cm middle leg (item 6 blank) size the rows behind with 5.5 cm too."""
    m = measured(fork_trial=None)
    m["front_row_walls_cm"] = {"value": [4.3, 18.25, 23.75, 37.7], "source": "tape"}
    spec = B.make_spec(m)
    assert spec["face_42"]["leg_width_mid_m"]["value"] == pytest.approx(0.055)
    assert B.widest_leg_m(spec) == pytest.approx(0.055)
    # left pocket from the grid: 0.21 - (0.21 - 0.19 + 0.0275) .. 0.21 - (0.21 - 0.0275) -> y [0.0275, 0.1625]
    assert B.build(m)["lateral"]["clearance_per_side_m"] == pytest.approx(0.040)


# --- Codex walls round 4 ---------------------------------------------------------------------------------------------
def test_a_support_shortfall_still_flags_a_stale_depth_line():
    """P2: the along error past the prior marks the line for redrawing even when support is predicted short."""
    errors = {"slam_lateral_m": 0.005, "tracking_lateral_m": 0.005, "heading_deg": 1.0, "stop_m": 0.03,
              "slam_along_m": 0.0}
    out = B.build(measured(fork_trial=None), errors=errors, place_yaw_deg=2.0, place_along_m=0.0,
                  **{**OP, "along_prior_m": 0.02})
    assert out["longitudinal"]["feasible"] is False
    assert out["depth_line"]["stale"] is True and "depth_line_stale" in out["not_ready"]


def test_the_grid_alone_binds_with_a_derived_mid_width_and_wider_blades():
    """Round 4 P3: blades 10 mm further out each; the walls (outer walls 1 cm further out) give 44.5 mm, the 5.5 cm
    grid (the derived mid width) 30 mm."""
    m = measured(fork_trial=None)
    m["front_row_walls_cm"] = {"value": [3.3, 18.25, 23.75, 38.7], "source": "tape"}
    blades = [(0.105, 0.055), (-0.105, 0.055)]
    lat = B.build(m, blades=blades)["lateral"]
    # walls alone: left pocket y [0.0275, 0.177], blade [0.0775, 0.1325] -> 44.5 mm; the grid's [0.0275, 0.1625] -> 30
    assert lat["clearance_per_side_m"] == pytest.approx(0.030)
