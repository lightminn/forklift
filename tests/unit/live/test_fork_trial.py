"""The fork fit trial (docs/design/2026-12-04-p8a2b-fork-trial-input.md 3): the real forks as the gauge -- the common
lateral clearance m, its reference shift d_c, the verified depth, the blades' maximum reach and the depth line, and
what makes the trial unusable."""

import math

import pytest

from forklift_core.live import fork_trial as ft

BLADES = [(0.095, 0.040), (-0.095, 0.040)]  # (y_m, width_m), left first
TOP = 0.0525


def trial(**over):
    t = {"pallet_id": "P1", "depth_line_mm": 312.0, "lift_height_m": 0.012,
         "fork": {"y_m": [0.095, -0.095], "width_m": [0.040, 0.040], "top_m": TOP},
         "faces": {"A": {"fit": "in", "moves_mm": [5.0, 5.5, 4.0, 4.5], "retreat_mm": [0.5, 1.0]},
                   "B": {"fit": "in", "moves_mm": [4.5, 5.0, 4.0, 4.0], "retreat_mm": [1.0, 0.5]}}}
    t.update(over)
    return t


KW = {"blades": BLADES, "top_m": TOP, "lift_height_m": 0.010, "lift_tol_m": 0.005, "max_reach_m": 0.300,
      "required_line_m": 0.310, "forward_limit_m": 0.346}


def test_common_clearance_verified_depth_and_reference_shift():
    r = ft.judge(ft.parse(trial()), **KW)
    assert r.m_m == pytest.approx(0.002)  # the smallest of eight (4.0 mm) less 2 mm
    assert r.d_c_m == pytest.approx(0.0)  # symmetric blades: the trial centre is the rear axle's
    assert r.m_eff_m == pytest.approx(0.002)
    assert r.usable_depth_m == pytest.approx(0.312 - 0.001 - 0.002)
    assert r.ready and r.not_ready == [] and r.pallet_id == "P1"
    assert len(r.fork_sha12) == 12


def test_an_offset_blade_pair_shifts_the_reference():
    blades = [(0.105, 0.040), (-0.085, 0.040)]  # 10 mm to the left
    t = trial(fork={"y_m": [0.105, -0.085], "width_m": [0.040, 0.040], "top_m": TOP})
    r = ft.judge(ft.parse(t), **{**KW, "blades": blades})
    assert r.d_c_m == pytest.approx(0.010)
    assert r.m_eff_m == pytest.approx(0.002 - 0.010)
    assert "m_eff_negative" in r.not_ready


def test_max_reach_uses_the_outermost_blade_corner():
    reach = ft.max_reach_m(0.300, along_error_m=0.010, yaw_max_deg=3.0, blades=BLADES, lateral_offset_m=0.0)
    assert reach == pytest.approx(0.310 + 0.115 * math.sin(math.radians(3.0)))
    assert ft.max_reach_m(0.300, along_error_m=0.010, yaw_max_deg=-3.0, blades=BLADES, lateral_offset_m=0.0) == pytest.approx(reach)
    assert ft.depth_line_mm(reach) == pytest.approx(reach * 1000 + 4.0)


@pytest.mark.parametrize("change,code", [
    (lambda t: t["faces"].pop("B"), "trial_invalid:faces"),
    (lambda t: t["faces"]["A"].update(moves_mm=[5.0, 5.5, 4.0]), "trial_invalid:A:moves_mm"),
    (lambda t: t["faces"]["A"].update(retreat_mm=[0.5]), "trial_invalid:A:retreat_mm"),
    (lambda t: t["faces"]["A"].update(fit="maybe"), "trial_invalid:A:fit"),
    (lambda t: t.pop("pallet_id"), "trial_invalid:keys"),
    (lambda t: t["fork"].pop("top_m"), "trial_invalid:fork"),
])
def test_a_malformed_trial_is_refused(change, code):
    t = trial()
    change(t)
    with pytest.raises(ft.ForkTrialRefused) as e:
        ft.parse(t)
    assert e.value.code == code


@pytest.mark.parametrize("change,reason", [
    (lambda t: t["faces"]["A"].update(moves_mm=[5.0, 7.5, 4.0, 4.5]), "trial_rotated:A:left"),
    (lambda t: t["faces"]["B"].update(retreat_mm=[2.5, 0.5]), "trial_retreat:B"),
    (lambda t: t["faces"]["B"].update(fit="stuck"), "stuck:B"),
    (lambda t: t["fork"].update(y_m=[0.098, -0.095]), "fork_changed"),  # the inner edge 3 mm nearer the leg
    (lambda t: t.update(lift_height_m=0.020), "lift_height"),
    (lambda t: t.update(depth_line_mm=302.0), "depth_short"),  # usable 0.299 < reach 0.300
])
def test_what_makes_a_trial_unusable(change, reason):
    t = trial()
    change(t)
    r = ft.judge(ft.parse(t), **KW)
    assert not r.ready and reason in r.not_ready


def test_without_a_lift_tolerance_the_height_is_unknown():
    r = ft.judge(ft.parse(trial()), **{**KW, "lift_tol_m": None})
    assert "lift_height_unknown" in r.not_ready


def test_a_small_fork_difference_is_taken_off_m_eff_edge_by_edge():
    """The trial's forks 0.2 mm off and 0.1 mm wider: the left blade's outer edge sits 0.25 mm further out now --
    the largest growth of the four edges towards the wall each faces -- and comes off m_eff (Codex P8a-2b r1 P1-1)."""
    t = trial(fork={"y_m": [0.0952, -0.0948], "width_m": [0.0401, 0.040], "top_m": 0.0526})
    r = ft.judge(ft.parse(t), **KW)
    assert "fork_changed" not in r.not_ready
    # in use (+-0.095, 0.040) against the trial's: left outer 0.115 vs 0.11525 (in by 0.25), left inner 0.075 vs
    # 0.07515 (out by 0.15), right inner -0.075 vs -0.0748 (in by 0.2), right outer -0.115 vs -0.1148 (out by 0.2)
    assert r.fork_growth_m == pytest.approx(0.0002)
    assert r.m_eff_m == pytest.approx(0.002 - abs(r.d_c_m) - 0.0002)


def test_operating_check_uses_m_eff():
    r = ft.judge(ft.parse(trial()), **KW)
    assert ft.lateral_fits(r, offset_m=0.0005, yaw_deg=0.05, budget_m=0.001)
    assert not ft.lateral_fits(r, offset_m=0.0005, yaw_deg=0.2, budget_m=0.001)  # 0.2 deg over 312 mm ~ 1.1 mm


def test_without_the_operating_lift_height_it_is_unknown():
    r = ft.judge(ft.parse(trial()), **{**KW, "lift_height_m": None})
    assert "lift_height_unknown" in r.not_ready and "lift_height" not in r.not_ready


def test_without_the_fork_configuration_in_use_the_binding_is_unknown():
    """No measured blades or top given: the trial cannot be bound to the forks in use (never read as the same)."""
    for kw in ({"blades": None}, {"top_m": None}):
        r = ft.judge(ft.parse(trial()), **{**KW, **kw})
        assert "fork_unknown" in r.not_ready and "fork_changed" not in r.not_ready



# --- Codex P8a-2b round 1 -------------------------------------------------------------------------------------------------
def test_a_change_the_fingerprint_rounds_away_still_comes_off_m_eff():
    """P1-1: trial blades +-94.51 mm, 54.51 wide; in use +-95.49, 55.49 -- the same fingerprint, but both outer edges
    1.47 mm further out."""
    t = trial(fork={"y_m": [0.09451, -0.09451], "width_m": [0.05451, 0.05451], "top_m": TOP},
              faces={"A": {"fit": "in", "moves_mm": [4.5, 4.5, 4.5, 4.5], "retreat_mm": [0.5, 0.5]},
                     "B": {"fit": "in", "moves_mm": [4.5, 4.5, 4.5, 4.5], "retreat_mm": [0.5, 0.5]}})
    now = [(0.09549, 0.05549), (-0.09549, 0.05549)]
    r = ft.judge(ft.parse(t), **{**KW, "blades": now})
    assert ft.fork_sha12(now, TOP) == r.fork_sha12
    assert r.fork_growth_m == pytest.approx(0.00147)
    assert r.m_eff_m == pytest.approx(0.0025 - 0.00147)


@pytest.mark.parametrize("fork", [{"y_m": [0.092, -0.095], "width_m": [0.040, 0.040], "top_m": TOP},
                                  {"y_m": [0.095, -0.095], "width_m": [0.040, 0.040], "top_m": TOP - 0.0015}])
def test_more_than_the_drift_bound_is_another_fork_configuration(fork):
    """An edge 3 mm further out than in the trial, or a top 1.5 mm higher: the trial no longer stands for it."""
    assert "fork_changed" in ft.judge(ft.parse(trial(fork=fork)), **KW).not_ready


def test_narrower_blades_take_nothing_off():
    t = trial(fork={"y_m": [0.095, -0.095], "width_m": [0.042, 0.042], "top_m": TOP})
    r = ft.judge(ft.parse(t), **KW)
    assert r.fork_growth_m == 0.0 and "fork_changed" not in r.not_ready


@pytest.mark.parametrize("shift", [0.003, -0.003])
def test_a_blade_top_moved_either_way_is_another_configuration(shift):
    """Codex P8a-2b round 2 P1-1: the trial's lateral clearance holds at the height it was felt at; a lower blade
    meets the pocket's walls or ribs lower down, so a top 3 mm lower is another configuration as one 3 mm higher."""
    t = trial(fork={"y_m": [0.095, -0.095], "width_m": [0.040, 0.040], "top_m": TOP + shift})
    assert "fork_changed" in ft.judge(ft.parse(t), **KW).not_ready


@pytest.mark.parametrize("yaw", [45.0, -45.0, 60.0, float("nan"), float("inf")])
def test_the_reach_refuses_a_yaw_outside_its_range(yaw):
    with pytest.raises(ValueError):
        ft.max_reach_m(0.300, along_error_m=0.010, yaw_max_deg=yaw, blades=BLADES, lateral_offset_m=0.0)


@pytest.mark.parametrize("kw", [{"yaw_deg": 89.0}, {"yaw_deg": 178.0}, {"yaw_deg": float("nan")},
                                {"offset_m": float("nan")}, {"budget_m": float("nan")}, {"budget_m": -0.001}])
def test_the_operating_check_refuses_what_it_cannot_judge(kw):
    """P1-2: tan of 178 deg is negative -- an out-of-range yaw would add clearance; NaN compares false either way."""
    r = ft.judge(ft.parse(trial()), **KW)
    assert not ft.lateral_fits(r, **{"offset_m": 0.0, "yaw_deg": 0.0, "budget_m": 0.0, **kw})


@pytest.mark.parametrize("kw", [{"max_reach_m": float("nan")}, {"lift_height_m": float("nan")},
                                {"lift_tol_m": float("inf")}, {"lift_tol_m": -0.001}, {"max_reach_m": -0.1}])
def test_judge_refuses_inputs_that_are_not_numbers_it_can_compare(kw):
    with pytest.raises(ValueError):
        ft.judge(ft.parse(trial()), **{**KW, **kw})


def test_an_offset_taken_elsewhere_is_carried_to_the_face_plane_first():
    """P1-3: the check's offset is the blades' at the pallet's front face; a pose at the rear axle (1.29 m behind the
    tips, 0.95 m behind the face) carries its yaw over that distance first."""
    assert ft.offset_at_face_m(0.0, yaw_deg=1.0, reference_to_face_m=0.95) == pytest.approx(
        0.95 * math.tan(math.radians(1.0)))
    assert ft.offset_at_face_m(0.003, yaw_deg=-1.0, reference_to_face_m=0.95) == pytest.approx(
        0.003 - 0.95 * math.tan(math.radians(1.0)))
    with pytest.raises(ValueError):
        ft.offset_at_face_m(0.0, yaw_deg=50.0, reference_to_face_m=0.95)


def test_a_face_recorded_stuck_needs_no_moves():
    """P2-5: the sheet stops at a stuck face -- no moves or retreats are taken; the trial still reads, as stuck."""
    t = trial()
    t["faces"]["A"] = {"fit": "stuck", "moves_mm": None, "retreat_mm": None}
    r = ft.judge(ft.parse(t), **KW)
    assert "stuck:A" in r.not_ready and r.m_m is None and r.m_eff_m is None and r.usable_depth_m is None


def test_a_face_that_went_in_needs_its_moves():
    t = trial()
    t["faces"]["A"]["moves_mm"] = None
    with pytest.raises(ft.ForkTrialRefused) as e:
        ft.parse(t)
    assert e.value.code == "trial_invalid:A:moves_mm"


def test_the_reach_takes_the_wider_blades_outer_corner():
    """P3: asymmetric blades -- the right blade 60 mm wide, its outer corner 125 mm out (the left's 115)."""
    blades = [(0.095, 0.040), (-0.095, 0.060)]
    assert ft.outer_corner_m(blades) == pytest.approx(0.125)
    assert ft.max_reach_m(0.300, along_error_m=0.0, yaw_max_deg=3.0, blades=blades, lateral_offset_m=0.0) == pytest.approx(
        0.300 + 0.125 * math.sin(math.radians(3.0)))


def test_the_operating_check_takes_m_eff_not_m_when_the_trial_centre_is_off():
    """P3: d_c = (0.115 + -0.125) / 2 = -5 mm; m 12 mm, m_eff 7 mm -- a 7.5 mm budget passes m but not m_eff."""
    blades = [(0.095, 0.040), (-0.095, 0.060)]
    t = trial(fork={"y_m": [0.095, -0.095], "width_m": [0.040, 0.060], "top_m": TOP},
              faces={f: {"fit": "in", "moves_mm": [14.0, 14.0, 14.0, 14.0], "retreat_mm": [0.5, 0.5]} for f in "AB"})
    r = ft.judge(ft.parse(t), **{**KW, "blades": blades})
    assert r.d_c_m == pytest.approx(-0.005) and r.m_eff_m == pytest.approx(0.007)
    assert ft.lateral_fits(r, offset_m=0.0, yaw_deg=0.0, budget_m=0.0065)
    assert not ft.lateral_fits(r, offset_m=0.0, yaw_deg=0.0, budget_m=0.0075)


@pytest.mark.parametrize("blades", [
    [(0.095, 0.040), (float("nan"), 0.055)],
    [(float("inf"), 0.040), (-0.095, 0.040)],
    [(0.095, 0.0), (-0.095, 0.040)],
    [(0.095, float("nan")), (-0.095, 0.040)],
    [(-0.095, 0.040), (0.095, 0.040)],  # right first
    [(0.010, 0.040), (-0.010, 0.040)],  # overlapping
    [(0.095, 0.040)],
])
def test_the_shared_functions_refuse_a_fork_configuration_that_is_not_one(blades):
    """Codex P8a-2b round 2 P1-2: max() keeps a finite value it saw and skips a NaN after it, so a NaN blade gave a
    finite reach and ready=True; every shared function checks the blades before using them."""
    with pytest.raises(ValueError):
        ft.max_reach_m(0.300, along_error_m=0.010, yaw_max_deg=3.0, blades=blades, lateral_offset_m=0.0)
    with pytest.raises(ValueError):
        ft.judge(ft.parse(trial()), **{**KW, "blades": blades})


def test_a_face_marked_stuck_leaves_no_clearance_even_with_its_numbers():
    """Codex P8a-2b round 2 P2-3: a stuck face with moves still written gave a positive m_eff the lateral check
    passed."""
    t = trial()
    t["faces"]["A"]["fit"] = "stuck"
    r = ft.judge(ft.parse(t), **KW)
    assert "stuck:A" in r.not_ready and r.m_eff_m is None and r.m_m is None and r.usable_depth_m is None
    assert not ft.lateral_fits(r, offset_m=0.0, yaw_deg=0.0, budget_m=0.0)


def test_the_lateral_check_needs_a_ready_trial():
    """Codex P8a-2b round 2 P2-3: fork_unknown (or any other not_ready) keeps m_eff for the report, but the operating
    check is closed."""
    t = trial(faces={f: {"fit": "in", "moves_mm": [14.0] * 4, "retreat_mm": [0.5, 0.5]} for f in "AB"})
    r = ft.judge(ft.parse(t), **{**KW, "blades": None, "top_m": None})
    assert "fork_unknown" in r.not_ready and r.m_eff_m and r.m_eff_m > 0
    assert not ft.lateral_fits(r, offset_m=0.0, yaw_deg=0.0, budget_m=0.0)
    assert ft.lateral_fits(ft.judge(ft.parse(t), **KW), offset_m=0.0, yaw_deg=0.0, budget_m=0.0)


def test_one_blade_moved_out_grows_by_that_blade_alone():
    """P3: only the left blade 1 mm further out: its outer edge grows 1 mm toward the left pocket's outer wall."""
    t = trial(fork={"y_m": [0.094, -0.095], "width_m": [0.040, 0.040], "top_m": TOP})
    r = ft.judge(ft.parse(t), **KW)
    assert r.fork_growth_m == pytest.approx(0.001) and "fork_changed" not in r.not_ready


@pytest.mark.parametrize("over,code", [({"required_line_m": 0.313}, "depth_line_short"),
                                       ({"forward_limit_m": 0.311}, "depth_line_unreachable"),
                                       ({"required_line_m": None}, "depth_line_unknown"),
                                       ({"forward_limit_m": None}, "depth_line_unknown")])
def test_the_shared_judgement_holds_the_trial_line_to_todays_line_and_the_forward_limit(over, code):
    """Codex P8a-2b round 3 P2-1: P5b asks lateral_fits alone, so the trial line checks belong in judge -- a 312 mm
    trial is short of a 313 mm line today, and cannot have been drawn past a 311 mm forward limit."""
    r = ft.judge(ft.parse(trial()), **{**KW, **over})
    assert code in r.not_ready and not ft.lateral_fits(r, offset_m=0.0, yaw_deg=0.0, budget_m=0.0)


def test_the_blade_height_in_use_is_held_to_the_trials_real_height():
    """Codex P8a-2b round 3 P2-3: trial top 52.5 mm lifted 3 mm (55.5 mm), now top 51.6 mm at 0 (51.6 mm): each
    difference alone passes (0.9 mm, 3 mm), the real height is 3.9 mm lower than the 3 mm tolerance."""
    t = trial(lift_height_m=0.003, fork={"y_m": [0.095, -0.095], "width_m": [0.040, 0.040], "top_m": 0.0525})
    r = ft.judge(ft.parse(t), **{**KW, "top_m": 0.0516, "lift_height_m": 0.0, "lift_tol_m": 0.003})
    assert "lift_height" in r.not_ready
    ok = ft.judge(ft.parse(t), **{**KW, "top_m": 0.0525, "lift_height_m": 0.003, "lift_tol_m": 0.003})
    assert "lift_height" not in ok.not_ready


def test_overlapping_blades_in_the_trial_file_are_refused_on_reading():
    """P3: the parser names the file's fork entry rather than leaving judge's ValueError."""
    t = trial(fork={"y_m": [0.010, -0.010], "width_m": [0.040, 0.040], "top_m": TOP})
    with pytest.raises(ft.ForkTrialRefused) as e:
        ft.parse(t)
    assert e.value.code == "trial_invalid:fork"


def test_the_reach_adds_the_lateral_offset_turned_into_depth_by_the_yaw():
    """Codex P8a-2b round 5 P1: a blade 20 mm off the pallet's centre line and a 3 deg yaw reach 20 x sin 3 deg
    deeper (or shallower) along the pallet's axis -- the gate can pass that offset, so the reach must hold it."""
    base = ft.max_reach_m(0.180, along_error_m=0.023, yaw_max_deg=3.0, blades=BLADES, lateral_offset_m=0.0)
    off = ft.max_reach_m(0.180, along_error_m=0.023, yaw_max_deg=3.0, blades=BLADES, lateral_offset_m=-0.020)
    assert off - base == pytest.approx(0.020 * math.sin(math.radians(3.0)))
    with pytest.raises(TypeError):
        ft.max_reach_m(0.180, along_error_m=0.023, yaw_max_deg=3.0, blades=BLADES)  # noqa -- required


# --- the nominal fit while no trial is taken (lead 2026-12-06) --------------------------------------------------------
# the bundled pallet's estimated 42 face walls (cm from the deck's left edge) on a 0.42 m deck, blades at +-0.095 m
WALLS = [0.0425, 0.1875, 0.2325, 0.3775]
BLADES_19 = [(0.095, 0.055), (-0.095, 0.055)]
GRID = (0.19, 0.045)  # the tape legs: centres 19 cm apart, 4.5 cm wide at the top


def test_the_nominal_fit_is_each_blades_smallest_gap_to_its_pocket_walls():
    r = ft.nominal_result(WALLS, deck_width_m=0.42, blades=BLADES_19, reach_m=0.18, walls_provenance="estimate", fork_provenance="measured", row_grid=GRID)
    # left pocket y 0.1675..0.0225, blade 0.0675..0.1225: 45 mm both sides; the right pocket mirrors it
    assert r.m_eff_m == pytest.approx(0.045) and r.m_m == pytest.approx(0.045) and r.d_c_m == 0.0
    assert r.ready and r.basis == "nominal" and r.depth_line_m == pytest.approx(0.18)
    assert ft.fit_warnings(r) == ["fork_trial_nominal", "fork_fit_estimated"]
    assert ft.lateral_fits(r, offset_m=0.02, yaw_deg=2.0, budget_m=0.01)
    assert not ft.lateral_fits(r, offset_m=0.04, yaw_deg=2.0, budget_m=0.01)


def test_measured_walls_drop_the_estimate_warning_but_keep_the_nominal_one():
    r = ft.nominal_result(WALLS, deck_width_m=0.42, blades=BLADES_19, reach_m=0.18, walls_provenance="measured", fork_provenance="measured", row_grid=GRID)
    assert ft.fit_warnings(r) == ["fork_trial_nominal"]


def test_an_off_centre_blade_takes_its_tighter_side():
    blades = [(0.105, 0.055), (-0.095, 0.055)]  # the left blade 10 mm out: 35 mm to the outer wall
    r = ft.nominal_result(WALLS, deck_width_m=0.42, blades=blades, reach_m=0.18, walls_provenance="estimate", fork_provenance="measured", row_grid=GRID)
    assert r.m_eff_m == pytest.approx(0.035)


def test_blades_set_for_another_pallet_do_not_fit_and_are_refused():
    """A physical judgement on the measured legs: the EPAL spacing (0.3725 m) puts both blades into the outer legs."""
    blades = [(0.18625, 0.055), (-0.18625, 0.055)]
    r = ft.nominal_result(WALLS, deck_width_m=0.42, blades=blades, reach_m=0.18, walls_provenance="estimate", fork_provenance="measured", row_grid=GRID)
    assert not r.ready and "m_eff_negative" in r.not_ready
    assert not ft.lateral_fits(r, offset_m=0.0, yaw_deg=0.0, budget_m=0.0)


@pytest.mark.parametrize("bad", [dict(walls_m=[0.0425, 0.1875, 0.2325]), dict(walls_m=[0.0425, 0.2325, 0.1875, 0.3775]),
                                 dict(walls_m=[0.0425, 0.1875, 0.2325, 0.45]), dict(deck_width_m=0.0),
                                 dict(reach_m=float("nan")), dict(walls_provenance="guess"),
                                 dict(row_grid=None), dict(row_grid=(0.19, -0.01))])
def test_the_nominal_fit_refuses_inputs_it_cannot_judge(bad):
    kw = dict(walls_m=WALLS, deck_width_m=0.42, blades=BLADES_19, reach_m=0.18, walls_provenance="estimate", fork_provenance="measured", row_grid=GRID)
    kw.update(bad)
    with pytest.raises(ValueError):
        ft.nominal_result(**kw)


def test_a_judged_trial_carries_no_nominal_warning():
    assert ft.FitResult("P1", 0.04, 0.0, 0.04, 0.2, 0.22, "x", []).basis == "trial"
    assert ft.fit_warnings(ft.FitResult("P1", 0.04, 0.0, 0.04, 0.2, 0.22, "x", [])) == []


# --- the real truck's nominal fork configuration (lead 2026-12-06) ----------------------------------------------------
def test_the_real_forks_nominal_configuration_is_the_bundled_42_face_one_with_its_source():
    cfg = ft.NOMINAL_REAL_FORK
    assert cfg["blades"] == ((0.095, 0.055), (-0.095, 0.055)) and cfg["top_m"] == 0.0525
    for words in ("fork trial design", "42", "55-380 mm"):
        assert words in cfg["source"], words


def test_unmeasured_forks_add_their_warning_to_the_nominal_fit():
    r = ft.nominal_result(WALLS, deck_width_m=0.42, blades=ft.NOMINAL_REAL_FORK["blades"], reach_m=0.18,
                          walls_provenance="estimate", fork_provenance="nominal", row_grid=GRID)
    assert r.m_eff_m == pytest.approx(0.045)
    assert ft.fit_warnings(r) == ["fork_trial_nominal", "fork_fit_estimated", "fork_config_unmeasured"]
    measured = ft.nominal_result(WALLS, deck_width_m=0.42, blades=BLADES_19, reach_m=0.18,
                                 walls_provenance="measured", fork_provenance="measured", row_grid=GRID)
    assert ft.fit_warnings(measured) == ["fork_trial_nominal"]
    with pytest.raises(ValueError):
        ft.nominal_result(WALLS, deck_width_m=0.42, blades=BLADES_19, reach_m=0.18, walls_provenance="measured",
                          fork_provenance="guess", row_grid=GRID)


# --- Codex walls round 1 P1-2: the far face and the rows behind ------------------------------------------------------
def test_walls_measured_on_one_face_also_bound_the_mirrored_face():
    """Recognition does not tell the two 42 faces apart: walls shifted 10 mm left on the face measured are 10 mm right
    on the other, and the corridor keeps both."""
    shifted = [0.0325, 0.1775, 0.2225, 0.3675]
    blades = [(0.105, 0.055), (-0.085, 0.055)]
    r = ft.nominal_result(shifted, deck_width_m=0.42, blades=blades, reach_m=0.18, walls_provenance="measured",
                          fork_provenance="measured", row_grid=GRID)
    corridor = ft.nominal_corridor_m(shifted, deck_width_m=0.42, row_grid=GRID)
    mirror = [0.42 - v for v in reversed(shifted)]
    assert corridor[0] >= max(shifted[0], mirror[0]) and corridor[1] <= min(shifted[1], mirror[1])
    # face as measured: left blade 35 mm from the... mirrored face takes 15 mm off
    alone = min((0.105 - 0.0275) - (0.21 - shifted[1]), (0.21 - shifted[0]) - (0.105 + 0.0275),
                (-0.085 - 0.0275) - (0.21 - shifted[3]), (0.21 - shifted[2]) - (-0.085 + 0.0275))
    assert r.m_eff_m < alone - 1e-9


def test_the_rows_behind_follow_the_tape_leg_grid_around_the_front_rows_middle_leg():
    """Walls measured wider than the tape legs at the face do not widen the rows the blades reach behind it."""
    wide = [0.0400, 0.1900, 0.2300, 0.3800]  # a 4 cm middle leg and outer walls 2.5 mm further out
    corridor = ft.nominal_corridor_m(wide, deck_width_m=0.42, row_grid=GRID)
    assert corridor == pytest.approx([0.0425, 0.1875, 0.2325, 0.3775])


# --- Codex walls round 2 ---------------------------------------------------------------------------------------------
def test_the_corridor_takes_the_rows_behind_in_both_orientations():
    """P1 (round 3 P3: a case the walls' mirror alone does not cover): a front row 5 mm off centre with 42.5 mm legs at
    mid height; the 45 mm grid seen from the far face is centred at 0.205 m and is tighter than both wall sets."""
    off = [0.04625, 0.19375, 0.23625, 0.38375]
    corridor = ft.nominal_corridor_m(off, deck_width_m=0.42, row_grid=GRID)
    mirror = [0.42 - v for v in reversed(off)]
    grid_far = [0.205 - 0.19 + 0.0225, 0.205 - 0.0225, 0.205 + 0.0225, 0.205 + 0.19 - 0.0225]
    assert grid_far[1] < min(off[1], mirror[1]) - 1e-9  # the case: only the far grid binds this wall
    assert corridor[1] == pytest.approx(grid_far[1]) and corridor[2] >= grid_far[2] - 1e-12
