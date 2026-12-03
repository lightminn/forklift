"""The per-job lift plan (docs/plans/2026-12-03-lift-height-surfaces.md 2.1-2.2): pick and drop surface heights in,
the lift targets, rise margins and refusals out. Floor jobs (0, 0) keep today's constants exactly."""
from __future__ import annotations

import math

import pytest

from forklift_core.mission.lift_plan import (
    FLOOR_LIFT_TIME_S,
    LiftGeometry,
    LiftPlanRefused,
    PocketBand,
    SagModel,
    plan_lift,
    sag_m,
    stage_timing,
)

GEOMETRY = LiftGeometry(blade_bottom_m=0.0275, blade_top_m=0.0525, stroke_m=0.28, end_margin_m=0.01)
EPAL6 = PocketBand(floor_m=0.022, ceiling_m=0.100)
T11_06 = PocketBand(floor_m=0.015, ceiling_m=0.060)
SIM_SAG = SagModel(carriage_kg=1.6, stiffness_n_per_m=4000.0)
EPAL6_KG = 4.93
T11_KG = 2.49


def plan(pick, drop, band=EPAL6, load_kg=EPAL6_KG, sag=SIM_SAG, base_carry=0.20):
    return plan_lift(pick, drop, geometry=GEOMETRY, band=band, load_kg=load_kg, sag=sag, base_carry_m=base_carry)


def test_sag_follows_the_carriage_and_the_load():
    assert sag_m(0.0, SIM_SAG) == pytest.approx(1.6 * 9.81 / 4000.0)
    assert sag_m(EPAL6_KG, SIM_SAG) == pytest.approx((1.6 + 4.93) * 9.81 / 4000.0)
    assert sag_m(T11_KG, None) == 0.0  # the real truck is position controlled: no sag term


def test_a_floor_job_is_todays_constants():
    p = plan(0.0, 0.0)
    assert p.floor
    assert p.carry_command_m == 0.20
    assert p.pick_command_m == 0.0 and p.drop_command_m == 0.0


def test_conveyor_to_conveyor_at_0_14_carries_at_the_stroke_end():
    p = plan(0.14, 0.14)
    assert not p.floor
    assert p.carry_command_m == pytest.approx(0.27)
    assert p.pick_command_m == pytest.approx(0.14 + sag_m(0.0, SIM_SAG))
    assert p.drop_command_m == pytest.approx(0.14 + sag_m(0.0, SIM_SAG))
    # rise over the pick surface: carry - sag(m) - (s + c - t0)
    assert p.rise_pick_m == pytest.approx(0.27 - sag_m(EPAL6_KG, SIM_SAG) - (0.14 + 0.100 - 0.0525))
    assert p.rise_pick_m >= 0.065


def test_floor_to_rack_lifts_once_to_what_the_drop_needs():
    p = plan(0.0, 0.14)
    need = 0.14 + (0.100 - 0.0525) + sag_m(EPAL6_KG, SIM_SAG) + 0.065
    assert p.carry_command_m == pytest.approx(need)
    assert p.pick_command_m == 0.0
    # the command and the loaded joint height it settles at are different numbers (EPAL 6: 0.268515 / 0.252500)
    assert p.carry_command_m == pytest.approx(0.268515, abs=1e-6)
    assert p.carry_joint_m == pytest.approx(0.252500, abs=1e-6)


def test_raised_to_floor_carries_pick_plus_the_base_height_capped_by_the_stroke():
    p = plan(0.05, 0.0)
    assert p.carry_command_m == pytest.approx(0.25)


@pytest.mark.parametrize("band, load, limit", [
    (EPAL6, EPAL6_KG, 0.27 - (1.6 + 4.93) * 9.81 / 4000.0 - (0.100 - 0.0525) - 0.065),
    (T11_06, T11_KG, 0.27 - (1.6 + 2.49) * 9.81 / 4000.0 - (0.060 - 0.0525) - 0.065),
])
def test_the_highest_surface_is_where_the_rise_margin_runs_out(band, load, limit):
    ok = plan(limit - 0.0005, limit - 0.0005, band=band, load_kg=load)
    assert ok.rise_pick_m >= 0.065
    with pytest.raises(LiftPlanRefused) as e:
        plan(limit + 0.0005, 0.0, band=band, load_kg=load)
    assert e.value.reason == "surface_too_high"
    assert e.value.detail["surface"] == "pick"
    assert e.value.detail["max_surface_m"] == pytest.approx(limit)
    with pytest.raises(LiftPlanRefused) as e:
        plan(0.0, limit + 0.0005, band=band, load_kg=load)
    assert e.value.reason == "surface_too_high" and e.value.detail["surface"] == "drop"


@pytest.mark.parametrize("pick, drop", [(-0.01, 0.0), (0.0, math.nan), (math.inf, 0.0)])
def test_a_negative_or_non_finite_surface_is_invalid(pick, drop):
    with pytest.raises(LiftPlanRefused) as e:
        plan(pick, drop)
    assert e.value.reason == "surface_invalid"


def test_a_pick_command_beyond_the_stroke_end_is_refused_before_the_rise_check():
    with pytest.raises(LiftPlanRefused) as e:
        plan(0.27, 0.0, band=T11_06, load_kg=0.0)
    assert e.value.reason == "lift_target_exceeds_stroke"


def test_the_real_truck_has_no_sag_term():
    p = plan(0.10, 0.10, band=T11_06, load_kg=T11_KG, sag=None)
    assert p.pick_command_m == 0.10 and p.drop_command_m == 0.10
    assert p.sag_empty_m == 0.0 and p.sag_loaded_m == 0.0


def test_the_plan_is_frozen_and_carries_its_inputs():
    p = plan(0.14, 0.0)
    assert (p.pick_m, p.drop_m) == (0.14, 0.0)
    with pytest.raises(Exception):
        p.pick_m = 0.0  # type: ignore[misc]


def test_stage_timing_for_raised_stages():
    t = stage_timing(0.07, 0.06)
    assert t.verdict_start_s == pytest.approx(0.07 / 0.06 + 1.17)
    assert t.verdict_limit_s == pytest.approx(0.07 / 0.06 + 1.17 + 3.0)
    assert t.motion_limit_s == pytest.approx(0.07 / 0.06 + 3.0)
    assert FLOOR_LIFT_TIME_S == 4.5  # the floor keeps its constant branch, not the formula (4.503 s at 0.20)
    with pytest.raises(ValueError):
        stage_timing(0.07, 0.0)
