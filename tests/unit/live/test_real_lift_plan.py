"""17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 1.2-1.3): the real run's lift plan for a job whose pallet
stands on a raised surface and is put on the floor."""
import pytest

from forklift_core.live import real_lift_plan as rlp

BLADES = (0.0275, 0.0525)  # dls08_measured fork_collision bottom / top at lift 0


def c11(*rows):
    return {"hold": [dict(r) for r in rows]}


def plan(pick, drop=0.0, *, travel=0.25, rate=0.02):
    return rlp.plan_for(pick_m=pick, drop_m=drop, blades=BLADES, travel_max_m=travel, entry_height_m=0.065,
                        base_carry_m=0.20, load_kg=1.0, lift_rate_mps=rate)


def test_a_floor_job_has_no_plan_and_no_warning():
    p = plan(0.0)
    assert p.plan is None and p.warnings == [] and p.record is None


def test_a_conveyor_pick_freezes_its_targets_and_warns_what_is_unproven():
    p = plan(0.13)
    assert (p.plan.pick_command_m, p.plan.drop_command_m) == (0.13, 0.0)
    assert p.plan.carry_command_m == pytest.approx(0.24)
    assert p.record["pick_m"] == 0.13 and p.record["carry_command_m"] == pytest.approx(0.24)
    (w,) = p.warnings
    assert w["kind"] == "raised_surface_real" and w["carry_command_m"] == pytest.approx(0.24)
    assert {"d5_floor_based", "no_s9a_tip_test", "conveyor_sweep_assumed"} <= set(w["unproven"])


def test_a_surface_above_what_the_lift_reaches_is_refused():
    with pytest.raises(rlp.RealLiftRefused) as e:
        plan(0.20)
    assert e.value.reasons == ["lift_plan:surface_too_high"]


def test_putting_on_a_raised_surface_is_taken_with_the_switch_on_alone(monkeypatch):
    assert plan(0.13, 0.13).plan.drop_command_m == pytest.approx(0.13)
    monkeypatch.setattr(rlp, "RAISED_DROP", False)
    with pytest.raises(rlp.RealLiftRefused) as e:
        plan(0.13, 0.13)
    assert e.value.reasons == ["lift_plan:raised_drop_real_later"]


def test_the_carry_height_needs_a_c11_row_whose_reading_followed_the_tape_that_high():
    """Lead 2026-12-08: STATE.lift_m is a single-turn reading of an unmeasured gearing; a carry above the highest C11
    row whose reading matched the tape (no wrap) is refused by the operating judgement."""
    p = plan(0.13).plan
    bad = ["precondition:C11:lift:carry_unproven"]
    assert rlp.carry_refusal(p, c11({"raised_cm": 24.5, "state_lift_m": 0.246})) == []
    assert rlp.carry_refusal(p, c11({"raised_cm": 20.0, "state_lift_m": 0.201})) == bad
    assert rlp.carry_refusal(p, c11({"raised_cm": 24.5, "state_lift_m": 0.09})) == bad  # wrapped: left the tape
    assert rlp.carry_refusal(p, c11({"raised_cm": 24.5})) == bad  # no reading written down
    assert rlp.carry_refusal(p, None) == bad
    assert rlp.carry_refusal(p, c11({"raised_cm": 20.0, "state_lift_m": 0.2},
                                    {"raised_cm": 23.6, "state_lift_m": 0.237})) == bad  # 0.236 m proven, under 0.24
    # Codex impl r1 P1-2: a row is good to the lower of tape and reading -- 23.6 cm read as 0.227 proves no 0.24
    assert rlp.carry_refusal(p, c11({"raised_cm": 23.6, "state_lift_m": 0.227})) == bad
    assert rlp.carry_refusal(p, c11({"raised_cm": 24.5, "state_lift_m": 0.239})) == bad  # read under the carry
    assert rlp.carry_refusal(p, c11({"raised_cm": 24.5, "state_lift_m": 0.241})) == []
    assert rlp.carry_refusal(None, None) == []  # a floor job: nothing to prove


def test_a_host_lift_rate_above_the_board_is_named_in_the_warning():
    (w,) = plan(0.13, rate=0.06).warnings
    assert "lift_rate_above_board" in w["unproven"]
    assert "lift_rate_above_board" not in plan(0.13).warnings[0]["unproven"]


def test_an_unproven_carry_comes_with_what_to_do_about_it():
    """Lead 2026-12-08: the refusal is shown with its remedy -- a C11 hold row taped at 24.5 cm with its STATE reading,
    or the pallet registered on the floor. The refusal comes before the console starts, so the hint travels with the
    precheck record and the run's end row."""
    (h,) = rlp.refusal_hints(["precondition:C11:lift:missing", "precondition:C11:lift:carry_unproven"])
    assert h["reason"] == "precondition:C11:lift:carry_unproven"
    assert "24.5" in h["text"] and "state_lift_m" in h["text"] and "surface_m: 0" in h["text"]
    assert rlp.refusal_hints([]) == [] and rlp.refusal_hints(["lift_plan:surface_too_high"]) == []


# ---------------------------------------------------------------- docs/plans/2026-12-29-drop-height.md
def by_time(pick, drop, *, top=0.252):
    return rlp.plan_for(pick_m=pick, drop_m=drop, blades=BLADES, travel_max_m=0.25, entry_height_m=0.065, base_carry_m=0.20,
                        load_kg=1.0, lift_rate_mps=0.02, top_m=top, sure_m=top / 1.15)


def test_a_drop_the_reckoned_height_is_not_sure_to_clear_is_carried_at_the_very_top():
    assert by_time(0.0, 0.10).plan == plan(0.0, 0.10).plan  # as before
    for drop in (0.15, 0.162, 0.20, 0.222):
        p = by_time(0.0, drop)
        assert p.plan.carry_command_m == 0.252 and p.plan.drop_command_m == pytest.approx(drop) and not p.plan.floor
        # the pallet's underside over the platform
        assert p.plan.carry_command_m - p.plan.contact_offset_m - drop >= 0.0174
        assert p.record["carry_command_m"] == 0.252
    with pytest.raises(rlp.RealLiftRefused) as e:
        by_time(0.0, 0.223)
    assert e.value.reasons == ["lift_plan:surface_too_high"]


def test_the_highest_drop_is_the_round_tools_and_the_highest_pick_stays():
    import math

    from forklift_core.plant.lift_timed import load_lift_timed
    from forklift_core.plant.put_down import put_limit_m

    t = load_lift_timed()
    made = dict(blades=BLADES, blades_xy=(), travel_max_m=0.25, entry_height_m=0.065, base_carry_m=0.20)
    now, was = rlp.LiftInputs(**made, top_m=t.top_m, sure_m=t.raise_limit_m), rlp.LiftInputs(**made)
    assert put_limit_m(t) == pytest.approx(0.222) and now.max_drop_m() == pytest.approx(math.floor(put_limit_m(t) * 1000) / 1000)
    assert was.max_drop_m() == pytest.approx(0.162) and now.max_pick_m() == was.max_pick_m()


def test_a_lift_by_drive_time_aims_between_the_pallets_boards():
    """Right at the platform's height the blades lie on the pallet's lower boards: the count's or the camera's few mm less, and they
    are pushed into them."""
    p = rlp.plan_for(pick_m=0.10, drop_m=0.0, blades=BLADES, travel_max_m=0.25, entry_height_m=0.065, base_carry_m=0.20, load_kg=1.0,
                     lift_rate_mps=0.02, top_m=0.25, sure_m=0.217).plan
    assert p.pick_command_m == pytest.approx(0.106) and 0.0 < p.pick_command_m - p.pick_m < p.contact_offset_m
    assert (p.drop_command_m, p.carry_command_m) == (0.0, plan(0.10).plan.carry_command_m)
