"""Raised-surface lift targets and verdicts in the mission core (docs/plans/2026-12-03-lift-height-surfaces.md 2.2,
2.4, 2.5). A job with ``options.lift_plan`` None or a floor plan keeps today's branch; a raised plan ramps to its own
targets, judges the lift and the lowering against the surface, and ends a failure holding the forks where they are
(``recovery_required:<cause>``) instead of lowering into the pocket."""
from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.mission.core import MissionCore
from forklift_core.mission.lift_plan import LiftGeometry, PocketBand, SagModel, plan_lift, stage_timing
from forklift_core.mission.stand_window import StandSample
from forklift_core.mission.state import MissionState

GEOMETRY = LiftGeometry(blade_bottom_m=0.0275, blade_top_m=0.0525, stroke_m=0.28, end_margin_m=0.01)
EPAL6 = PocketBand(floor_m=0.022, ceiling_m=0.100)
SAG = SagModel(carriage_kg=1.6, stiffness_n_per_m=4000.0)
RATE = 0.06


def raised(pick=0.14, drop=0.14):
    return plan_lift(pick, drop, geometry=GEOMETRY, band=EPAL6, load_kg=4.93, sag=SAG, base_carry_m=0.20)


class Log(list):
    def hook(self, name, result=None):
        def call(*args, **kwargs):
            self.append((name, args, kwargs))
            return result() if callable(result) else result
        return call


def make(phase, *, plan=None, truth=None):
    log = Log()
    truth = {"pallet_z": 0.0, "lift": 0.0, "tilt": 0.0, "speed": 0.0, "wheels_zero": True, "pose": (0.0, 0.0, 0.0),
             "tips_out": 0.10, "evidence": None, "insert_clear": 0.0055, "pocket_clear": 0.004, "load": "unknown", **(truth or {})}

    def require(ok, reason):
        log.append(("require", (bool(ok), reason), {}))
        if not ok:
            raise RuntimeError(reason)

    hooks = SimpleNamespace(
        echo=log.hook("echo"), record_json=lambda v: f"{v['from']}->{v['to']}", snapshot=log.hook("snapshot"),
        require=require, pallet_z=log.hook("pallet_z", lambda: truth["pallet_z"]),
        pallet_tilt_rad=log.hook("pallet_tilt_rad", lambda: truth["tilt"]),
        lift_position=log.hook("lift_position", lambda: truth["lift"]),
        slam_rear=log.hook("slam_rear", np.array([4.0, 5.0, 0.2])),
        stand_sample=lambda t: StandSample(stamp_s=t, speed_mps=truth["speed"], yaw_rate_radps=0.0,
                                           wheels_zero=truth["wheels_zero"], pose=truth["pose"]),
        tips_outside_face_m=log.hook("tips_outside_face_m", lambda: truth["tips_out"]),
        surface_evidence=log.hook("surface_evidence", lambda: truth["evidence"]),
        insert_sweep_clearance_m=log.hook("insert_sweep_clearance_m", lambda: truth["insert_clear"]),
        fork_pocket_clearance_m=log.hook("fork_pocket_clearance_m", lambda: truth["pocket_clear"]),
        fork_load_state=log.hook("fork_load_state", lambda: truth["load"]),
    )
    ms = MissionState(phase=phase, phase_started=10.0)
    state = {"transitions": [], "near_tracking": {}}
    options = SimpleNamespace(near_tracking_stop_at=None, d7_docking=False, dwells=None, safety_stops=None,
                              home_rear=SimpleNamespace(x_m=1.0, y_m=1.0, yaw_rad=0.0), lift_plan=plan)
    core = MissionCore(ms, state=state, obstacle=None, slam=None, pocket={"check": None}, paths={}, trackers={},
                       geometry=SimpleNamespace(), settings={"lift_target_m": 0.20, "lift_rate_mps": RATE},
                       pallet_geometry=None, hooks=hooks, near=None, options=options)
    return core, ms, state, log, truth


def ramp(core, ms, t0, seconds, dt=0.01):
    t = t0
    for _ in range(int(round(seconds / dt))):
        t += dt
        core.lift_and_timers(t, dt)
    return t


@pytest.mark.parametrize("phase", ["lift", "extract", "transport"])
def test_a_floor_plan_keeps_todays_target(phase):
    plan = plan_lift(0.0, 0.0, geometry=GEOMETRY, band=EPAL6, load_kg=4.93, sag=SAG, base_carry_m=0.20)
    for p in (None, plan):
        core, ms, _, _, _ = make(phase, plan=p)
        ms.phase_started = 100.0
        for _ in range(10):
            core.lift_and_timers(101.0, 0.5)
        assert ms.lift_command == pytest.approx(0.20)


@pytest.mark.parametrize("phase, target", [
    ("insert", "pick_command_m"), ("lift", "carry_command_m"),  # raise_pick: only with its stand window
    ("extract", "carry_command_m"), ("transport", "carry_command_m"), ("lower", "drop_command_m"),
    ("withdraw", "drop_command_m"), ("approach", None), ("return_home", None),
])
def test_a_raised_plan_ramps_each_phase_to_its_own_target(phase, target):
    plan = raised()
    core, ms, _, _, _ = make(phase, plan=plan)
    ms.phase_started = 100.0
    ms.lift_command = 0.10
    for _ in range(20):
        core.lift_and_timers(100.5, 0.5)
    expected = 0.0 if target is None else getattr(plan, target)
    assert ms.lift_command == pytest.approx(expected)


def test_a_raised_lift_waits_for_the_command_and_the_measured_lift_then_judges_against_the_surface():
    plan = raised()
    core, ms, state, _, truth = make("lift", plan=plan)
    ms.lift_command = plan.pick_command_m
    truth["lift"] = plan.pick_m
    timing = stage_timing(plan.carry_command_m - plan.pick_command_m, RATE)
    # ramp to the carry command while the measured lift lags behind it by the loaded sag
    t = 10.0
    while t < 10.0 + timing.verdict_start_s - 0.05:
        t += 0.01
        core.lift_and_timers(t, 0.01)
        truth["lift"] = ms.lift_command - plan.sag_loaded_m
        truth["pallet_z"] = plan.pick_m + max(0.0, truth["lift"] - plan.pick_m - 0.0475)
    assert ms.phase == "lift"
    truth["lift"] = plan.carry_joint_m
    truth["pallet_z"] = plan.pick_m + 0.065
    t = ramp(core, ms, t, 0.5)
    assert ms.phase == "extract"
    assert ms.lift_command == pytest.approx(plan.carry_command_m)


def test_a_raised_lift_that_did_not_raise_the_pallet_ends_holding_the_forks():
    plan = raised()
    core, ms, state, _, truth = make("lift", plan=plan)
    ms.lift_command = plan.carry_command_m
    truth["lift"] = plan.carry_joint_m
    truth["pallet_z"] = plan.pick_m + 0.03  # caught: not lifted by more than 0.06 above the pick surface
    with pytest.raises(RuntimeError, match="recovery_required:pallet_not_lifted"):
        ramp(core, ms, 10.0, 6.0)
    end = state["raised_end"]
    assert end["cause"] == "pallet_not_lifted"
    # the blades at the carry height but the pallet's ceiling 0.0475 m above its bottom is not on them: what the forks
    # hold is not known, so no hold target -- the runner's end boundary stops the simulation where it is
    assert end["load"] == "unknown" and end["hold_command_m"] is None
    assert ms.phase == "lift"  # no recover_lower: the forks stay in the pocket at their height


def test_a_raised_lift_that_never_reaches_its_target_times_out_holding():
    plan = raised()
    core, ms, state, _, truth = make("lift", plan=plan)
    ms.lift_command = plan.carry_command_m
    truth["lift"] = plan.carry_joint_m - 0.02  # stuck 20 mm short
    truth["pallet_z"] = truth["lift"] - plan.contact_offset_m
    truth["load"] = "loaded"  # the contacts: on the blades, off its support
    timing = stage_timing(plan.carry_command_m - plan.pick_command_m, RATE)
    with pytest.raises(RuntimeError, match="recovery_required:lift_timeout"):
        ramp(core, ms, 10.0, timing.verdict_limit_s + 0.1)
    assert state["raised_end"]["hold_command_m"] == pytest.approx(truth["lift"] + plan.sag_loaded_m)


def test_a_raised_lowering_seats_the_pallet_on_the_drop_surface():
    plan = raised()
    core, ms, state, _, truth = make("lower", plan=plan)
    ms.lift_command = plan.drop_command_m
    truth["lift"] = plan.drop_m
    truth["pallet_z"] = plan.drop_m + 0.003
    ramp(core, ms, 10.0, stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_start_s + 0.3)
    assert ms.phase == "withdraw"


@pytest.mark.parametrize("pallet_dz, tilt, cause", [(0.012, 0.0, "pallet_not_seated"),
                                                    (0.0, np.radians(2.5), "pallet_tilted")])
def test_a_raised_lowering_that_does_not_seat_ends_holding(pallet_dz, tilt, cause):
    plan = raised()
    core, ms, state, _, truth = make("lower", plan=plan)
    ms.lift_command = plan.drop_command_m
    truth.update(lift=plan.drop_m, pallet_z=plan.drop_m + pallet_dz, tilt=tilt)
    with pytest.raises(RuntimeError, match=f"recovery_required:{cause}"):
        ramp(core, ms, 10.0, stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_start_s + 0.3)
    assert state["raised_end"]["cause"] == cause


def test_a_measured_lift_still_moving_is_not_an_arrival():
    plan = raised()
    core, ms, _, _, truth = make("lower", plan=plan)
    ms.lift_command = plan.drop_command_m
    truth["pallet_z"] = plan.drop_m
    start = stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_start_s
    t = 10.0
    for i in range(int((start + 0.3) / 0.01)):
        t += 0.01
        truth["lift"] = plan.drop_m + (0.0015 if i % 2 else -0.0015)  # inside +-2 mm but moving 30 cm/s
        core.lift_and_timers(t, 0.01)
    assert ms.phase == "lower"


# --- the stand-and-lift stage at the approach end (plan 2.3) ---------------------------------------------------------

def track(position=0.004, yaw=0.01):
    return SimpleNamespace(position_error_m=position, yaw_error_rad=yaw)


def stand_tick(core, ms, truth, plan, t, dt=0.01, follow=True):
    standing = core.raise_pick_wait(t)
    core.lift_and_timers(t, dt)
    if follow:
        truth["lift"] = max(0.0, ms.lift_command - plan.sag_empty_m)
    return standing


def test_the_approach_end_goes_to_the_stand_and_lift_only_for_a_raised_pick():
    core, ms, _, log, _ = make("approach", plan=raised())
    core.arrive(20.0, track())
    assert ms.phase == "raise_pick"
    assert ("surface_evidence", (), {}) in log
    core, ms, _, log, _ = make("approach", plan=raised(pick=0.0, drop=0.14))
    core.arrive(20.0, track())
    assert ms.phase == "insert"  # floor -> rack inserts at 0, after the evidence check
    assert ("surface_evidence", (), {}) in log
    core, ms, _, log, _ = make("approach", plan=None)
    core.arrive(20.0, track())
    assert ms.phase == "insert" and not any(n == "surface_evidence" for n, *_ in log)  # floor: no new call


def test_the_surface_evidence_refusal_stops_before_any_lift():
    core, ms, _, _, _ = make("approach", plan=raised(), truth={"evidence": "support_mismatch"})
    with pytest.raises(RuntimeError, match="surface:support_mismatch"):
        core.arrive(20.0, track())
    assert ms.phase == "approach" and ms.lift_command == 0.0


def test_the_lift_waits_for_the_stand_window_then_rises_and_inserts():
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    assert core.raise_pick_wait(10.0) is True
    t = 10.0
    for _ in range(15):  # 0.15 s: the zero output is not yet held long enough
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert ms.lift_command == 0.0
    while ms.phase == "raise_pick" and t < 20.0:
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert ms.phase == "insert"
    assert ms.lift_command == pytest.approx(plan.pick_command_m)
    assert state["raise_pick"]["end"]["tips_outside_face_m"] == pytest.approx(0.10)


def test_a_moving_truck_freezes_the_lift_where_it_is():
    plan = raised()
    core, ms, _, _, truth = make("raise_pick", plan=plan)
    t = 10.0
    for _ in range(100):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    held = ms.lift_command
    assert 0.0 < held < plan.pick_command_m
    truth["speed"] = 0.05
    for _ in range(5):  # the windowed mean closes the window within a few ticks
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    frozen = ms.lift_command
    assert frozen - held <= 3 * RATE * 0.01 + 1e-12
    for _ in range(45):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert ms.lift_command == pytest.approx(frozen)
    assert ms.phase == "raise_pick"


def test_tips_inside_the_face_stop_the_stand_and_lift_before_the_lift_moves():
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan, truth={"tips_out": 0.03})
    t = 10.0
    with pytest.raises(RuntimeError, match="recovery_required:tips_inside_face"):
        while t < 20.0:
            t += 0.01
            stand_tick(core, ms, truth, plan, t)
    assert state["raised_end"]["measured_lift_m"] == 0.0  # checked at the window's opening, before any rise
    assert state["raised_end"]["hold_command_m"] == pytest.approx(plan.sag_empty_m)


def test_tips_moving_inside_the_face_at_the_end_hold_and_end():
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    t = 10.0
    with pytest.raises(RuntimeError, match="recovery_required:tips_inside_face"):
        while t < 20.0:
            t += 0.01
            stand_tick(core, ms, truth, plan, t)
            if ms.lift_command > 0.10:
                truth["tips_out"] = 0.03  # the face came closer during the rise (read again at the arrival)
    assert state["raised_end"]["hold_command_m"] == pytest.approx(plan.pick_m + plan.sag_empty_m, abs=0.0025)


def test_the_window_needs_the_move_allowance_beyond_0_05_m_and_a_closing_holds_the_measurement():
    plan = raised()
    core, ms, _, _, truth = make("raise_pick", plan=plan, truth={"tips_out": 0.053})
    with pytest.raises(RuntimeError, match="recovery_required:tips_inside_face"):
        t = 10.0
        while t < 12.0:
            t += 0.01
            stand_tick(core, ms, truth, plan, t)
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    t = 10.0
    for _ in range(60):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    truth["lift"] = ms.lift_command - plan.sag_empty_m - 0.004  # the joint lags its command
    truth["wheels_zero"] = False
    stand_tick(core, ms, truth, plan, t + 0.01, follow=False)
    assert ms.lift_command == pytest.approx(truth["lift"] + plan.sag_empty_m)  # not the last command
    assert state["raise_pick"]["closings"] == 1


def test_a_stand_and_lift_that_never_arrives_times_out_holding():
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    t = 10.0
    limit = stage_timing(plan.pick_command_m, RATE).motion_limit_s
    with pytest.raises(RuntimeError, match="recovery_required:raise_timeout"):
        while t < 10.0 + limit + 1.0:
            t += 0.01
            stand_tick(core, ms, truth, plan, t, follow=False)
            truth["lift"] = 0.05  # stuck
    assert state["raised_end"]["cause"] == "raise_timeout"


def test_outside_the_stand_phase_it_does_not_stand():
    core, ms, _, _, _ = make("insert", plan=raised())
    assert core.raise_pick_wait(10.0) is False
    core, ms, _, _, _ = make("raise_pick", plan=None)
    assert core.raise_pick_wait(10.0) is False


# --- clearance before the insertion and the withdrawal (plan 2.1, 2.4) ----------------------------------------------

def test_the_blades_must_clear_the_pocket_by_2_mm_before_the_insertion():
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan, truth={"insert_clear": 0.0015})
    t = 10.0
    with pytest.raises(RuntimeError, match="recovery_required:insert_not_clear"):
        while t < 20.0:
            t += 0.01
            stand_tick(core, ms, truth, plan, t)
    core, ms, _, _, _ = make("approach", plan=raised(pick=0.0, drop=0.14), truth={"insert_clear": 0.001})
    with pytest.raises(RuntimeError, match="recovery_required:insert_not_clear"):
        core.arrive(20.0, track())  # floor -> rack: the same check at the common entry, before the floor insertion
    core, ms, _, log, _ = make("approach", plan=None)
    core.arrive(20.0, track())
    assert not any(n == "insert_sweep_clearance_m" for n, *_ in log)  # floor only: no new call


def seated_lower(plan, **truth):
    core, ms, state, log, tr = make("lower", plan=plan, truth=truth)
    ms.lift_command = plan.drop_command_m
    tr["lift"] = plan.drop_m
    tr["pallet_z"] = plan.drop_m + 0.002
    tr["load"] = "empty"  # the contacts: on its support, off the blades
    return core, ms, state, log, tr


def test_the_withdrawal_waits_for_2_mm_of_pocket_clearance_held_for_0_2_s():
    plan = raised()
    core, ms, state, _, truth = seated_lower(plan, pocket_clear=0.001)
    start = stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_start_s
    t = ramp(core, ms, 10.0, start + 0.5)
    assert ms.phase == "lower"  # seated, but a blade still touches the pocket
    truth["pocket_clear"] = 0.003
    t = ramp(core, ms, t, 0.15)
    assert ms.phase == "lower"
    ramp(core, ms, t, 0.1)
    assert ms.phase == "withdraw"


def test_no_withdrawal_clearance_by_the_limit_ends_holding():
    plan = raised()
    core, ms, state, _, truth = seated_lower(plan, pocket_clear=0.0)
    limit = stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_limit_s
    with pytest.raises(RuntimeError, match="recovery_required:withdraw_not_clear"):
        ramp(core, ms, 10.0, limit + 0.2)
    end = state["raised_end"]
    assert end["load"] == "empty"  # seated: the forks carry nothing, the hold does not raise the blades
    assert end["hold_command_m"] == pytest.approx(plan.drop_m + plan.sag_empty_m)


def test_nan_clearance_never_permits_the_withdrawal():
    plan = raised()
    core, ms, state, _, truth = seated_lower(plan, pocket_clear=float("nan"))
    limit = stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_limit_s
    with pytest.raises(RuntimeError, match="recovery_required:withdraw_not_clear"):
        ramp(core, ms, 10.0, limit + 0.2)


def test_the_withdrawals_last_tick_is_checked_before_the_forks_are_free():
    plan = raised()
    core, ms, state, _, truth = make("withdraw", plan=plan, truth={"pocket_clear": 0.001})
    truth["lift"] = plan.drop_m
    with pytest.raises(RuntimeError, match="recovery_required:withdraw_contact"):
        core.arrive(20.0, track())
    assert ms.phase == "withdraw" and not state["transitions"]  # no withdraw -> settle (the forks not made free)


def test_contact_during_the_withdrawal_stops_it_holding():
    plan = raised()
    core, ms, state, _, truth = make("withdraw", plan=plan, truth={"pocket_clear": 0.004})
    ms.lift_command = plan.drop_command_m
    truth["lift"] = plan.drop_m
    t = ramp(core, ms, 10.0, 0.5)
    assert ms.phase == "withdraw"
    truth["pocket_clear"] = 0.0015
    with pytest.raises(RuntimeError, match="recovery_required:withdraw_contact"):
        ramp(core, ms, t, 0.02)
    assert state["raised_end"]["phase"] == "withdraw"


def test_a_floor_drop_has_no_withdrawal_permission():
    plan = raised(pick=0.14, drop=0.0)
    core, ms, _, log, truth = seated_lower(plan, pocket_clear=0.0)
    truth.update(lift=0.0, pallet_z=0.002)
    ms.lift_command = 0.0
    ramp(core, ms, 10.0, stage_timing(plan.carry_command_m, RATE).verdict_start_s + 0.5)
    assert ms.phase == "withdraw" and not any(n == "fork_pocket_clearance_m" for n, *_ in log)


@pytest.mark.parametrize("to", ["recover_lower", "recover_withdraw"])
def test_a_raised_job_never_enters_the_lowering_recovery(to):
    plan = raised()
    core, ms, state, _, truth = make("lift", plan=plan)
    truth.update(lift=plan.carry_joint_m, pallet_z=plan.pick_m + 0.065, load="loaded")
    with pytest.raises(RuntimeError, match="recovery_required:recovery_from_lift"):
        core.transition(to, 12.0)
    assert ms.phase == "lift" and state["raised_end"]["load"] == "loaded"
    assert state["raised_end"]["hold_command_m"] == pytest.approx(plan.carry_joint_m + plan.sag_loaded_m)
    core, ms, _, _, _ = make("lift", plan=None)
    core.transition(to, 12.0)
    assert ms.phase == to  # a floor job keeps its recovery


# --- the raised settle after a raised drop (plan 2.4) ---------------------------------------------------------------

def settle_core(*, slam=False, home=True, plan=None, **truth):
    plan = raised() if plan is None else plan
    core, ms, state, log, tr = make("withdraw", plan=plan, truth=truth)
    if slam:
        core.slam = {"tracker": SimpleNamespace(mode="holding"), "holds": [], "pending_release": None}
    if home:
        core.trackers["return_home"] = object()
    ms.lift_command = plan.drop_command_m
    tr["lift"] = plan.drop_m
    core.transition("settle", 10.0)
    return core, ms, state, tr, plan


def settle_tick(core, ms, truth, plan, t, dt=0.01, follow=True):
    done = core.lift_and_timers(t, dt)
    if follow:
        truth["lift"] = max(0.0, ms.lift_command - plan.sag_empty_m)
    return done


def run_settle(core, ms, truth, plan, t, until, **kw):
    while ms.phase == "settle" and t < until:
        t += 0.01
        settle_tick(core, ms, truth, plan, t, **kw)
    return t


def test_a_raised_settle_holds_the_drop_height_until_the_stand_window_opens():
    core, ms, state, truth, plan = settle_core(speed=0.05)  # still rolling at the end of the withdrawal
    t = run_settle(core, ms, truth, plan, 10.0, 12.0)
    assert ms.phase == "settle"  # not the floor's one second
    assert ms.lift_command == pytest.approx(plan.drop_command_m)
    truth["speed"] = 0.0
    run_settle(core, ms, truth, plan, t, 30.0)
    assert ms.phase == "return_home"
    assert ms.lift_command == pytest.approx(0.0)
    assert truth["lift"] <= 0.001
    assert state["raised_settle"]["tips_outside_face_m"] == pytest.approx(0.10)


def test_a_raised_settle_without_a_return_completes_once_lowered():
    core, ms, _, truth, plan = settle_core(home=False)
    done, t = False, 10.0
    while not done and t < 30.0:
        t += 0.01
        done = settle_tick(core, ms, truth, plan, t)
    assert done and ms.phase == "complete" and truth["lift"] <= 0.001


def test_a_raised_settle_does_not_end_before_the_measured_lift_is_down():
    core, ms, _, truth, plan = settle_core()
    t = 10.0
    while t < 10.0 + stage_timing(plan.drop_command_m, RATE).motion_limit_s - 0.1:
        t += 0.01
        settle_tick(core, ms, truth, plan, t, follow=False)
        truth["lift"] = max(0.003, ms.lift_command)  # stops 3 mm up
    assert ms.phase == "settle"


def test_tips_inside_the_face_at_a_raised_settle_hold_the_drop_height():
    core, ms, state, truth, plan = settle_core(tips_out=0.02)
    with pytest.raises(RuntimeError, match="recovery_required:tips_inside_face"):
        run_settle(core, ms, truth, plan, 10.0, 20.0)
    assert state["raised_end"]["hold_command_m"] == pytest.approx(plan.drop_m + plan.sag_empty_m, abs=1e-9)
    assert ms.phase == "settle"


def test_a_raised_settle_that_never_lowers_times_out_holding():
    core, ms, state, truth, plan = settle_core()
    limit = stage_timing(plan.drop_command_m, RATE).motion_limit_s
    t = 10.0
    with pytest.raises(RuntimeError, match="recovery_required:settle_timeout"):
        while t < 10.0 + limit + 1.0:
            t += 0.01
            settle_tick(core, ms, truth, plan, t, follow=False)
            truth["lift"] = 0.05
    assert state["raised_end"]["cause"] == "settle_timeout"


def test_a_raised_settle_releases_the_slam_hold_only_after_lowering_and_waits_for_it():
    core, ms, state, truth, plan = settle_core(slam=True)
    assert core.slam["pending_release"] is None  # not at the entry, as the floor settle does
    t = 10.0
    while core.slam["pending_release"] is None and t < 30.0:
        t += 0.01
        settle_tick(core, ms, truth, plan, t)
    assert core.slam["pending_release"] == "settle" and truth["lift"] <= 0.001
    t = run_settle(core, ms, truth, plan, t, t + 2.0)
    assert ms.phase == "settle"  # the release has not run
    core.slam["pending_release"] = None  # the runner's release gate released it and asked for a return replan
    core.pending = SimpleNamespace(site="release")
    t = run_settle(core, ms, truth, plan, t, t + 1.0)
    assert ms.phase == "settle"  # that replan is not yet taken
    core.pending = None
    run_settle(core, ms, truth, plan, t, t + 1.0)
    assert ms.phase == "return_home"


def test_a_rack_to_floor_settle_is_the_floor_settle():
    plan = raised(pick=0.14, drop=0.0)
    core, ms, _, truth, _ = settle_core(slam=True, plan=plan)
    assert core.slam["pending_release"] == "settle"  # scheduled at the entry, as today
    ms.lift_command = 0.0
    truth["lift"] = 0.0
    ramp(core, ms, 10.0, 1.1)
    assert ms.phase == "return_home"


# --- a stop during a raised lift stage (plan 2.3: STOP / pause, unit-tested in stage 1) -------------------------------

def paused(core):
    core.slam = {"tracker": SimpleNamespace(mode="holding"), "holds": [], "pending_release": None, "stop_now": True,
                 "docking": {}}
    core.commands.status = "paused"
    core.commands.paused_since = 20.0
    core.commands.pauses.append([20.0, None])
    core.paused_tick(20.0, np.array([4.0, 5.0, 0.2]), 0.0, False)


@pytest.mark.parametrize("phase, lift, load, sag", [
    ("raise_pick", 0.10, "loaded", "sag_empty_m"),  # outside the pocket: empty by the phase, the hook not read
    ("lift", 0.20, "loaded", "sag_loaded_m"),  # the contacts say the blades bear it
    ("lift", 0.16, "empty", "sag_empty_m"),  # the contacts say its support bears it
    ("lower", 0.20, "loaded", "sag_loaded_m"),
    ("lower", 0.19, "unknown", None),  # a transfer: the measurement alone
    ("lift", 0.19, "both", None),  # anything but empty / loaded is unknown
])
def test_a_stop_in_a_raised_stage_holds_the_measured_height_plus_the_sag_it_carries(phase, lift, load, sag):
    plan = raised()
    core, ms, state, _, truth = make(phase, plan=plan)
    ms.lift_command = 0.12
    truth.update(lift=lift, load=load)
    paused(core)
    assert ms.lift_command == pytest.approx(lift + (0.0 if sag is None else getattr(plan, sag)))
    assert state["raised_pause"]["measured_lift_m"] == pytest.approx(lift)
    truth["lift"] = lift + 0.004  # within the resume tolerance of the height the stop held
    assert not core._lift_resume_mismatch()
    truth["lift"] = lift - 0.012
    assert core._lift_resume_mismatch()


def test_a_raised_failure_during_a_load_transfer_has_no_hold_command():
    plan = raised()
    core, ms, state, _, truth = make("lift", plan=plan)
    ms.lift_command = 0.2
    truth.update(lift=0.19, pallet_z=0.14)
    with pytest.raises(RuntimeError, match="recovery_required:recovery_from_lift"):
        core.transition("recover_lower", 12.0)
    assert state["raised_end"]["load"] == "unknown" and state["raised_end"]["hold_command_m"] is None
    assert ms.lift_command == 0.2  # left for the runner's end boundary, which stops the simulation


def test_a_floor_resume_reads_the_lift_only_where_it_did():
    core, ms, _, log, _ = make("transport", plan=None)
    assert not core._lift_resume_mismatch()
    assert not any(n == "lift_position" for n, *_ in log)


@pytest.mark.parametrize("moved, refused", [((0.0, 0.0, 0.0), False), ((0.02, 0.0, 0.0), True),
                                            ((0.0, 0.0, math.radians(1.5)), True)])
def test_a_raised_stand_resumes_only_where_it_stopped_with_a_new_window(moved, refused):
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    t = 10.0
    for _ in range(40):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert state["raise_pick"]["open"]
    truth["lift"] = 0.05
    paused(core)
    core.commands.stop_pose = (4.0, 5.0, 0.2)
    rear = np.array([4.0 + moved[0], 5.0 + moved[1], 0.2 + moved[2]])
    core.commands.status = "resuming"
    core.resume_step(21.0, rear, False, True)
    check = core.commands.resume_check
    if refused:
        assert check.get("reason") == "state_verified:raised_moved"
    else:
        assert check.get("reason") != "state_verified:raised_moved"
        assert not state["raise_pick"]["open"]


def test_a_stop_while_a_raised_settle_lowers_holds_too():
    core, ms, state, truth, plan = settle_core()
    t = 10.0
    while not state.get("raised_settle", {}).get("lowering") and t < 12.0:
        t += 0.01
        settle_tick(core, ms, truth, plan, t)
    t = run_settle(core, ms, truth, plan, t, t + 0.5)
    measured = truth["lift"]
    assert 0.01 < measured < plan.drop_m
    paused(core)
    assert ms.lift_command == pytest.approx(measured + plan.sag_empty_m)


def test_a_floor_stop_keeps_todays_measured_hold():
    core, ms, state, _, truth = make("lift", plan=None)
    ms.lift_command = 0.12
    truth["lift"] = 0.10
    paused(core)
    assert ms.lift_command == pytest.approx(0.10) and "raised_pause" not in state


def test_a_floor_settle_keeps_its_entry_release_and_one_second():
    core, ms, _, _, _ = make("withdraw", plan=None)
    core.slam = {"tracker": SimpleNamespace(mode="holding"), "holds": [], "pending_release": None}
    core.trackers["return_home"] = object()
    core.transition("settle", 10.0)
    assert core.slam["pending_release"] == "settle"
    ramp(core, ms, 10.0, 1.1)
    assert ms.phase == "return_home"


def test_the_raised_latches_are_the_missions_and_a_new_mission_starts_a_new_stand_window():
    from forklift_core.mission.baseline import MISSION_KEYS

    for key in ("raise_pick", "lift_surface", "raised_end", "raised_settle", "raised_pause", "withdraw_permit",
                "insert_clearance"):
        assert key in MISSION_KEYS["state"]
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    t = 10.0
    for _ in range(30):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert state["raise_pick"]["open"]
    state.pop("raise_pick")  # what a mission baseline restore leaves (absent at capture)
    t += 0.01
    core.raise_pick_wait(t)
    assert not state["raise_pick"]["open"]  # a fresh window: the zero output is held again from here


@pytest.mark.parametrize("live, real, reason", [(True, False, "surface_unsupported:live"),
                                                (False, True, "surface_unsupported:real_recognised")])
def test_a_raised_job_reaching_a_live_or_real_mission_stops_before_any_lift(live, real, reason):
    """A live (console simulation) raised job stops; on the real truck (17-a) only a recognised pallet's (B, C) does --
    an operator-registered one (A) is test_core_real_raised's."""
    core, ms, _, _, _ = make("approach", plan=raised())
    core.baseline = object() if live else None
    core.options.real_vehicle = real
    core.mission_kind = "C" if real else core.mission_kind
    with pytest.raises(RuntimeError, match=reason):
        core.arrive(20.0, track())
    assert ms.phase == "approach" and ms.lift_command == 0.0


@pytest.mark.parametrize("frm, to", [("raise_pick", "observe"), ("insert", "approach")])
def test_a_reobservation_after_the_stand_and_lift_ends_holding(frm, to):
    plan = raised()
    core, ms, state, _, truth = make(frm, plan=plan)
    truth["lift"] = plan.pick_m
    with pytest.raises(RuntimeError, match=f"recovery_required:reobserve_from_{frm}"):
        core.transition(to, 12.0)
    assert ms.phase == frm


def test_floor_to_rack_lifts_straight_to_the_carry_height_and_keeps_it_through_the_transport():
    plan = raised(pick=0.0, drop=0.14)
    assert plan.pick_command_m == pytest.approx(0.0, abs=0.01)
    for phase in ("lift", "extract", "transport"):  # a D7 docking stays in transport: the carry height is kept
        core, ms, _, _, _ = make(phase, plan=plan)
        ms.phase_started = 100.0
        for _ in range(20):
            core.lift_and_timers(100.5, 0.5)
        assert ms.lift_command == pytest.approx(plan.carry_command_m)


@pytest.mark.parametrize("phase", ["extract", "transport"])
def test_a_carried_pallet_is_loaded_only_by_the_contacts(phase):
    plan = raised()
    core, ms, state, log, truth = make(phase, plan=plan)
    truth.update(lift=plan.carry_joint_m, load="loaded")
    assert core._raised_load(plan, truth["lift"]) == "loaded"
    truth["load"] = "unknown"  # dropped, or caught on something: the contacts do not show the blades bearing it
    assert core._raised_load(plan, truth["lift"]) == "unknown"
    assert not any(n in ("pallet_z", "lift_position") for n, *_ in log)  # no inference from heights


def test_an_invalid_lift_reading_is_never_a_position_target():
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    ms.lift_command = 0.05
    truth["lift"] = float("nan")
    with pytest.raises(RuntimeError, match="recovery_required:lift_reading_invalid"):
        paused(core)
    assert ms.lift_command == 0.05 and state["raised_end"]["hold_command_m"] is None
    core, ms, state, _, truth = make("raise_pick", plan=plan)
    t = 10.0
    for _ in range(60):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    held = ms.lift_command
    truth.update(lift=float("nan"), wheels_zero=False)
    with pytest.raises(RuntimeError, match="recovery_required:lift_reading_invalid"):
        stand_tick(core, ms, truth, plan, t + 0.01, follow=False)
    assert ms.lift_command == held


def test_a_repeated_last_sample_closes_the_window_once_it_is_older_than_the_gap():
    plan = raised()
    core, ms, state, log, truth = make("raise_pick", plan=plan)
    t = 10.0
    for _ in range(40):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert state["raise_pick"]["open"]
    frozen = t
    core.hooks.stand_sample = lambda now: StandSample(stamp_s=frozen, speed_mps=0.0, yaw_rate_radps=0.0,
                                                      wheels_zero=True, pose=(0.0, 0.0, 0.0))
    for _ in range(10):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert not state["raise_pick"]["open"]  # the odometry stopped: no longer evidence of standing


def test_the_window_opening_needs_the_yaw_allowance_too():
    plan = raised()
    need = 0.05 + 0.005 + 0.25 * math.sin(math.radians(0.3))
    core, ms, _, _, truth = make("raise_pick", plan=plan, truth={"tips_out": 0.0555})
    with pytest.raises(RuntimeError, match="recovery_required:tips_inside_face"):
        t = 10.0
        while t < 12.0:
            t += 0.01
            stand_tick(core, ms, truth, plan, t)
    core, ms, state, _, truth = make("raise_pick", plan=plan, truth={"tips_out": need + 0.0001})
    t = 10.0
    for _ in range(40):
        t += 0.01
        stand_tick(core, ms, truth, plan, t)
    assert state["raise_pick"]["open"]


def test_the_withdraw_permissions_0_2_s_restarts_when_the_arrival_breaks():
    plan = raised()
    core, ms, state, _, truth = seated_lower(plan, pocket_clear=0.004)
    start = stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_start_s
    truth["pocket_clear"] = 0.001
    t = ramp(core, ms, 10.0, start + 0.3)
    truth["pocket_clear"] = 0.004
    t = ramp(core, ms, t, 0.07)
    assert ms.phase == "lower"
    truth["lift"] = plan.drop_m + 0.003  # the arrival breaks
    t = ramp(core, ms, t, 0.05)
    truth["lift"] = plan.drop_m
    t = ramp(core, ms, t, 0.15)
    assert ms.phase == "lower"  # 0.2 s of the arrival is needed again first, and the clearance counts from there
    ramp(core, ms, t, 0.5)
    assert ms.phase == "withdraw"


def test_a_lift_rising_again_after_the_settle_is_down_ends_the_job():
    core, ms, state, truth, plan = settle_core(slam=True)
    t = 10.0
    while core.slam["pending_release"] is None and t < 30.0:
        t += 0.01
        settle_tick(core, ms, truth, plan, t)
    truth["lift"] = 0.004
    core.slam["pending_release"] = None
    with pytest.raises(RuntimeError, match="recovery_required:settle_lift_rose"):
        settle_tick(core, ms, truth, plan, t + 0.01, follow=False)
    assert ms.phase == "settle"


def test_an_invalid_lift_reading_never_lets_the_stand_window_lift():
    plan = raised()
    core, ms, state, _, truth = make("raise_pick", plan=plan, truth={"lift": float("nan")})
    with pytest.raises(RuntimeError, match="recovery_required:lift_reading_invalid"):
        core.raise_pick_wait(10.01)
    assert ms.lift_command == 0.0


def test_a_stop_restarts_the_withdraw_permissions_0_2_s():
    plan = raised()
    core, ms, state, _, truth = seated_lower(plan, pocket_clear=0.004)
    start = stage_timing(plan.carry_command_m - plan.drop_command_m, RATE).verdict_start_s
    truth["pocket_clear"] = 0.001
    t = ramp(core, ms, 10.0, start + 0.3)
    truth["pocket_clear"] = 0.004
    t = ramp(core, ms, t, 0.07)
    paused(core)  # a stop: no timer ticks for 0.5 s
    core.commands.status = "running"
    t = ramp(core, ms, t + 0.5, 0.05)
    assert ms.phase == "lower"  # the 0.2 s counts again from after the stop


def test_the_raised_settle_release_does_not_fire_with_the_lift_up_again():
    core, ms, state, truth, plan = settle_core(slam=True)
    t = 10.0
    while core.slam["pending_release"] is None and t < 30.0:
        t += 0.01
        settle_tick(core, ms, truth, plan, t)
    fired = []
    core.slam_release = lambda now: fired.append(now)
    core.slam["stop_now"] = True
    core.slam["release_wait_from"] = t
    truth["lift"] = 0.004
    with pytest.raises(RuntimeError, match="recovery_required:settle_lift_rose"):
        core.release_gate(t + 0.01, np.array([4.0, 5.0, 0.2]))
    assert not fired  # the hold was not released


@pytest.mark.parametrize("load, sag", [("loaded", "sag_loaded_m"), ("empty", "sag_empty_m"), ("unknown", None)])
def test_a_withdrawal_contact_holds_by_what_the_contacts_show(load, sag):
    plan = raised()
    core, ms, state, log, truth = make("withdraw", plan=plan, truth={"pocket_clear": 0.004})
    ms.lift_command = plan.drop_command_m
    truth["lift"] = plan.drop_m
    t = ramp(core, ms, 10.0, 0.5)
    truth.update(pocket_clear=0.0015, load=load)  # caught again on the blades: the pallet may ride on them
    with pytest.raises(RuntimeError, match="recovery_required:withdraw_contact"):
        ramp(core, ms, t, 0.02)
    end = state["raised_end"]
    assert end["load"] == load
    if sag is None:
        assert end["hold_command_m"] is None
    else:
        assert end["hold_command_m"] == pytest.approx(plan.drop_m + getattr(plan, sag))


@pytest.mark.parametrize("phase", ["insert", "withdraw"])
def test_the_blades_in_the_pocket_read_the_contacts(phase):
    plan = raised()
    core, ms, state, log, truth = make(phase, plan=plan)
    truth["load"] = "loaded"
    assert core._raised_load(plan, 0.14) == "loaded"
    truth["load"] = "empty"
    assert core._raised_load(plan, 0.14) == "empty"


@pytest.mark.parametrize("phase", ["lift", "lower"])
def test_an_invalid_reading_in_a_lift_stage_leaves_the_command_as_it_was(phase):
    plan = raised()
    core, ms, state, _, truth = make(phase, plan=plan)
    ms.lift_command = 0.15
    truth["lift"] = float("nan")
    with pytest.raises(RuntimeError, match="recovery_required:lift_reading_invalid"):
        ramp(core, ms, 10.0, 0.01)
    assert ms.lift_command == 0.15


@pytest.mark.parametrize("phase, load, sag", [("transport", "loaded", "sag_loaded_m"),
                                              ("approach", None, "sag_empty_m"),
                                              # after the drop (Codex A2a r2 P2-5): empty by the phase
                                              ("return_home", None, "sag_empty_m"),
                                              ("home_settle", None, "sag_empty_m"),
                                              ("complete", None, "sag_empty_m")])
def test_the_runner_end_boundary_records_and_sets_the_hold_without_raising(phase, load, sag):
    # plan 2.5 (Codex A2a r1 P1): a failure the core did not end itself -- a scene check, the loop's budget -- gets
    # the same record and hold command, returned for the runner to apply before any further physics step
    plan = raised()
    core, ms, state, _, truth = make(phase, plan=plan)
    truth.update(lift=plan.carry_joint_m, load=load or "unknown")
    end = core.raised_end_hold(12.5, "Mission exceeded simulation time budget")
    assert end is state["raised_end"] and end["boundary"] == "runner" and end["time_s"] == 12.5
    assert end["cause"] == "Mission exceeded simulation time budget" and end["phase"] == phase
    assert end["hold_command_m"] == pytest.approx(plan.carry_joint_m + getattr(plan, sag))
    assert ms.lift_command == pytest.approx(end["hold_command_m"])


def test_the_runner_end_boundary_keeps_the_cores_own_record_and_an_unknown_load_holds_nothing():
    plan = raised()
    core, ms, state, _, truth = make("lift", plan=plan)
    ms.lift_command = 0.123
    truth.update(lift=plan.carry_joint_m - 0.01, load="unknown")
    end = core.raised_end_hold(11.0, "Truck body over support")
    assert end["load"] == "unknown" and end["hold_command_m"] is None and ms.lift_command == 0.123
    state["raised_end"] = {"cause": "lift_timeout", "hold_command_m": 0.2}
    assert core.raised_end_hold(13.0, "anything") == {"cause": "lift_timeout", "hold_command_m": 0.2}
