"""Raised-surface lift targets and verdicts in the mission core (docs/plans/2026-12-03-lift-height-surfaces.md 2.2,
2.4, 2.5). A job with ``options.lift_plan`` None or a floor plan keeps today's branch; a raised plan ramps to its own
targets, judges the lift and the lowering against the surface, and ends a failure holding the forks where they are
(``recovery_required:<cause>``) instead of lowering into the pocket."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.mission.core import MissionCore
from forklift_core.mission.lift_plan import LiftGeometry, PocketBand, SagModel, plan_lift, stage_timing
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
    truth = {"pallet_z": 0.0, "lift": 0.0, "tilt": 0.0, **(truth or {})}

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
    ("insert", "pick_command_m"), ("raise_pick", "pick_command_m"), ("lift", "carry_command_m"),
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
    assert end["hold_command_m"] == pytest.approx(plan.carry_joint_m + plan.sag_loaded_m)
    assert ms.phase == "lift"  # no recover_lower: the forks stay in the pocket at their height


def test_a_raised_lift_that_never_reaches_its_target_times_out_holding():
    plan = raised()
    core, ms, state, _, truth = make("lift", plan=plan)
    ms.lift_command = plan.carry_command_m
    truth["lift"] = plan.carry_joint_m - 0.02  # stuck 20 mm short
    truth["pallet_z"] = plan.pick_m + 0.065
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
