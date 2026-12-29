"""17-a (docs/plans/2026-12-08-real-raised-surface-17a.md 1.4): a raised pick on the real truck. The stand-and-lift
waits for the loop's wheel stand, rises to the pick height within the real reach band and inserts; the lift and the
lowering are the floor's real operator gates with the plan's carry target. Every hook goes through the real truck's
fail-closed contract, so a simulation-only or truth hook raises."""
from __future__ import annotations

from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.mission.core import MissionCore
from forklift_core.mission.hook_contract import TruthAccessViolation, fail_closed_hooks
from forklift_core.mission.lift_plan import LiftGeometry, PocketBand, plan_lift
from forklift_core.mission.state import MissionState

GEOMETRY = LiftGeometry(blade_bottom_m=0.0275, blade_top_m=0.0525, stroke_m=0.25, end_margin_m=0.01)
BUNDLED = PocketBand(floor_m=0.0, ceiling_m=0.065)


def conveyor(pick=0.13):
    return plan_lift(pick, 0.0, geometry=GEOMETRY, band=BUNDLED, load_kg=1.0, sag=None, base_carry_m=0.20)


class Hooks:
    def __init__(self):
        self.lift, self.now, self.stood, self.tips, self.answer = 0.0, 0.0, False, 0.10, None
        self.asked, self.evidence, self.warned, self.calls = [], [], [], []

    def require(self, ok, reason):
        if not ok:
            raise RuntimeError(reason)

    def lift_position(self):
        return self.lift

    def lift_sample(self):
        return self.lift, self.now, 0.01, True, self.lift, self.lift

    def raise_stand(self, t):
        self.calls.append(("raise_stand", t))
        return self.stood

    def tips_outside_face_m(self):
        self.calls.append(("tips",))
        return self.tips

    def surface_evidence(self):
        self.evidence.append(True)
        return None

    def operator_check(self, request):
        self.asked.append(dict(request))
        return self.answer

    def warn(self, t, kind, values, key=None):
        self.warned.append((kind, dict(values)))

    def echo(self, *_a):
        pass

    def record_json(self, v):
        return str(v)

    def snapshot(self, *_a):
        pass


def make(phase, plan, **opts):
    base = Hooks()
    ms = MissionState(phase=phase, phase_started=10.0)
    options = SimpleNamespace(near_tracking_stop_at=None, d7_docking=False, dwells=None, safety_stops=None,
                              home_rear=SimpleNamespace(x_m=1.0, y_m=1.0, yaw_rad=0.0), lift_plan=plan,
                              real_vehicle=True, drive_geometry=None, command_accel_mps2=0.8, **opts)
    core = MissionCore(ms, state={"transitions": [], "near_tracking": {}}, obstacle=None, slam=None,
                       pocket={"check": None, "planning_pickup": np.array([3.0, 0.0, 0.0])}, paths={}, trackers={},
                       geometry=SimpleNamespace(), settings={"lift_target_m": 0.20, "lift_rate_mps": 0.02,
                                                            "steering_command_rate_rad_s": 1.0},
                       pallet_geometry=None, hooks=fail_closed_hooks(base), near=None, options=options)
    core.commands.status, core.commands.mission_id = "running", "m1"
    moved = []
    real_transition = core.transition

    def transition(to, t):
        moved.append(to)
        ms.phase, ms.phase_started = to, float(t)

    core.transition = transition
    return core, ms, base, moved, real_transition


def tick(core, ms, base, t, follow=True):
    base.now = t
    standing = core.raise_pick_wait(t)
    core.lift_and_timers(t, 0.02)
    if follow:
        base.lift = ms.lift_command  # the board follows the command (sag 0)
    return standing


def test_the_real_approach_end_records_the_surface_evidence_and_stands_to_lift():
    core, ms, base, moved, _ = make("approach", conveyor())
    core.arrive(20.0, SimpleNamespace(position_error_m=0.004, yaw_error_rad=0.01))
    assert moved == ["raise_pick"] and base.evidence == [True]
    assert core.state["surface_evidence"]["state"] == "record_only_real"


def test_the_lift_moves_only_on_the_wheel_stand_then_reaches_the_pick_and_inserts():
    plan = conveyor()
    core, ms, base, moved, _ = make("raise_pick", plan)
    t = 10.0
    for _ in range(20):
        t += 0.02
        assert tick(core, ms, base, t) is True
    assert ms.lift_command == 0.0  # no stand evidence yet: the lift waits
    base.stood = True
    while ms.phase == "raise_pick" and t < 30.0:
        t += 0.02
        tick(core, ms, base, t)
    assert moved == ["insert"] and ms.lift_command == pytest.approx(plan.pick_command_m)
    end = core.state["raise_pick"]["end"]
    assert end["measured_lift_m"] == pytest.approx(0.13, abs=0.005) and end["tips_outside_face_m"] == 0.10
    assert core.state["insert_clearance"]["clearance_m"] == "unmeasured_real"
    assert ("insert_clearance_unmeasured" in [k for k, _ in base.warned])


def test_a_lift_by_drive_time_is_there_once_its_drive_is_over_not_only_counted_there(monkeypatch):
    """The camera's look comes after the count has it there; taken then, it would move the height under an insert begun."""
    plan = conveyor()
    core, ms, base, moved, _ = make("raise_pick", plan)
    drive = SimpleNamespace(over=False, done=lambda goal, way: drive.over and (goal, way) == (plan.pick_command_m, 1), limit_s=lambda: 60.0)
    monkeypatch.setattr(core, "_lift_drive", lambda: drive)
    base.stood, t = True, 10.0
    while t < 25.0:
        t += 0.02
        assert tick(core, ms, base, t) is True
    assert not moved and base.lift == pytest.approx(plan.pick_command_m)
    drive.over = True
    tick(core, ms, base, t + 0.02)
    assert moved == ["insert"]


def test_a_lost_wheel_stand_holds_the_measured_height():
    core, ms, base, moved, _ = make("raise_pick", conveyor())
    base.stood, t = True, 10.0
    for _ in range(100):  # 2 s at 0.02 m/s: about 0.04 m up
        t += 0.02
        tick(core, ms, base, t)
    base.stood = False
    base.lift = 0.035  # the forks stood a little lower than the last command
    t += 0.02
    tick(core, ms, base, t, follow=False)
    assert ms.lift_command == pytest.approx(0.035)
    for _ in range(10):
        t += 0.02
        tick(core, ms, base, t, follow=False)
    assert ms.lift_command == pytest.approx(0.035) and moved == []


def test_tips_inside_the_face_at_the_stand_stop_before_the_lift_moves():
    core, ms, base, moved, _ = make("raise_pick", conveyor())
    base.stood, base.tips = True, 0.05
    with pytest.raises(RuntimeError, match="recovery_required:tips_inside_face"):
        tick(core, ms, base, 10.02)
    assert ms.lift_command == 0.0 and core.state["raised_end"]["load"] == "empty"


def test_no_arrival_within_the_real_reach_limit_ends_the_stand_and_lift():
    core, ms, base, moved, _ = make("raise_pick", conveyor())
    base.stood, t = True, 10.0
    with pytest.raises(RuntimeError, match="recovery_required:raise_timeout"):
        while t < 40.0:
            t += 0.02
            tick(core, ms, base, t, follow=False)  # the lift never moves
    assert t > 10.0 + 4.5 + 10.0 - 0.05


def test_the_real_raised_lift_asks_the_operator_at_the_carry_height_about_the_support():
    plan = conveyor()
    core, ms, base, moved, _ = make("lift", plan)
    ms.lift_command = base.lift = plan.pick_command_m
    t = 10.0
    while not base.asked and t < 40.0:
        t += 0.02
        tick(core, ms, base, t)
    assert base.lift == pytest.approx(plan.carry_command_m, abs=0.005)  # 0.24 (within the reach), not 0.20
    assert base.asked[0]["kind"] == "lifted" and base.asked[0]["pick_surface_m"] == pytest.approx(0.13)
    base.answer = (base.asked[0]["serial"], "confirm")
    t += 0.02
    tick(core, ms, base, t)
    assert moved == ["extract"]


def test_forks_standing_at_the_pick_height_are_not_a_residual_lift():
    """Codex 17-a plan r2 P1-2: on a raised pick the residual stand counts only above the pick height's band, so forks
    stuck at the conveyor never open the lifted question."""
    plan = conveyor()
    core, ms, base, moved, _ = make("lift", plan)
    ms.lift_command = plan.pick_command_m
    base.lift, t = plan.pick_command_m, 10.0
    for _ in range(400):  # 8 s standing at the pick height
        t += 0.02
        tick(core, ms, base, t, follow=False)
    assert base.asked == [] and not [k for k, _ in base.warned if k == "lift_target_residual"]


def test_no_simulation_hook_is_reachable_on_the_real_raised_branch():
    core, ms, base, moved, _ = make("lift", conveyor())
    with pytest.raises(TruthAccessViolation):
        core.hooks.fork_load_state()
    assert core._raised_load(conveyor(), 0.13) in ("empty", "loaded", "unknown")  # noqa: SLF001


def test_the_spent_plan_outlives_the_missions_state():
    """Codex 17-a impl r1 P2-3: the plan used once stays spent when the mission's state is cleared at its end."""
    core, ms, base, moved, _ = make("settle", conveyor())
    core._spend_lift_plan(30.0)  # noqa: SLF001
    core.state.pop("lift_plan_spent")
    assert core._raised_plan() is None and core._carry_target_m() == pytest.approx(0.20)  # noqa: SLF001


def test_the_forks_off_the_pick_height_before_the_insert_moves_end_it_holding():
    """Codex 17-a impl r1 P2-1, r2: no stand-and-lift again from the insert -- the raised failure, holding the
    measured height."""
    core, ms, base, moved, _ = make("insert", conveyor())
    base.lift = 0.12
    with pytest.raises(RuntimeError, match="recovery_required:insert_lift_lost"):
        core.raised_insert_lift_lost(40.0)
    assert moved == [] and core.state["raised_end"]["measured_lift_m"] == pytest.approx(0.12)
