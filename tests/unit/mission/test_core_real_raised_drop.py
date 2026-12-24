"""docs/plans/2026-12-17-raised-drop.md 4: the real truck puts a pallet down on a support -- the forks stay at its
height until they are out, go down once, and only then the SLAM hold is released and the return begins."""
from __future__ import annotations

from types import SimpleNamespace

import pytest

from test_core_real_raised import BUNDLED, GEOMETRY, make, tick

from forklift_core.mission.lift_plan import plan_lift
from forklift_core.plant.put_down import FLOAT_M


def onto(drop=0.10, pick=0.0):
    return plan_lift(pick, drop, geometry=GEOMETRY, band=BUNDLED, load_kg=1.0, sag=None, base_carry_m=0.20)


class Drive:
    """The lift by drive time: at the goal as soon as ``run`` is called; ``held``: a support holds the motor."""

    short, held = False, False

    def __init__(self, base):
        self.base, self.calls = base, []

    def done(self, goal, way):
        return way < 0 and goal == 0.0 and self.held or (goal - self.base.lift) * way <= 0.004

    def limit_s(self):
        return 0.0

    def floor(self):
        self.calls.append(0.0)
        self.base.lift = 0.0

    def stands_at(self, height):
        self.calls.append(height)
        self.base.lift = height


def standing(core):
    core.safety_speed = lambda: SimpleNamespace(standing=lambda v: True, valid=True)


def lowered(plan, drive=False):
    core, ms, base, moved, _ = make("lower", plan)
    standing(core)
    ms.lift_command = base.lift = plan.carry_command_m
    if drive:
        base.drive = Drive(base)
        type(base).lift_drive = lambda self: getattr(self, "drive", None)
    t = 10.0
    while not base.asked and t < 30.0:
        t += 0.02
        tick(core, ms, base, t, follow=not drive)
        if drive and t > 15.0:
            base.lift, base.drive.held = plan.drop_command_m + 0.002, True  # what the drive time says; the real forks may be higher
    return core, ms, base, moved, t


@pytest.fixture(autouse=True)
def _no_drive_left():
    from test_core_real_raised import Hooks

    yield
    if "lift_drive" in vars(Hooks):
        del Hooks.lift_drive


def answer(base, verdict="confirm"):
    base.answer = (base.asked[-1]["serial"], verdict)


def test_the_forks_stay_at_the_drop_height_until_they_are_out_and_then_go_down():
    plan = onto()
    core, ms, base, moved, t = lowered(plan)
    assert base.asked[-1]["kind"] == "settled" and base.asked[-1]["drop_surface_m"] == pytest.approx(0.10)
    assert base.lift == pytest.approx(0.10, abs=0.005)
    answer(base)
    tick(core, ms, base, t + 0.02)
    assert moved == ["withdraw"] and core._raised_plan() is plan  # noqa: SLF001
    for k in range(200):
        tick(core, ms, base, t + 0.04 + 0.02 * k)
    assert base.lift == pytest.approx(0.10, abs=0.001)  # inside the pocket it never goes lower
    ms.phase, ms.phase_started, t = "settle", 40.0, 40.0
    base.stood, n = True, len(base.asked)
    while len(base.asked) == n and t < 45.0:
        t += 0.02
        tick(core, ms, base, t)
    assert base.asked[-1]["kind"] == "withdrawn" and base.asked[-1]["tips_over"] is False
    assert base.lift == pytest.approx(0.10, abs=0.001)
    answer(base)
    while ms.phase == "settle" and t < 70.0:
        t += 0.02
        tick(core, ms, base, t)
    assert moved[-1] == "complete" and base.lift < 0.012
    assert len({a["serial"] for a in base.asked if a["kind"] == "withdrawn"}) == 1
    assert core._raised_plan() is None  # noqa: SLF001 -- the job's plan is over


def test_the_forks_stop_where_they_are_while_the_wheels_do_not_stand():
    core, ms, base, moved, _ = make("settle", onto())
    standing(core)
    core.state["raised_settle"] = {"phase_started": 10.0, "open": True, "lowering": True, "lowering_s": 10.0,
                                   "down_s": None, "release_scheduled_s": None}
    ms.lift_command = base.lift = 0.08
    for k in range(50):
        tick(core, ms, base, 10.02 + 0.02 * k)
    assert ms.lift_command == pytest.approx(0.08) and moved == []


def test_tips_over_the_support_are_told_in_the_question():
    core, ms, base, moved, _ = make("settle", onto())
    standing(core)
    ms.lift_command = base.lift = 0.10
    base.stood, base.tips, t = True, 0.02, 10.0
    while not base.asked and t < 15.0:
        t += 0.02
        tick(core, ms, base, t)
    assert base.asked[-1]["tips_over"] is True


def test_the_slam_hold_is_released_only_with_the_forks_down():
    core, ms, base, moved, _ = make("settle", onto())
    standing(core)
    core.slam = {"tracker": SimpleNamespace(mode="holding"), "stop_now": True}
    ms.lift_command = base.lift = 0.10
    base.stood, t = True, 10.0
    while not base.asked:
        t += 0.02
        tick(core, ms, base, t)
    answer(base)
    while core.slam.get("pending_release") is None and t < 40.0:
        assert moved == []
        t += 0.02
        tick(core, ms, base, t)
    assert base.lift < 0.012 and moved == []  # it waits for the release
    core.slam["pending_release"] = None
    tick(core, ms, base, t + 0.02)
    assert moved == ["complete"]


def test_a_pallet_past_its_supports_edge_is_asked_before_the_lowering():
    core, ms, base, moved, _ = make("transport", onto())
    standing(core)
    over = [0.03]
    type(base).drop_overhang_m = lambda self, pose: over[0]
    type(base).rear = lambda self: (0.0, 0.0, 0.0)
    core.geometry.inserted_offset_m = 0.3
    try:
        assert core._drop_overhang_wait(20.0) is False and base.asked == []  # noqa: SLF001 -- 3 cm: as it is
        ms.phase_started, over[0] = 21.0, 0.08
        assert core._drop_overhang_wait(21.0) is True  # noqa: SLF001
        assert base.asked[-1]["kind"] == "overhang" and base.asked[-1]["overhang_m"] == pytest.approx(0.08)
        answer(base)
        assert core._drop_overhang_wait(21.02) is False and core._drop_overhang_wait(21.04) is False  # noqa: SLF001
        ms.phase_started = 22.0
        core._operator["request"] = None  # noqa: SLF001
        core._drop_overhang_wait(22.0)  # noqa: SLF001
        answer(base, "reject")
        with pytest.raises(RuntimeError, match="not over its support"):
            core._drop_overhang_wait(22.02)  # noqa: SLF001
    finally:
        del type(base).drop_overhang_m, type(base).rear


def test_by_drive_time_the_operator_steps_the_forks_and_the_support_sets_the_height():
    plan = onto()
    core, ms, base, moved, t = lowered(plan, drive=True)
    first = base.asked[-1]["serial"]
    assert base.asked[-1]["lift_steps"] is True
    at = base.lift
    assert core.nudge_lower(t, -1) is None
    assert core.operator_open() is None  # closed while it drives
    tick(core, ms, base, t + 0.02, follow=False)
    assert core.lift_goal_m == pytest.approx(at - 0.01) and core.lower_way == -1
    base.lift = core.lift_goal_m
    tick(core, ms, base, t + 0.04, follow=False)
    assert base.asked[-1]["serial"] > first
    assert core.nudge_lower(t, 1) is None and core.lower_way == 1
    base.lift = core.lift_goal_m = core.lower_nudge["goal_m"]
    tick(core, ms, base, t + 0.06, follow=False)
    answer(base)
    tick(core, ms, base, t + 0.08, follow=False)
    assert base.drive.calls == [pytest.approx(0.10)] and moved == []  # off the support first, not to drag it along
    tick(core, ms, base, t + 0.10, follow=False)
    assert core.lift_goal_m == pytest.approx(0.10 + FLOAT_M) and core.lower_way == 1 and moved == []
    base.lift = core.lift_goal_m
    tick(core, ms, base, t + 0.12, follow=False)
    assert moved == ["withdraw"]
    assert core.nudge_lower(t, -1) == "no_lift_step"


def test_a_step_down_near_the_counted_floor_is_still_one_step():
    core, ms, base, moved, t = lowered(onto(0.02), drive=True)
    base.lift = 0.008  # what the drive time says: a goal of 0 would be a drive to the floor
    assert core.nudge_lower(t, -1) is None
    assert base.lift - core.lift_goal_m == pytest.approx(0.01) and core.lift_goal_m > 0.0


def test_a_job_raised_only_at_its_drop_picks_off_the_floor():
    core, ms, base, moved, _ = make("approach", onto())
    core.arrive(20.0, SimpleNamespace(position_error_m=0.004, yaw_error_rad=0.01))
    assert moved == ["insert"] and base.evidence == [] and base.warned == []


def test_a_low_carry_over_the_drops_support_is_told_with_the_lifted_question():
    plan = onto(0.15)
    core, ms, base, moved, _ = make("lift", plan)
    ms.lift_command = plan.carry_command_m
    base.lift, t = plan.carry_command_m - 0.03, 10.0
    while not base.asked and t < 30.0:
        t += 0.02
        tick(core, ms, base, t, follow=False)
    assert base.asked[-1]["drop_room_m"] == pytest.approx(plan.rise_drop_m - 0.03)
