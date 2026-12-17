"""The transport that puts the pallet down on a support (docs/plans/2026-12-17-raised-drop.md 4) through the real loop on
the fake truck: where its forks truly are at every stage, with the lift's encoder and by drive time."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest

from forklift_core.live import real_lift_plan as rlp
from forklift_core.live.real_loop import RealLoop
from forklift_core.mission.lift_plan import LiftGeometry, PocketBand, plan_lift
from real_loop_rig import Rig
from test_real_loop_operator_wait import Plan, back, cut, drives, resume, run_until, seconds, sink, still
from test_real_loop_timed_lift import rig as timed_rig

DROP_M = 0.10
GEOMETRY = LiftGeometry(blade_bottom_m=0.0275, blade_top_m=0.0525, stroke_m=0.25, end_margin_m=0.01)
BLADES = ((-0.1, 0.25, 0.05, 0.1), (-0.1, 0.25, -0.1, -0.05))


def onto(r, drop=DROP_M, overhang=None):
    plan = plan_lift(0.0, drop, geometry=GEOMETRY, band=PocketBand(0.0, 0.065), load_kg=1.0, sag=None, base_carry_m=0.08)
    r.loop.raised_lift, r.core.options.lift_plan = rlp.RealLift(plan=plan, record={}, blades_xy=BLADES), plan
    hooks = object.__getattribute__(r.core.hooks, "_base")
    hooks._raise_stand, hooks._raise_tips = r.loop.raise_stand, r.loop.raise_tips  # noqa: SLF001
    hooks._drop_overhang = lambda pose: overhang  # noqa: SLF001
    return plan


def run(r, each=None, limit=30000):
    r.submit()
    seen = []
    for _ in range(limit):
        r.tick()
        if each is not None:
            each(r)
        seen.append((r.core.ms.phase, r.mcu.lift, max(r.mcu.cmd) < 0.0))
        if r.core.commands.status in ("done", "failed", "cancelled", "recovery_required"):
            return seen
    raise AssertionError(f"not over: {r.core.ms.phase} {r.loop.records[-1]}")


def heights(seen, *phases):
    return [h for p, h, _ in seen if p in phases]


def starts(seen) -> list:
    """The forks' height at each start of the wheels in the withdraw."""
    return [h for (_, _, was), (p, h, now) in zip(seen, seen[1:]) if p == "withdraw" and now and not was]


def test_the_forks_come_out_at_the_supports_height_and_go_down_before_the_return():
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    plan, settle = onto(r), {}
    seen = run(r, lambda r: settle.update(r.core.state.get("raised_settle") or {}))
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert [kind for kind, _ in r.asked] == ["lifted", "settled", "withdrawn"]
    assert min(heights(seen, "transport")) == pytest.approx(plan.carry_command_m, abs=0.005)
    out = heights(seen, "withdraw")
    assert min(out) > DROP_M - 0.005 and max(out) < DROP_M + 0.005
    assert max(heights(seen, "return_home")) < 0.012
    assert settle["down_s"] > settle["lowering_s"]
    assert r.core._raised_plan() is None  # noqa: SLF001


def test_the_tips_are_read_from_the_nearer_of_the_pallets_face_and_its_supports():
    core = SimpleNamespace(ms=SimpleNamespace(phase="settle"), placed_pose_now=lambda: (3.0, 0.0, 0.0),
                           options=SimpleNamespace(rear_axle_offset_m=-0.3), geometry=SimpleNamespace(pallet_depth_m=0.6))
    lp = SimpleNamespace(raised_lift=rlp.RealLift(plan=object(), blades_xy=((0.0, 0.5, 0.05, 0.1),)), core=core,
                         _rear_now=(1.0, 0.0, 0.0), placement=SimpleNamespace(drop={"pose": [2.96, 0.0, 0.0]}))
    assert RealLoop.raise_tips(lp) == pytest.approx(0.86)  # the tips at 1.8, the support's front at 2.66
    lp.placement.drop = None
    assert RealLoop.raise_tips(lp) == pytest.approx(0.9)
    core.placed_pose_now = lambda: None
    assert math.isnan(RealLoop.raise_tips(lp))


@pytest.mark.parametrize("wait", [0, 100], ids=["at its start", "in a wait"])
def test_forks_that_sank_before_the_withdraw_go_back_up_first(wait):
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    onto(r)
    n, inner = [0], r.loop._ready  # noqa: SLF001
    r.loop._ready = lambda now, stage, *a, **k: ("wait:test" if 0 < n[0] <= wait and stage == "drive"  # noqa: SLF001
                                            else inner(now, stage, *a, **k))

    def sink(r):
        n[0] += r.core.ms.phase == "withdraw"
        if n[0] == wait // 2 + 1 and r.core.ms.phase == "withdraw":
            r.mcu.lift = r.mcu.lift_target = DROP_M - 0.02

    seen = run(r, sink)
    assert r.core.commands.status == "done", r.core.commands.end_reason
    assert min(heights(seen, "withdraw")) < DROP_M - 0.015
    assert starts(seen) and min(starts(seen)) > DROP_M - 0.0055


def test_after_the_operators_wait_the_forks_are_measured_against_the_drop_height():
    """Codex PR 2 round 2 P1: a few mm low as the wait began and a few more in it -- neither alone is over the limit."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, real_layer=True, plan=Plan(1.0, 1.4))
    r.arbiter.config = replace(r.arbiter.config, auto_lease_loss="wait")
    r.start()
    onto(r)
    r.submit()
    moving = lambda: bool(drives(r, -3)) and not still(drives(r, -3)[-1])  # noqa: E731
    run_until(r, lambda rec: r.core.ms.phase == "withdraw" and moving())
    r.mcu.lift = r.mcu.lift_target = DROP_M - 0.004
    cut(r)
    seconds(r, 1.0)
    low = r.mcu.lift
    sink(r, 0.0045)
    seconds(r, 0.5)
    assert DROP_M - low < 0.005 < DROP_M - r.mcu.lift
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    sent = len(r.transport.sent)
    run_until(r, lambda rec: any(not still(m) for m in drives(r, sent)), 600)
    assert r.mcu.lift > DROP_M - 0.0055 and r.core.commands.status == "running"


@pytest.mark.parametrize("top", [DROP_M - 0.004, DROP_M - 0.02])
def test_forks_that_do_not_come_back_up_still_come_out_and_the_operator_is_asked(top):
    """A raise that does not arrive is told and passed over; the question waits for the wheels alone."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    onto(r)

    def stuck(r):
        if r.core.ms.phase in ("withdraw", "settle"):
            r.mcu.lift = min(r.mcu.lift, top)

    seen = run(r, stuck)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete"), r.core.commands.end_reason
    assert [kind for kind, _ in r.asked] == ["lifted", "settled", "withdrawn"]
    assert max(heights(seen, "return_home")) < 0.012


def test_past_the_supports_edge_the_operator_is_asked_before_the_lowering():
    r = Rig(frames=True, operator="confirm_all", full_transport=True)
    r.start()
    onto(r, overhang=0.08)
    run(r)
    assert r.core.commands.status == "done"
    assert [kind for kind, _ in r.asked] == ["lifted", "overhang", "settled", "withdrawn"]


@pytest.mark.parametrize("up,down", [(1.0, 1.0), (1.15, 0.85), (0.85, 1.15)])
def test_by_drive_time_the_operator_brings_the_forks_to_the_support(monkeypatch, up, down):
    r = timed_rig(monkeypatch, up=up, down=down)
    onto(r)
    hooks = object.__getattribute__(r.core.hooks, "_base")
    at, inner, steps = [], hooks.operator_check, []

    def look(request):
        if request["kind"] != "settled":
            return inner(request)
        off = r.mcu.lift - DROP_M  # what the operator sees
        if abs(off) > 0.006 and len(steps) < 12:
            steps.append((request["serial"], -1 if off > 0 else 1))
            return None
        at.append(r.mcu.lift)
        return inner(request)

    hooks.operator_check = look

    def step(r):
        if steps and steps[-1] is not None and len(steps) % 2:
            assert r.core.nudge_lower(r.loop._t(r.now), steps[-1][1]) is None  # noqa: SLF001
            steps.append(None)

    seen = run(r, step)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete"), r.core.commands.end_reason
    assert at and abs(at[-1] - DROP_M) <= 0.006 and bool(steps) == (up != 1.0)
    out = heights(seen, "withdraw")
    assert max(out) - min(out) < 1e-9  # no press inside the pocket
    assert max(heights(seen, "return_home")) < 0.005 and not math.isnan(r.loop.lift_view()["height_m"])


@pytest.mark.parametrize("cut_s", [0.3, 0.2])
def test_a_lowering_the_board_ended_early_goes_on_before_the_return(monkeypatch, cut_s):
    """Codex PR 2 rounds 1-2 P2: by drive time every press of it was over with the forks 4 cm up (8 cm: twice), and
    nobody is asked."""
    r = timed_rig(monkeypatch)
    onto(r)

    def early(r):
        r.mcu.cut_low_s = cut_s if r.core.ms.phase == "settle" else None

    seen = run(r, early)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete"), r.core.commands.end_reason
    assert max(heights(seen, "return_home")) < 0.012
