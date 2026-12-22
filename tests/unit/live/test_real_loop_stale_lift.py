"""The lift goes on while the SLAM answer is late (lead 2026-12-23): in the lift and the lowering, with the wheels asked
nothing and standing by their encoders, the forks need no fresh position. The 5 s wait's end stays, no verdict and no
next stage is taken on an old position, and wheels that slip hold the lift."""

import pytest
from test_from_stand import COUNTS_PER_M
from real_loop_rig import MS, Plan
from test_real_loop_operator_wait import at, cut, drives, run_until, seconds, still

from forklift_core.live import real_autonomy as ra


def late(phase):
    r = at(phase)
    r.slam.auto = False
    run_until(r, lambda rec: r.loop._stale_wait is not None, 60)  # noqa: SLF001
    r.tick(2)
    return r


@pytest.mark.parametrize("phase, way", [("lift", 1), ("lower", -1)])
def test_the_lift_goes_on_with_a_late_answer_and_the_wheels_at_zero(phase, way):
    r = late(phase)
    h, k = r.mcu.lift, len(r.transport.sent)
    seconds(r, 1.0)
    assert r.loop.records[-1].branch == "auto" and r.loop._stale_wait is not None  # noqa: SLF001
    assert way * (r.mcu.lift - h) > 0.03
    sent = drives(r, k)
    assert sent and all(still(m) for m in sent)
    r.slam.auto = True
    run_until(r, lambda rec: r.loop._stale_wait is None, 60)  # noqa: SLF001
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running"
    run_until(r, lambda rec: r.core.commands.status != "running", 20000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_the_five_second_end_stays_and_no_stage_is_entered_on_an_old_position():
    r = late("lift")
    seconds(r, 4.4)  # the forks are up, the operator would have confirmed
    assert r.mcu.lift == pytest.approx(r.core.settings["lift_target_m"], abs=0.005) and r.core.ms.phase == "lift"
    run_until(r, lambda rec: r.permit.state == ra.LATCHED, 60)
    assert "slam_stale_timeout" in str(r.core.commands.end_reason)


def test_wheels_that_slip_hold_the_lift():
    r = late("lift")
    seconds(r, 0.3)
    push = 0.02 * COUNTS_PER_M * r.step_ns / 1e9  # both wheels 20 mm/s down a slope, asked nothing

    def slip(ticks):
        for _ in range(ticks):
            r.mcu.counts = [c + push for c in r.mcu.counts]
            r.tick()
        return r.mcu.lift
    before, held = r.mcu.lift, slip(10)
    assert held - before < 0.008  # stopped within a few ticks
    assert slip(40) == pytest.approx(held, abs=1e-3)
    assert r.mcu.lift < r.core.settings["lift_target_m"] - 0.02


def test_only_the_held_ticks_are_taken_off_the_reach_limit():
    r = late("lift")
    t0 = r.loop._t(r.now)  # noqa: SLF001
    seconds(r, 1.0)
    assert r.core.lift_held_s(t0, r.loop._t(r.now)) < 0.05  # noqa: SLF001


def held(r, ticks=10):
    """The lift stays where it is (what was under way at the first such tick runs out within a few)."""
    r.tick(3)
    h = r.mcu.lift
    r.tick(ticks)
    assert r.mcu.lift == pytest.approx(h, abs=1e-3) and r.permit.state == ra.DRIVING
    return r.loop.records[-1].reason


def test_any_other_wait_beside_it_holds_the_lift(monkeypatch):
    """Codex r1 P1-1: the readiness names the late SLAM ahead of an install waited for and of a slow tick."""
    r = late("lift")
    lay = r.core.obstacle["layer"]
    monkeypatch.setattr(type(lay), "installing", lambda self, *a, **k: True, raising=False)
    assert "wait:" in str(held(r))
    monkeypatch.undo()
    r.tick(5)
    r.tick_cost_ns = 31 * MS
    assert held(r, 5)


def test_a_lease_gone_at_the_send_holds_the_lift():
    r = late("lift")
    cut(r)
    r.tick(2)
    h = r.mcu.lift
    r.tick(20)
    assert r.mcu.lift == pytest.approx(h, abs=1e-3)


def test_a_rise_after_the_slip_is_still_an_axis_moving_by_itself():
    """Codex r1 P1-2: the hold after the slip is watched from its own height."""
    r = late("lower")
    seconds(r, 0.4)
    for _ in range(4):
        r.mcu.counts = [c + 0.02 * COUNTS_PER_M * r.step_ns / 1e9 for c in r.mcu.counts]
        r.tick()
    r.mcu.lift += 0.009
    r.mcu.lift_target = r.mcu.lift
    r.tick(3)
    assert r.permit.state == ra.LATCHED and "wait_axis_moved:lift" in str(r.core.commands.end_reason)


def test_the_goal_is_this_stages_even_when_no_whole_tick_of_it_ran():
    """Codex r1 P2-4."""
    r = late("lift")
    r.core.lift_goal_m = 0.0  # the insert's
    h = r.mcu.lift
    seconds(r, 0.5)
    assert r.mcu.lift - h > 0.01


def test_a_lift_without_its_sensor_goes_on_by_its_time(monkeypatch):
    """Codex r1 P2-3: a board that counts no height moves by duty and time; its wait is no rise by itself."""
    from test_real_loop_timed_lift import rig

    r = rig(monkeypatch, rig_args=dict(frames=True, operator="confirm_all", full_transport=True, reloc=True, plan=Plan(1.0, 1.4),
                                       real_layer=True))
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == "lift" and r.permit.state == ra.DRIVING, 20000)
    r.tick(20)
    r.slam.auto = False
    run_until(r, lambda rec: r.loop._stale_wait is not None, 60)  # noqa: SLF001
    h = r.mcu.lift
    seconds(r, 1.0)
    assert r.permit.state == ra.DRIVING and r.mcu.lift > h
    r.slam.auto = True
    run_until(r, lambda rec: r.core.commands.status != "running", 20000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
