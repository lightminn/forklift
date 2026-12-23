"""The board's command ran out under a program that stopped for a moment: the board stands by itself and lets go of the drive.
Once the program runs in time again it arms anew by itself and the stage goes on (the user, 2026-12-24). A STOP, a fault of the
board or of a driver, an overcurrent and the drive taken over end the mission as before."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import FaultFlag

from test_real_loop_operator_wait import STAGES, at, drives, run_until, seconds, still
from test_real_loop_slow_hold import late_start, late_work, rows


def rearms(r):
    return [e for e in r.permit.events if e.event == "rearm_asked"]


@pytest.mark.parametrize("phase, ms", [(p, 300) for p in STAGES] + [("transport", 110), ("lift", 700)])
def test_the_board_let_go_and_the_stage_goes_on(phase, ms):
    r = at(phase)
    arms, sent, lift = r.mcu.arms, len(r.transport.sent), r.core.ms.lift_command
    late_start(r, ms)
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running", r.loop.records[-1]
    assert r.loop.real_status(r.now)["slow_hold"] is not None
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and r.mcu.arms == arms + 1 and r.core.ms.phase == phase
    assert abs(r.core.ms.lift_command - lift) < 0.02
    assert all(still(m) for m in drives(r, sent)[:-1])
    if (phase, ms) in (("insert", 300), ("lower", 300)):
        run_until(r, lambda rec: r.core.commands.status == "idle")
        assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


@pytest.mark.parametrize("ms", [140, 300])
def test_a_tick_s_own_work_past_the_board_s_command_does_too(ms):
    r = at("transport")
    late_work(r, ms)
    run_until(r, lambda rec: rows(r) and rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and len(rearms(r)) == 1


def test_a_link_quiet_for_a_moment_too():
    r = at("transport")
    r.transport.silent = True
    r.tick(7)
    assert r.core.commands.status == "running" and r.permit.state == ra.REARMING
    r.transport.silent = False
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed"


def test_a_link_that_stays_quiet_ends_it():
    """Without the board's STATEs no scan is placed on the map: the map's own second, before the stand's ten."""
    r = at("transport")
    r.transport.silent = True
    seconds(r, 0.7)
    assert r.core.commands.status == "running" and r.permit.state == ra.REARMING
    seconds(r, 1.0)
    assert r.core.commands.status != "running" and r.permit.reason == "layer_latency_exceeded" and not rearms(r)


def test_nothing_that_lets_it_arm_ends_it_in_ten_seconds():
    r = at("transport")
    late_start(r, 300)
    r.loop._pre_arm_refusal = lambda now: "not_still"  # noqa: SLF001
    seconds(r, 9.5)
    assert r.core.commands.status == "running" and r.permit.state == ra.REARMING and not rearms(r)
    seconds(r, 1.0)
    assert r.core.commands.status != "running" and r.permit.state in (ra.DISARMING, ra.LATCHED)


def test_it_arms_only_once_the_ticks_are_in_time_and_the_truck_stands():
    r = at("transport")
    late_start(r, 300)
    for _ in range(4):  # (the rig scans once a tick: more of them and its map is late)
        late_start(r, 70)
        assert r.permit.state == ra.REARMING and not rearms(r), r.loop.records[-1]
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 200)
    assert len(rearms(r)) == 1


@pytest.mark.parametrize("fault", [FaultFlag.OVERCURRENT_L, FaultFlag.DRIVER_FAULT_R, FaultFlag.ESTOP_INPUT])
def test_a_fault_is_a_person_s(fault):
    r = at("transport")
    r.mcu.faults = fault | FaultFlag.COMMAND_TIMEOUT
    late_start(r, 300)
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r)


@pytest.mark.parametrize("fault", [FaultFlag.OVERCURRENT_L, FaultFlag.ESTOP_INPUT])
def test_a_fault_seen_while_it_waits_is_too(fault):
    r = at("transport")
    late_start(r, 300)
    assert r.permit.state == ra.REARMING
    r.mcu.faults = fault
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r)


def test_a_stop_while_it_waits_ends_it():
    r = at("transport")
    late_start(r, 300)
    r.say("stop")
    r.tick(3)
    assert r.core.commands.status != "running" and r.arbiter.mode == "STOPPED"
    seconds(r, 2.0)
    assert not rearms(r)


def test_a_board_that_started_anew_is_a_person_s():
    r = at("transport")
    late_start(r, 300)
    r.mcu.boot += 1
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r)


def test_an_arm_the_board_does_not_take_is_asked_again():
    r = at("transport")
    late_start(r, 300)
    r.mcu.arm_delay = 60  # 0.6 s: past the ARM's own 0.3 s
    run_until(r, lambda rec: len(rearms(r)) == 1, 200)
    r.tick(20)
    r.mcu.arm_delay, r.mcu._arm_due = 0, None  # noqa: SLF001
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and len(rearms(r)) >= 2


def test_the_operator_s_page_lost_meanwhile_is_waited_for():
    from test_real_loop_operator_wait import back, cut, resume

    r = at("transport")
    late_start(r, 300)
    cut(r)
    seconds(r, 2.0)
    assert r.core.commands.status == "running" and not rearms(r)  # nobody holds the truck: it is not armed
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 400)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running" and len(rearms(r)) == 1


def test_letting_go_again_and_again_is_a_computer_too_slow():
    r = at("transport")
    r.loop.SLOW_HOLDS_MAX = 3
    for k in range(3):
        assert r.core.commands.status == "running", k
        late_start(r, 300)
        if k < 2:
            run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
            r.tick(5)
    r.tick(2)
    assert r.core.commands.status != "running"
