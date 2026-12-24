"""The board holds a fault (an overcurrent, a driver's, the emergency button) and the operating run stands for it: a person's
press on the operating page lets it go there, as the driving screen's does (docs/plans/2026-12-25-clear-fault-operating.md).
Nothing goes on by itself: the mission ended, and the truck arms for a new start only."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import FaultFlag, Mode, RejectReason

from test_real_loop_operator_wait import at, seconds


def tripped(mode=Mode.FAULT, faults=FaultFlag.OVERCURRENT_L):
    r = at("approach", fault_clear=True)
    r.mcu.trip(mode, faults)
    r.tick(20)
    assert r.permit.state == ra.LATCHED and r.arbiter.mode == "STOPPED" and r.core.commands.status != "running"
    return r


def press(r, kind="fault_clear", ticks=3):
    rid = r.say(kind)
    r.tick(ticks)
    return next(m for m in reversed(r.console_out) if m.get("request_id") == rid)


def clears(r):
    return [s for s in r.transport.sent if s[1] == "CLEAR_FAULTS"]


@pytest.mark.parametrize("mode, faults", [(Mode.FAULT, FaultFlag.OVERCURRENT_L), (Mode.FAULT, FaultFlag.DRIVER_FAULT_R), (Mode.ESTOP, FaultFlag.ESTOP_INPUT)])
def test_a_press_lets_the_fault_go_and_the_run_can_start_anew(mode, faults):
    r = tripped(mode, faults)
    assert r.loop.real_status(r.now)["why"]["clear"] is True
    seconds(r, 2.0)
    assert not clears(r)  # never by itself
    gen, arms = r.arbiter.control_gen, r.mcu.arms
    assert press(r)["t"] == "ack"
    r.tick(20)
    assert len(clears(r)) == 1 and r.mcu.mode == Mode.DISARMED and not int(r.mcu.faults)
    assert r.arbiter.mode == "STOPPED" and r.arbiter.control_gen == gen + 1  # a boundary: what was asked before it is over
    why = r.loop.real_status(r.now)["why"]
    assert why is not None and why["clear"] is False
    seconds(r, 2.0)  # the wheels seen standing since
    assert r.mcu.arms == arms and r.arbiter.mode == "STOPPED"  # nothing arms by the clear alone
    assert press(r, "rearm")["t"] == "ack"
    assert r.arbiter.mode == "PAUSED" and r.permit.state == ra.OFF and r.mcu.arms == arms


def test_the_disarm_asked_again_every_tenth_of_a_second_does_not_take_the_clear_back():
    """A board in FAULT answers no DISARM, so the permit asks on -- and each one drops what is queued before it."""
    r = tripped()
    for wait in range(8):  # (0.02 s each)
        r.mcu.trip(Mode.FAULT, FaultFlag.OVERCURRENT_L)
        r.say("stop")  # its DISARM is the first of them
        r.tick(5 + wait)
        assert press(r)["t"] == "ack"
        r.tick(5)
        assert len(clears(r)) == wait + 1 and r.mcu.mode == Mode.DISARMED, wait


def test_the_stand_s_own_disarm_does_not_take_it_back_either():
    """Standing unarmed the loop asks a DISARM every second for its clock: whenever the press comes, the clear goes out."""
    r = tripped()
    press(r)
    seconds(r, 2.0)
    for wait in range(48, 53):  # around that second
        n = len(clears(r))
        r.mcu.trip(Mode.FAULT, FaultFlag.OVERCURRENT_L)
        r.permit._disarm_first_ns = None  # noqa: SLF001 -- no DISARM of the permit's own is awaited
        r.tick(3)
        r.permit._disarm_first_ns = None  # noqa: SLF001
        r.permit._anchor_ns = r.now - wait * r.step_ns  # noqa: SLF001
        assert press(r)["t"] == "ack"
        r.tick(5)
        assert len(clears(r)) == n + 1 and r.mcu.mode == Mode.DISARMED, wait
        seconds(r, 1.0)


def test_a_fault_after_a_stop_is_a_stop_of_its_own():
    """A press that waits for the truck to stand must not clear a fault that came after it: the page sees one more stop."""
    r = at("approach", fault_clear=True)
    r.say("stop")
    r.tick(3)
    gen = r.arbiter.control_gen
    r.mcu.trip(Mode.ESTOP, FaultFlag.ESTOP_INPUT)
    r.tick(20)
    assert r.arbiter.control_gen == gen + 1 and r.loop.real_status(r.now)["why"]["clear"] is True


def test_a_clear_the_board_refuses_is_told():
    r = tripped()
    r.mcu.refuse_clear = RejectReason.ESTOP_ACTIVE
    press(r)
    seconds(r, 0.3)
    why = r.loop.real_status(r.now)["why"]
    assert why["clear"] is True and "거부" in why["text"] and "ESTOP_ACTIVE" in why["text"]


@pytest.mark.parametrize("case, reason", [("no_fault", "not_latched"), ("silent", "no_state"), ("no_lease", None)])
def test_what_is_not_there_to_let_go_is_refused(case, reason):
    r = at("approach", fault_clear=True) if case == "no_fault" else tripped()
    if case == "silent":
        r.transport.silent = True
        r.tick(30)
    if case == "no_lease":
        r.lease = "someone-else"
    got = press(r)
    assert got["t"] == "reject" and (reason is None or got["reason"] == reason), got
    r.transport.silent = False
    r.tick(10)
    assert not clears(r)
    if case == "no_fault":
        assert r.core.commands.status == "running"  # a stray press stops nothing


def test_a_fault_while_nothing_runs_is_told_and_let_go_too():
    r = at("approach", fault_clear=True)
    r.say("stop")
    r.tick(3)
    seconds(r, 2.0)
    assert press(r, "rearm")["t"] == "ack" and r.permit.state == ra.OFF
    gen = r.arbiter.control_gen
    r.mcu.trip(Mode.ESTOP, FaultFlag.ESTOP_INPUT)
    seconds(r, 0.5)
    assert r.arbiter.mode == "STOPPED" and r.arbiter.control_gen == gen + 1  # once
    assert r.loop.real_status(r.now)["why"]["clear"] is True
    assert press(r)["t"] == "ack"
    r.tick(10)
    assert r.mcu.mode == Mode.DISARMED and r.arbiter.mode == "STOPPED"
    seconds(r, 2.0)
    assert press(r, "rearm")["t"] == "ack"
