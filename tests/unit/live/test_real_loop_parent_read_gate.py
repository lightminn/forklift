"""The read pool's fallback in the loop's process against the ARM (2026-12-07 Jetson, Codex GIL rounds 1-2 P2):
the loop publishes the gate each tick and holds the ARM while a frame is read here."""

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_recognition_feed import ParentReadGate
from forklift_core.mcu_link.messages import Arm

from real_loop_rig import Rig


def _arms(r, since):
    return [m for (_, _, _, m) in r.transport.sent[since:] if isinstance(m, Arm)]


def test_the_gate_is_open_while_disarmed_with_no_mission_and_shut_once_a_mission_is_in():
    r = Rig()
    r.loop.parent_read_gate = gate = ParentReadGate()
    r.start()
    r.tick()
    assert gate.allowed
    r.submit()
    for _ in range(3):  # the submit is taken within a tick, after that tick's publish
        r.tick()
    assert r.core.commands.status in r.loop.MISSION_ACTIVE and not gate.allowed


def test_a_frame_read_in_the_loops_process_holds_the_arm_until_it_ends():
    r = Rig()
    r.loop.parent_read_gate = gate = ParentReadGate()
    r.start()
    r.tick()
    assert gate.enter()  # a fallback frame read began while disarmed
    since = len(r.transport.sent)
    r.submit()
    for _ in range(30):
        r.tick()
    assert _arms(r, since) == [] and r.permit.state == ra.OFF
    gate.leave()
    for _ in range(80):
        r.tick()
        if r.permit.state == ra.DRIVING:
            break
    assert len(_arms(r, since)) == 1 and r.permit.state == ra.DRIVING
    assert not gate.enter()  # armed: no frame may start here


def test_a_frame_read_that_does_not_end_cancels_the_mission_after_the_hold_limit(monkeypatch):
    from forklift_core.live import real_loop

    monkeypatch.setattr(real_loop, "PARENT_READ_HOLD_S", 0.2)
    r = Rig()
    r.loop.parent_read_gate = gate = ParentReadGate()
    r.start()
    r.tick()
    assert gate.enter()  # never left
    since = len(r.transport.sent)
    r.submit()
    for _ in range(60):
        r.tick()
        if r.core.commands.status not in r.loop.MISSION_ACTIVE:
            break
    assert r.core.commands.status == "cancelled" and _arms(r, since) == []
    assert gate.reading == 1  # the read itself is not forced out


def test_the_stands_periodic_disarm_does_not_shut_the_gate_once_disarmed_is_seen():
    r = Rig()
    r.loop.parent_read_gate = gate = ParentReadGate()
    r.start()
    r.tick()
    r.loop._latch_disarm_seen = True  # noqa: SLF001 -- a DISARMED seen after a latch
    r.permit.state = ra.LATCHED
    armed = type(r.permit).armed
    try:
        type(r.permit).armed = property(lambda self: True)  # the refresh DISARM written, its answer not yet in
        r.tick()
        assert gate.allowed
    finally:
        type(r.permit).armed = armed
