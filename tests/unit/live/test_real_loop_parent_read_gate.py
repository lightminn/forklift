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
