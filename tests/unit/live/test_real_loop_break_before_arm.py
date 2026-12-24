"""A wheel count broken between the submit and the ARM (HIL 2026-12-17, there a gap; since 2026-12-24 a gap with the wheels
standing goes on, test_real_loop_u3b2.py, so a jump here): the odometry is gone, so the layer starts again and the mission ends -- told as the break it is, not as a missing map, and what its text
asks for (the place checked again, the stop cleared, start) starts it with the pallet and the drop still placed."""

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import FaultFlag

from real_loop_rig import Rig
from test_real_loop_console import ask, run_until, start_and_submit


def test_a_wheel_count_broken_before_the_arm_is_told_as_the_break_and_the_start_can_be_pressed_again():
    r = Rig(frames=True, real_requests=True, reloc=True, real_layer=True)
    r.start()
    r.console_out.clear()
    start_and_submit(r)
    run_until(r, lambda rec: r.loop._before_arm(), 50)  # noqa: SLF001
    r.mcu.faults = FaultFlag.ENCODER_JUMP_L
    rec = r.tick()
    r.mcu.faults = FaultFlag(0)
    assert (rec.branch, rec.reason) == ("emergency", "prepare:odometry_break")
    assert r.permit.state == ra.LATCHED and r.core.commands.end_reason == "real:prepare:odometry_break"
    r.tick(100)
    assert r.layer.ok(r.loop._t(r.now))  # noqa: SLF001 -- the map itself is back at once; the place is what is asked for
    gen = r.core.relocalize_generation()
    reply, _ = ask(r, "relocalize_confirm", generation=gen)
    assert reply["t"] == "ack", reply
    run_until(r, lambda rec: r.core.relocalize_generation() is None, 300)
    reply, _ = ask(r, "rearm")
    assert reply["t"] == "ack", reply
    r.tick(30)
    pallet, drop = r.core.targets.pallets["P-S10"], r.core.targets.destinations["D-S10"]
    assert pallet.state != "unknown" and drop is not None
    reply, _ = ask(r, "operator_start")
    assert reply["t"] == "ack", reply
    r.say("mission_submit", pallet_id="P-S10", destination_id="D-S10", targets_revision=r.core.targets.revision)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 600)
