"""An encoder gap between the submit and the ARM (HIL 2026-12-17: the model process held 55 ms by the host): the odometry
is gone, so the layer starts again and the mission ends -- told as the break it is, not as a missing map."""

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import FaultFlag

from real_loop_rig import Rig


def test_an_encoder_gap_before_the_arm_is_told_as_the_break():
    r = Rig(frames=True, operator="confirm_all", real_layer=True)
    r.start()
    r.tick(40)
    r.submit()
    while not r.loop._before_arm():  # noqa: SLF001
        r.tick()
    r.mcu.faults = FaultFlag.ENCODER_GAP
    rec = r.tick()
    r.mcu.faults = FaultFlag(0)
    assert (rec.branch, rec.reason) == ("emergency", "prepare:odometry_break")
    assert r.permit.state == ra.LATCHED and r.core.commands.end_reason == "real:prepare:odometry_break"
    r.tick(100)
    assert r.layer.ok(r.loop._t(r.now))  # noqa: SLF001 -- the map itself is back at once
    assert r.core.relocalize_generation() is not None  # what is left is the pose
