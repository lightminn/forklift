"""Teleop console (e) design 2 (docs/plans/2026-12-07-teleop-video-mode.md): one video switch for the page and the
vehicle. With ``video_enabled`` off the arbiter refuses every video command (``video_off``), registered frame or not,
without a preempt; the shared default stays on, so the Isaac consoles are unchanged."""

import itertools

import pytest

from forklift_core.safety.arbiter import Arbiter, ArbiterConfig, Feedback

EPOCH = 3
SAFE = {"load": {"loaded": False}, "fork_in_pocket": {"value": False}, "near": None,
        "frame": {"hold": "none", "slam": True}, "mission": {"phase": "observe"}}


def rig(**cfg):
    counter = itertools.count(1)
    a = Arbiter(EPOCH, ArbiterConfig(**cfg), lambda: f"tok{next(counter)}")
    a.connect("op", 0.0)
    lease_id = a.handle("op", {"t": "lease_request", "request_id": "L", "session_epoch": EPOCH}, 0.0)["lease_id"]
    t = 0.0
    for _ in range(40):
        t += 1 / 120
        a.observe(t, Feedback(t, 0.0))
        a.step(t, SAFE, (0.0, 0.0))
    a.last_safety = SAFE
    base = {"session_epoch": EPOCH, "lease_id": lease_id}
    a.handle("op", {**base, "t": "mode_request", "request_id": "M", "control_gen": a.control_gen, "to": "TELEOP"}, t)
    arm = a.handle("op", {**base, "t": "arm", "request_id": "A", "control_gen": a.control_gen}, t)
    return a, base, t, arm["arm_gen"]


def command(a, base, arm_gen, tick, seq, **fields):
    return {**base, "t": "teleop", "control_gen": a.control_gen, "arm_gen": arm_gen, "seq": seq,
            "echo": {"state_seq": tick["state_seq"], "token": tick["token"]}, "mode": "direct", "deadman": True,
            "speed_ratio": 0.5, "curvature_ratio": 0.0, "lift_dir": 0, **fields}


def test_the_shared_default_keeps_video_on():
    assert ArbiterConfig().video_enabled is True


def test_with_video_off_a_video_command_on_a_fresh_registered_frame_is_refused_without_a_preempt():
    a, base, t, arm_gen = rig(video_enabled=False)
    a.register_frame(7, t - 0.01)
    tick = a.tick(t)
    gen = a.control_gen
    a.handle("op", command(a, base, arm_gen, tick, 1, mode="video", frame_echo={"frame_id": 7}), t)
    assert a.last_teleop_reject == "video_off" and a.teleop is None
    assert a.armed and a.preempt_latch is None and a.control_gen == gen  # nothing was driving on video


def test_with_video_off_direct_commands_still_drive():
    a, base, t, arm_gen = rig(video_enabled=False)
    tick = a.tick(t)
    a.handle("op", command(a, base, arm_gen, tick, 1), t)
    assert a.teleop is not None and a.teleop["mode"] == "direct"


def test_with_video_off_a_refused_video_command_leaves_the_last_direct_deadline_to_stop_the_truck():
    a, base, t, arm_gen = rig(video_enabled=False)
    tick = a.tick(t)
    a.handle("op", command(a, base, arm_gen, tick, 1), t)
    a.handle("op", command(a, base, arm_gen, tick, 2, mode="video", frame_echo={"frame_id": 1}), t + 0.1)
    assert a.last_teleop_reject == "video_off" and a.teleop["deadline"] == pytest.approx(t + 0.30)
    a.observe(t + 0.31, Feedback(t + 0.31, 0.2))
    assert not a.armed and a.preempt_latch == "expired"


def test_with_video_on_a_fresh_video_command_drives_as_before():
    a, base, t, arm_gen = rig(video_enabled=True, camera_latency_bound_s=0.10)
    a.register_frame(7, t - 0.25)  # its video deadline (t + 0.15) comes before the command age (t + 0.30)
    tick = a.tick(t)
    a.handle("op", command(a, base, arm_gen, tick, 1, mode="video", frame_echo={"frame_id": 7}), t)
    assert a.teleop is not None and a.teleop["mode"] == "video"
    assert a.teleop["deadline"] == pytest.approx(t - 0.25 + 0.5 - 0.10)


def test_video_enabled_must_be_a_bool():
    with pytest.raises(ValueError):
        ArbiterConfig(video_enabled=1)
