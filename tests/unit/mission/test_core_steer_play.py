"""The steering play inverse in the core's command assembly (docs/plans/2026-12-10-sim-real-defects.md 3.1)."""

import sys
from pathlib import Path

import numpy as np
import pytest

from forklift_core.control import ackermann_command
from forklift_core.control.steering_play import SteeringPlayLearner

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_core_kinematics import GEOMETRY, assemble, make  # noqa: E402


def make_on(phase="transport", half=0.05, **kw):
    core, _ = make(phase=phase, **kw)
    core.options.steer_play_learn = "on"
    p = core.steer_play
    p.half_up = p.half_down = half
    return core


def test_off_by_default_nothing_changes():
    core, _ = make()
    assert core.steer_play is None
    assert core.steer_play_record() is None
    core.steer_play_observe(0.01, 0.001)  # a no-op
    out = assemble(core, np.zeros(2), dt=1.0)
    assert np.allclose(out.steering_command, ackermann_command(0.4, 0.2, GEOMETRY).steering_rad)


def test_a_path_following_tick_adds_the_learned_play_on_the_side_pushed_from():
    core = make_on()
    assert isinstance(core.steer_play, SteeringPlayLearner) and core.steer_play.max_half_rad == pytest.approx(0.0585)
    d = np.asarray(ackermann_command(0.4, 0.2, GEOMETRY).steering_rad)
    out = assemble(core, np.zeros(2), dt=1.0)  # dt 1 s: the slew reaches the target
    assert np.allclose(out.steering_command, d + 0.05)
    assert core.steer_play_record()["half_up_rad"] == pytest.approx(0.05)


@pytest.mark.parametrize("phase", ["insert", "lift", "extract", "lower", "withdraw"])
def test_the_pocket_phases_are_left_alone(phase):
    core = make_on(phase=phase)
    out = assemble(core, np.zeros(2), dt=1.0)
    assert np.allclose(out.steering_command, ackermann_command(0.4, 0.2, GEOMETRY).steering_rad)


def test_a_hold_keeps_the_steering_held():
    core = make_on()
    held = np.array([0.1, 0.1])
    out = assemble(core, held.copy(), dt=1.0, holds=(False, True, False, False, False))
    assert np.allclose(out.steering_command, held)


def test_the_near_tracker_and_a_scene_escape_are_left_alone():
    core = make_on(phase="approach")
    core.near = {"tracker": object(), "commands": type("C", (), {"add": lambda *a: None})()}
    out = assemble(core, np.zeros(2), dt=1.0)
    assert np.allclose(out.steering_command, ackermann_command(0.4, 0.2, GEOMETRY).steering_rad)
    core = make_on()
    core.scene_escape = object()
    out = assemble(core, np.zeros(2), dt=1.0)
    assert np.allclose(out.steering_command, ackermann_command(0.4, 0.2, GEOMETRY).steering_rad)


def test_a_teleop_target_goes_through_the_same_inverse():
    core = make_on()
    d = np.array([0.1, 0.12])
    assert np.allclose(core.steer_play_target(d, np.zeros(2)), d + 0.05)
    off, _ = make()
    assert np.allclose(off.steer_play_target(d, np.zeros(2)), d)


def test_a_scene_replan_presteer_is_left_alone():
    """Codex fix round 5 P2: the replan's standing presteer settles on the nominal angle before an escape exists."""
    core = make_on()
    core.scene_replan.active = lambda: True
    out = assemble(core, np.zeros(2), dt=1.0)
    assert np.allclose(out.steering_command, ackermann_command(0.4, 0.2, GEOMETRY).steering_rad)


def test_a_preview_is_the_target_and_changes_nothing():
    core = make_on()
    d = np.array([0.1, 0.12])
    side = core.steer_play.side
    assert np.allclose(core.steer_play_preview(d, np.zeros(2)), d + 0.05) and core.steer_play.side == side
    off, _ = make()
    assert np.allclose(off.steer_play_preview(d, np.zeros(2)), d)
