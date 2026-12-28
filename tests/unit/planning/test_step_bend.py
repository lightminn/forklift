"""The short way on before the pallet, steered (docs/plans/2026-12-28-steered-step.md)."""
import math

import numpy as np
import pytest

from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
from forklift_core.planning import step_bend as sb

DEPTH_M = 0.21


def off(pose, face):
    """(what the truck's axis is off at the face, the angle) of a truck at ``pose``."""
    c, s = math.cos(face[2]), math.sin(face[2])
    dx, dy, turn = pose[0] - face[0], pose[1] - face[1], pose[2] - face[2]
    return (-s * dx + c * dy) - math.tan(turn) * (c * dx + s * dy), turn


@pytest.mark.parametrize("side, deg", [(0.02, 0.0), (-0.02, 0.0), (0.0, 1.5), (0.015, -1.5), (0.02, 2.0)])
def test_the_bends_take_out_most_of_what_the_stand_is_off(side, deg):
    face = (1.45, side, math.radians(deg))
    bend = sb.pick(face, 0.27, DEPTH_M)
    poses, kappas = sb.way((0.0, 0.0, 0.0), bend, 0.27)
    room = [abs(o) + DEPTH_M * abs(math.tan(t)) for o, t in (off((0.27, 0.0, 0.0), face), off(poses[-1], face))]
    assert room[1] < max(0.5 * room[0], 0.006)  # (6 mm: turned about the face's middle, straight on is as good)
    assert np.abs(kappas).max() <= sb.BEND_MAX_INV_M
    assert np.hypot(*np.diff(poses[:, :2], axis=0).T).sum() == pytest.approx(0.27, abs=1e-4)
    assert np.all(kappas[-4:] == 0.0)  # the wheels come back to the middle on the way


def test_in_line_or_too_short_it_is_not_bent():
    assert sb.pick((1.45, 0.0, 0.0), 0.27, DEPTH_M) == (0.0, 0.0)
    assert sb.pick((1.45, 0.02, 0.0), 0.10, DEPTH_M) is None


def test_the_follower_drives_it_and_ends_with_the_wheels_in_the_middle():
    face = (1.45, 0.02, math.radians(1.0))
    poses, kappas = sb.way((0.0, 0.0, 0.0), sb.pick(face, 0.27, DEPTH_M), 0.27)
    follow = RearAxlePathTracker(poses, np.ones(len(poses)), kappas, TrackerConfig(
        cruise_speed_mps=0.06, max_curvature_inv_m=0.9, lookahead_m=sb.LOOKAHEAD_M, position_tolerance_m=0.008,
        yaw_tolerance_rad=0.02))
    x, y, yaw, v, kappa = 0.0, 0.0, 0.0, 0.0, float(kappas[0])
    for _ in range(1000):
        cmd = follow.update((x, y, yaw), v, 0.02)
        if cmd.status == "arrived":
            break
        kappa += max(-0.03, min(0.03, cmd.curvature_inv_m - kappa))  # the wheels turn at 1.5 1/m a second
        v += 0.3 * (cmd.speed_mps - v)
        x, y, yaw = x + v * 0.02 * math.cos(yaw), y + v * 0.02 * math.sin(yaw), yaw + kappa * v * 0.02
    assert cmd.status == "arrived" and abs(kappa) < 0.02
    before, after = off((0.27, 0.0, 0.0), face), off((x, y, yaw), face)
    assert abs(after[0]) + DEPTH_M * abs(after[1]) < 0.5 * (abs(before[0]) + DEPTH_M * abs(before[1]))
