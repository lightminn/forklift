"""The short way on before the pallet, steered (docs/plans/2026-12-28-steered-step.md)."""
import math

import numpy as np
import pytest

from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
from forklift_core.planning import step_bend as sb

DEPTH_M, ROOM_M, CENTRE_M, SEAT = 0.21, 0.025, 0.15, (0.02, 0.02)
ASKED = {"depth_m": DEPTH_M, "room_m": ROOM_M, "centre_m": CENTRE_M, "seat": SEAT}


def used(pose, face):
    """The largest share of what the line-up allows that a truck at ``pose`` uses up (over 1: it does not go in)."""
    o, t = off(pose, face)
    tan = math.tan(t)
    return max((abs(o) + DEPTH_M * abs(tan)) / ROOM_M, abs(tan) / SEAT[1], abs(o + CENTRE_M * tan) / SEAT[0])


def off(pose, face):
    """(what the truck's axis is off at the face, the angle) of a truck at ``pose``."""
    c, s = math.cos(face[2]), math.sin(face[2])
    dx, dy, turn = pose[0] - face[0], pose[1] - face[1], pose[2] - face[2]
    return (-s * dx + c * dy) - math.tan(turn) * (c * dx + s * dy), turn


@pytest.mark.parametrize("side, deg", [(0.025, 0.0), (-0.025, 0.0), (0.0, 1.5), (0.0, -1.5), (0.015, 1.5), (-0.03, -1.8)])
def test_a_stand_a_little_off_is_brought_into_line(side, deg):
    face = (1.45, side, math.radians(deg))
    bend = sb.pick(face, 0.27, **ASKED)
    poses, kappas = sb.way((0.0, 0.0, 0.0), bend, 0.27)
    was, now = used((0.27, 0.0, 0.0), face), used(poses[-1], face)
    assert was > 1.0 > now
    assert np.abs(kappas).max() <= sb.BEND_MAX_INV_M
    assert np.hypot(*np.diff(poses[:, :2], axis=0).T).sum() == pytest.approx(0.27, abs=1e-4)
    assert np.all(kappas[-4:] == 0.0)  # the wheels come back to the middle on the way


def test_a_stand_too_far_off_for_one_step_is_brought_nearer():
    face = (1.45, 0.015, math.radians(-1.5))  # beside it, and turned away from it
    poses, _ = sb.way((0.0, 0.0, 0.0), sb.pick(face, 0.27, **ASKED), 0.27)
    assert 1.0 < used(poses[-1], face) < used((0.27, 0.0, 0.0), face)


def test_in_line_or_too_short_it_is_not_bent():
    assert sb.pick((1.45, 0.0, 0.0), 0.27, **ASKED) == (0.0, 0.0)
    assert sb.pick((1.45, 0.02, 0.0), 0.10, **ASKED) is None


def test_the_follower_drives_it_and_ends_with_the_wheels_in_the_middle():
    face = (1.45, 0.02, math.radians(1.0))
    poses, kappas = sb.way((0.0, 0.0, 0.0), sb.pick(face, 0.27, **ASKED), 0.27)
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
    assert used((0.27, 0.0, 0.0), face) > 1.0 and used((x, y, yaw), face) < 1.0
