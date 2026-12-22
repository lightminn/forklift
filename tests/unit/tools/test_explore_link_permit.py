"""The autonomous survey's permit through the loose steering link (docs/plans/2026-12-22-explore-steer-link.md): turning
left the wheels turn less than the motor says, and what stands there must stop the truck."""

import math
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / "tools"), str(ROOT / "tests" / "unit" / "tools")]

import teleop_bridge as tb  # noqa: E402
from test_bridge_scan import VEH, World  # noqa: E402

from forklift_core.live import real_teleop as rt  # noqa: E402
from forklift_core.plant import steer_link  # noqa: E402
from forklift_core.plant.real_vehicle import STEERING_BACKLASH_RAD  # noqa: E402

Q = math.radians(13.4)  # the motor's angle; the wheels 5.6-6.0 deg (the rigid reading takes 6.7-20.1)
LESS = (1.65, 1.85, -0.53, -0.33)  # ahead of the right front corner: in the way of wheels that turn less
LINK = steer_link.load(use="loose")


def rigid_arcs(q):
    """The core's reading of the play without the table: the motor's angle and a fixed bound to both sides."""
    return rt.bundle(*VEH.steering.curvature_span((q, q), STEERING_BACKLASH_RAD))


def session(q, *, explore, box=(6.0, 6.2, 3.0, 3.2)):
    w = World([box], by_hand=True)
    w.permit.set_explorer(True)  # the explorer drives: what the LiDAR saw alone
    core = object.__new__(rt.TeleopBridge)
    core.strict, core.degrade, core.link_band, core.survey_advisory = False, False, None, False
    core.floor_permit, core.reading, core.q_cmd = w.permit, SimpleNamespace(steering_rad=q), q
    assert tb.goto_permit_link(None, w.permit, VEH, core, explore=explore) is explore
    return w, core


def covered(q, *, explore):
    w, core = session(q, explore=explore)
    asked = []
    core.floor_permit = lambda ks, direction, speed: (asked.extend(ks), (0.3, "ok"))[1]
    core._permit(rigid_arcs(q), 1, 0.13)
    wheels = [math.tan(LINK.branch(b, q)) / VEH.steering.wheelbase_m for b in (0, 1)]
    return min(asked) <= min(wheels) and max(wheels) <= max(asked)


def test_the_arcs_hold_the_wheels_at_every_motor_angle():
    angles = [math.radians(d) for d in range(-30, 31, 2)]
    assert all(covered(q, explore=True) for q in angles)
    missed = [q for q in angles if not covered(q, explore=False)]
    assert missed and min(missed) > 0.0  # turning left the wheels turn less than the fixed bound allows for


def permit(box, *, explore):
    w, core = session(Q, explore=explore, box=box)
    w.step(60)
    return core._permit(rigid_arcs(Q), 1, 0.13)


def test_what_stands_where_the_wheels_turn_less_than_the_motor_says_slows_the_survey():
    assert permit(LESS, explore=True)[0] < permit(LESS, explore=False)[0]


def test_an_open_floor_is_driven_with_the_table_too():
    away = (6.0, 6.2, 3.0, 3.2)
    assert permit(away, explore=True)[0] == pytest.approx(permit(away, explore=False)[0]) and permit(away, explore=True)[0] > 0
