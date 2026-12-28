"""``plan_hybrid_astar(barred=...)``: a pose no motion of a plan goes through one way (docs/plans/2026-12-22-goto-blocked-way.md)."""

import dataclasses
import math

import numpy as np
import pytest

from forklift_core.planning import Bounds, Footprint, Pose2D, Rectangle
from forklift_core.planning.hybrid_astar import BARRED_M, BARRED_RAD, PlannerConfig, plan_hybrid_astar

# The 0.50 m stop of the HIL reproduction (UBAI 1165627): a corner beside and ahead of the nose, the goal behind it the
# other way round -- planned forward, three times.
BOUNDS, TRUCK = Bounds(-4.0, 6.0, -4.0, 4.0), Footprint(1.29, 0.17, 0.36)
CORNER = [Rectangle(1.99, -0.70, 0.4, 0.6, 0.0)]
STOP, GOAL = Pose2D(0.1608, -0.0013, 0.0225), Pose2D(-0.9, 0.0, math.pi)
CONFIG = PlannerConfig(curvature_limit_inv_m=0.252, clearance_m=0.10, max_expansions=20000,
                       goal_connection="reeds_shepp", yaw_resolution_rad=math.radians(5.0),
                       obstacle_heuristic_resolution_m=0.2)


def plan(start=STOP, barred=()):
    return plan_hybrid_astar(start, GOAL, CORNER, TRUCK, BOUNDS, CONFIG, barred=barred)


def through(result, x, y, yaw, direction):
    """The plan's poses a motion the barred way leads to, inside the bar."""
    p, d = np.asarray(result.poses), np.asarray(result.directions)
    d = d[-len(p):] if len(d) >= len(p) else np.concatenate((d[:1], d))
    near = np.hypot(p[:, 0] - x, p[:, 1] - y) <= BARRED_M
    turned = np.abs(np.remainder(p[:, 2] - yaw + math.pi, 2 * math.pi) - math.pi) <= BARRED_RAD
    return [i for i in range(1, len(p)) if near[i] and turned[i] and d[i] == direction]


def test_a_barred_way_is_not_taken_from_the_pose_it_was_barred_at():
    assert plan().success and plan().directions[0] == 1  # what the client drove into the stall
    got = plan(barred=((STOP.x_m, STOP.y_m, STOP.yaw_rad, 1),))
    assert got.success and got.directions[0] == -1


def test_a_plan_does_not_back_off_and_come_forward_through_the_bar_again():
    start = Pose2D(STOP.x_m - 0.6 * math.cos(STOP.yaw_rad), STOP.y_m - 0.6 * math.sin(STOP.yaw_rad), STOP.yaw_rad)
    bar = (STOP.x_m, STOP.y_m, STOP.yaw_rad, 1)
    got = plan(start, barred=(bar,))
    assert got.success and not through(got, *bar)


def test_the_other_way_through_a_bar_stays_open():
    free = plan(barred=((STOP.x_m, STOP.y_m, STOP.yaw_rad, 1),))
    both = plan(barred=((STOP.x_m, STOP.y_m, STOP.yaw_rad, 1), (STOP.x_m, STOP.y_m, STOP.yaw_rad, -1)))
    assert free.success and not both.success


def test_the_shot_to_the_goal_keeps_to_the_bars_too():
    ahead = Pose2D(3.0, 0.0, 0.0)
    straight = plan_hybrid_astar(Pose2D(0.0, 0.0, 0.0), ahead, (), TRUCK, BOUNDS, CONFIG)
    assert straight.expanded_nodes == 1 and set(straight.directions) == {1}
    bar = (1.0, 0.0, 0.0, 1)
    got = plan_hybrid_astar(Pose2D(0.0, 0.0, 0.0), ahead, (), TRUCK, BOUNDS, CONFIG, barred=(bar,))
    assert got.success and not through(got, *bar)


def test_a_bar_elsewhere_or_the_other_way_round_changes_nothing():
    base = plan()
    for bar in ((3.0, 3.0, 0.0, 1), (STOP.x_m, STOP.y_m, STOP.yaw_rad + math.pi, 1)):
        got = plan(barred=(bar,))
        assert np.array_equal(got.poses, base.poses) and got.expanded_nodes == base.expanded_nodes


@pytest.mark.parametrize("bar", [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 0), (math.nan, 0.0, 0.0, 1)])
def test_a_malformed_bar_is_refused(bar):
    with pytest.raises(ValueError):
        plan(barred=(bar,))


@pytest.mark.parametrize("back, left", [(None, 3), (0.0, 2), (0.5, 1)])
def test_both_halves_of_a_turn_cycle_keep_to_the_bars_too(back, left):
    """The start alone opened: of its cycles those that begin forward fall to a bar where the truck stands, those that
    come forward after backing to one 0.5 m behind (Codex impl r1 P2-3: a search that reached the goal said nothing)."""
    cfg = dataclasses.replace(CONFIG, turn_cycles=True, max_expansions=1)
    bars = () if back is None else (
        (STOP.x_m - back * math.cos(STOP.yaw_rad), STOP.y_m - back * math.sin(STOP.yaw_rad), STOP.yaw_rad, 1),)
    got = plan_hybrid_astar(STOP, GOAL, CORNER, TRUCK, BOUNDS, cfg, barred=bars)
    assert got.cycles_generated == left


@pytest.mark.parametrize("ahead", [0.05, 0.14])
def test_a_look_that_puts_the_truck_past_the_bar_does_not_open_it(ahead):
    """Codex design r1 P2-3: 0.14 m past it the first sample ahead is out of the bar already."""
    c, s = math.cos(STOP.yaw_rad), math.sin(STOP.yaw_rad)
    got = plan(barred=((STOP.x_m - ahead * c, STOP.y_m - ahead * s, STOP.yaw_rad, 1),))
    assert got.success and got.directions[0] == -1


def test_a_bars_heading_wraps():
    got = plan(barred=((STOP.x_m, STOP.y_m, STOP.yaw_rad - 2 * math.pi, 1),))
    assert got.success and got.directions[0] == -1


def test_a_bar_may_say_how_near_counts_itself():
    """An aisle's turn on the spot is made of strokes of 6-12 cm: the usual 15 cm shut them all out (ws1 34262)."""
    from forklift_core.planning.hybrid_astar import _through_bar

    pose, bar = (0.10, 0.0, 0.0), (0.0, 0.0, 0.0, 1)
    assert _through_bar(pose, 1, (bar,)) and not _through_bar(pose, 1, ((*bar, 0.03, 0.05),))
    assert _through_bar((0.02, 0.0, 0.04), 1, ((*bar, 0.03, 0.05),)) and not _through_bar((0.02, 0.0, 0.06), 1, ((*bar, 0.03, 0.05),))
    got = plan(barred=((STOP.x_m, STOP.y_m, STOP.yaw_rad, 1, 0.03, 0.05),))
    assert got.success and got.directions[0] == -1
    with pytest.raises(ValueError):
        plan(barred=((STOP.x_m, STOP.y_m, STOP.yaw_rad, 1, 0.03),))
