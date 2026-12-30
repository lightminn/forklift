"""What may go on past a platform's unseen side, for the operating run's ways: gone round where there is a way, driven past where there is none."""
import math
import time

import numpy as np

from forklift_core.planning import other_pallets as op
from forklift_core.planning.geometry import Bounds, Footprint, Pose2D
from forklift_core.planning.hybrid_astar import PlannerConfig, PlanResult, plan_hybrid_astar

TRUCK = Footprint(0.40, 0.20, 0.25)
CONFIG = PlannerConfig(curvature_limit_inv_m=1.0, clearance_m=0.05, max_expansions=20000, goal_connection="reeds_shepp")
FROM, TO = Pose2D(0.5, 1.0, 0.0), Pose2D(4.5, 1.0, 0.0)
BOARD = op.Support("board", 2.5, 2.2, math.pi / 2, 0.8, 0.8, 0.03, past=(2.5, 1.8, math.pi / 2, 1.6, 0.8))  # to 1.0: over the line


def way(bounds):
    """(the way, how far it keeps off what may be there, and off what was measured)"""
    others = op.SupportsOnRoute((BOARD,)).on("return")
    parts = ((TRUCK.front_m, TRUCK.rear_m, TRUCK.half_width_m, 0.0),)
    got = op.route(lambda more, limit: plan_hybrid_astar(FROM, TO, list(more), TRUCK, bounds, CONFIG, deadline=limit), others, parts, TRUCK,
                   (FROM, TO), CONFIG.clearance_m, 30.0)
    assert got.success, got.status
    return got, op.part_gap(got.poses, parts[0], op._room(others[0])), op.part_gap(got.poses, parts[0], others[0].rectangle)


def test_a_way_round_it_is_taken_where_there_is_one():
    got, past, board = way(Bounds(0.0, 5.0, -1.5, 3.5))
    assert past > 0.0 and board > 0.0 and np.asarray(got.poses)[:, 1].min() < 0.9 and not got.other_pallets


def test_no_way_round_it_ends_nothing_the_measured_size_alone_is_kept_off():
    got, past, board = way(Bounds(0.0, 5.0, 0.55, 2.9))
    assert past == 0.0 and board > 0.0 and got.other_pallets == {"past": ["board"]}


def test_a_search_with_no_end_is_given_up_for_the_way_at_hand(monkeypatch):
    """The way at hand first, as long as it took before; then the time of the wider one alone."""
    monkeypatch.setattr(op, "PAST_S", 0.2)
    asked = []

    def search(more, limit):
        asked.append((len(more), None if limit is None else round(float(limit) - time.monotonic(), 1)))
        if more:
            time.sleep(max(0.0, float(limit) - time.monotonic()))
            return PlanResult(False, "timeout", np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0)
        poses = np.column_stack((np.linspace(0.5, 4.5, 101), np.full(101, 1.0), np.zeros(101)))
        return PlanResult(True, "success", poses, np.ones(101, np.int8), np.zeros(101), 4.0, 0)

    others, t0 = op.SupportsOnRoute((BOARD,)).on("return"), time.monotonic()
    got = op.route(search, others, ((0.40, 0.20, 0.25, 0.0),), TRUCK, (FROM, TO), 0.05)
    assert got.success and got.other_pallets == {"past": ["board"]} and asked == [(0, None), (1, 0.2)] and time.monotonic() - t0 < 1.0
