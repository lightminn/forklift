"""The clearances a narrow aisle's ways are looked for at (``PlannerConfig.spot_turns``). ws1 33862, 2026-12-27: the approach drawn at
0.05 m, the drive permission asking for 0.06, stood at one corner of the block opposite six times over, on the same way each time."""

from dataclasses import replace

import pytest

from forklift_core.planning import pallet_mission as pm
from forklift_core.planning.geometry import Bounds, Pose2D, Rectangle
from forklift_core.planning.hybrid_astar import PlannerConfig


def asked(monkeypatch, config, wide_goes=True):
    """The clearances the approach's search is asked for at, and each one's share of the time."""
    rows, real = [], pm.plan_hybrid_astar

    def narrow(start, goal, obstacles, footprint, bounds, cfg, occupancy, deadline, share=1.0):
        rows.append((round(cfg.clearance_m, 3), share))
        got = real(start, goal, obstacles, footprint, bounds, cfg)
        return got if wide_goes or len(rows) > 1 else replace(got, success=False, status="no_path")

    def usual(start, goal, obstacles, footprint, bounds, cfg, **kw):
        rows.append((round(cfg.clearance_m, 3), None))
        return real(start, goal, obstacles, footprint, bounds, cfg, **kw)
    monkeypatch.setattr(pm, "_narrow_search", narrow)
    monkeypatch.setattr(pm, "plan_hybrid_astar", usual)
    scenario = pm.TransportScenario(seed=0, start_rear=Pose2D(0.0, 0.0, 0.0), pickup=pm.PalletSite(4.0, 0.0, 0.0),
                                    destination=pm.PalletSite(4.0, 3.0, 0.0), props=(), bounds=Bounds(-5.0, 5.0, -5.0, 5.0))
    got = pm.plan_approach_leg(scenario, Pose2D(0.0, 0.0, 0.0), Pose2D(1.0, 0.0, 0.0), Pose2D(1.3, 0.0, 0.0), config,
                               pickup_obstacle=Rectangle(4.0, 0.0, 0.3, 0.45, 0.0))
    assert got.success, got.status
    return rows


def test_a_narrow_way_is_looked_for_wider_than_the_permission_asks_then_at_what_it_asks(monkeypatch):
    config = PlannerConfig(clearance_m=0.06, spot_turns=True)
    assert asked(monkeypatch, config) == [(0.08, 0.5)]
    assert asked(monkeypatch, config, wide_goes=False) == [(0.08, 0.5), (0.06, 1.0)]  # half the time is left for it


@pytest.mark.parametrize("clearance, searched", [(0.10, 0.05), (0.04, 0.04)])
def test_elsewhere_the_approach_is_searched_at_half_its_stopping_gap_as_before(monkeypatch, clearance, searched):
    assert {row[0] for row in asked(monkeypatch, PlannerConfig(clearance_m=clearance))} == {searched}


@pytest.mark.parametrize("status, told", [("timeout", pm.LADDER_STOPPED), ("no_path", pm.LADDER_STOPPED), ("invalid_goal", "invalid_goal")])
def test_a_narrow_search_may_be_asked_for_without_the_ladder_after_it(monkeypatch, status, told):
    """docs/plans/2026-12-31-narrow-aisle-approach.md: the ladder takes minutes, and stood before the search at the clearance that had
    a way in 15 s."""
    monkeypatch.setattr(pm, "_narrow_search", lambda *a, **kw: pm.PlanResult(False, status, *_nothing()))
    ladder = []
    monkeypatch.setattr(pm, "plan_hybrid_astar", lambda *a, **kw: ladder.append(1) or pm.PlanResult(False, "no_path", *_nothing()))
    config = PlannerConfig(clearance_m=0.06, spot_turns=True)
    ask = (Pose2D(0.0, 0.0, 0.0), Pose2D(1.0, 0.0, 0.0), [], pm.SyntheticMissionGeometry().unloaded_footprint, Bounds(-5.0, 5.0, -5.0, 5.0))
    got = pm._search(*ask, replace(config, ladder_steps=0))  # noqa: SLF001
    assert not got.success and got.status == told and not ladder
    pm._search(*ask, config)  # noqa: SLF001
    assert ladder


def _nothing():
    import numpy as np

    return np.empty((0, 3)), np.empty(0, dtype=np.int8), np.empty(0), 0.0, 0
