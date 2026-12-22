"""Could a goto have started where the truck stood on 2026-12-21? The last 2 s of the survey's six stands -- raw scans,
STATEs, the map -- through the scan permit with the survey fallback and the repo's own settings (docs/plans/
2026-12-22-goto-permit-survey-fallback.md 2.6; lead's pass condition 2, 2026-12-22)."""

from __future__ import annotations

import pytest
from hwday import goto_start_replay as gs

from forklift_core.plant.real_vehicle import load_real_vehicle

STANDS = gs.REPO / "tests" / "fixtures" / "goto_start" / "survey_2026_12_21_stands.npz"
ERROR_MPS = gs.speed_error_mps(load_real_vehicle(gs.REPO / "config" / "real" / "vehicle.yaml"))


def last_moment(stand, **kw):
    events, dmap, nodes = stand
    return gs.replay(events, dmap, nodes, warm_s=1.5, **kw)[-1]


@pytest.fixture(scope="module")
def stands():
    return list(gs.load_stands(STANDS))


def test_every_stand_starts_straight_both_ways_with_the_map_and_none_without(stands):
    assert len(stands) == 6
    for i, stand in enumerate(stands):
        row = last_moment(stand)
        assert row["standing"] and row["off"] is None, (i, row)
        assert all(gs.may_start(row["limits"]["straight"], d, ERROR_MPS) for d in (1, -1)), (i, row)
        bare = last_moment(stand, fallback=False)
        assert not any(gs.may_start(v, d, ERROR_MPS) for v in bare["limits"].values() for d in (1, -1)), (i, bare)


def test_a_start_needs_the_other_way_to_allow_the_speed_error():
    """The HIL's stand of 2026-12-22: 0.051 m/s ahead, 0.019 behind, the encoders' error 0.028 -- nothing moved."""
    assert 0.02 < ERROR_MPS < 0.04
    assert not gs.may_start((0.051, 0.019), 1, ERROR_MPS)
    assert gs.may_start((0.051, 0.05), 1, ERROR_MPS)


def test_the_summary_counts_stands_and_moving_moments():
    def row(t, driven, standing, limit):
        return {"t_s": t, "driven_m": driven, "standing": standing, "limits": {s: (limit, limit) for s in gs.STEERS}}

    rows = [row(0, 0.0, True, 0.1), row(1, 0.0, True, 0.1), row(2, 0.5, False, 0.0), row(3, 1.0, True, 0.0),
            row(4, 1.0, True, 0.1)]
    out = gs.summary(rows, ERROR_MPS)
    assert out["stands"] == 2 and out["moving_asked"] == 1 and out["stands_with_a_start"] == 1
    assert out["stand_starts"]["straight+1"] == [1.0, 0.5] and out["moving_starts"]["left-1"] == 0.0
