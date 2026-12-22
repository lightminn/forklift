"""Could a goto have started where the truck stood on 2026-12-21? The last 2 s of the survey's six stands -- raw scans,
STATEs, the map and its zone -- through the scan permit with the survey fallback and the repo's own settings
(docs/plans/2026-12-22-goto-permit-survey-fallback.md 2.6; lead's pass condition 2, 2026-12-22)."""

from __future__ import annotations

import pytest
from hwday import goto_start_replay as gs

STANDS = gs.REPO / "tests" / "fixtures" / "goto_start" / "survey_2026_12_21_stands.npz"


def last_moment(stand, **kw):
    events, dmap, nodes = stand
    return gs.replay(events, dmap, nodes, warm_s=1.5, **kw)[-1]


@pytest.fixture(scope="module")
def stands():
    return list(gs.load_stands(STANDS))


def test_every_stand_in_the_zone_starts_at_every_steering_with_the_map_and_none_without(stands):
    rows = [last_moment(s) for s in stands]
    # the sixth stood 0.16 m outside the survey's zone, where the goto client does not start (out_of_zone)
    assert [r["in_zone"] for r in rows] == [True] * 5 + [False]
    for row in rows[:5]:
        assert row["standing"] and row["off"] is None and all(0.02 < v < 0.08 for v in row["error_mps"].values()), row
        assert all(gs.may_start(v, d, row["error_mps"][s]) for s, v in row["limits"].items() for d in (1, -1)), row
    for stand in stands:
        bare = last_moment(stand, fallback=False)
        assert not any(gs.may_start(v, d, bare["error_mps"][s]) for s, v in bare["limits"].items() for d in (1, -1)), bare


def test_a_start_needs_the_other_way_to_allow_the_speed_error():
    """The HIL's stand of 2026-12-22: 0.051 m/s ahead, 0.019 behind -- nothing moved."""
    assert not gs.may_start((0.051, 0.019), 1, 0.028)
    assert gs.may_start((0.051, 0.05), 1, 0.028)
    assert not gs.may_start((0.051, 0.05), 1, None)  # no speed read: no start


def test_the_summary_counts_stands_and_moving_moments():
    def row(t, driven, standing, limit):
        return {"t_s": t, "driven_m": driven, "standing": standing, "in_zone": True, "error_mps": dict.fromkeys(gs.STEERS, 0.03),
                "limits": {s: (limit, limit) for s in gs.STEERS}}

    rows = [row(0, 0.0, True, 0.1), row(1, 0.0, True, 0.1), row(2, 0.5, False, 0.0), row(3, 1.0, True, 0.0),
            row(4, 1.0, True, 0.1)]
    out = gs.summary(rows)
    assert out["stands"] == 2 and out["moving_asked"] == 1 and out["stands_with_a_start"] == 1
    assert out["stand_starts"]["straight+1"] == [1.0, 0.5] and out["moving_starts"]["left-1"] == 0.0
