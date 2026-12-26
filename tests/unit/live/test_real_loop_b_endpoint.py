"""docs/plans/2026-12-27-too-close-read-first.md: a real B approach's end arrives where the truck stands, as A's and C's do. The
camera reads the pallet from there, and that says whether the truck is brought up again."""

import pytest

from test_real_loop_b_mission import b_rig, b_submitted, ended, run_until
from test_real_loop_c_endpoint import miss_in, warned


@pytest.mark.parametrize("off", [{"yaw_off": 0.0, "side_m": 0.018}, {"yaw_off": 0.03}])
def test_a_b_end_missed_arrives_where_it_stands(off, monkeypatch):
    """Mock f2_d_100: short turns ended 18 mm beside the stand with no way left, and the truck stood there without a word."""
    r = b_rig()
    miss_in(r, "approach", monkeypatch, within_m=0.02, **off)
    b_submitted(r)
    run_until(r, lambda: ended(r), limit=8000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "approach_only_done")
    assert [row["phase"] for row in warned(r, "endpoint_off_tolerance")] == ["approach"]
