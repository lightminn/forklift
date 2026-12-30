"""docs/plans/2026-12-29-shorter-ways.md: the truck's way home in an empty room of 15.5 x 10 m does not go once round it."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_real_run_steer_link import DATA, VEHICLE  # noqa: E402

from forklift_core.live import real_run as rr  # noqa: E402
from forklift_core.planning import pallet_mission as pm  # noqa: E402
from forklift_core.planning.geometry import Bounds, Pose2D  # noqa: E402
from forklift_core.plant import steer_link as sl  # noqa: E402

ROOM = Bounds(-3.0, 12.5, -5.0, 5.0)


@pytest.fixture(scope="module")
def truck():
    urdf = (rr.REPO / "sim/models/dls08_measured/forklift.urdf").read_bytes()
    return rr.planning_settings(DATA, rr.read_vehicle(VEHICLE, link=sl.load())[1])[1], rr.mission_geometry(urdf, 0.295, 0.455)


# (the drop, how long the way home was with the plain connection)
@pytest.mark.parametrize("drop, was_m", [((3.5, 0.0, 0.0), None), ((3.5, -0.7, 90), 32.2), ((3.5, 0.0, -45), 26.4), ((4.25, 0.0, 180), 34.3),
                                         ((5.0, 0.7, 180), 35.5)])
def test_the_way_home_is_no_round_of_the_room(truck, drop, was_m):
    planner, geometry = truck
    x, y, yaw = drop
    out = pm.site_poses(pm.PalletSite(x, y, math.radians(yaw)), geometry)["withdrawn"]
    way = pm._search(out, Pose2D(0.0, 0.0, 0.0), [], geometry.unloaded_footprint, ROOM, planner)  # noqa: SLF001
    assert way.success
    changes = int(np.count_nonzero(np.diff(way.directions[1:])))
    assert way.length_m <= math.hypot(out.x_m, out.y_m) + 9.0 < (was_m or 99.0) and changes <= 3, (way.length_m, changes)


def test_the_narrow_aisle_keeps_its_own_search():
    kin = rr.read_vehicle(VEHICLE, link=sl.load())[1]
    aisle, wide = (rr.planning_settings(DATA, kin, narrow_aisle=n)[1] for n in (True, False))
    assert (aisle.goal_connection, aisle.shot_cap_m, aisle.spot_turns) == ("dubins", None, True)
    assert (wide.goal_connection, wide.shot_cap_m, wide.rs_min_segment_m) == ("reeds_shepp", 4.0, 0.25)


def test_a_file_on_the_truck_puts_the_ways_back(tmp_path, monkeypatch):
    import real_autonomy as tool

    kin = rr.read_vehicle(VEHICLE, link=sl.load())[1]
    before = rr.planning_settings(DATA, kin, short_ways=False)[1]
    assert (before.goal_connection, before.shot_cap_m) == ("dubins", None)
    monkeypatch.setattr(tool, "LONG_WAYS", tmp_path / "long_ways")
    args = tool.build_parser().parse_args(["--run", "--client", "real"])
    assert tool.run_paths(args).short_ways == "on"
    tool.LONG_WAYS.touch()
    assert tool.run_paths(args).short_ways == "off"


def test_a_file_on_the_truck_puts_the_wheel_watchs_end_back(tmp_path, monkeypatch):
    """docs/plans/2026-12-30-slow-wheel-goes-on.md."""
    import real_autonomy as tool

    monkeypatch.setattr(tool, "WHEEL_OFF_ENDS", tmp_path / "wheel_off_ends")
    args = tool.build_parser().parse_args(["--run", "--client", "real"])
    assert tool.run_paths(args).wheel_off == "told"
    tool.WHEEL_OFF_ENDS.touch()
    assert tool.run_paths(args).wheel_off == "ends"
