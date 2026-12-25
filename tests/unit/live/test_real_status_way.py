"""real_status.path and .battery: what the console's page draws of an operating run (plan 2026-12-24 new console)."""
import dataclasses
import math
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.live import real_run
from forklift_core.live.real_loop import WAY_POINTS

from test_real_gap_correction import started
from test_real_loop_u3b2 import rig as op_rig
from test_real_placement import place, placed, status
from test_real_register_on_forks import stood


def test_the_way_being_followed_is_shown_and_changes_with_the_leg():
    r = stood(placed(op_rig()))
    place(r, "pallet", [2.6, 0.0, 0.0])
    assert status(r)["path"] is None  # nothing to follow yet
    started(r, back_m=0.5)
    for _ in range(400):
        r.tick()
        if r.core.commands.status == "running":
            break
    way = status(r)["path"]
    end = r.core.trackers["approach"].path_arrays()[0][-1]
    assert len(way) <= WAY_POINTS and way[-1] == pytest.approx(end[:2], abs=1e-3)
    assert min(x for x, _ in way) == pytest.approx(way[0][0] - 0.5, abs=2e-3)  # the change of gear is on it
    assert status(r)["path"] is way  # made once for each way
    for _ in range(8000):
        r.tick()
        if r.core.ms.phase != "approach":
            break
    assert r.core.ms.phase == "insert" and status(r)["path"][-1][0] > way[-1][0]


def test_a_long_way_keeps_its_changes_of_gear_and_none_is_shown_without_the_trucks_place():
    r = stood(placed(op_rig()))
    n = 5000
    x = np.r_[np.linspace(3.0, 4.0, 1235), np.linspace(4.0, -9.0, n)[1:]]
    poses = np.column_stack((x, np.full(len(x), 1.5), np.zeros(len(x))))
    gears = np.r_[np.ones(1235), -np.ones(n - 1)]
    r.core.trackers["approach"] = SimpleNamespace(path_arrays=lambda: (poses, gears, None))
    r.core.ms.phase, r.core.commands.status = "approach", "running"
    way = r.loop.way_in_map()
    assert len(way) <= WAY_POINTS and way[0] == [3.0, 1.5] and way[-1] == [-9.0, 1.5] and [4.0, 1.5] in way
    r.core.commands.status = "preparing"  # the last mission's ways are still there
    assert r.loop.way_in_map() is None
    r.core.commands.status = "running"
    r.loop.rear_in_map = lambda: None  # its place is not known
    assert r.loop.way_in_map() is None


def test_the_battery_reads_as_on_the_bridge_and_needs_no_lift_table(monkeypatch):
    r = stood(placed(op_rig()))
    prep = SimpleNamespace(lift_timed_error=None, lift_timed=None)
    real_run.wire_timed_lift(r.loop, prep, SimpleNamespace(transport=None))
    assert r.loop.battery_volts_of is None  # without a table the drives' speeds are as they were
    at = r.loop.host.state
    monkeypatch.setattr(type(r.loop.host), "state", property(lambda _: dataclasses.replace(at, battery_adc=raw)))
    raw = 23000
    b = status(r)["battery"]
    assert b["raw"] == 23000 and 11 < b["v"] < 14 and math.isfinite(b["low_v"]) and set(b) == {"low_v", "v", "raw", "measured"}
    raw = None  # a board that sends none
    assert status(r)["battery"]["v"] is None
