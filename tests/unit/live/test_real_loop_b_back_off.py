"""A B from too close to the pallet (docs/plans/2026-12-27-too-close-start.md): straight back out of its reach first."""
import math

import numpy as np
import pytest

from test_real_loop_b_mission import b_rig, b_submitted

ON = {"rig_kw": {"core_options": {"real_b_back_off_m": 1.20}}}


def test_the_plan_is_asked_with_the_way_back_and_the_smallest_rectangle_only_with_the_option():
    asked = {}
    for name, kw in (("on", ON), ("off", {})):
        r = b_rig(**kw)
        b_submitted(r)
        r.tick(2)
        asked[name] = [p for n, p in r.jobs.submitted if n == "plan_approach"][-1]["kwargs"]
    assert "back_off_m" not in asked["off"] and "back_off_least" not in asked["off"]
    least, whole = asked["on"]["back_off_least"], asked["on"]["pickup_obstacle"]
    assert asked["on"]["back_off_m"] == 1.20
    assert least.length_m < whole.length_m and least.width_m < whole.width_m
    assert whole == asked["off"]["pickup_obstacle"]


def test_an_answers_nearer_side_is_the_hull_from_then_on():
    r = b_rig(**ON)
    b_submitted(r)
    r.tick(2)
    core, b = r.core, dict(r.loop.frozen.b)
    whole = core.b_hull(b)
    near = core.b_hull({**b, "clip_m": 0.20})
    assert near.length_m == pytest.approx(whole.length_m - 0.20)
    far_side = [h.x_m * math.cos(h.yaw_rad) + h.y_m * math.sin(h.yaw_rad) + h.length_m / 2 for h in (whole, near)]
    assert far_side[0] == pytest.approx(far_side[1])
    got = core._b_clipped_inputs({"b": b}, {"b": {"back_off": {"clip_m": 0.20}}})
    assert core.b_hull(got["b"]) == near


def test_only_the_straight_back_at_the_head_of_the_way_is_let_out_of_the_pallets_reach():
    r = b_rig(**ON)
    b_submitted(r)
    r.tick(2)
    core, b = r.core, dict(r.loop.frozen.b)
    hull, fp, reach = core.b_hull(b), core.geometry.unloaded_footprint, float(b["hull_reach_m"])
    yaw = hull.yaw_rad
    near = hull.length_m / 2 + fp.front_m + reach / 2  # inside the reach
    x0, y0 = hull.x_m - near * math.cos(yaw), hull.y_m - near * math.sin(yaw)
    d = np.linspace(0.0, 0.8, 41)
    poses = np.stack((x0 - d * math.cos(yaw), y0 - d * math.sin(yaw), np.full(41, yaw)), axis=1)

    class Way:
        pass

    back, on = Way(), Way()
    back.poses, back.directions = poses, np.full(41, -1)
    on.poses, on.directions = poses[::-1], np.full(41, 1)
    assert not core._b_reach_refusal(back, b)
    assert core._b_reach_refusal(on, b)
    core.options.real_b_back_off_m = 0.0
    assert core._b_reach_refusal(back, b)
