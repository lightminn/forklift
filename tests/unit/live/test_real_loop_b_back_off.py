"""A B from too close to the pallet (docs/plans/2026-12-27-too-close-start.md): straight back out of its reach first."""
import math

import numpy as np
import pytest

from test_real_loop_b_mission import b_rig, b_submitted, run_until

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


def test_a_later_request_of_a_nearer_stand_keeps_that_stand():
    r = b_rig(**ON)
    b_submitted(r)
    r.tick(2)
    core = r.core
    first = [p for n, p in r.jobs.submitted if n == "plan_approach"][-1]["kwargs"]
    inputs = {**core.b_request, "b": {**core.b_request["b"], "clip_m": 0.20}} if core.b_request else None
    if inputs is None:
        pytest.skip("the rig has no request yet")
    pose = first["start_rear"]
    again = core._b_approach_payload(inputs, pose, world=object())["kwargs"]
    assert again["c_stop_distance_m"] == pytest.approx(first["c_stop_distance_m"] - 0.20)
    assert again["pickup_obstacle"].length_m == pytest.approx(first["pickup_obstacle"].length_m - 0.20)
    assert again["back_off_m"] == 1.20 and "back_off_least" not in again


def test_backing_off_is_over_for_good_once_the_way_has_come_that_far():
    r = b_rig(**ON)
    b_submitted(r)
    r.tick(2)
    loop, core, b = r.loop, r.core, dict(r.loop.frozen.b)
    hull, fp, reach = core.b_hull(b), core.geometry.unloaded_footprint, float(b["hull_reach_m"])
    yaw, near = hull.yaw_rad, hull.length_m / 2 + fp.front_m + reach / 2
    d = np.linspace(0.0, 0.8, 41)
    x0, y0 = hull.x_m - near * math.cos(yaw), hull.y_m - near * math.sin(yaw)

    class Way:
        poses = np.stack((x0 - d * math.cos(yaw), y0 - d * math.sin(yaw), np.full(41, yaw)), axis=1)
        directions = np.full(41, -1)

    class Tracker:
        leg_start_index, straight_first_m, at = 0, 0.0, 0.0

        def progress_m(self):
            return self.at

    core.paths["approach"], core.trackers["approach"] = Way(), Tracker()
    tracker = core.trackers["approach"]
    assert loop._b_backing_off() and 0.0 < tracker.straight_first_m < 0.8
    tracker.at = tracker.straight_first_m
    loop._rear_now = tuple(Way.poses[0])  # a correction puts it back near the pallet: asked about all the same
    assert not loop._b_backing_off()


def test_with_the_blades_out_it_backs_off_as_fast_as_its_stop_fits_and_is_slow_again_at_the_end(tmp_path):
    """Lead 2026-12-30: 0.42 and 0.35 m straight back took 8 and 6 s at 0.06 m/s. The blades still at the pallet as it may lie
    (its outline grown by the error of its place): 0.06. The outline is asked about again from the end on: down to 0.06 there."""
    r = b_rig(**ON)
    b_submitted(r)
    r.tick(2)
    loop, core, b = r.loop, r.core, dict(r.loop.frozen.b)
    low, full = loop._b_speed_cap(), loop.max_speed_mps
    hull, fp = core.b_hull(b), core.geometry.unloaded_footprint
    d = np.linspace(0.0, 0.8, 41)
    at = lambda m: (hull.x_m - m * math.cos(hull.yaw_rad), hull.y_m - m * math.sin(hull.yaw_rad), hull.yaw_rad)  # noqa: E731
    touch = hull.length_m / 2 + fp.front_m

    class Way:
        poses = np.array([at(touch - 0.10 + m) for m in d])
        directions = np.full(41, -1)

    class Tracker:
        leg_start_index, straight_first_m, at = 0, 0.6, 0.0

        def progress_m(self):
            return self.at

    core.paths["approach"], core.trackers["approach"] = Way(), Tracker()
    loop._b_off, tracker = (core.paths["approach"], 0.6), core.trackers["approach"]
    asked = []
    loop._b_sweep_at = lambda v: asked.append(v)  # its stop fits the confirmed area at any speed

    def cap(gone):
        tracker.at, loop._rear_now = gone, at(touch - 0.10 + gone)
        return loop._b_approach_cap(low, full)

    assert cap(0.0) == cap(0.09) == low and not asked  # the tips still inside the outline
    assert cap(0.12) == cap(0.25) == full and asked
    near = [cap(g) for g in (0.42, 0.49, 0.54, 0.57, 0.599)]
    assert full > near[0] > near[1] > near[2] > near[3] == pytest.approx(low) == near[4]  # there 3 cm before it: a correction moves it on
    loop._b_sweep_at = lambda v: None if v <= loop._b_read_at(0.10) else "b_sweep_bound"
    assert low < cap(0.25) <= 0.10
    loop._b_sweep_at = lambda v: None
    loop.slow_steps_file = tmp_path / "slow_near_steps"
    loop.slow_steps_file.touch()
    loop._slow_steps = (None, False)
    assert cap(0.25) == low


def test_the_tracker_knows_the_straight_before_its_first_command(monkeypatch):
    from forklift_core.planning import b_approach as ba

    monkeypatch.setattr(ba, "leaving", lambda poses, *a, **kw: 5)
    r = b_rig(**ON)
    b_submitted(r)
    core, seen = r.core, []
    follow = core.follow

    def noting(*a, **kw):
        if core.ms.phase == "approach":
            seen.append(core.trackers["approach"].straight_first_m)
        return follow(*a, **kw)

    core.follow = noting
    run_until(r, lambda: seen)  # (the rig's way goes on, not back: only the first command is looked at)
    assert seen[0] > 0.0
