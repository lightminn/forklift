"""The survey tour's recoveries after V-G2 attempt 2 (gyro-heading plan docs/plans/2026-10-21-gyro-heading-odometry.md
4.5): F1 arm again after a disarm, F2 plan the coverage inside a margin, F3 replans that keep the judged cells
covered."""

import json

import numpy as np
import pytest
import yaml

from tools import survey_tour as st

SCENE = {
    "scenario": {"seed": 0, "start_rear": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                 "pickup": {"x_m": 1.8, "y_m": 0.0, "yaw_rad": 0.0}, "destination": {"x_m": 1.8, "y_m": 0.0, "yaw_rad": 0.0},
                 "props": [], "bounds": {"x_min_m": -3.0, "x_max_m": 3.0, "y_min_m": -3.0, "y_max_m": 3.0}},
    "geometry": {"unloaded_footprint": {"front_m": 1.29, "rear_m": 0.17, "half_width_m": 0.36}, "pallet_depth_m": 0.6,
                 "pallet_width_m": 0.8, "inserted_offset_m": 1.26, "prealign_offset_m": 3.79},
    "travel_planner_config": {"clearance_m": 0.1},
}


def _straight_with_cusp():
    fwd = np.column_stack((np.linspace(0, 2, 41), np.zeros(41), np.zeros(41)))
    back = np.column_stack((np.linspace(2, 1, 21)[1:], np.zeros(20), np.zeros(20)))
    poses = np.vstack((fwd, back))
    return poses, np.r_[np.ones(41), -np.ones(20)].astype(np.int8), np.zeros(len(poses))


def _state(seq, x=0.0, speed=0.0, armed=True, stopped=None, latch=None):
    return {"state_seq": seq, "mode": "TELEOP", "armed": armed, "rear_axle_speed_mps": speed,
            "stopped_confirmed": abs(speed) < 0.01 if stopped is None else stopped, "feedback_ok": True,
            "stop_latch": latch, "applied": {"speed_mps": speed, "curvature_inv_m": 0.0}, "steering_rad": [0.0, 0.0],
            "pose": {"x_m": x, "y_m": 0.0, "yaw_rad": 0.0, "correction_version": 7},
            "pacing": {"target_factor": 0.3, "ok": True}}


def _departed(**kw):
    poses = np.column_stack((np.linspace(0, 2, 41), np.zeros(41), np.zeros(41)))
    driver = st.TourDriver(poses, np.ones(41, dtype=np.int8), np.zeros(41), waypoints=[], **kw)
    driver.start(0.0)
    t, seq = 0.0, 0
    for x in np.linspace(0.0, 0.6, 12):
        seq, t = seq + 1, t + 0.1
        driver.step(t, _state(seq, x=x, speed=0.2))
    return driver, t, seq


# --- F1 ------------------------------------------------------------------------------------------------------------

def test_a_disarm_mid_tour_is_armed_again_and_the_tour_arrives():
    """V-G2 attempt 2 SEED 1: an expired deadline disarmed the teleop mid-drive and the tour never armed again."""
    out = st.simulate_tour(*_straight_with_cusp(), max_sim_s=300.0, disarm_at_s=(2.0, 8.0))
    names = [e["event"] for e in out["events"]]
    assert out["end"] == "arrived"
    assert names.count("disarmed") == 2 and names.count("rearm_sent") == 2 and names.count("rearmed") == 2
    assert "steer_timeout" not in names and "stall_replan" not in names


def test_without_arming_again_the_same_disarm_never_arrives():
    """The attempt 2 failure itself, on the CPU model: no arm sent, the truck stands until the rearm budget ends."""
    driver, t, seq = _departed(rearm_wait_s=5.0)
    end = None
    while end is None and t < 60.0:
        seq, t = seq + 1, t + 0.1
        _, end = driver.step(t, _state(seq, x=0.6, armed=False))
    assert end == "disarmed" and driver.rearm_request and 4.9 < t - 1.3 < 5.5


def test_arm_is_asked_only_once_the_stop_is_confirmed_and_once_per_disarm():
    driver, t, seq = _departed()
    seq, t = seq + 1, t + 0.1
    command, end = driver.step(t, _state(seq, x=0.6, speed=0.15, armed=False, latch={"kind": "preempt"}))
    assert command == (0.0, 0.0) and end is None and not driver.rearm_request  # still moving, latched
    seq, t = seq + 1, t + 0.1
    driver.step(t, _state(seq, x=0.62, armed=False, latch={"kind": "preempt"}))
    assert not driver.rearm_request  # standing but the latch holds
    seq, t = seq + 1, t + 0.1
    driver.step(t, _state(seq, x=0.62, armed=False, stopped=False))
    assert not driver.rearm_request  # the vehicle has not confirmed the stop
    seq, t = seq + 1, t + 0.1
    driver.step(t, _state(seq, x=0.62, armed=False))
    assert driver.rearm_request
    driver.rearm_sent(t, {"t": "ack", "arm_gen": 2})
    for _ in range(30):  # the old disarmed state still showing after the ack: no second arm
        seq, t = seq + 1, t + 0.1
        assert driver.step(t, _state(seq, x=0.62, armed=False)) == ((0.0, 0.0), None)
        assert not driver.rearm_request
    seq, t = seq + 1, t + 0.1
    command, end = driver.step(t, _state(seq, x=0.62))
    assert end is None and command[0] == 0.0  # armed: the leg starts again by steering standing
    rearmed = [e for e in driver.events if e["event"] == "rearmed"]
    assert len(rearmed) == 1 and driver.rearms == 1
    seq, t = seq + 1, t + 0.1
    command, end = driver.step(t, _state(seq, x=0.62))
    assert end is None and command[0] > 0.0


def _refused(driver, t, seq, until, x=0.6):
    """Disarmed, every arm refused, until the time ``until`` or the tour's end; the times arm was sent at."""
    end, sent = None, []
    while end is None and t < until:
        seq, t = seq + 1, t + 0.1
        _, end = driver.step(t, _state(seq, x=x, armed=False))
        if driver.rearm_request:
            driver.rearm_sent(t, {"t": "reject", "reason": "invalid"})
            sent.append(t)
    return t, seq, end, sent


def test_a_refused_arm_is_asked_again_ever_farther_apart_and_no_number_of_them_ends_the_tour():
    driver, t, seq = _departed()
    t0 = t
    t, seq, end, sent = _refused(driver, t, seq, 200.0)
    gaps = np.diff(sent)
    assert end is None and driver.rearms == len(sent) > 5  # five ended it before (keep-going audit A2)
    assert gaps[:4] == pytest.approx([1.0, 2.0, 4.0, 8.0], abs=0.11) and gaps[4:] == pytest.approx(10.0, abs=0.11)
    # the cause passes at last: armed, and it drives on
    for _ in range(3):
        seq, t = seq + 1, t + 0.1
        command, end = driver.step(t, _state(seq, x=0.6))
    assert end is None and command[0] > 0.0
    # it never passes: the tour ends at the whole limit, not before
    driver, t, seq = _departed()
    t, seq, end, _ = _refused(driver, t, seq, 1000.0)
    assert end == "disarmed" and t - t0 == pytest.approx(300.0, abs=0.5)
    assert driver.events[-1]["event"] == "rearm_timeout"


@pytest.mark.parametrize("held_s", [0.1, 0.8, 5.0, 60.0, 290.0])
def test_a_disarm_before_the_leg_begins_is_armed_again(held_s):
    """Between two legs, or the caller's own arm refused: nobody armed it and 20 s later the tour ended."""
    poses = np.column_stack((np.linspace(0, 2, 41), np.zeros(41), np.zeros(41)))
    driver = st.TourDriver(poses, np.ones(41, dtype=np.int8), np.zeros(41))
    driver.start(0.0)
    t, seq, armed, asked, x = 0.0, 0, False, [], 0.0
    while t < held_s + 30.0 and x < 0.3:
        seq, t = seq + 1, t + 0.1
        command, end = driver.step(t, _state(seq, x=x, armed=armed))
        assert end is None
        if driver.rearm_request:
            asked.append(t)
            armed = t >= held_s
            driver.rearm_sent(t, {"t": "ack", "arm_gen": 2} if armed else {"t": "reject", "reason": "invalid"})
        x += 0.02 * bool(armed and command and command[0] > 0.0)
    assert x >= 0.3 and driver.departed and asked[0] >= 1.0  # the caller's own arm may only not show yet
    assert [e["event"] for e in driver.events if e["event"] in ("departed", "rearmed")] == ["departed", "rearmed"]


def test_an_arm_that_only_shows_late_is_not_asked_for_twice():
    poses = np.column_stack((np.linspace(0, 2, 41), np.zeros(41), np.zeros(41)))
    driver = st.TourDriver(poses, np.ones(41, dtype=np.int8), np.zeros(41))
    driver.start(0.0)
    for seq in range(1, 6):
        driver.step(seq * 0.1, _state(seq, armed=False))
        assert not driver.rearm_request
    driver.step(0.6, _state(6))
    assert driver.departed and driver.rearms == 0


def test_an_arm_lost_at_once_each_time_waits_longer_and_progress_starts_afresh():
    driver, t, seq = _departed()
    asked, gen = [], 1
    while t < 60.0:  # armed for one state, then disarmed again: a storm, but no fast one
        seq, t = seq + 1, t + 0.1
        _, end = driver.step(t, {**_state(seq, x=0.6, armed=False), "arm_gen": gen})
        assert end is None
        if driver.rearm_request:
            asked.append(t)
            gen += 1
            driver.rearm_sent(t, {"t": "ack", "arm_gen": gen})
            seq, t = seq + 1, t + 0.1
            driver.step(t, {**_state(seq, x=0.6), "arm_gen": gen})
    assert len(asked) < 12 and np.diff(asked)[-1] == pytest.approx(10.0, abs=0.3)
    for x in np.linspace(0.6, 1.0, 12):  # it drives on: the next disarm is a first one again
        seq, t = seq + 1, t + 0.1
        driver.step(t, {**_state(seq, x=x, speed=0.2), "arm_gen": gen + 1})
    seq, t = seq + 1, t + 0.1
    driver.step(t, {**_state(seq, x=1.0, armed=False), "arm_gen": gen + 1})
    assert driver.rearm_request and driver.disarmed_idle == 0.0


def test_disarmed_time_spends_neither_the_stall_nor_the_steering_budget():
    driver, t, seq = _departed(stall_s=5.0, replan_stall_s=3.0, steer_wait_s=2.0, rearm_wait_s=100.0)
    for _ in range(400):  # 40 s disarmed, refused every time (so it stays disarmed)
        seq, t = seq + 1, t + 0.1
        _, end = driver.step(t, _state(seq, x=0.6, armed=False))
        assert end is None
        if driver.rearm_request:
            driver.rearm_sent(t, {"t": "reject", "reason": "not_stopped"})
    names = [e["event"] for e in driver.events]
    assert "stall_replan" not in names and "stalled" not in names and "steer_timeout" not in names
    assert driver.drivable_idle == 0.0


def test_a_mode_that_leaves_teleop_still_fails_while_disarmed():
    driver, t, seq = _departed()
    seq, t = seq + 1, t + 0.1
    driver.step(t, _state(seq, x=0.6, armed=False))
    seq, t = seq + 1, t + 0.1
    assert driver.step(t, {**_state(seq, x=0.6, armed=False), "mode": "STOPPED"})[1] == "left_teleop"


def test_the_driven_poses_are_kept_at_their_spacing_with_their_state():
    driver, _, _ = _departed()
    xs = [d[0] for d in driver.driven]
    assert xs[0] == 0.0 and all(b - a >= 0.25 - 1e-9 for a, b in zip(xs, xs[1:]))
    assert driver.driven[0][2] == 1 and driver.driven[0][3] == 7


# --- F2 / F3 -------------------------------------------------------------------------------------------------------

def test_the_distance_is_the_same_whatever_the_chunks():
    rng = np.random.default_rng(3)
    points, sites = rng.uniform(-5, 5, (700, 2)), rng.uniform(-5, 5, (900, 2))
    full = np.sqrt(((points[:, None, :] - sites[None, :, :]) ** 2).sum(axis=2)).min(axis=1)
    assert np.array_equal(st.nearest_distance(points, sites, chunk=128), full)
    assert np.array_equal(st.nearest_distance(points, sites), full)


def test_a_replan_that_would_skip_a_judged_cell_adds_a_waypoint_for_it():
    """V-G2 attempt 2 gyro SEED 0: the replan through the waypoints left skipped a stretch the first path covered."""
    judged = np.array([[-2.0, 2.0]])
    start = (0.0, -2.0, 0.0)
    plain = st.plan_tour(SCENE, [], start=start)
    assert plain.success and st.region_coverage(judged, np.asarray(plain.poses)[:, :2], 1.0)["uncovered"] == 1
    log = []
    tour, plan, coverage = st.replan_tour(SCENE, [], start, driven=[(0.0, -2.0, 1, 0)], judged=judged, radius_m=1.0,
                                          log=log)
    assert plan.success and coverage["ok"] and len(tour) == 1 and any("added" in line for line in log)
    # the added waypoint stays for the next replan (the scene's planner default curvature is above the tour's 0.36)
    driver = st.TourDriver(*_straight_with_cusp(), waypoints=[], kappa=float(np.abs(plan.curvatures_inv_m).max()))
    driver.replan_request = (start, [])
    assert driver.adopt(1.0, plan, tour, coverage) and driver.waypoints == [tuple(tour[0])]


def test_the_poses_already_driven_count_as_covered():
    judged = np.array([[-2.0, 2.0]])
    tour, plan, coverage = st.replan_tour(SCENE, [], (0.0, -2.0, 0.0), driven=[(-2.0, 1.6, 3, 1)], judged=judged,
                                          radius_m=1.0)
    assert coverage["ok"] and tour == []


def test_a_cell_no_waypoint_can_cover_fails_the_replan_instead_of_dropping_it():
    judged = np.array([[-2.95, -2.95]])  # in the corner: no pose within 0.3 m of it keeps the clearance
    tour, plan, coverage = st.replan_tour(SCENE, [], (0.0, -2.0, 0.0), judged=judged, radius_m=0.3)
    assert plan.success and not coverage["ok"] and coverage["uncovered"] == 1
    driver = st.TourDriver(*_straight_with_cusp(), waypoints=[])
    driver.replan_request = ((0.0, -2.0, 0.0), [])
    assert not driver.adopt(1.0, plan, tour, coverage)
    assert driver.step(1.1, _state(1))[1] == "coverage_unrecoverable"
    assert driver.events[-1]["event"] == "coverage_unrecoverable" and driver.events[-1]["uncovered"] == 1


def test_without_judged_cells_a_replan_is_the_plain_plan():
    tour, plan, coverage = st.replan_tour(SCENE, [[-1.0, -1.5, 0.0]], (0.0, -2.0, 0.0))
    assert coverage is None and tour == [[-1.0, -1.5, 0.0]] and plan.success


def test_the_plan_with_a_margin_carries_its_judged_cells_and_fails_when_it_misses_them(tmp_path):
    result = tmp_path / "result.json"
    result.write_text(json.dumps({**SCENE, "arguments": {"rear_axle_offset_m": -0.34}}))
    config = tmp_path / "tour.yaml"
    config.write_text(yaml.safe_dump({"aisles": [[[-1.0, -1.5], [0.0, -1.5]]], "tour": [[-1.0, -1.5, 0.0]]}))
    out = tmp_path / "tour.npz"
    assert st.main(["plan", "--result", str(result), "--tour", str(config), "--out", str(out), "--margin-m", "0.3"]) == 0
    report = json.loads(out.with_suffix(".json").read_text())
    assert report["judged_margin"]["ok"] and report["judged_margin"]["radius_m"] == st.CELL_RADIUS_M - 0.3
    with np.load(out) as data:
        assert len(data["judged"]) == report["judged"]["cells"]
        assert float(data["coverage_radius_m"]) == st.CELL_RADIUS_M - 0.3
        assert json.loads(str(data["judged_source"]))["margin_m"] == 0.3
    # a margin no tour reaches: the plan succeeds but the tour is not ready
    assert st.main(["plan", "--result", str(result), "--tour", str(config), "--out", str(out), "--margin-m",
                    str(st.CELL_RADIUS_M - 0.01)]) == 1
    # without a margin the tour file is as before (no judged cells: replans are plain)
    assert st.main(["plan", "--result", str(result), "--tour", str(config), "--out", str(out)]) == 0
    with np.load(out) as data:
        assert "judged" not in data.files


def test_an_arm_of_the_disarmed_generation_is_not_a_rearm():
    """Codex F1-F3 review P2: an ack lost to a timeout -- the state's generation tells a new arm from the old one."""
    driver, t, seq = _departed()
    seq, t = seq + 1, t + 0.1
    driver.step(t, {**_state(seq, x=0.6, armed=False), "arm_gen": 1})
    assert driver.rearm_request
    driver.rearm_sent(t, None)  # no reply
    seq, t = seq + 1, t + 0.1
    assert driver.step(t, {**_state(seq, x=0.6), "arm_gen": 1}) == ((0.0, 0.0), None)  # armed, but generation 1
    assert driver.arm_gen is None and not [e for e in driver.events if e["event"] == "rearmed"]
    seq, t = seq + 1, t + 0.1
    driver.step(t, {**_state(seq, x=0.6), "arm_gen": 2})
    assert driver.arm_gen == 2 and [e for e in driver.events if e["event"] == "rearmed"][0]["arm_gen"] == 2


def test_refine_checks_its_candidates_at_the_clearance_the_plan_was_made_with():
    """Codex F1-F3 review P2: a start that cannot keep 0.30 m plans the route at the run's 0.10 m; a waypoint
    candidate in the same 1 m corridor is placeable at 0.10 m."""
    walls = [{"rectangle": {"x_m": -3.5, "y_m": y, "length_m": 5.0, "width_m": 1.0, "yaw_rad": 0.0}}
             for y in (1.0, -1.0)]
    scene = {**SCENE, "scenario": {**SCENE["scenario"], "props": walls,
                                   "bounds": {"x_min_m": -6.5, "x_max_m": 3.0, "y_min_m": -3.0, "y_max_m": 3.0}}}
    start = (-2.0, 0.0, 0.0)
    plain = st.plan_tour(scene, [], start=start)
    assert plain.success and plain.clearance_m == 0.1
    tour, plan, coverage = st.replan_tour(scene, [], start, judged=np.array([[-5.0, 0.0]]), radius_m=1.0)
    assert coverage["ok"] and len(tour) == 1


def test_a_bounded_replan_returns_the_plan_and_its_refine_log():
    log = []
    tour, plan, coverage, error = st.replan_tour_bounded(SCENE, [], (0.0, -2.0, 0.0), judged=np.array([[-2.0, 2.0]]),
                                                          radius_m=1.0, log=log)
    assert error is None and plan.success and coverage["ok"] and any("added" in line for line in log)


def test_no_arm_is_asked_for_while_the_goal_waits_for_its_page_however_long():
    """Keep-going audit A4: the bridge holds the truck; its time is not the disarmed wait's, and the page back starts it."""
    driver, t, seq = _departed()
    for _ in range(400):
        seq, t = seq + 1, t + 1.0
        out, end = driver.step(t, {**_state(seq, x=0.6, armed=False), "arm_gen": 1,
                                   "goto": {"goal": {"waiting": {"why": "goto_watch_lost", "press": True}}}})
        assert end is None and out == (0.0, 0.0) and not driver.rearm_request
    driver.step(t + 0.1, {**_state(seq + 1, x=0.6, armed=False), "arm_gen": 1, "goto": {"goal": {"waiting": None}}})
    assert driver.rearm_request


def test_a_disarm_after_an_ack_but_before_an_armed_state_is_asked_for_again():
    """Codex F1-F3 recheck P2: disarmed gen 1, arm acked (gen 2), disarmed again at gen 2 before any armed state."""
    driver, t, seq = _departed()
    seq, t = seq + 1, t + 0.1
    driver.step(t, {**_state(seq, x=0.6, armed=False), "arm_gen": 1})
    driver.rearm_sent(t, {"t": "ack", "arm_gen": 2})
    seq, t = seq + 1, t + 0.1
    driver.step(t, {**_state(seq, x=0.6, armed=False), "arm_gen": 2})
    assert [e["event"] for e in driver.events].count("disarmed") == 2 and driver.rearms == 1
    seq, t = seq + 1, t + 1.0
    driver.step(t, {**_state(seq, x=0.6, armed=False), "arm_gen": 2})
    assert driver.rearm_request  # a new disarm: after the wait of one request, not of an arm still to be seen
    driver.rearm_sent(t, {"t": "ack", "arm_gen": 3})
    seq, t = seq + 1, t + 0.1
    driver.step(t, {**_state(seq, x=0.6), "arm_gen": 3})
    assert driver.arm_gen == 3 and driver.rearms == 2


def test_the_stop_clock_of_one_replan_does_not_carry_into_the_next():
    """Codex F1-F3 recheck P2: stepped while the first replan planned, the stop clock started and stayed; the next
    tracker failure, the truck still braking, then failed stop_timeout at once."""
    poses, directions, curv = _straight_with_cusp()
    driver = st.TourDriver(poses, directions, curv, waypoints=[[2.0, 0.0, 0.0]], stop_wait_s=2.0)
    driver.start(0.0)
    t, seq = 0.0, 0
    driver._replan_wait = [[2.0, 0.0, 0.0]]  # a first tracker failure, the truck standing
    seq, t = seq + 1, t + 0.1
    driver.step(t, _state(seq))
    assert driver.replan_request is not None
    for _ in range(30):  # 3 s of states while the caller plans
        seq, t = seq + 1, t + 0.1
        assert driver.step(t, _state(seq)) == ((0.0, 0.0), None)
    plan = st.SimpleNamespace(success=True, poses=poses, directions=directions, curvatures_inv_m=curv, length_m=3.0)
    driver.adopt(t, plan, [[2.0, 0.0, 0.0]])
    driver._replan_wait = [[2.0, 0.0, 0.0]]  # the next failure while still braking at 0.18 m/s
    seq, t = seq + 1, t + 0.1
    assert driver.step(t, _state(seq, x=0.5, speed=0.18))[1] is None


def test_a_replan_does_not_reset_the_state_clocks():
    """Codex 4.6 review P2: the states are stepped while the caller plans, so an adopt keeps their real arrivals --
    a state that stops coming is stale after stale_s, not after stale_s plus the planning time."""
    poses, directions, curv = _straight_with_cusp()
    driver = st.TourDriver(poses, directions, curv, waypoints=[[2.0, 0.0, 0.0]], stale_s=10.0)
    driver.start(0.0)
    driver.step(2.0, _state(1))
    driver.replan_request = ((0.0, 0.0, 0.0), [[2.0, 0.0, 0.0]])
    plan = st.SimpleNamespace(success=True, poses=poses, directions=directions, curvatures_inv_m=curv, length_m=3.0)
    driver.adopt(11.96, plan, [[2.0, 0.0, 0.0]])
    assert driver.step(12.1, _state(1))[1] == "state_stale"


def test_the_bundle_judges_the_cells_the_tour_was_planned_for(tmp_path):
    """Codex 4.6 review P2: the region rebuilt at the end must be the tour file's judged cells -- a reference run left
    out (fewer observation discs) judges another region and fails the coverage."""
    from tools import slam_survey_bundle as sb

    result = {**SCENE, "arguments": {"rear_axle_offset_m": -0.34}}
    config = {"aisles": [[[-1.0, -1.5], [0.0, -1.5]]]}
    cells = st.judged_region(result, [tuple(map(tuple, a)) for a in config["aisles"]], [(2.0, 2.0)])
    nodes = {"x": np.array([0.0, -1.0, 2.0]), "y": np.array([0.0, -1.5, 2.0]), "yaw": np.zeros(3)}
    tour = tmp_path / "tour.npz"
    np.savez(tour, poses=np.zeros((2, 3)), scenario_sha256=np.asarray(st.scenario_sha256(result)), judged=cells)
    observed = tmp_path / "ref"
    observed.mkdir()
    (observed / "result.json").write_text(json.dumps({"runtime_viewpoints": [{"pose": [2.0, 2.0, 0.0]}]}))
    same = sb.judged_coverage(result, nodes, config, [observed], tour)
    assert same["judged_matches_tour"] and same["tour_sha256"]
    missing = sb.judged_coverage(result, nodes, config, [], tour)  # the reference run not given
    assert missing["judged_matches_tour"] is False and missing["ok"] is False
