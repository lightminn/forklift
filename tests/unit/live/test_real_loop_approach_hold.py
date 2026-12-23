"""The real truck's registered approach holds the SLAM correction from the stand before the pallet, not from its start
(mock day 2026-12-17): the operator's pallet is a map pose, so the approach may follow the map, and the hold's 1.5 m of
dead reckoning no longer grows with the distance to the pallet."""

import pytest

from forklift_core.live import real_autonomy as ra

from real_loop_rig import Plan, Rig

LATE = {"known_approach_late_hold": True}
APPROACH_M, INSERT_M = 2.0, 0.43  # 3.7 m from the start to the pallet's centre, as the planner's lengths give


def rig(**options):
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True,
            plan=Plan(APPROACH_M, APPROACH_M + INSERT_M), core_options=options or None)
    r.start()
    r.submit()
    return r


def run_until(r, cond, limit=6000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} end {r.core.commands.end_reason} "
                         f"permit {r.permit.state} hold {r.tracker.mode} {r.tracker.hold_travel_m}")


def ended(r):
    return r.permit.state == ra.LATCHED or r.core.commands.end_reason is not None


def test_held_from_its_start_a_long_approach_ends_on_the_holds_limit():
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "approach")
    assert r.tracker.mode == "holding"
    run_until(r, lambda rec: ended(r))
    assert r.core.ms.phase == "approach" and r.tracker.hold_travel_m > ra.HOLD_MAX_M


def test_the_late_hold_begins_where_the_truck_stands_for_the_pocket_and_reaches_the_lift():
    r = rig(**LATE)
    run_until(r, lambda rec: r.core.ms.phase == "approach" and r.tracker.mode == "holding")
    left = r.core.trackers["approach"].remaining_to_goal_m()
    stand = r.core.geometry.alignment_straight_m + r.core.KNOWN_FRAME_LEAD_M
    assert left == pytest.approx(stand, abs=0.03)
    assert r.core.pocket.get("check") is None  # before the pocket's first frame
    assert [(h["phase"], h["event"]) for h in r.core.slam["holds"]] == [("approach", "hold")]
    run_until(r, lambda rec: r.core.ms.phase == "lift" or ended(r))
    assert r.core.ms.phase == "lift", r.core.commands.end_reason
    assert r.tracker.hold_travel_m == pytest.approx(stand + INSERT_M, abs=0.05) and r.tracker.hold_travel_m < ra.HOLD_MAX_M
    assert r.core.hold_mission_id == r.core.commands.mission_id


def test_a_correction_before_the_stand_is_followed_and_one_after_it_waits_for_the_release():
    r = rig(**LATE)
    run_until(r, lambda rec: r.core.ms.phase == "approach" and r.core.trackers["approach"].remaining_to_goal_m() < 1.5)
    r.slam.correction = (0.003, 0.0, 0.0)
    r.tick(10)
    assert r.tracker.applied[0] == (0.003, 0.0, 0.0) == tuple(r.core.obstacle["applied"])
    run_until(r, lambda rec: r.tracker.mode == "holding")
    r.slam.correction = (0.006, 0.0, 0.0)
    r.tick(10)
    assert r.tracker.applied[0] == (0.003, 0.0, 0.0) and r.tracker.received[0] == (0.006, 0.0, 0.0)
    run_until(r, lambda rec: r.core.ms.phase == "lift" or ended(r))
    assert r.core.ms.phase == "lift", r.core.commands.end_reason


@pytest.mark.parametrize("kind, source, late", [
    ("A", "operator_input", True), ("A", "observation", False), ("B", "operator_input", True),
    ("C", "recognition_c", False)])
def test_only_an_approach_to_a_place_in_the_map_holds_late(kind, source, late):
    """An observed pallet's estimate was made with the correction at its capture, and C accepted its plan on a hold over
    the whole approach; B's stand is a place in the map."""
    r = rig(**LATE)
    r.core.mission_kind, r.core.state["planning_target_source"] = kind, source
    assert r.core.late_approach_hold() is late
    r.core.options.known_approach_late_hold = False
    assert r.core.late_approach_hold() is False


def test_the_real_runs_options_hold_late():
    from forklift_core.live.real_run import core_options

    got = core_options({"drive_acceleration_mps2": 0.3}, 0.2)
    assert got["known_approach_late_hold"] is True and got["known_approach_lead_retry"] is False
    # only where the adoption refuses a reverse inside the lead: the operating run, never the HIL or a replay
    assert core_options({"drive_acceleration_mps2": 0.3}, 0.2, lead_retry=True)["known_approach_lead_retry"] is True
