"""docs/plans/2026-12-25-operating-start-place.md in the loop: a truck whose place on the map its scans did not settle starts
nothing until a person says where it is, and a job ends where its start was pressed."""

import math

import pytest
from test_real_loop_b_mission import ended, run_until
from test_real_loop_console import ask
from test_real_loop_one_press import camera_at_the_stand, press_rig, pressed, put
from test_real_loop_relocalize import open_generation, rig, stand, status

from forklift_core.planning.geometry import Pose2D

SPOTS = [[0.0, 0.0, 0.0], [3.0, 1.0, 3.1]]


def unsure(r, *, writes=True):
    r.wrote = []
    r.loop.start_choice = {"id": "c1", "candidates": SPOTS, "why": "several_fit", "said": False}
    r.loop.leave_place = lambda pose, by: r.wrote.append((pose, by)) or writes
    return r


def test_until_a_person_says_where_it_stands_neither_the_scans_nor_a_declaration_place_it():
    r = unsure(rig())
    gen = open_generation(r)
    stand(r)
    for kind in ("relocalize_confirm", "relocalize_declare"):
        assert ask(r, kind, generation=gen)[0]["t"] == "reject", kind
    assert ask(r, "operator_start")[0]["reason"] == "relocalize_required"
    r.tick(300)
    assert r.core.relocalize_generation() == gen and status(r)["state"] == "idle"
    assert r.loop.real_status(r.now)["start_choice"]["candidates"] == SPOTS


def test_the_persons_pick_is_left_for_the_next_start():
    r = unsure(rig())
    gen = open_generation(r)
    stand(r)
    assert ask(r, "start_place", id="c0", pose=SPOTS[1])[0]["reason"] == "stale_start_choice"
    reply, _ = ask(r, "start_place", id="c1", pose=SPOTS[1])
    assert reply["t"] == "ack" and reply["restart"] is True and r.wrote == [(tuple(SPOTS[1]), "person")]
    assert r.loop.real_status(r.now)["start_choice"]["said"] is True
    assert ask(r, "relocalize_declare", generation=gen)[0]["t"] == "reject"  # this run's start is still not the place


def test_a_pick_that_could_not_be_written_is_not_taken():
    r = unsure(rig(), writes=False)
    open_generation(r)
    stand(r)
    assert ask(r, "start_place", id="c1", pose=SPOTS[1])[0]["reason"] == "start_place_not_written"
    assert r.loop.real_status(r.now)["start_choice"]["said"] is False


def test_a_truck_whose_place_is_known_takes_no_pick():
    r = rig()
    open_generation(r)
    stand(r)
    assert ask(r, "start_place", id="c1", pose=SPOTS[1])[0]["reason"] == "start_place_known"


def test_the_job_ends_where_its_start_was_pressed():
    """Not where the run came up; and the insertion the same press covers does not move it to the approach's stand."""
    r = press_rig()
    r.loop.wait_pose = Pose2D(9.0, 9.0, 1.0)  # where the run came up
    here = r.loop.rear_in_map()
    put(r)
    pressed(r)
    run_until(r, lambda: ended(r))
    assert r.core.commands.end_reason == "approach_only_done"
    camera_at_the_stand(r)
    run_until(r, lambda: (r.loop.relook_last or {}).get("state") == "gone_in", limit=4000)
    run_until(r, lambda: r.loop.frozen is not None and r.loop.frozen.kind == "C"
              and r.core.options.return_to_pose is not None, limit=2000)
    for home in (r.loop.wait_pose, r.core.options.return_to_pose):
        assert (home.x_m, home.y_m, home.yaw_rad) == pytest.approx(here, abs=0.01)
    assert r.loop.rear_in_map()[0] > here[0] + 0.1  # pressed there, not here


@pytest.mark.parametrize("off, kept", [((0.10, 0.0, 3.0), True), ((0.0, -0.12, -4.0), True), ((0.20, 0.0, 0.0), False),
                                       ((0.0, 0.0, 7.0), False), ((0.12, 0.12, 0.0), False)])
def test_a_job_pressed_beside_the_last_ones_start_ends_at_that_start(off, kept):
    """Each way back ends a few cm short: were every job's end the next one's start, they would add up job after job."""
    r = press_rig()
    here = r.loop.rear_in_map()
    put(r)
    last = (here[0] + off[0], here[1] + off[1], here[2] + math.radians(off[2]))
    r.loop.home_pressed = last  # what the last job's press left
    pressed(r)
    run_until(r, lambda: r.core.options.return_to_pose is not None and r.loop.frozen is not None, limit=2000)
    home = r.loop.wait_pose
    assert (home.x_m, home.y_m, home.yaw_rad) == pytest.approx(last if kept else here, abs=1e-6)
    assert r.loop.home_pressed == pytest.approx(last if kept else here, abs=1e-6)  # and for the job after this one
