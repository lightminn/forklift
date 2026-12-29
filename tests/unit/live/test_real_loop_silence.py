"""The board's STATEs gone for a while with the board running on: its wheel counts carry the odometry over the silence (the
lead, 2026-12-24; docs/validation/2026-12-24-counts-over-a-silence.md). A short one goes on by itself, a longer one after the
operator's press; a truck that moved more than it rolls by itself waits for a person; a restarted board ends the mission."""
import math

import pytest

from forklift_core.live import real_autonomy as ra
from test_real_loop_operator_wait import at, run_until, seconds
from test_real_loop_rearm import STAGES, kept, rearms

PUSHED = 51_200  # about 0.1 m: an eighth of a wheel turn (409,600 counts)


def silent(r, s, counts=0):
    r.transport.silent = True
    seconds(r, s)
    r.mcu.counts = [c + counts for c in r.mcu.counts]
    r.transport.silent = False


def told(r, kind):
    return [e for e in r.loop.warnings if e.get("kind") == kind]


@pytest.mark.parametrize("phase", STAGES)
def test_a_third_of_a_second_goes_on_by_itself(phase):
    r = at(phase)
    where, gen = r.odo.pose, r.loop.odom_gen
    silent(r, 0.32)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop._slow_hold is None, 400)  # noqa: SLF001
    row = told(r, "silence_carried")[-1]
    assert 0.3 < row["gap_s"] < 0.4 and row["moved_m"] <= row["limit_m"], row
    assert r.loop.odom_gen == gen and kept(r) is None and len(rearms(r)) == 1
    assert math.dist(where[:2], r.odo.pose[:2]) < 0.1
    if phase in ("insert", "transport"):
        run_until(r, lambda rec: r.core.commands.status == "idle")
        assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


@pytest.mark.parametrize("phase, s", [("transport", 1.5), ("insert", 5.0), ("transport", 5.0), ("lower", 5.0)])
def test_a_longer_one_goes_on_by_itself(phase, s):
    """Until 2026-12-29 the map late over the rig's one second asked for a press."""
    r = at(phase)
    silent(r, s)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop._slow_hold is None, 400)  # noqa: SLF001
    assert told(r, "silence_carried")[-1]["gap_s"] > s - 0.1 and kept(r) is None and len(rearms(r)) == 1
    run_until(r, lambda rec: r.core.commands.status == "idle")
    assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


def test_the_counts_of_the_silence_are_in_the_pose():
    r = at("transport")
    before = r.odo.pose
    silent(r, 0.32, counts=2000)  # about 4 mm
    r.tick(2)
    row = told(r, "silence_carried")[-1]
    assert row["moved_m"] > 0.003 and math.dist(before[:2], r.odo.pose[:2]) == pytest.approx(row["moved_m"], abs=0.01)


@pytest.mark.parametrize("s", [0.32, 5.0])
def test_a_truck_moved_meanwhile_waits_for_a_person(s):
    r = at("approach")
    silent(r, s, counts=PUSHED)
    r.tick(2)
    row = told(r, "silence_carried")[-1]
    assert row["moved_m"] > row["limit_m"], row  # (the roll at 0.20 m/s: 0.088 m)
    assert kept(r)["reason"] == "moved_in_silence" and r.core.commands.status == "running" and not kept(r)["resume"]
    seconds(r, 3.0)
    assert not rearms(r) and r.permit.state == ra.REARMING


def test_a_press_before_it_was_known_is_not_for_it():
    r = at("approach")
    r.loop._emergency(r.now, "computer_too_slow")  # noqa: SLF001
    r.tick(2)
    old = kept(r)["id"]
    r.say("mission_resume", mission_id=r.core.commands.mission_id, wait_id=old)
    r.say("mission_resume", mission_id=r.core.commands.mission_id)  # nor one that does not say which wait it saw
    silent(r, 0.4, counts=PUSHED)
    r.tick(2)
    assert kept(r)["reason"] == "moved_in_silence" and kept(r)["id"] != old and not kept(r)["resume"]
    assert not rearms(r)


@pytest.mark.parametrize("s", [0.32, 5.0])
def test_a_board_that_started_anew_ends_it(s):
    r = at("transport")
    r.transport.silent = True
    seconds(r, s)
    r.mcu.boot += 1
    r.transport.silent = False
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r) and kept(r) is None


def test_no_scan_is_placed_inside_the_silence():
    r = at("transport")
    silent(r, 0.32)
    r.tick(1)
    assert any(not e[3] for e in list(r.loop.odom_history)[-6:])
    assert any(not h[2] for h in list(r.loop.pose_history)[-6:])


def test_before_the_arm_a_moved_truck_is_a_break_as_before():
    from real_loop_rig import Rig

    r = Rig()
    r.tick(20)
    gen, asked, ask = r.loop.odom_gen, [], r.core.require_relocalization
    r.core.require_relocalization = lambda t, why: (asked.append(why), ask(t, why))
    silent(r, 0.4, counts=PUSHED)
    r.tick(3)
    assert r.loop.odom_gen == gen + 1 and kept(r) is None
    assert asked == ["odometry_break"]


def test_moved_past_what_the_slam_hold_has_left_is_the_hold_s_own_end():
    """Loaded, the rig's SLAM holds its correction and has 65 mm of dead reckoning left: the push counts as such."""
    r = at("transport")
    silent(r, 0.32, counts=PUSHED)
    r.tick(3)
    assert "while holding" in str(r.permit.reason) and not rearms(r)
