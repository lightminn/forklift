"""docs/plans/2026-12-26-late-at-the-start.md: the program late, or the board silent, for a moment while a start is under way.
From the ARM to the first move's proof the mission used to end (``arm_failed``, ``authorization_revoked``), and a look of the
camera broken off so called the person: the start and the look are made again. What a person clears still ends it."""

import pytest
from test_real_loop_b_mission import ended, moving_drives, run_until
from test_real_loop_one_press import arrived_again, camera_at_the_stand, goes_in, notes, press_rig, pressed, put

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import FaultFlag

MS = 1_000_000


def starting(leg, at):
    """A camera job in its approach's (``leg`` 1) or its insert's (2) start: the first ARM asked and unanswered (``arming``),
    or the first moving frame out and unproven (``unproven``)."""
    r = press_rig()
    put(r)
    pressed(r)
    if leg == 2:
        arrived_again(r, 1)
        camera_at_the_stand(r)
        run_until(r, lambda: "gone_in" in notes(r), limit=4000)
    run_until(r, lambda: r.permit.state == ra.ARMING if at == "arming" else r.loop._first_drive_open(), limit=4000)  # noqa: SLF001
    assert r.core.commands.status == "running"
    return r


def late(r, how):
    if how == "silent":
        r.transport.silent = True
        r.tick(8)
        r.transport.silent = False
    else:
        r.now += how * MS
        r.tick()


@pytest.mark.parametrize("how", [100, 300, "silent"])
@pytest.mark.parametrize("at", ["arming", "unproven"])
@pytest.mark.parametrize("leg", [1, 2])
def test_a_moment_lost_at_the_start_starts_again(leg, at, how):
    r = starting(leg, at)
    mid, arms, n = r.core.commands.mission_id, r.mcu.arms, len(r.loop.session.results)
    late(r, how)
    run_until(r, lambda: r.core.commands.status != "running" or r.permit.state == ra.DRIVING
              and r.loop._first_drive is not None and r.loop._first_drive["proven"], limit=1500)  # noqa: SLF001
    assert (r.core.commands.mission_id, r.core.commands.status) == (mid, "running"), r.core.commands.end_reason
    assert len(r.loop.session.results) == n and r.mcu.arms > arms
    assert [e.event for e in r.permit.events].count("back_to_start") == 1
    assert not r.permit.rearming and r.loop.real_status(r.now)["slow_hold"] is None
    if leg == 2:
        assert goes_in(r, 2) == "complete"
    else:
        run_until(r, lambda: ended(r), limit=6000)
        assert r.core.commands.end_reason == "approach_only_done"


@pytest.mark.parametrize("why", ["stop", "fault", "boot", "moved"])
def test_what_a_person_clears_still_ends_it(why):
    r = starting(1, "unproven")
    late(r, 300)
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running"
    if why == "stop":
        r.say("stop")
    elif why == "fault":
        r.mcu.faults = FaultFlag.OVERCURRENT_L
    elif why == "boot":
        r.mcu.boot += 1
    else:  # pushed off the place its start was checked for
        run_until(r, lambda: r.permit.state != ra.REARMING, limit=1500)
        r.loop._span_base["bad"] = True  # noqa: SLF001
        fz = r.loop.recognition.registration.result.frozen
        object.__setattr__(fz, "start_ref_odom", (fz.start_ref_odom[0] - 0.03, *fz.start_ref_odom[1:]))
    arms, moves = r.mcu.arms, len(moving_drives(r))
    run_until(r, lambda: r.core.commands.status != "running", limit=1500)
    r.tick(100)
    assert r.permit.state == ra.LATCHED and len(moving_drives(r)) == moves
    assert why == "moved" or r.mcu.arms == arms


def test_a_start_lost_again_and_again_waits_for_a_person_and_their_press_starts_it():
    from test_real_loop_operator_wait import resume

    r = starting(1, "arming")
    for _ in range(12):
        late(r, 300)
        run_until(r, lambda: r.permit.state == ra.ARMING or r.arbiter.operator_wait is not None, limit=1500)
        if r.arbiter.operator_wait is not None:
            break
    assert r.arbiter.operator_wait.reason == "computer_too_slow" and r.core.commands.status == "running"
    arms = r.mcu.arms
    r.tick(500)
    assert r.mcu.arms == arms  # nothing is asked meanwhile
    r.loop._fresh_ns = r.now  # noqa: SLF001 -- a scan of now (the rig has no processed ones)
    resume(r)
    run_until(r, lambda: ended(r), limit=6000)
    assert r.core.commands.end_reason == "approach_only_done"


@pytest.mark.parametrize("ticks, goes_on", [(8, True), (60, False)])
def test_a_look_broken_off_is_made_again(ticks, goes_on):
    """The stand not shown for 0.16 s in the middle of the read called the person (``stop_ended``); a second and more loses the
    place itself, and that is still a person's."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r)
    run_until(r, lambda: r.loop.recognition.busy(), limit=4000)
    r.transport.silent = True
    r.tick(ticks)
    r.transport.silent = False
    run_until(r, lambda: notes(r)[-1:] in (["gone_in"], ["person"]), limit=4000)
    assert notes(r)[-1] == ("gone_in" if goes_on else "person"), r.loop.relook_last
    if goes_on:
        assert goes_in(r, 2) == "complete"
