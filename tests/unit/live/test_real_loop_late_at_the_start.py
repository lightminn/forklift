"""docs/plans/2026-12-26-late-at-the-start.md: the program late, or the board silent, for a moment while a start is under way.
From the ARM to the first move's proof the mission used to end (``arm_failed``, ``authorization_revoked``), and a look of the
camera broken off so called the person: the start and the look are made again. What a person clears still ends it."""

import pytest
from real_loop_rig import Path_, Plan
from test_real_loop_b_mission import ended, moving_drives, run_until
from test_real_loop_one_press import (
    arrived_again,
    camera_at_the_stand,
    goes_in,
    looks_from_here,
    notes,
    off_the_line,
    press_rig,
    pressed,
    put,
)

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_loop as rl
from forklift_core.mcu_link.messages import FaultFlag, Mode, encode

MS = 1_000_000


def starting(leg, at, **kw):
    """A camera job in its approach's (``leg`` 1) or its insert's (2) start: the first ARM asked and unanswered (``arming``),
    or the first moving frame out and unproven (``unproven``)."""
    r = press_rig(**kw)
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


@pytest.mark.parametrize("how", [200, 300, "silent"])  # at 100 the board still has its command (150 ms)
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


def ends(r):
    """The mission ends, nothing armed or driven since."""
    arms, moves = r.mcu.arms, len(moving_drives(r))
    run_until(r, lambda: r.core.commands.status != "running", limit=1500)
    r.tick(100)
    return r.permit.state == ra.LATCHED and (r.mcu.arms, len(moving_drives(r))) == (arms, moves)


@pytest.mark.parametrize("other", [0, 1])
def test_an_arm_of_another_program_is_not_taken_for_the_start_s_own(other):
    """The start's own ARM was answered with its generation already: one more is not ours."""
    r = starting(1, "arming")
    gen = r.host.state.arm_gen
    run_until(r, lambda: r.host.state.arm_gen != gen, limit=20)
    assert r.permit.state == ra.ARMING
    late(r, 300)
    r.mcu.gen += other
    if other:
        assert ends(r)
    else:
        run_until(r, lambda: ended(r), limit=6000)
        assert r.core.commands.end_reason == "approach_only_done"


def test_a_fault_shown_and_cleared_within_one_read_still_ends_the_start():
    r = starting(1, "unproven")
    r.mcu.advance(1000)
    r.mcu.trip(Mode.FAULT, FaultFlag.OVERCURRENT_L)
    r.host.on_bytes(encode(r.mcu.state(), 1), r.now)
    r.mcu.mode, r.mcu.faults = Mode.DISARMED, FaultFlag(0)
    r.tick()
    assert ends(r)


@pytest.mark.parametrize("at", ["arming", "unproven"])
def test_a_lift_seen_moved_while_the_start_waits_ends_it_though_it_came_back(at):
    r = starting(1, at)
    late(r, 300)
    assert r.permit.state == ra.REARMING
    r.mcu.lift += 0.025
    r.tick()
    r.mcu.lift -= 0.025
    assert ends(r)


@pytest.mark.parametrize("tilted", [False, True])
def test_a_tilt_seen_in_the_start_s_loss_ends_it(tilted):
    r = starting(1, "arming", rig_kw={"imu": True})
    if tilted:
        r.imu.accel = (3.36, 0.0, 9.22)
        r.now += 40 * MS
    r.now += 60 * MS
    r.tick()
    r.imu.accel = (0.0, 0.0, 9.81)
    if tilted:
        assert ends(r)
    else:
        run_until(r, lambda: ended(r), limit=6000)
        assert r.core.commands.end_reason == "approach_only_done"


def test_the_start_s_limit_counts_from_its_first_loss_over_the_arms_between():
    r = starting(1, "unproven")
    late(r, 300)
    run_until(r, lambda: r.loop._start_retry is not None, limit=1500)  # noqa: SLF001
    since = r.loop._start_retry["since_ns"]  # noqa: SLF001
    run_until(r, r.loop._first_drive_open, limit=1500)  # noqa: SLF001
    assert r.loop._start_retry is None  # noqa: SLF001 -- armed in between
    late(r, 300)
    run_until(r, lambda: r.loop._start_retry is not None, limit=1500)  # noqa: SLF001
    assert r.loop._start_retry["since_ns"] == since  # noqa: SLF001


def test_a_new_arm_on_the_way_whose_first_byte_came_late_is_asked_again():
    r = starting(1, "unproven")
    run_until(r, lambda: r.loop._first_drive["proven"], limit=100)  # noqa: SLF001
    r.tick(20)
    late(r, 300)
    assert r.permit.state == ra.REARMING
    r.transport.eagain = {"ARM"}
    run_until(r, lambda: r.permit.state == ra.ARMING, limit=1500)
    assert not r.permit.arm_written
    r.loop._emergency(r.now, "first_byte:tick_late")  # noqa: SLF001 -- as the gate of that write says it
    assert r.permit.state == ra.REARMING
    r.transport.eagain = set()
    run_until(r, lambda: r.permit.state == ra.DRIVING, limit=1500)
    assert r.core.commands.status == "running" and "back_to_start" not in [e.event for e in r.permit.events]


def test_a_start_lost_again_and_again_is_tried_on():
    r = starting(1, "arming")
    for _ in range(12):
        late(r, 300)
        run_until(r, lambda: r.permit.state == ra.ARMING or r.arbiter.operator_wait is not None, limit=1500)
        assert r.arbiter.operator_wait is None and r.core.commands.status == "running"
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


def test_a_look_that_cannot_be_asked_again_in_time_calls_the_person(monkeypatch):
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r)
    run_until(r, lambda: r.loop.recognition.busy(), limit=4000)
    late(r, "silent")
    monkeypatch.setattr(r.loop, "_real_request_", lambda *a, **k: (sorted(rl.GO_WAITS)[0], {}))
    r.tick(1400)
    assert notes(r)[-1] == "observing"
    run_until(r, lambda: notes(r)[-1] == "person", limit=250)


def spoiled(r, why, times):
    """The next ``times`` looks end with ``why`` as they are under way."""
    rec, end, n = r.loop.recognition, r.loop.recognition._end, [times]  # noqa: SLF001

    def ends(status, **kw):
        if n[0] and status != "computing":
            n[0] -= 1
            return end(why)
        return end(status, **kw)

    rec._end = ends  # noqa: SLF001
    return n


@pytest.mark.parametrize("why", ["worker_failed", "camera_changed", "frames_short"])
@pytest.mark.parametrize("times", [1, 2])
def test_a_look_the_camera_or_its_reader_lost_is_made_again(why, times):
    """One exception in the reader, a gap in the camera's frames as it computed, or no frame in time called the person."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r)
    left = spoiled(r, why, times)
    run_until(r, lambda: notes(r)[-1:] in (["gone_in"], ["person"]), limit=4000)
    assert notes(r)[-1] == "gone_in" and left == [0], r.loop.relook_last
    assert goes_in(r, 2) == "complete"


def test_a_camera_lost_for_good_calls_the_person_and_says_why():
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r)
    left = spoiled(r, "worker_failed", 10_000)
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=6000)
    assert r.loop.relook_last["why"] == "worker_failed" and 10_000 - left[0] > 2, (r.loop.relook_last, left)


def test_a_second_look_refused_for_a_moment_is_asked_again(monkeypatch):
    """Nothing read, and the look once more from there refused as the stand was not shown for a tick: the person was called."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r, off=1.0)
    r.loop._relook_step = lambda rl: (None, "lens_too_close")  # noqa: SLF001
    ask, refused = r.loop._real_request_, []  # noqa: SLF001

    def once(kind, msg, **kw):
        if kind == "recognize" and notes(r).count("observing") and len(refused) < 3:
            refused.append(1)
            return "not_still", {}
        return ask(kind, msg, **kw)

    monkeypatch.setattr(r.loop, "_real_request_", once)
    run_until(r, lambda: notes(r).count("observing") >= 2 or notes(r)[-1:] == ["person"], limit=4000)
    assert notes(r)[-1] == "observing" and len(refused) == 3, r.loop.relook_last


def test_a_second_look_refused_for_good_calls_the_person_once_with_that_reason(monkeypatch):
    """Codex: the look before it was judged again after the call, and the reason became ``relook_spent`` with nothing moved."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    camera_at_the_stand(r, off=1.0)
    r.loop._relook_step = lambda rl: (None, "lens_too_close")  # noqa: SLF001
    ask = r.loop._real_request_  # noqa: SLF001

    def never(kind, msg, **kw):
        return ("not_still", {}) if kind == "recognize" and "observing" in notes(r) else ask(kind, msg, **kw)

    monkeypatch.setattr(r.loop, "_real_request_", never)
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=6000)
    r.tick(20)
    assert notes(r).count("person") == 1 and r.loop.relook_last["why"] == "recognize:not_still", r.loop.relook_last


def backed_off_to_read(r):
    r.core.options.real_b_back_off_m = 1.2
    put(r)
    way = r.plan
    r.plan = Plan(approach_to=-0.40)
    r.plan.approach = Path_(0.0, -0.40, -1)
    pressed(r)
    run_until(r, lambda: r.core.b_plan is not None)
    r.core.b_plan["back_off"] = {"reads": True, "length_m": 0.40}
    arrived_again(r, 1)
    return way


@pytest.mark.parametrize("why", ["worker_failed", "frames_short"])
def test_a_read_lost_where_it_backed_off_is_no_read_without_the_pallet(why):
    """Codex: nothing read, then the reader failed once: the person, 0.62 s after the first look."""
    r = press_rig()
    way = backed_off_to_read(r)
    camera_at_the_stand(r, 9.0)
    run_until(r, lambda: notes(r).count("observing") == 2, limit=8000)
    left = spoiled(r, why, 1)
    run_until(r, lambda: left == [0], limit=4000)
    camera_at_the_stand(r, 0.02)
    r.plan = way
    run_until(r, lambda: "read_back" in notes(r) or notes(r)[-1:] == ["person"], limit=8000)
    assert "read_back" in notes(r) and left == [0], r.loop.relook_last


def test_the_reader_lost_for_good_where_it_backed_off_calls_the_person_and_says_why():
    r = press_rig()
    backed_off_to_read(r)
    camera_at_the_stand(r, 9.0)
    left = spoiled(r, "worker_failed", 10_000)
    run_until(r, lambda: notes(r)[-1:] == ["person"], limit=8000)
    r.tick(20)
    assert r.loop.relook_last["why"] == "worker_failed" and 10_000 - left[0] > 2 and notes(r).count("person") == 1, r.loop.relook_last


def test_the_look_at_its_line_again_broken_off_by_a_stop_still_goes_by_the_first_one():
    """Codex: asked anew it had another number, and the first read was not found by it any more."""
    r = press_rig()
    put(r)
    pressed(r)
    arrived_again(r, 1)
    off_the_line(r, 0.05, 3.0)
    run_until(r, lambda: looks_from_here(r), limit=8000)
    left, n = spoiled(r, "stop_ended", 1), notes(r).count("observing")
    kept, r.reads.ahead = r.reads.ahead, 9.0  # and the one made instead reads nothing
    run_until(r, lambda: notes(r).count("observing") > n and r.loop.recognition.observe["status"] == "c_unresolved",
              limit=8000)
    r.reads.ahead = kept
    assert left == [0] and arrived_again(r, 2) == ["approach_only_done"] * 2
