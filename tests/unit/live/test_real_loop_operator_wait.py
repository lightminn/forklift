"""docs/plans/2026-12-17-operator-loss-pause.md: the operator's lost connection stands the real truck armed for at most
``operator_wait_s`` in every stage; the same operator, back and answering, goes on on evidence from after the loss, and any stop
ends it."""

from dataclasses import replace

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import Drive

from real_loop_rig import Plan, Rig

STAGES = ["approach", "insert", "lift", "extract", "transport", "lower", "withdraw", "return_home"]


def run_until(r, cond, limit=8000):
    for _ in range(limit):
        rec = r.tick()
        if cond(rec):
            return rec
    raise AssertionError(f"not reached: phase {r.core.ms.phase} end {r.core.commands.end_reason} "
                         f"permit {r.permit.state} {r.loop.records[-1]}")


def at(phase, **kw):
    """A full transport with the wait on, some ticks into ``phase``."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, real_layer=True,
            plan=Plan(1.0, 1.4), **kw)
    r.arbiter.config = replace(r.arbiter.config, auto_lease_loss="wait")
    r.rows = []
    r.loop.events = r.rows.append
    r.start()
    r.submit()
    run_until(r, lambda rec: r.core.ms.phase == phase and r.permit.state == ra.DRIVING)
    r.tick(10)
    assert r.core.ms.phase == phase
    return r


def cut(r):
    r.channels.disconnect("c1", "op")
    r.lease = None
    r.tick()


def back(r):
    """The page opened again: a new connection of the same client, which asks for the lease."""
    r.channels.connect("c1", "op")
    r.tick()
    r.say("lease_request")
    r.tick()
    r.lease = r.arbiter.lease.lease_id


def stand(r, s):
    """The lease back, the page's answers not counted yet: the wait goes on."""
    renew, r.arbiter._renew = r.arbiter._renew, lambda *a: True  # noqa: SLF001
    seconds(r, s)
    r.arbiter._renew = renew  # noqa: SLF001
    r.arbiter.lease = replace(r.arbiter.lease, renewed_mono=r.now / 1e9)


def resume(r):
    r.say("mission_resume", mission_id=r.core.commands.mission_id)


def drives(r, since):
    return [m for _, k, _, m in r.transport.sent[since:] if isinstance(m, Drive)]


def still(m):
    return m.left_wheel_rad_s == 0.0 and m.right_wheel_rad_s == 0.0


def seconds(r, s):
    r.tick(round(s * 1e9 / r.step_ns))


@pytest.mark.parametrize("phase", STAGES)
def test_a_five_second_cut_stands_and_the_stage_goes_on(phase):
    r = at(phase)
    lift, sent = r.core.ms.lift_command, len(r.transport.sent)
    cut(r)
    assert r.arbiter.operator_wait is not None and r.permit.state == ra.DRIVING
    seconds(r, 5.0)
    out = drives(r, sent)
    assert out and all(still(m) for m in out)
    begun = next(i for i, e in enumerate(r.rows) if e.get("t") == "operator_wait")
    assert {e["purpose"] for e in r.rows[begun:] if e.get("t") == "frame_queued"} == {"hold"}
    assert r.core.ms.phase == phase and r.core.ms.lift_command == lift
    assert r.core.commands.status == "running"
    back(r)  # no press: the page answers again (the lead, 2026-12-28)
    assert r.arbiter.operator_wait is not None
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    run_until(r, lambda rec: r.core.commands.end_reason is not None)
    assert r.core.commands.end_reason == "complete", (r.core.commands.end_reason, r.permit.reason)
    rows = [e for e in r.rows if e.get("t") == "operator_wait"]
    assert [e["event"] for e in rows] == ["start", "end"] and rows[0]["phase"] == phase
    assert rows[1]["why"] == "resumed" and rows[1]["length_s"] == pytest.approx(5.5, abs=0.5)


def carrying():
    """In the transport with the wheels turning: past the stand for SLAM's release at its start."""
    r = at("transport")
    run_until(r, lambda rec: not still(drives(r, -5)[-1]) if drives(r, -5) else False, 1500)
    return r


def sink(r, drop_m):
    """The forks creep down while nothing but holds at the measured height goes out."""
    r.mcu.lift -= drop_m
    r.mcu.lift_target = r.mcu.lift


def test_forks_that_sank_in_the_wait_are_told_and_raised_again_before_the_wheels_turn():
    r = carrying()
    want = r.core.ms.lift_command
    cut(r)
    seconds(r, 1.0)
    sink(r, 0.012)
    seconds(r, 0.5)
    back(r)
    warned = [w for w in r.loop.warnings if w["kind"] == "operator_wait_lift_sank"]
    assert len(warned) == 1 and warned[0]["sank_m"] == pytest.approx(0.012, abs=0.001)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    sent = len(r.transport.sent)
    run_until(r, lambda rec: not still(drives(r, sent)[-1]) if drives(r, sent) else False, 200)
    assert r.mcu.lift == pytest.approx(want, abs=0.0055)
    up = [m for m in drives(r, sent) if still(m)]
    assert up and all(m.lift_m == pytest.approx(want, abs=1e-4) for m in up[-3:])
    end = [e for e in r.rows if e.get("t") == "operator_wait" and e["event"] == "end"]
    assert end[0]["lift_sank_m"] == pytest.approx(0.012, abs=0.001)
    assert r.core.commands.status == "running" and r.core.ms.lift_command == want


def test_forks_that_stay_down_are_told_and_the_mission_goes_on():
    """A quality shortfall, not a protection: told, then on with the mission."""
    r = carrying()
    cut(r)
    sink(r, 0.012)
    r.mcu.LIFT_RATE = 0.0
    seconds(r, 0.5)
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    sent = len(r.transport.sent)
    seconds(r, 9.0)
    assert all(still(m) for m in drives(r, sent))
    run_until(r, lambda rec: not still(drives(r, sent)[-1]), 100)
    assert "operator_wait_lift_not_restored" in [w["kind"] for w in r.loop.warnings]


def test_the_raise_after_a_wait_is_not_counted_while_the_slam_holds_it():
    """Codex 2026-12-23 r1 P2-5: the holds for a fresh SLAM pose are no time to raise."""
    r = carrying()
    cut(r)
    sink(r, 0.012)
    r.mcu.LIFT_RATE = 0.0
    seconds(r, 0.5)
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    seconds(r, 1.0)
    for _ in range(2):
        r.slam.auto = False
        run_until(r, lambda rec: r.loop._stale_wait is not None, 60)  # noqa: SLF001
        seconds(r, 3.0)
        r.slam.auto = True
        run_until(r, lambda rec: r.loop._stale_wait is None, 60)  # noqa: SLF001
        seconds(r, 1.0)
    seconds(r, 4.0)  # over 12 s on the clock, about 7 s to move
    assert "operator_wait_lift_not_restored" not in [w["kind"] for w in r.loop.warnings]
    seconds(r, 5.0)
    assert "operator_wait_lift_not_restored" in [w["kind"] for w in r.loop.warnings]


def test_a_raise_held_again_keeps_only_the_time_it_could_move():
    """Codex 2026-12-23 r2 P2-2: the time so far is read before the wait's own span covers it."""
    r = carrying()
    cut(r)
    sink(r, 0.012)
    r.mcu.LIFT_RATE = 0.0
    seconds(r, 0.5)
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    seconds(r, 1.0)
    r.slam.auto = False
    run_until(r, lambda rec: r.loop._stale_wait is not None, 60)  # noqa: SLF001
    seconds(r, 3.0)
    r.slam.auto = True
    run_until(r, lambda rec: r.loop._stale_wait is None, 60)  # noqa: SLF001
    seconds(r, 1.0)
    cut(r)
    assert 1.5 < r.loop._lift_back["raised_s"] < 3.0  # noqa: SLF001


def test_the_raises_clocks_take_every_tick_once():
    """Codex 2026-12-23 r4: a wait first met at the send held that tick; the tick a new wait closes the raise in is
    counted too."""
    r = carrying()
    cut(r)
    sink(r, 0.012)
    r.mcu.LIFT_RATE = 0.0
    seconds(r, 0.5)
    back(r)
    resume(r)
    run_until(r, lambda rec: r.loop._lift_back is not None and r.loop._lift_back["since"] is not None, 60)  # noqa: SLF001
    lift = r.loop._lift_back  # noqa: SLF001
    seconds(r, 1.0)
    ready, t1, moved = r.loop._ready, r.loop._t(r.now), lift["raised_s"]  # noqa: SLF001
    r.loop._ready = lambda now, stage, **k: (r.loop._stale_wait_note(now) or "wait:slam_stale") if stage == "drive" \
        else ready(now, stage, **k)  # noqa: SLF001 -- late at this tick's send alone
    r.tick()
    r.loop._ready = ready  # noqa: SLF001
    r.tick(5)
    assert 0.0 < lift["slam_s"] < 0.06  # until the next answer
    cut(r)
    assert lift["since"] is None
    assert lift["raised_s"] - moved + lift["slam_s"] == pytest.approx(r.loop._t(r.now) - t1, abs=1e-6)  # noqa: SLF001


def test_forks_going_down_in_the_lowering_are_no_warning():
    r = at("lower")
    cut(r)
    sink(r, 0.012)
    seconds(r, 0.5)
    assert not [w for w in r.loop.warnings if w["kind"] == "operator_wait_lift_sank"]
    down = r.mcu.lift
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    sent = len(r.transport.sent)
    r.tick(20)
    assert drives(r, sent) and all(m.lift_m <= down + 1e-4 for m in drives(r, sent))  # on down, never up first


def test_forks_that_sank_in_the_pocket_are_not_raised_there():
    """A raised pick's insert has its own rule for a lost height (insert_lift_lost): no raise inside the pocket."""
    r = at("insert")
    r.arbiter.operator_wait = None
    r.loop._lift_back = {"height_m": 0.1, "sank_m": 0.012, "since": None}  # noqa: SLF001
    r.loop._lift_back_begin(1.0)  # noqa: SLF001
    assert r.loop._lift_back is None  # noqa: SLF001


def test_a_second_loss_during_the_raise_counts_its_time_once_and_sinking_afresh():
    r = carrying()
    cut(r)
    sink(r, 0.012)
    r.mcu.LIFT_RATE = 0.0
    seconds(r, 0.5)
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    r.loop._wait_reason = "plan_wait"  # noqa: SLF001 -- what held before the loss does not hold the raise
    sent = len(r.transport.sent)
    seconds(r, 1.0)
    assert all(m.lift_m == pytest.approx(r.core.ms.lift_command, abs=1e-4) for m in drives(r, sent)[5:])
    began = r.loop._lift_back["since"]  # noqa: SLF001
    r.mcu.lift = r.mcu.lift_target = r.loop._lift_back["height_m"]  # noqa: SLF001
    cut(r)
    again = r.loop._operator_row["time"]  # noqa: SLF001
    assert [began, again] in r.core.commands.waits
    seconds(r, 0.3)
    assert r.loop._lift_back["sank_m"] < 0.005 and r.loop._lift_back["since"] is None  # noqa: SLF001
    assert len([w for w in r.loop.warnings if w["kind"] == "operator_wait_lift_sank"]) == 1


def test_five_minutes_are_waited_by_default():
    r = at("approach")
    cut(r)
    assert r.arbiter.operator_wait.until - r.arbiter.operator_wait.since == 300.0
    seconds(r, 30.0)  # three times what ended the truck's mission on 2026-12-28
    back(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    assert r.core.commands.status == "running" and r.permit.state == ra.DRIVING


def test_past_its_time_without_the_operator_disarm_and_end():
    r = at("approach")
    r.arbiter.config = replace(r.arbiter.config, operator_wait_s=10.0)
    cut(r)
    seconds(r, 9.9)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running"
    run_until(r, lambda rec: r.core.commands.end_reason is not None, 120)
    assert r.core.commands.end_reason == "real:operator_lost" and r.permit.reason == "operator_lost"
    assert [(e["event"], e.get("why")) for e in r.rows if e.get("t") == "operator_wait"] == [
        ("start", None), ("end", "operator_lost")]


def test_the_lease_back_with_nothing_answered_ends_at_the_deadline():
    r = at("approach")
    r.arbiter.config = replace(r.arbiter.config, operator_wait_s=10.0)
    cut(r)
    r.echo = False  # the lease was the last thing the link brought
    back(r)
    run_until(r, lambda rec: r.core.commands.end_reason is not None, 700)
    assert r.core.commands.end_reason == "real:operator_lost"


@pytest.mark.parametrize("what, why", [("stop", "stop"), ("disarm", "console_disarm")])
def test_a_stop_or_a_disarm_ends_the_wait_at_once(what, why):
    r = at("approach")
    cut(r)
    back(r)
    r.say(what)
    rec = r.tick()
    assert rec.branch == "emergency" and r.permit.reason == why, (rec, r.permit.reason)
    assert r.arbiter.operator_wait is None


@pytest.mark.parametrize("what", ["disarm", "lease_release"])
def test_an_end_asked_for_just_before_the_page_closed_is_kept(what):
    r = at("approach")
    r.say(what)
    r.channels.disconnect("c1", "op")
    rec = r.tick()
    assert rec.branch == "emergency" and r.arbiter.operator_wait is None


def test_an_old_pages_late_release_does_not_end_the_wait():
    r = at("approach")
    r.channels.message("old", "op", {"t": "lease_release", "request_id": "old1", "session_epoch": r.arbiter.session_epoch,
                                     "control_gen": r.arbiter.control_gen, "lease_id": "an earlier lease"})
    r.channels.disconnect("c1", "op")
    r.tick()
    assert r.arbiter.operator_wait is not None and r.permit.state == ra.DRIVING


def test_an_end_asked_for_just_before_a_second_loss_is_kept():
    r = at("approach")
    cut(r)
    back(r)
    r.say("lease_release")
    r.channels.disconnect("c1", "op")
    rec = r.tick()
    assert rec.branch == "emergency" and r.arbiter.operator_wait is None


def test_a_second_loss_is_told_and_gives_no_more_time():
    r = at("approach")
    cut(r)
    until = r.arbiter.operator_wait.until
    back(r)
    cut(r)
    assert r.arbiter.operator_wait.until == until
    assert [(e["event"], e["losses"]) for e in r.rows if e.get("t") == "operator_wait"] == [("start", 1), ("again", 2)]


def test_a_cusp_stand_is_measured_again_after_the_wait():
    """Its 5 s and its settle run on the host clock: the wait is no part of them."""
    r = at("approach")
    cut(r)
    r.loop._cusp_wait = w = {"key": None, "seqs": set(), "stop": {}, "sent_ns": r.now, "since_ns": r.now}  # noqa: SLF001
    seconds(r, 3.0)
    back(r)
    resume(r)
    plain, seen = r.loop._operator_row_end, []  # noqa: SLF001
    r.loop._operator_row_end = lambda *a: (seen.append((w["sent_ns"], w["since_ns"], r.now)), plain(*a))[1]  # noqa: SLF001
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 60)
    sent, since, now = seen[0]
    assert since is None and sent == now


def test_a_dead_slam_link_ends_the_wait_without_a_lease():
    r = at("approach")
    cut(r)
    r.slam.auto = False
    run_until(r, lambda rec: rec.branch == "emergency", 400)
    assert r.loop.fatal_source == "slam_stale_timeout"


@pytest.mark.parametrize("phase", ["approach", "lift"])
def test_the_resume_waits_for_evidence_from_after_the_loss(phase):
    r = at(phase)
    cut(r)
    new = r.loop._operator_evidence_new  # noqa: SLF001
    r.loop._operator_evidence_new = lambda: False  # noqa: SLF001
    back(r)
    seconds(r, 1.0)
    lift, sent = r.core.ms.lift_command, len(r.transport.sent)
    resume(r)
    r.tick(15)
    assert r.arbiter.operator_wait.resume and all(still(m) for m in drives(r, sent))
    assert r.core.ms.lift_command == lift and r.core.ms.phase == phase
    r.loop._operator_evidence_new = new  # noqa: SLF001
    r.tick()
    assert r.arbiter.operator_wait is None


def test_one_press_before_the_truck_stands_is_enough():
    r = at("approach")
    cut(r)
    back(r)
    assert not r.arbiter.stop_confirmed
    resume(r)
    r.tick()
    assert r.arbiter.operator_wait.resume
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 100)
    assert r.arbiter.stop_confirmed


def test_the_evidence_is_new_only_when_both_the_pose_and_the_map_are():
    r = at("approach")
    cut(r)
    r.tick(5)
    lost = r.arbiter.operator_wait.lost_at
    ns, newest = round(lost * 1e9), []
    r.layer.installed_newest_s = lambda: r.loop._t(newest[0])  # noqa: SLF001
    for pose, map_, want in ((ns, ns + 1000, False), (ns + 1000, ns - 1000, False), (None, ns + 1000, False),
                             (ns + 1000, ns + 1000, True)):
        r.loop._fresh_ns, newest[:] = pose, [map_]  # noqa: SLF001
        for bypassed in (False, True):
            r.loop._bypassed = lambda name, b=bypassed: b  # noqa: SLF001
            assert r.loop._operator_evidence_new() is want, (pose, map_, bypassed)  # noqa: SLF001


def test_a_lease_that_runs_out_at_the_first_byte_moves_nothing_and_opens_the_wait():
    r = at("approach")
    r.echo = False
    r.tick()  # its last echo is taken
    r.tick_cost_ns = 5_000_000  # the first byte comes 5 ms after the tick's start
    r.arbiter.lease = replace(r.arbiter.lease, renewed_mono=(r.now + r.step_ns) / 1e9 + 0.002 - 1.0)
    sent = len(r.transport.sent)
    rec = r.tick()
    assert r.arbiter.operator_wait is None and r.arbiter.lease is not None  # the tick's head saw it valid
    assert rec.branch == "wait" and [still(m) for m in drives(r, sent)] == [True], rec
    r.tick()
    assert r.arbiter.operator_wait is not None and r.permit.state == ra.DRIVING


def test_a_page_closed_at_the_first_byte_writes_nothing_and_opens_the_wait():
    r = at("approach")
    sent = len(r.transport.sent)
    plain = r.loop._send  # noqa: SLF001
    r.loop._send = lambda *a: (r.channels.disconnect("c1", "op"), plain(*a))[1]  # noqa: SLF001
    rec = r.tick()
    r.loop._send = plain  # noqa: SLF001
    assert rec.branch != "emergency" and not drives(r, sent)
    r.tick()
    assert r.arbiter.operator_wait is not None and r.permit.state == ra.DRIVING


def test_an_alarm_found_with_the_closed_page_is_still_an_alarm():
    r = at("approach")
    plain = r.loop._lease_refusal  # noqa: SLF001

    def refuse(booked, ns):
        r.channels.disconnect("c1", "op")
        return "send:one_time_fault", "alarm"

    r.loop._lease_refusal = refuse  # noqa: SLF001
    rec = r.tick()
    r.loop._lease_refusal = plain  # noqa: SLF001
    assert rec.branch == "emergency" and r.permit.state == ra.LATCHED and r.permit.reason == "first_byte:send:one_time_fault"


def test_a_resume_read_past_the_deadline_is_late():
    r = at("approach")
    cut(r)
    back(r)
    stand(r, 1.0)
    r.arbiter.operator_wait = replace(r.arbiter.operator_wait, resume=True, until=(r.now + r.step_ns) / 1e9 + 0.002)
    clock = r.loop.clock
    tick = r.loop._operator_wait_tick  # noqa: SLF001

    def late(*a):
        r.loop.clock = lambda: clock() + 5_000_000
        try:
            return tick(*a)
        finally:
            r.loop.clock = clock

    r.loop._operator_wait_tick = late  # noqa: SLF001
    assert r.tick().branch == "wait"
    assert r.tick().branch == "emergency" and r.permit.reason == "operator_lost"


@pytest.mark.parametrize("gone", ["lease", "page"])
def test_a_lease_or_a_page_gone_during_the_resumes_own_tick_is_no_resume(gone):
    r = at("approach")
    cut(r)
    back(r)
    stand(r, 1.0)
    until = r.arbiter.operator_wait.until
    r.arbiter.operator_wait = replace(r.arbiter.operator_wait, resume=True)
    plain = r.loop._operator_evidence_new  # noqa: SLF001

    def late():
        if gone == "page":
            r.channels.disconnect("c1", "op")
        else:
            r.arbiter.lease = replace(r.arbiter.lease, renewed_mono=0.0)
        return plain()

    r.loop._operator_evidence_new = late  # noqa: SLF001
    assert r.tick().branch == "wait"
    r.loop._operator_evidence_new = plain  # noqa: SLF001
    r.tick()
    assert r.arbiter.operator_wait.until == until and not r.arbiter.operator_wait.resume


def test_a_stop_at_the_same_first_byte_still_ends():
    r = at("approach")
    plain = r.loop._send  # noqa: SLF001

    def both(*a):
        r.channels.disconnect("c1", "op")
        r.channels.message("c1", "op", {"t": "stop", "request_id": "S1"})
        return plain(*a)

    r.loop._send = both  # noqa: SLF001
    assert r.tick().branch == "emergency"


def test_before_the_truck_drives_a_lost_operator_ends_as_before():
    r = Rig(frames=True, full_transport=True, reloc=True, real_layer=True)
    r.arbiter.config = replace(r.arbiter.config, auto_lease_loss="wait")
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.ARMING)
    cut(r)
    assert r.arbiter.operator_wait is None and r.permit.state == ra.LATCHED


def test_the_status_says_how_long_and_with_what():
    r = at("approach")
    cut(r)
    seconds(r, 2.0)
    w = r.loop.real_status(r.now)["operator_wait"]
    assert w["left_s"] == pytest.approx(298.0, abs=0.1) and w["client_id"] == "op" and w["phase"] == "approach" and w["loaded"] is False
    assert w["reason"] == "disconnected" and w["resume"] is False


def test_each_wait_has_its_own_id():
    """The page sends a press again when its answer was lost: the id keeps it to the wait it was pressed for."""
    def seen():
        w = r.loop.real_status(r.now)["operator_wait"]
        return None if w is None else w["id"]

    r = at("approach")
    cut(r)
    first = seen()
    assert type(first) is int
    back(r)
    cut(r)
    assert seen() == first and r.arbiter.operator_wait.losses == 2
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None)
    cut(r)
    assert seen() not in (None, first)
