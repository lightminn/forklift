"""The board's command ran out under a program that stopped for a moment: the board stands by itself and lets go of the drive.
Once the program runs in time again it arms anew by itself and the stage goes on (the user, 2026-12-24). A STOP, a fault of the
board or of a driver, an overcurrent and the drive taken over end the mission as before."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.mcu_link.messages import FaultFlag

from test_real_loop_operator_wait import STAGES, at, carrying, drives, run_until, seconds, sink, still
from test_real_loop_slow_hold import late_start, late_work, rows


def rearms(r):
    return [e for e in r.permit.events if e.event == "rearm_asked"]


@pytest.mark.parametrize("phase, ms", [(p, 300) for p in STAGES] + [("transport", 110), ("lift", 700)])
def test_the_board_let_go_and_the_stage_goes_on(phase, ms):
    r = at(phase)
    arms, sent, lift = r.mcu.arms, len(r.transport.sent), r.core.ms.lift_command
    late_start(r, ms)
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running", r.loop.records[-1]
    assert r.loop.real_status(r.now)["slow_hold"] is not None
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and r.mcu.arms == arms + 1 and r.core.ms.phase == phase
    assert abs(r.core.ms.lift_command - lift) < 0.02
    assert all(still(m) for m in drives(r, sent)[:-1])
    if (phase, ms) in (("insert", 300), ("lower", 300)):
        run_until(r, lambda rec: r.core.commands.status == "idle")
        assert r.core.commands.end_reason == "complete", r.core.commands.end_reason


@pytest.mark.parametrize("ms", [140, 300])
def test_a_tick_s_own_work_past_the_board_s_command_does_too(ms):
    r = at("transport")
    late_work(r, ms)
    run_until(r, lambda rec: rows(r) and rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and len(rearms(r)) == 1


def test_a_link_quiet_for_a_moment_too():
    r = at("transport")
    r.transport.silent = True
    r.tick(7)
    assert r.core.commands.status == "running" and r.permit.state == ra.REARMING
    r.transport.silent = False
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed"


def test_a_link_that_stays_quiet_ends_it():
    """Without the board's STATEs no scan is placed on the map: the map's own second, before the stand's ten."""
    r = at("transport")
    r.transport.silent = True
    seconds(r, 0.7)
    assert r.core.commands.status == "running" and r.permit.state == ra.REARMING
    seconds(r, 1.0)
    assert r.core.commands.status != "running" and r.permit.reason == "layer_latency_exceeded" and not rearms(r)


def test_nothing_that_lets_it_arm_keeps_it_for_a_person_after_ten_seconds():
    r = at("transport")
    late_start(r, 300)
    r.loop._pre_arm_refusal = lambda now: "not_still"  # noqa: SLF001
    seconds(r, 9.5)
    assert r.core.commands.status == "running" and r.permit.state == ra.REARMING and not rearms(r)
    assert r.loop.real_status(r.now)["operator_wait"] is None
    seconds(r, 1.0)
    assert r.core.commands.status == "running" and r.permit.state == ra.REARMING
    assert kept(r)["reason"] == "loop_slow" and kept(r)["left_s"] is None


def test_it_arms_only_once_the_ticks_are_in_time_and_the_truck_stands():
    r = at("transport")
    late_start(r, 300)
    for _ in range(4):  # (the rig scans once a tick: more of them and its map is late)
        late_start(r, 70)
        assert r.permit.state == ra.REARMING and not rearms(r), r.loop.records[-1]
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 200)
    assert len(rearms(r)) == 1


@pytest.mark.parametrize("fault", [FaultFlag.OVERCURRENT_L, FaultFlag.DRIVER_FAULT_R, FaultFlag.ESTOP_INPUT])
def test_a_fault_is_a_person_s(fault):
    r = at("transport")
    r.mcu.faults = fault | FaultFlag.COMMAND_TIMEOUT
    late_start(r, 300)
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r)


@pytest.mark.parametrize("fault", [FaultFlag.OVERCURRENT_L, FaultFlag.ESTOP_INPUT])
def test_a_fault_seen_while_it_waits_is_too(fault):
    r = at("transport")
    late_start(r, 300)
    assert r.permit.state == ra.REARMING
    r.mcu.faults = fault
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r)


def test_a_stop_while_it_waits_ends_it():
    r = at("transport")
    late_start(r, 300)
    r.say("stop")
    r.tick(3)
    assert r.core.commands.status != "running" and r.arbiter.mode == "STOPPED"
    seconds(r, 2.0)
    assert not rearms(r)


def test_a_board_that_started_anew_is_a_person_s():
    r = at("transport")
    late_start(r, 300)
    r.mcu.boot += 1
    r.tick(5)
    assert r.core.commands.status != "running" and not rearms(r)


def test_an_arm_the_board_does_not_take_is_asked_again():
    r = at("transport")
    late_start(r, 300)
    r.mcu.arm_delay = 60  # 0.6 s: past the ARM's own 0.3 s
    run_until(r, lambda rec: len(rearms(r)) == 1, 200)
    r.tick(20)
    r.mcu.arm_delay, r.mcu._arm_due = 0, None  # noqa: SLF001
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and len(rearms(r)) >= 2


def test_the_operator_s_page_lost_meanwhile_is_waited_for():
    from test_real_loop_operator_wait import back, cut, resume

    r = at("transport")
    late_start(r, 300)
    cut(r)
    seconds(r, 2.0)
    assert r.core.commands.status == "running" and not rearms(r)  # nobody holds the truck: it is not armed
    back(r)
    resume(r)
    run_until(r, lambda rec: r.arbiter.operator_wait is None, 400)
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running" and len(rearms(r)) == 1


def test_letting_go_again_and_again_is_a_computer_too_slow():
    r = at("transport")
    r.loop.SLOW_HOLDS_MAX = 3
    for k in range(3):
        assert r.core.commands.status == "running", k
        late_start(r, 300)
        if k < 2:
            run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
            r.tick(5)
    r.tick(2)
    assert r.core.commands.status != "running"


# --- Codex, 2026-12-24 --------------------------------------------------------------------------------------------------
def test_another_s_arming_is_not_a_want_of_commands():
    r = at("transport")
    r.mcu.gen += 1
    r.tick(5)
    assert r.permit.host.revoked_why == "arm_gen_changed"
    assert r.core.commands.status != "running" and not rearms(r)


def test_a_cancel_of_the_very_tick_comes_before_the_arm():
    r = at("transport")
    late_start(r, 300)
    seen, may = [], r.loop._pre_arm_refusal  # noqa: SLF001

    def cancelled_now(now):
        seen.append(may(now))
        return seen[-1]

    r.loop._pre_arm_refusal = cancelled_now  # noqa: SLF001
    rearm_tick = r.loop._rearm_tick  # noqa: SLF001

    def tick_(now):
        if seen and seen[-1] is None or r.permit.rearm_refusal(now) is None:
            r.core.commands.status = "cancelled"  # as the tick's own commands leave it
        rearm_tick(now)

    r.loop._rearm_tick = tick_  # noqa: SLF001
    seconds(r, 2.0)
    assert not rearms(r)


def test_a_late_slam_answer_while_it_waits_keeps_its_five_seconds():
    r = at("transport")
    late_start(r, 300)
    assert r.permit.state == ra.REARMING and r.loop._stale_wait_stage()  # noqa: SLF001


def test_a_late_tick_in_the_new_arming_asks_again():
    r = at("transport")
    late_start(r, 300)
    run_until(r, lambda rec: r.permit.state == ra.ARMING, 200)
    late_work(r, 140)
    assert r.core.commands.status == "running"
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed"


def test_a_stand_already_open_is_counted_once():
    r = at("transport")
    late_start(r)  # 62 ms: the hold alone
    n = len(r.loop._slow_times)  # noqa: SLF001
    late_start(r, 300)
    assert r.permit.state == ra.REARMING and len(r.loop._slow_times) == n  # noqa: SLF001


def test_forks_that_sank_within_the_late_tick_are_raised_again():
    r = carrying()
    want = r.core.ms.lift_command
    sink(r, 0.012)
    late_start(r, 300)
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and r.loop._lift_back is not None  # noqa: SLF001
    run_until(r, lambda rec: r.loop._lift_back is None, 400)  # noqa: SLF001
    assert abs(r.mcu.lift - want) < 0.006


def test_the_insert_goes_on_as_a_resume():
    r = at("insert")
    run_until(r, lambda rec: r.loop._insert_moving, 600)  # noqa: SLF001
    late_start(r, 300)
    assert not r.loop._insert_moving  # noqa: SLF001





@pytest.mark.parametrize("phase", ["insert", "lift", "transport"])
def test_the_new_arm_goes_out_under_the_insert_record_this_mission_opened(phase, tmp_path, monkeypatch):
    """The HIL, 2026-12-24: the real record's guard refused the ARM as another start's."""
    import test_real_loop_operator_wait as ow
    from test_real_loop_recovery_core import RecoveryWriter, _real_claim

    _, own = _real_claim(tmp_path, "run-1")
    made = ow.Rig

    def rig(*a, **kw):
        r = made(*a, **kw)
        r.transport.ownership = own
        r.transport._guard_args = lambda f: ("autonomy", {}) if f.kind in ("ARM", "DRIVE") else None  # noqa: SLF001
        r.loop.recovery_writer = RecoveryWriter(sync=True)
        return r

    monkeypatch.setattr(ow, "Rig", rig)
    r = at(phase)
    assert own.record.status == "closed" and r.loop._insert_record["state"] == "durable"  # noqa: SLF001
    late_start(r, 300)
    run_until(r, lambda rec: rows(r)[-1]["event"] == "end", 400)
    assert rows(r)[-1]["why"] == "resumed" and len(rearms(r)) == 1
