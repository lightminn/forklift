"""Samples of the accelerometer that do not come while a mission runs (the truck 2026-12-28; the lead's keep-going rule): a
moment without them stands the truck, which goes on by itself, watched again; samples that stay away leave it without its
tilt watch, told and recorded. A tilt and a lost camera end as before."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live import real_loop as rl

from test_real_loop_imu import driving, rig, tilted
from test_real_loop_operator_wait import STAGES, at, drives, run_until, still


def missing(r, ms):
    r.imu.paused = True
    r.tick(ms // 20)
    r.imu.paused = False


def off(r):
    return [w["why"] for w in r.loop.warnings if w["kind"] == "imu_watch_off"]


def goes_on(r, limit=700):
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop._slow_hold is None, limit)  # noqa: SLF001


@pytest.mark.parametrize("ms", [60, 120, 300, 480, 1500, 4000])
def test_samples_missing_for_a_moment_stand_the_truck_and_it_goes_on_watched(ms):
    r = at("transport", imu=True)
    arms, sent = r.mcu.arms, len(r.transport.sent)
    missing(r, ms)
    goes_on(r)
    assert r.mcu.arms == arms + (ms > 100) and r.loop.imu_watch.armed and r.loop.imu_off is None and not off(r)
    assert ms < 100 or r.loop.warnings[-1]["kind"] == "board_let_go"
    run_until(r, lambda rec: any(not still(m) for m in drives(r, sent)[-1:]), 1500)
    assert r.core.commands.status == "running" and r.core.ms.phase == "transport"


@pytest.mark.parametrize("phase", STAGES)
def test_every_stage_goes_on_and_the_job_is_done(phase):
    r = at(phase, imu=True)
    arms = r.mcu.arms
    missing(r, 300)
    run_until(r, lambda rec: r.core.commands.status == "idle")
    assert r.core.commands.end_reason == "complete" and r.mcu.arms == arms + 1 and not off(r)


def test_samples_that_stay_away_leave_the_truck_without_its_watch_until_a_stand_has_them_again():
    r = at("transport", imu=True)
    arms, r.imu.paused, since = r.mcu.arms, True, r.now
    r.tick(10)
    goes_on(r)
    assert (r.now - since) / 1e9 < rl.IMU_WAIT_S + 2.0 and r.mcu.arms == arms + 1
    assert r.loop.imu_off == "imu_no_baseline" == r.loop.real_status(r.now)["imu_off"] and off(r) == ["imu_no_baseline"]
    assert not r.loop.imu_watch.armed
    r.imu.paused = False
    r.tick(100)
    assert r.permit.state == ra.DRIVING and not r.loop.imu_watch.armed  # no baseline is taken while it drives
    run_until(r, lambda rec: r.core.commands.status == "idle")
    assert r.core.commands.end_reason == "complete"
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING)
    assert r.loop.imu_watch.armed and r.loop.imu_off is None
    assert [e["event"] for e in r.rows if e.get("t") == "imu_watch"] == ["off", "on"]


def test_a_truck_found_tilted_after_it_does_not_arm():
    r = at("transport", imu=True)
    arms, r.imu.accel = r.mcu.arms, tilted(12)
    missing(r, 300)
    r.tick(800)
    assert r.mcu.arms == arms and r.permit.state != ra.DRIVING and not off(r)


def test_a_lost_camera_is_no_moment():
    r = driving()
    r.imu.paused = r.imu.gone = True
    rec = run_until(r, lambda rec: rec.branch == "emergency", 20)
    assert "watch_imu" in rec.reason and r.permit.state in (ra.DISARMING, ra.LATCHED)


def test_the_watch_comes_back_at_the_next_stand_of_the_same_job():
    r = at("transport", imu=True)
    r.imu.paused = True
    r.tick(10)
    goes_on(r)
    assert r.loop.imu_off is not None
    r.imu.paused = False
    run_until(r, lambda rec: r.loop.imu_watch.armed, 6000)
    assert r.loop.imu_off is None and r.core.commands.status == "running" and r.permit.state in (ra.READY, ra.DRIVING)
    run_until(r, lambda rec: r.core.commands.status == "idle", 6000)
    assert r.core.commands.end_reason == "complete" and [e["event"] for e in r.rows if e.get("t") == "imu_watch"] == ["off", "on"]


def test_samples_missing_while_the_first_arm_waits_unsent_do_not_end_the_start():
    r = rig()
    r.submit()
    run_until(r, lambda rec: r.loop.imu_watch.armed)
    assert r.permit.state == ra.ARMING
    r.permit._arm_written = False  # noqa: SLF001 -- asked, and kept in the queue
    r.loop.imu_watch._trip = "watch_imu_stale"  # noqa: SLF001
    said, r.loop._emergency = [], lambda now, why: said.append(why)  # noqa: SLF001
    r.tick()
    assert "imu_late" not in said  # left to the send gate, which takes the ARM back
    r.permit._arm_written = True  # noqa: SLF001 -- the board has it: let go as any late tick
    r.tick()
    assert "imu_late" in said


def test_a_tilt_the_samples_before_a_new_generation_show_is_a_tilt():
    r = driving()
    w = r.loop.imu_watch
    w.settled(r.now)
    for k in range(1, 81):  # 0.4 s of it, then the generation changes before anyone judged them
        w.add_interval(w._gen, r.now + k * 5_000_000, r.now + k * 5_000_000, tilted(12), r.now + 10**9)  # noqa: SLF001
    w.note_generation(object())
    assert w.judge(r.now + 10**9) == "watch_tilt"
