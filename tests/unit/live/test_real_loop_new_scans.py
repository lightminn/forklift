"""The LiDAR's stream breaks while a mission is prepared (mock 2026-12-29, aisle 2.60 m: the connection changed as the way in
was planned and the whole job ended ``real:prepare:layer:scan_generation_changed``). Nothing has moved and nothing is
armed: the preparation waits for the new stream's own map and pose and plans on them. Driving, the truck disarms, stands and
goes on by itself with them."""

import pytest

from forklift_core.live import real_autonomy as ra

from real_loop_rig import Rig
from test_real_loop_console import run_until, start_and_submit


def preparing(asked=True):
    """The plan asked and held out, so that the break comes as it is computed."""
    r = Rig(frames=True, real_requests=True, reloc=True, real_layer=True, operating=True)
    r.start()
    r.console_out.clear()
    r.poll, r.asked = r.core.jobs.poll, []
    r.core.jobs.poll = lambda *a, **k: None
    submit = r.core.jobs.submit

    def submitted(*a, **k):
        r.asked.append(r.layer.installed_newest_s())
        return submit(*a, **k)

    r.core.jobs.submit = submitted
    start_and_submit(r)
    run_until(r, lambda rec: r.core.job_pending(), 100)
    return r


def silent(r, on=True):
    """No scan and no answer of SLAM, as when the LiDAR says nothing."""
    r.scan_on, r.slam.auto = not on, not on
    if not on:
        r._next_scan_ns, r.slam._next = r.now, r.now  # noqa: SLF001


def broken(r, how):
    if how in ("lost", "lost then changed"):
        r.layer.source_lost("lidar")
        r.tick(5)
        r.layer.source_connected("lidar")
    if how in ("changed", "lost then changed"):
        r.loop.scan_boundary(r.now, "lidar")
    if how == "late":
        r.layer._exceeded = "layer_latency_exceeded"  # noqa: SLF001


def drives(r, mid, broke_s):
    r.core.jobs.poll = r.poll
    k = len(r.loop.records)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 900)
    assert r.core.commands.mission_id == mid and all(x.branch != "emergency" for x in r.loop.records[k:])
    assert len(r.asked) >= 2 and r.asked[-1] > broke_s, (r.asked, broke_s)  # the plan it drives by is of the new scans' map


@pytest.mark.parametrize("ticks", [1, 5, 60, 600])  # 0.02 s to 12 s: past the 5 s of an ordinary wait for SLAM
@pytest.mark.parametrize("how", ["changed", "lost", "late", "lost then changed"])
def test_a_preparation_goes_on_with_the_new_scans(how, ticks):
    r = preparing()
    mid = r.core.commands.mission_id
    silent(r)
    broke_s = r.loop._t(r.now)  # noqa: SLF001
    broken(r, how)
    r.tick(ticks)
    assert r.core.commands.status in ("accepted", "preparing"), r.core.commands.end_reason
    assert r.permit.state == ra.OFF and not r.core.job_pending() and len(r.asked) == 1  # nothing on what was seen before
    silent(r, on=False)
    drives(r, mid, broke_s)
    assert [w["kind"] for w in r.loop.warnings].count("waits_for_scans") == 1


@pytest.mark.parametrize("first", ["map", "pose"])
def test_the_new_map_and_the_new_pose_come_in_either_order(first):
    r = preparing()
    mid = r.core.commands.mission_id
    silent(r)
    broken(r, "changed")
    broke_s = r.loop._t(r.now)  # noqa: SLF001
    r.tick(10)
    r.scan_on, r._next_scan_ns = first == "map", r.now  # noqa: SLF001
    r.slam.auto, r.slam._next = first == "pose", r.now  # noqa: SLF001
    r.tick(60)
    assert r.core.commands.status in ("accepted", "preparing") and len(r.asked) == 1, r.core.commands.end_reason
    silent(r, on=False)
    drives(r, mid, broke_s)


def test_it_waits_for_as_long_as_they_do_not_come_and_says_so():
    r = preparing()
    silent(r)
    broken(r, "changed")
    r.tick(1500)
    assert r.core.commands.status in ("accepted", "preparing"), r.core.commands.end_reason
    wait = r.loop.real_status(r.now)["prepare_wait"]
    assert wait["on"] == "scans" and wait["since_s"] == pytest.approx(30.0, abs=0.5)


def test_one_break_after_another_uses_up_no_try():
    r = preparing()
    mid = r.core.commands.mission_id
    for _ in range(6):
        broken(r, "changed")
        r.tick(60)
        assert r.core.commands.status in ("accepted", "preparing"), r.core.commands.end_reason
    assert r.core.prepare_attempts <= 1
    drives(r, mid, 0.0)


def speed(r):
    return 0.0 if r.loop.book.confirmed is None else r.loop.book.confirmed.speed_mps


def driving():
    r = preparing()
    r.core.jobs.poll = r.poll
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and speed(r) != 0.0, 1500)
    return r


def goes_on(r, mid, broke_s, travel):
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and speed(r) != 0.0 and r.loop.odom_travel > travel + 0.02, 1500)
    assert r.core.commands.mission_id == mid and r.core.commands.status == "running", r.core.commands.end_reason
    assert r.layer.installed_newest_s() > broke_s and r.loop._t(r.loop._fresh_ns) > broke_s  # noqa: SLF001
    assert not r.loop.kept_for_person and r.loop.fatal_source is None


@pytest.mark.parametrize("ticks", [1, 5, 60, 300, 900, 1800])  # 0.02 s to 36 s: past SLAM's 5 s, the map's 10 s and the hold's 10 s
@pytest.mark.parametrize("how", ["changed", "lost", "late", "lost then changed", "silent"])
def test_driving_the_truck_stands_and_goes_on_with_the_new_scans(how, ticks):
    """The lead, 2026-12-29: until then a break ended the mission, a silence of 5 s the whole run."""
    r = driving()
    mid = r.core.commands.mission_id
    silent(r)
    broke_s, travel = r.loop._t(r.now), r.loop.odom_travel  # noqa: SLF001
    broken(r, how)
    r.tick(ticks)
    assert r.core.commands.status == "running", r.core.commands.end_reason
    if ticks >= 60:
        assert speed(r) == 0.0
        stood = r.loop.odom_travel
        r.tick(5)
        assert r.loop.odom_travel == pytest.approx(stood, abs=1e-6)
    silent(r, on=False)
    goes_on(r, mid, broke_s, travel)
    if how != "silent":
        assert [w["kind"] for w in r.loop.warnings].count("waits_for_scans") == 1


def test_driving_one_break_after_another_is_gone_on_from_each_time():
    r = driving()
    mid = r.core.commands.mission_id
    for _ in range(12):
        travel, broke_s = r.loop.odom_travel, r.loop._t(r.now)  # noqa: SLF001
        broken(r, "changed")
        r.tick(5)
        goes_on(r, mid, broke_s, travel)


def test_the_silences_of_the_trucks_own_record_are_gone_on_from():
    """2026-12-28 14:46: the scans silent nine times, for 0.42 to 3.48 s, at the start as in the drive."""
    r = Rig(frames=True, real_requests=True, reloc=True, real_layer=True, operating=True)
    r.start()
    r.layer.overdue_end_s = 10.0  # the operating run's
    r.console_out.clear()
    start_and_submit(r)
    for s in (0.58, 1.88, 1.32):  # before it drives
        silent(r)
        r.tick(round(50 * s))
        silent(r, on=False)
        r.tick(10)
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and speed(r) != 0.0, 1500)
    mid = r.core.commands.mission_id
    for s in (3.48, 0.74, 0.56, 0.42, 1.9, 1.9):
        travel, broke_s = r.loop.odom_travel, r.loop._t(r.now)  # noqa: SLF001
        silent(r)
        r.tick(round(50 * s))
        if s > 3.0:
            assert r.loop.real_status(r.now)["slow_hold"]["why"] == "new_scans"
        silent(r, on=False)
        goes_on(r, mid, broke_s, travel)
    assert not [w for w in r.loop.warnings if w["kind"] == "waits_for_scans"]  # none of them long enough to disarm


def test_a_stop_while_it_waits_ends_the_mission():
    r = driving()
    silent(r)
    broken(r, "changed")
    r.tick(100)
    wait = r.loop.real_status(r.now)["slow_hold"]
    assert wait["why"] == "new_scans" and wait["limit_s"] is None and wait["since_s"] == pytest.approx(2.0, abs=0.2)
    r.say("stop")
    r.tick(3)
    silent(r, on=False)
    r.tick(400)
    assert r.permit.state not in (ra.READY, ra.DRIVING) and r.core.commands.status != "running"


@pytest.mark.parametrize("ticks", [1, 60, 1800])  # to 36 s: past the start's own 30 s
def test_a_break_before_the_arm_of_an_adopted_mission_is_waited_out(ticks):
    r = preparing()
    mid = r.core.commands.mission_id
    r.core.jobs.poll = r.poll
    run_until(r, lambda rec: r.core.commands.status == "running", 200)
    assert r.permit.state == ra.OFF
    silent(r)
    broke_s, travel = r.loop._t(r.now), r.loop.odom_travel  # noqa: SLF001
    broken(r, "changed")
    r.tick(ticks)
    assert r.core.commands.status == "running" and r.permit.state == ra.OFF, r.core.commands.end_reason
    silent(r, on=False)
    goes_on(r, mid, broke_s, travel)


def test_a_dead_worker_still_ends_a_drive():
    r = driving()
    r.layer.worker.alive = False
    r.tick(3)
    assert r.permit.state in (ra.LATCHED, ra.DISARMING) and "layer_worker_dead" in r.core.commands.end_reason


def test_a_dead_worker_still_ends_a_preparation():
    r = preparing()
    r.layer.worker.alive = False
    r.tick(3)
    assert r.core.commands.status not in ("accepted", "preparing") and "layer_worker_dead" in r.core.commands.end_reason


@pytest.mark.parametrize("first", ["map", "pose"])
def test_driving_nothing_is_armed_until_both_are_in_and_the_page_says_what_it_waits_for(first):
    r = driving()
    mid, arms = r.core.commands.mission_id, r.mcu.arms
    silent(r)
    broken(r, "changed")
    r.tick(60)
    broke_s, travel = r.loop._t(r.now), r.loop.odom_travel  # noqa: SLF001
    assert r.loop.real_status(r.now)["slow_hold"]["why"] == "new_scans"
    r.scan_on, r._next_scan_ns = first == "map", r.now  # noqa: SLF001
    r.slam.auto, r.slam._next = first == "pose", r.now  # noqa: SLF001
    r.tick(600)  # past the hold's own ten seconds
    assert r.mcu.arms == arms and r.core.commands.status == "running", r.core.commands.end_reason
    assert r.loop.real_status(r.now)["slow_hold"]["why"] == ("new_pose" if first == "map" else "new_scans")
    silent(r, on=False)
    goes_on(r, mid, broke_s, travel)
    assert r.mcu.arms == arms + 1


def test_a_map_whose_limit_passes_between_the_decision_and_the_write_is_waited_for():
    r = driving()
    mid, travel = r.core.commands.mission_id, r.loop.odom_travel
    r.layer.watchdog = lambda t: "layer_latency_exceeded"  # as read at the write, the tick having been decided before it
    r.loop._emergency(r.now, "send:snapshot:scan_stale")  # noqa: SLF001
    assert r.permit.state == ra.REARMING and r.core.commands.status == "running", r.core.commands.end_reason
    del r.layer.watchdog
    goes_on(r, mid, r.loop._t(r.now), travel)  # noqa: SLF001


def test_the_starts_own_limit_does_not_run_while_the_scans_are_away():
    from forklift_core.live import real_loop as rl

    r = driving()
    r.permit.state = ra.OFF  # as before its ARM
    r.loop._start_failed(r.now, r.loop._t(r.now), "not_still")  # noqa: SLF001
    r.loop._start_retry["since_ns"] = r.now - round((rl.START_RETRY_S - 1.0) * 1e9)  # noqa: SLF001
    r.loop._scans_away = {"mission_id": r.core.commands.mission_id, "since_s": 0.0, "last_s": 0.0}  # noqa: SLF001
    for s in (0, 5, 10):
        assert r.loop._start_retry_tick(r.now + s * 10**9, r.loop._t(r.now) + s) is None  # noqa: SLF001


def test_a_late_map_is_no_time_of_the_withdraws_wait():
    r = driving()
    seen = []
    r.core.limits_without = seen.append
    r.layer.worker.held = True
    r.tick(40)
    assert r.layer.overdue_since is not None and sum(seen) > 0.2, (r.layer.overdue_since, seen[:3])
