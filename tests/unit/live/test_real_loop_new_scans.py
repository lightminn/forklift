"""The LiDAR's stream breaks while a mission is prepared (mock 2026-12-29, aisle 2.60 m: the connection changed as the way in
was planned and the whole job ended ``real:prepare:layer:scan_generation_changed``). Nothing has moved and nothing is
armed: the preparation waits for the new stream's own map and pose and plans on them. Driving, the ends are as before."""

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
    assert [w["kind"] for w in r.loop.warnings].count("prepare_new_scans") == 1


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


def test_driving_it_ends_as_before():
    r = preparing()
    r.core.jobs.poll = r.poll
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 900)
    broken(r, "changed")
    r.tick(3)
    assert r.permit.state == ra.LATCHED and "scan_generation_changed" in r.core.commands.end_reason


def test_a_dead_worker_still_ends_a_preparation():
    r = preparing()
    r.layer.worker.alive = False
    r.tick(3)
    assert r.core.commands.status not in ("accepted", "preparing") and "layer_worker_dead" in r.core.commands.end_reason
