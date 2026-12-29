"""The LiDAR's stream breaks while a mission is prepared (mock 2026-12-29, aisle 2.60 m: the connection changed as the way in
was planned and the whole job ended ``real:prepare:layer:scan_generation_changed``). Nothing has moved and nothing is
armed: the preparation waits for the new stream's own map and plans on that one. Armed and driving, the ends are as before."""

import pytest

from forklift_core.live import real_autonomy as ra

from real_loop_rig import Rig
from test_real_loop_console import run_until, start_and_submit


def preparing(plan_held=False):
    r = Rig(frames=True, real_requests=True, reloc=True, real_layer=True, operating=True)
    r.start()
    r.console_out.clear()
    start_and_submit(r)
    run_until(r, lambda rec: r.core.commands.status in ("accepted", "preparing"), 50)
    return r


def broken(r, how):
    if how == "changed":
        r.loop.scan_boundary(r.now, "lidar")
    elif how == "lost":
        r.layer.source_lost("lidar")
    else:
        r.layer._exceeded = "layer_latency_exceeded"  # noqa: SLF001


@pytest.mark.parametrize("silent_ticks", [0, 5, 60, 600])
@pytest.mark.parametrize("how", ["changed", "lost", "late"])
def test_a_preparation_goes_on_with_the_new_scans(how, silent_ticks):
    r = preparing()
    mid = r.core.commands.mission_id
    r.layer.worker.held = True
    broken(r, how)
    r.tick(silent_ticks + 1)
    assert r.core.commands.status in ("accepted", "preparing"), r.core.commands.end_reason
    assert r.permit.state == ra.OFF
    if how == "changed":
        assert not r.core.job_pending()  # nothing is planned on the stream that went
    r.layer.worker.held = False
    if how == "lost":
        r.layer.source_connected("lidar")
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 900)
    assert r.core.commands.mission_id == mid
    assert [w["kind"] for w in r.loop.warnings].count("prepare_new_scans") == 1


def test_it_waits_for_as_long_as_they_do_not_come_and_says_so():
    r = preparing()
    r.layer.worker.held = True
    broken(r, "changed")
    r.tick(1500)
    assert r.core.commands.status in ("accepted", "preparing"), r.core.commands.end_reason
    assert r.loop.real_status(r.now)["prepare_wait"]["on"] == "scans"


def test_driving_it_ends_as_before():
    r = preparing()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING, 900)
    broken(r, "changed")
    r.tick(3)
    assert r.permit.state == ra.LATCHED and "scan_generation_changed" in r.core.commands.end_reason


def test_a_dead_worker_still_ends_a_preparation():
    r = preparing()
    r.layer.worker.alive = False
    r.tick(3)
    assert r.core.commands.status not in ("accepted", "preparing") and "layer_worker_dead" in r.core.commands.end_reason
