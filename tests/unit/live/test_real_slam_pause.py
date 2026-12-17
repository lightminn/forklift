"""The SLAM's answers pause (lead 2026-12-17, ws1 job 29826), through the real source: the truck stands from 0.5 s, goes
on when they are back within 5 s and ends on the SLAM link past that -- driving, and while the mission is prepared."""

import pytest

from forklift_core.live import real_autonomy as ra
from forklift_core.live.real_run import RUN_REPLY_WAIT_S

from real_loop_rig import Rig
from test_real_loop_console import run_until
from test_real_loop_real_slam import real
from test_real_loop_stale_wait import HeldAnswers
from test_real_slam_source import _OPEN, _close_sockets  # noqa: F401 -- the fixture closes the pair


def paused(stage):
    r = Rig(frames=True, reloc=True, real_layer=True)
    src, bridge, marks = real(r)
    src.reply_wait_s = RUN_REPLY_WAIT_S
    r.start()
    run_until(r, lambda rec: r.loop.provenance is not None, 400)
    if stage == "preparing":
        r.jobs.answers = HeldAnswers(r.jobs.answers)
    r.tick(20)
    r.submit()
    if stage == "preparing":
        run_until(r, lambda rec: r.core.commands.status == "preparing", 60)
        r.tick(5)
    else:
        run_until(r, lambda rec: speed(r) != 0.0, 400)
    bridge.hold = True
    r.tick(30)  # 0.6 s: past the pose's age
    assert speed(r) == 0.0 and r.loop._stale_wait is not None  # noqa: SLF001
    if stage == "preparing":
        r.jobs.answers.held = False  # the plan comes while the SLAM's answers are away
    return r, bridge, marks


def speed(r):
    book = r.loop.book.confirmed
    return 0.0 if book is None else book.speed_mps


@pytest.mark.parametrize("stage", ["preparing", "driving"])
def test_back_after_1_5_s_the_mission_goes_on(stage):
    r, bridge, marks = paused(stage)
    for _ in range(45):
        rec = r.tick()
        assert speed(r) == 0.0 and rec.branch != "emergency", rec
    assert r.permit.state == (ra.OFF if stage == "preparing" else ra.DRIVING)
    bridge.release()
    run_until(r, lambda rec: speed(r) != 0.0, 60)
    assert r.core.commands.status == "running" and r.loop.fatal_source is None and not marks


@pytest.mark.parametrize("stage", ["preparing", "driving"])
def test_away_for_6_s_the_run_ends_after_5_on_the_slam_link(stage):
    r, bridge, marks = paused(stage)
    deadline = r.loop._stale_wait["deadline_ns"]  # noqa: SLF001
    for _ in range(270):
        rec = r.tick()
        assert speed(r) == 0.0
        if rec.branch == "emergency":
            break
    assert rec.reason == "source_fatal:slam_stale_timeout" and not marks, rec
    assert 0 <= r.now - deadline < 2 * r.step_ns
    assert r.core.commands.status in ("cancelled", "idle")
