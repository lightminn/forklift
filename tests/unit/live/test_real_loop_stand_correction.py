"""The SLAM correction of a standing truck (mock day 2026-12-17, md4): the real bridge answers every scan, a standing
truck's too, and its correction jumped by up to 14 mm (22 mm in all; 10 mm and 0.4 deg on the desk's A2M12). Each was a
new grid generation: the preparation dropped 327 plans and the transport ended on ``grid_wait_timeout``."""

import math

import numpy as np
from forklift_core.live import real_autonomy as ra
from real_loop_rig import Plan, Rig


def rig():
    r = Rig(frames=True, operator="confirm_all", reloc=True, real_layer=True)
    r.start()
    r.tick(30)
    return r


def jitter(r, rng):
    r.slam.correction = (float(rng.uniform(-0.011, 0.011)), float(rng.uniform(-0.007, 0.007)),
                         float(math.radians(rng.uniform(-0.2, 0.2))))


def test_a_standing_trucks_jitter_is_one_correction_and_the_mission_starts():
    r, rng = rig(), np.random.default_rng(7)
    version, applied = r.core.obstacle["version"], r.tracker.applied[0]
    for i in range(150):
        if i % 5 == 0:
            jitter(r, rng)
        r.tick()
    assert r.tracker.received[0] != applied  # the replies do move
    assert r.core.obstacle["version"] == version and r.tracker.applied[0] == applied
    r.submit()
    for i in range(400):
        if i % 5 == 0:
            jitter(r, rng)
        r.tick()
        if r.core.commands.status == "running":
            break
    assert r.core.commands.status == "running" and r.core.obstacle["version"] == version


def test_the_correction_held_back_at_the_stand_comes_in_with_the_motion_and_the_pockets_hold_has_it():
    """The worst difference the stand keeps back, let in at once as the truck starts: no latch, no new stop, and the
    registered pallet's hold (before the pocket) begins on the received correction, not on the stand's old one."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, plan=Plan(2.0, 2.43),
            core_options={"known_approach_late_hold": True})
    r.start()
    r.submit()
    late = (0.015, 0.02, math.radians(0.4))
    for _ in range(800):
        r.slam.correction = late
        r.tick()
        if r.loop.stand_since_ns is None and r.core.ms.phase == "approach":
            break
        assert r.tracker.applied[0] == (0.0, 0.0, 0.0)
    r.tick(10)
    assert r.tracker.applied[0] == late == tuple(r.core.obstacle["applied"])
    moving = True
    for _ in range(6000):
        r.tick()
        if r.tracker.mode == "holding" or r.core.commands.end_reason is not None:
            break
        moving = moving and r.loop.stand_since_ns is None
    assert moving and r.core.ms.phase == "approach" and r.tracker.mode == "holding", r.core.commands.end_reason
    assert r.tracker.applied[0] == late
    for _ in range(6000):
        r.tick()
        if r.core.ms.phase == "lift" or r.core.commands.end_reason is not None:
            break
    assert r.core.ms.phase == "lift" and r.tracker.applied[0] == late, r.core.commands.end_reason


def test_a_hold_begun_right_after_the_start_waits_for_no_reply_to_have_the_received_correction():
    """Codex on #948: the approach 0.5 mm longer than the pocket's stand -- the hold begins before the next reply."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, plan=Plan(1.0005, 1.4305),
            core_options={"known_approach_late_hold": True})
    r.start()
    r.submit()
    late = r.slam.correction = (0.0, 0.02, math.radians(0.3))
    started = None
    for _ in range(800):
        r.tick()
        if started is None and r.loop.stand_since_ns is None and r.core.ms.phase == "approach":
            started, r.slam.auto = r.slam._scan, False  # noqa: SLF001 -- it moves: no reply from here on
        if r.tracker.mode == "holding" or r.core.commands.end_reason is not None:
            break
    assert r.tracker.mode == "holding" and r.core.ms.phase == "approach", r.core.commands.end_reason
    assert started is not None and r.slam._scan == started  # noqa: SLF001
    assert r.tracker.applied[0] == late == tuple(r.core.obstacle["applied"])


def test_a_start_whose_replies_stop_waits_for_slam_and_drives_on():
    """Codex on #948: the stand ends in the tick the last reply turns stale -- the kept correction is let in on the
    stale wait's closed read, not on an open one that ends the mission."""
    stops = set()
    for silent_before in range(20, 30, 2):  # the last reply's age in ticks as the drive begins
        r = Rig(frames=True, reloc=True, real_layer=True, operator="confirm_all", full_transport=True,
                plan=Plan(2.0, 2.43), core_options={"known_approach_late_hold": True})
        r.start()
        r.tick(30)
        r.slam.correction = (0.02, 0.0, 0.0)
        r.tick(10)
        r.submit()
        for _ in range(500):
            r.tick()
            if r.core.commands.status == "running" and r.permit.state == ra.DRIVING:
                break
        r.slam.auto = False
        t = r.loop._t(r.now)  # noqa: SLF001
        r.tracker.received = (r.tracker.received[0], t - 0.02 * silent_before, r.tracker.received[2])
        r.loop._fresh_ns = int(r.loop.start_ns + (t - 0.02 * silent_before) * 1e9)  # noqa: SLF001
        for _ in range(60):
            rec = r.tick()
            stops.add(rec.reason)
        assert r.permit.state != ra.LATCHED and r.core.commands.end_reason is None, (silent_before, rec)
        r.slam.auto = True
        for _ in range(200):
            r.tick()
        assert r.core.commands.end_reason is None and r.tracker.applied[0] == (0.02, 0.0, 0.0)
    assert "wait:slam_stale" in stops


def test_an_approach_that_begins_inside_the_pockets_stand_holds_on_the_received_correction_too():
    """The hold is due in the first follow tick, the truck still standing: the kept correction first, then the hold."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, plan=Plan(0.9, 1.33),
            core_options={"known_approach_late_hold": True})
    r.start()
    r.submit()
    late = (0.0, 0.02, math.radians(0.3))
    r.slam.correction = late
    for _ in range(800):
        r.tick()
        if r.tracker.mode == "holding" or r.core.commands.end_reason is not None:
            break
        if r.core.ms.phase != "approach":
            assert r.tracker.applied[0] == (0.0, 0.0, 0.0)
    assert r.tracker.mode == "holding" and r.loop.stand_since_ns is not None, r.core.commands.end_reason
    assert r.tracker.applied[0] == late == tuple(r.core.obstacle["applied"])
    for _ in range(4000):
        r.tick()
        if r.core.ms.phase == "lift" or r.core.commands.end_reason is not None:
            break
    assert r.core.ms.phase == "lift" and r.tracker.applied[0] == late, r.core.commands.end_reason


def test_a_leg_whose_end_is_at_the_truck_judges_its_arrival_on_the_received_correction():
    """Codex on #948: 6 mm from the goal at a stand that kept 20 mm back -- the arrival (8 mm) was judged on the older
    pose and then shifted: a return home ended 25 mm off without driving."""
    r = Rig(frames=True, operator="confirm_all", full_transport=True, reloc=True, plan=Plan(0.006, 0.436),
            core_options={"known_approach_late_hold": True})
    r.start()
    r.submit()
    late = r.slam.correction = (-0.02, 0.0, 0.0)
    was = None
    for _ in range(1500):
        r.tick()
        ph = r.core.ms.phase
        if was == "approach" and ph != "approach" or r.core.commands.end_reason is not None:
            break
        was = ph
    x = r.loop.odom_pose[0] + late[0]
    assert r.tracker.applied[0] == late and r.core.commands.end_reason is None, r.core.commands.end_reason
    assert was == "approach" and ph == "insert" and abs(x - 0.006) <= 0.0085, (ph, x)
