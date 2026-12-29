"""A scan lost while driving (lead 2026-12-17): past SCAN_MAX_AGE_S the truck stands and drives on from the next map;
it latches only at the layer's own end. Two operating runs (ws1 2026-12-17) latched on ``send:snapshot:scan_stale``
one tick after the layer's hold, on one dropped frame: the next scan came 0.30 s after the last one's first beam and
was still inside its own deadline (no ``layer_overdue``) when the map in use passed 0.35 s."""

from dataclasses import replace

import pytest

from forklift_core.live import real_autonomy as ra

from real_loop_rig import Rig
from test_real_loop_layer import run_until


def driving():
    """Driving at speed with the autonomous run's numbers (period 0.12 s, budget 0.10 s: config/real)."""
    r = Rig(frames=True, operator=[(1, "confirm")], real_layer=True, scan_period_s=0.12)
    r.start()
    r.layer.worker.__class__ = type("Slow", (type(r.layer.worker),), {"take": slow_take})
    r.layer.worker.slow = False
    r.tick(40)
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0)
    return r


def slow_take(self):
    """The worker's results held back while ``slow`` (a busy computer), else as they come."""
    if self.slow:
        return []
    out, self.done = self.done, []
    return out


def lose_one(r, slow_ticks=4):
    """One revolution never comes and the next one's map takes ``slow_ticks`` ticks: the two runs' gap."""
    n = r.layer.counts["scans"]
    run_until(r, lambda rec: r.layer.counts["scans"] > n, 20)
    r._next_scan_ns += 100_000_000  # noqa: SLF001 -- the lost one
    r.tick(9)
    assert r.layer.counts["scans"] == n + 1
    r.layer.worker.slow = True
    reasons = [r.tick().reason for _ in range(slow_ticks)]
    assert r.layer.counts["scans"] == n + 2  # received, inside its own deadline, not installed yet
    return reasons


def quiet(r):
    """The scans stop: until the tick whose output is the late scan's wait (or the latch)."""
    r.scan_on = False
    return run_until(r, lambda rec: "scan_stale" in str(rec.reason) or "overdue" in str(rec.reason)
                     or rec.branch == "emergency", 60)


def confirmed(r):
    return r.loop.book.confirmed.speed_mps


def test_a_lost_scan_stands_the_truck_and_it_drives_on_from_the_next_map():
    r = driving()
    mission, phase = r.core.commands.mission_id, r.core.ms.phase
    lose_one(r)
    r.tick(2)
    assert r.permit.state in (ra.READY, ra.DRIVING), r.loop.records[-1]
    assert r.loop._ready(r.now, "drive") == "wait:layer_overdue"  # noqa: SLF001
    assert confirmed(r) == 0.0
    held, k = r.layer.counts["installs"], len(r.loop.records)
    r.layer.worker.slow = False
    run_until(r, lambda rec: confirmed(r) != 0.0, 60)
    assert r.layer.counts["installs"] > held
    assert all(x.branch != "emergency" for x in r.loop.records[k:])
    assert r.core.commands.mission_id == mission and r.core.ms.phase == phase
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running"


def test_scans_silent_for_most_of_a_second_stand_the_truck_and_it_drives_on():
    """Row 2 of the lead's order (2026-12-17): the receive gap of the same lidar is the late scan's wait."""
    r = driving()
    mission = r.core.commands.mission_id
    r.scan_on = False
    r.tick(45)  # 0.9 s
    assert confirmed(r) == 0.0 and r.permit.state in (ra.READY, ra.DRIVING), r.loop.records[-1]
    held, k = r.layer.counts["installs"], len(r.loop.records)
    r.scan_on, r._next_scan_ns = True, r.now  # noqa: SLF001
    run_until(r, lambda rec: confirmed(r) != 0.0, 60)
    assert r.layer.counts["installs"] > held
    assert all(x.branch != "emergency" for x in r.loop.records[k:])
    assert r.core.commands.mission_id == mission and r.core.commands.status == "running"


def test_the_restart_asks_the_permission_again_on_the_new_map():
    r = driving()
    asked, limit = [], r.layer.limit

    def limit_(now, **kw):
        got = limit(now, **kw)
        asked.append((now, r.layer.installed_newest_s(), got))
        return got

    r.layer.limit = limit_
    lose_one(r)
    r.tick(2)
    k, t = len(asked), r.loop._t(r.now)  # noqa: SLF001
    assert asked[-1][2][0] == 0.0
    r.layer.worker.slow = False
    run_until(r, lambda rec: confirmed(r) != 0.0, 60)
    moving = [a for a in asked[k:] if a[2][0] > 0.0]
    assert moving and all(now - newest <= ra.SCAN_MAX_AGE_S for now, newest, _ in moving)
    assert moving[0][0] > t  # nothing moved on a permission from before the wait


def test_scans_that_never_come_stand_the_truck_disarmed_from_the_layers_own_end():
    """Until 2026-12-24 the run ended there, until 2026-12-29 a person's press was waited for."""
    r = driving()
    t0 = r.loop._t(r.now)  # noqa: SLF001
    quiet(r)
    rec = run_until(r, lambda rec: rec.branch == "emergency", 200)
    assert rec.reason.endswith("layer_latency_exceeded"), rec
    assert r.permit.state == ra.REARMING and not r.loop.kept_for_person and r.core.commands.status == "running"
    assert r.loop._t(r.now) - t0 <= 0.1 + ra.SCAN_MAX_AGE_S + r.layer.overdue_end_s + 0.1  # noqa: SLF001


def test_maps_that_keep_coming_too_old_end_the_run_too():
    """Codex on this fix: a budget long enough kept installing maps older than the limit with no deadline passed."""
    r = driving()
    r.layer.budget_s = 0.30
    late = []

    def later(scan):  # each scan 30 ms later than the last, to 0.27 s: in order, inside the budget, never young enough
        late.append(min(0.27, 0.03 * (len(late) + 1)))
        return replace(scan, first_s=scan.first_s - late[-1], last_s=scan.last_s - late[-1])

    r.scan_edit = later
    rec = run_until(r, lambda rec: rec.branch == "emergency", 200)
    assert rec.reason.endswith("layer_latency_exceeded"), rec


def test_maps_at_the_limit_never_restart_the_wait_for_ever():
    """Codex round 2: a map installed a few ms inside the limit and over it at the send restarted the 1.0 s count."""
    r = driving()
    r.layer.budget_s = 0.30
    overdue, now = [], 100.0
    inst = r.layer._installed  # noqa: SLF001
    r.layer._deadlines, r.layer._expected_s = {}, None  # noqa: SLF001
    for _ in range(60):  # 10 ms: a map 0.348 s old goes in, 0.358 s at the write
        inst["newest_scan_s"] = now - 0.348
        overdue += [r.layer.watchdog(now), r.layer.watchdog(now + 0.01)]
        now += 0.02
    assert "layer_latency_exceeded" in overdue
    r.layer.end_taken()


def test_the_layers_limit_is_never_longer_than_the_readinesss():
    """Codex round 2: with a configured sensor timeout over the readiness's limit the readiness latched first again."""
    from forklift_core.live import real_run as rr

    assert rr.layer_max_age_s({"permission": {"sensor_timeout_s": 0.40}}) == ra.SCAN_MAX_AGE_S
    assert rr.layer_max_age_s({"permission": {"sensor_timeout_s": 0.20}}) == 0.45  # and the room that costs its distance


def test_a_lost_scan_in_the_insertion_holds_and_the_insertion_is_finished():
    """The insertion's own hold and resume: as any other ``layer_overdue`` there."""
    r = driving()
    run_until(r, lambda rec: r.core.ms.phase == "insert" and confirmed(r) != 0.0)
    r.tick(12)
    assert r.core.ms.phase == "insert"
    lose_one(r)
    r.tick(2)
    assert r.permit.state in (ra.READY, ra.DRIVING) and confirmed(r) == 0.0, r.loop.records[-1]
    r.layer.worker.slow = False
    run_until(r, lambda rec: r.permit.state == ra.LATCHED and r.loop.session.results)
    assert [e["reason"] for e in r.loop.session.results] == ["s10_lifted"]


def epoch_driving():
    """Driving on the real SLAM source's contract (epochs, a reply's own first beam)."""
    r = Rig(frames=True, reloc=True, real_layer=True)
    r.start()
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0)
    return r


@pytest.mark.parametrize("last_one_in_the_map", [True, False])
def test_after_the_silence_the_truck_waits_for_a_pose_of_a_scan_from_after_it(last_one_in_the_map, monkeypatch):
    """Codex P1: a new map with the pose answer from before the silence, still under its own 0.5 s, drove one tick.
    Round 2: so did the answer to a last scan the map never took (a late worker, a failed placement)."""
    monkeypatch.setattr(ra, "SLAM_MAX_AGE_S", 0.8)  # the silence is 0.60 s and the next map's time: still under it
    r = epoch_driving()
    r.slam.auto = False
    taken = []
    r.scan_edit = lambda scan: taken.append(scan.first_s) or scan
    run_until(r, lambda rec: taken, 20)
    r.scan_on, last = False, taken[0]
    if last_one_in_the_map:
        run_until(r, lambda rec: r.layer.installed_newest_s() == last, 10)
    else:
        r.layer.worker.__class__ = type("Slow", (type(r.layer.worker),), {"take": slow_take})
        r.layer.worker.slow = True
    # the rig's replies are not tied to its scans: the last one is made the answer to the last scan
    r.loop._fresh_ns = r.loop.start_ns + round(last * 1e9)  # noqa: SLF001
    run_until(r, lambda rec: r.loop._t(r.now) - last > ra.SCAN_MAX_AGE_S, 40)  # noqa: SLF001
    r.layer.worker.slow = False
    assert r.permit.state in (ra.READY, ra.DRIVING) and confirmed(r) == 0.0, r.loop.records[-1]
    held, fresh = r.layer.counts["installs"], r.loop._fresh_ns  # noqa: SLF001
    r.scan_on, r._next_scan_ns = True, r.now  # noqa: SLF001
    run_until(r, lambda rec: r.layer.counts["installs"] > held, 10)
    r.tick()
    assert r.now - fresh < ra.SLAM_MAX_AGE_S * 1e9 and r.loop._fresh_ns == fresh  # noqa: SLF001
    for _ in range(40):
        assert r.loop.records[-1].branch != "emergency", r.loop.records[-1]
        assert confirmed(r) == 0.0 and r.loop._ready(r.now, "drive").startswith("wait:")  # noqa: SLF001
        r.tick()
    r.slam.auto = True
    run_until(r, lambda rec: confirmed(r) != 0.0, 60)
    assert r.loop._fresh_ns > fresh and r.core.commands.status == "running"  # noqa: SLF001


def test_a_lidar_lost_for_good_ends_on_its_own_boundary_not_on_the_pose_it_aged():
    """Codex P2: at 1.0 s the boundary voids the pose's evidence; the pose read raised ahead of the layer's end."""
    r = epoch_driving()
    r.scan_on = r.slam.auto = False
    r.tick(50)  # 1.0 s
    assert r.permit.state in (ra.READY, ra.DRIVING), r.loop.records[-1]
    r.layer.source_lost("lidar")
    r.loop.scan_boundary(r.now, "lidar")
    rec = r.tick()
    assert (rec.branch, rec.reason) == ("emergency", "scan_generation_changed"), rec
