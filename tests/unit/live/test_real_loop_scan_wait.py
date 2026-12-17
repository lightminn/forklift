"""A scan lost while driving (lead 2026-12-17): past SCAN_MAX_AGE_S the truck stands and drives on from the next map;
it latches only at the layer's own end. Two operating runs (ws1 2026-12-17) latched on ``send:snapshot:scan_stale``
one tick after the layer's hold, on one dropped frame: between 0.35 s and the layer's ``layer_overdue`` wait the
readiness still latched."""

import pytest

from forklift_core.live import real_autonomy as ra

from real_loop_rig import Rig
from test_real_autonomy_assembly import NOW, evidence
from test_real_loop_layer import run_until


def old(**kw):
    return ra.SnapshotView((0.0, 0.0, 0.0), kw.get("applied", (0.0, 0.0, 0.0)), NOW - 4 * 10**8, False, 4, 4,
                           kw.get("layer_wait"))


def test_an_old_scan_is_a_wait_while_driving_and_still_refuses_a_submit():
    ev = evidence(snapshot=lambda n: old())
    assert ra.auto_ready_refusal(NOW, "drive", ev) == "wait:scan_stale"
    assert not ra.latches("wait:scan_stale")
    assert ra.auto_ready_refusal(NOW, "submit", ev) == "snapshot:scan_stale"
    # no scan in the installed result at all is no late one: the latch as before
    none_ = evidence(snapshot=lambda n: ra.SnapshotView((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), None, False, 4, 4))
    assert ra.auto_ready_refusal(NOW, "drive", none_) == "snapshot:scan_stale"


@pytest.mark.parametrize("over, why", [
    ({"core_refusal": lambda n: "recovery_required"}, "core:recovery_required"),
    ({"layer_ok": lambda n: False}, "layer:missing"),
    ({"snapshot": lambda n: old(layer_wait="layer_overdue")}, "wait:layer_overdue"),
])
def test_the_latches_and_the_layers_own_wait_keep_their_names(over, why):
    assert ra.auto_ready_refusal(NOW, "drive", evidence(**{"snapshot": lambda n: old(), **over})) == why


def driving():
    """Driving at speed with the truck's numbers: the layer's budget reaches past 0.35 s (period 0.12 s)."""
    r = Rig(frames=True, operator=[(1, "confirm")], real_layer=True, scan_period_s=0.12)
    r.start()
    r.layer.budget_s = BUDGET_S
    r.tick(40)
    r.submit()
    run_until(r, lambda rec: r.permit.state == ra.DRIVING and r.loop.book.confirmed is not None
              and r.loop.book.confirmed.speed_mps != 0.0)
    return r


BUDGET_S = 0.20  # obstacle_layer_real.yaml layer_budget_s


def quiet(r):
    """The scans stop: until the tick whose output is the scan's wait (or the latch)."""
    r.scan_on = False
    return run_until(r, lambda rec: "scan_stale" in str(rec.reason) or rec.branch == "emergency", 60)


def confirmed(r):
    return r.loop.book.confirmed.speed_mps


def test_a_lost_scan_stands_the_truck_and_it_drives_on_from_the_next_map():
    r = driving()
    mission, phase, installs = r.core.commands.mission_id, r.core.ms.phase, r.layer.counts["installs"]
    quiet(r)
    r.tick(3)  # 60 ms: the send check meets the old scan too
    assert r.permit.state in (ra.READY, ra.DRIVING), r.loop.records[-1]
    assert r.loop._ready(r.now, "drive") == "wait:scan_stale"  # noqa: SLF001
    assert confirmed(r) == 0.0
    held = r.layer.counts["installs"]
    r.scan_on = True
    r._next_scan_ns = r.now + 20_000_000  # noqa: SLF001 -- the next revolution, not those missed
    moved = run_until(r, lambda rec: confirmed(r) != 0.0, 60)
    assert r.layer.counts["installs"] > held >= installs  # driven on the new map, not on the old permission
    assert moved.branch == "auto" and r.core.commands.mission_id == mission and r.core.ms.phase == phase
    assert r.permit.state == ra.DRIVING and r.core.commands.status == "running"


def test_no_drive_moves_before_the_new_map_is_installed():
    """The restart is the other holds': the new scan received but not installed opens nothing."""
    r = driving()
    quiet(r)
    r.tick(2)
    asked = []
    limit = r.layer.limit
    r.layer.limit = lambda now, **kw: asked.append((now, r.layer.installed_newest_s())) or limit(now, **kw)
    r.scan_on = True
    r._next_scan_ns = r.now + 20_000_000  # noqa: SLF001
    run_until(r, lambda rec: confirmed(r) != 0.0, 60)
    now, newest = asked[-1]
    assert now - newest <= ra.SCAN_MAX_AGE_S  # the permission asked again, on a fresh map


def test_scans_that_never_come_end_the_run_at_the_layers_own_end():
    r = driving()
    t0 = r.loop._t(r.now)  # noqa: SLF001
    quiet(r)
    rec = run_until(r, lambda rec: rec.branch == "emergency", 200)
    assert rec.reason.endswith("layer_latency_exceeded"), rec
    assert r.permit.state in (ra.DISARMING, ra.LATCHED)
    # last scan + period + budget, then the overdue end: no second limit on top
    assert r.loop._t(r.now) - t0 <= 0.1 + 0.12 + BUDGET_S + r.layer.overdue_end_s + 0.1  # noqa: SLF001


def test_an_old_scan_in_the_insertion_holds_and_resumes_as_the_layers_wait_does():
    """The insertion's own hold and resume rules: the same scan gap as ``layer_overdue`` gives, the same end state."""
    ends = []
    for budget in (BUDGET_S, 0.10):  # 0.10: the layer is overdue before the scan is old -- today's wait
        r = driving()
        run_until(r, lambda rec: r.core.ms.phase == "insert" and confirmed(r) != 0.0)
        r.layer.budget_s = budget
        r.tick(12)
        r.scan_on = False
        r.tick(22)  # 0.44 s without a scan
        assert r.permit.state in (ra.READY, ra.DRIVING), r.loop.records[-1]
        assert confirmed(r) == 0.0
        r.scan_on = True
        r._next_scan_ns = r.now + 20_000_000  # noqa: SLF001
        run_until(r, lambda rec: r.permit.state == ra.LATCHED and r.loop.session.results)
        ends.append([e["reason"] for e in r.loop.session.results])
    assert ends == [["s10_lifted"], ["s10_lifted"]]
