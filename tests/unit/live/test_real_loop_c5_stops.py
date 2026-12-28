"""Transport plan PR-c1 C1 / C2a / C5 on the fake truck with a real RealLayer (docs/plans/2026-12-03-real-full-pipeline.md,
PR-c rows): the full transport on the layer with the moving pallet model (carried with the forks, left where it was
put down; by default giving no returns, the plan's premise (ii)), the final key the C1 cap is judged under, and the
stops the layer must give -- the carried pallet that reflects, a new obstacle behind or beside the withdraw. Each run
is a whole transport on the real layer (about 30 s): run on ws1."""

import math

from real_loop_rig import Rig
from test_real_loop_c1_cap import ENDED, ON, moving, run_until


def rig(**kw):
    r = Rig(frames=True, operator="confirm_all", full_transport=True, core_options=ON, real_layer=True, **kw)
    r.events = []
    r.loop.events = r.events.append
    r.start()
    r.submit()
    return r


def behind(r, d, lateral=0.0, half=0.1):
    """An axis-aligned box ``d`` behind the rear axle along the heading (``lateral`` to the left)."""
    x, y, yaw = r.loop.odom_pose
    c, s = math.cos(yaw), math.sin(yaw)
    return (x - c * d - s * lateral, y - s * d + c * lateral, half, half)


def rear_gap(r, box):
    """The rear body's distance to the box's near face along the heading (an axis-aligned box's extent on it)."""
    x, y, yaw = r.loop.odom_pose
    hx, hy = math.cos(yaw), math.sin(yaw)
    rx, ry = x - hx * r.layer.body.rear_m, y - hy * r.layer.body.rear_m
    return (rx - box[0]) * hx + (ry - box[1]) * hy - box[2] * abs(hx) - box[3] * abs(hy)


def stands_short_of(r, box, ticks=600, margin=0.05, phase="withdraw"):
    """The permission's stop: the allowed speed falls with the gap (v·latency + v²/2a + margin within it), so the
    truck may still creep while its speed allows a stop short of the box -- the gap never closes past the margin and
    the truck is (nearly) still at the end."""
    gaps = []
    for _ in range(ticks):
        r.tick()
        gaps.append(rear_gap(r, box))
    assert r.core.ms.phase == phase
    assert min(gaps) >= margin - 1e-3, (min(gaps), gaps[-1])
    assert abs(r.loop.speed.signed_mps) <= 0.01, r.loop.speed.signed_mps


def rows(r, kind):
    return [e for e in r.events if e.get("t") == kind]


def real_gate(r):
    """The loop's real inside-body gate on the fake MCU's trusted lift count (``count_valid``): both cargo states
    approved over any height and bound to the rig's calibration, boot, count origin, epoch and LiDAR settings, so a
    revolution inside one approved segment can be ``on`` and only the gate's own rules turn it off (Codex PR-c1 impl
    rounds 4-5 P2)."""
    from forklift_core.live.inside_free_gate import Approval, InsideFreeGate
    from forklift_core.live.real_loop import LATE_START_S

    m = r.mcu
    m.count_valid = True
    bind = {"vehicle_calibration": m.CALIBRATION, "boot_id": int(m.state().boot_id),
            "lift_origin_count": m.LIFT_ORIGIN, "lift_epoch": m.LIFT_EPOCH, "lidar_sha256": "rig"}
    gate = InsideFreeGate(approvals={k: Approval((-1.0, 1.0), bind) for k in ("loaded", "unloaded")},
                          counts_per_m=m.COUNTS_PER_M, reading_error_m=0.001, speed_bound_mps=0.02,
                          lidar_sha256="rig", transition_margin_s=LATE_START_S)
    r.loop.inside_free = gate
    r.layer.inside_free_gate = gate.verdict
    return gate


def install_tick(r, t_scan, limit=100):
    """Tick until the installed result's newest scan is exactly ``t_scan`` (no later scan is taken meanwhile: the
    caller has the revolutions off); returns the tick's record and the DRIVEs written on it."""
    for _ in range(limit):
        k = len(r.transport.sent)
        rec = r.tick()
        newest = r.layer.installed_newest_s()
        if newest is not None and abs(newest - t_scan) < 1e-9:
            return rec, r.loop_drives(k)
        assert newest is None or newest < t_scan, (newest, t_scan)
    raise AssertionError("the scan was never installed")


def test_the_full_transport_completes_on_the_real_layer_with_the_moving_pallet():
    r = rig()
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
    assert r.layer.counts["installs"] > 0


def test_a_layer_context_changed_after_the_ask_waits_for_its_own_key():
    """Codex PR-c1 impl round 1 P1-1: a transition after the tick head's layer request (a leg, the phase or the load,
    here forced in ``lift_and_timers``) leaves the request on the old context -- the C1 stretch stands on a
    ``cap_key_wait`` wait frame until the new context's result is installed, then goes on."""
    r = rig()
    lat = r.core.lift_and_timers
    bump = {"on": False}

    def lift_and_timers(*a, **kw):
        out = lat(*a, **kw)
        if bump["on"]:
            r.loop._layer_asked = ("another context",)  # noqa: SLF001 -- as a leg / phase / load change would
            bump["on"] = False
        return out
    r.core.lift_and_timers = lift_and_timers
    run_until(r, lambda rec: r.core.ms.phase == "extract" and abs(r.loop.speed.signed_mps) > 0.02, limit=30000)
    bump["on"] = True
    k = len(r.transport.sent)
    r.tick()
    assert r.loop._wait_reason == "cap_key_wait"  # noqa: SLF001
    assert not moving(r.loop_drives(k))
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_carried_pallet_that_reflects_does_not_hold_the_extract_and_a_box_behind_it_does():
    """The loaded self-reflection case: the carried pallet's returns hide the ground at its far edge. Nobody has seen it
    ("unknown", the one reason the extract stood here before 2026-12-29), and the truck is leaving it by the way it came:
    it goes on, backwards only. A box behind it is seen: it stands short of it, and goes on once the box is gone. The
    returns gone, the transport completes (docs/plans/2026-12-29-unseen-way-out.md)."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "extract", limit=30000)
    r.carried_returns = True
    k = len(r.transport.sent)
    r.tick(60)
    sent = moving(r.loop_drives(k))
    assert r.core.ms.phase == "extract" and sent and all(d.left_wheel_rad_s < 0.0 for d in sent)
    assert not [e for e in rows(r, "cap_zero") if e["reason"] == "unknown"]
    box = behind(r, 0.55)
    r.extra_boxes = (box,)
    stands_short_of(r, box, phase="extract")
    r.extra_boxes = ()
    run_until(r, lambda rec: r.core.ms.phase != "extract", limit=30000)
    r.carried_returns = False
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_new_obstacle_behind_the_withdraw_stops_the_truck_short_of_it():
    """A box appearing 0.7 m behind the rear axle on the withdraw: the truck stops with its rear body short of the box
    by at least the permission's margin and stands while it is there; the box gone, the transport completes. (ws1 job
    25520: after 10 s the wheels still turned at 0.048 rad/s -- the falling allowed speed, not a missed stop.)"""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "withdraw" and abs(r.loop.speed.signed_mps) > 0.02, limit=30000)
    box = behind(r, 0.7)
    r.extra_boxes = (box,)
    stands_short_of(r, box)
    r.extra_boxes = ()
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_new_obstacle_beside_the_withdraw_stops_the_truck():
    """A box beside the reverse path, inside the body's sweep: the withdraw stands while it is there."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "withdraw" and abs(r.loop.speed.signed_mps) > 0.02, limit=30000)
    box = behind(r, 0.45, lateral=r.layer.body.half_width_m - 0.02, half=0.05)
    r.extra_boxes = (box,)
    stands_short_of(r, box)
    r.extra_boxes = ()
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_reflection_right_after_settled_fails_check_two_and_waits_withdraw_blocked():
    """Stop test (a): a box appearing behind the truck right after the ``settled`` confirmation -- check (2) on a grid
    holding a scan after it fails on the real layer's grid, the truck waits on ``withdraw_blocked`` without moving;
    the box gone, the withdraw is checked again and the transport completes."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "lower", limit=30000)
    run_until(r, lambda rec: r.core.settled_at is not None, limit=30000)
    r.extra_boxes = (behind(r, 0.35),)
    k = len(r.transport.sent)
    run_until(r, lambda rec: any(w["kind"] == "withdraw_blocked" for w in r.loop.warnings), limit=3000)
    w = next(w for w in r.loop.warnings if w["kind"] == "withdraw_blocked")
    assert w["stage"] == "after_settled"
    r.tick(50)
    assert r.core.ms.phase != "withdraw" and not moving(r.loop_drives(k))
    r.extra_boxes = ()
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_an_injected_scan_on_the_withdraw_stops_the_drive_on_the_tick_it_is_installed():
    """Stop test (b), injected deterministically after the guard verdict [Cx-P2-1]: with the first reverse DRIVE
    written, later scans are held and one scan (its own first-beam time) carries a box behind the truck; on the tick
    whose layer snapshot first holds that scan, the permission is zero and every DRIVE written is zero."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "withdraw" and abs(r.loop.speed.signed_mps) > 0.02, limit=30000)
    r.scan_on = False
    r.extra_boxes = (behind(r, 0.4),)
    r._next_scan_ns = r.now + r.step_ns  # noqa: SLF001 -- exactly one revolution on the next tick
    r.scan_on = True
    r.tick()
    r.scan_on = False
    t_scan = r.loop._t(r.now) - 0.1  # noqa: SLF001 -- its first beam (the installed result's newest scan time)
    rec, drives = install_tick(r, t_scan)
    cap = r.core.obstacle.get("permission_cap")
    assert cap is not None and cap[1] == 0.0 and cap[0] == rec.t, (cap, rec.t)
    assert drives and not moving(drives), drives
    # the cause on that same tick: the box's cells occupied (Codex PR-c1 impl round 3 P2)
    row = [e for e in rows(r, "cap_zero") if e["time"] == cap[0]]
    assert row and "occupied" in row[-1]["reason"], (row, rows(r, "cap_zero")[-3:])


def test_a_real_transition_holds_until_its_own_result_is_installed():
    """Codex PR-c1 impl round 2 P2: the tracker's own change (extract -> transport: phase, path and context) with the
    old result still installed -- the worker's answer for the new context held back, every tick waits and every DRIVE
    written stays zero while it is; released, the new key's result installs and the transport goes on to complete."""
    r = rig()
    run_until(r, lambda rec: r.core.ms.phase == "transport", limit=30000)
    r.layer.worker.held = True
    k = len(r.transport.sent)
    waits = []
    for _ in range(25):
        r.tick()
        waits.append(r.loop._wait_reason)  # noqa: SLF001
    assert r.core.ms.phase == "transport"
    # the real change stands first on the SLAM release and then on the layer's own installing / overdue wait; the C1
    # context check is the same tick's backstop (the forced-context test above)
    assert None not in waits, waits
    assert not moving(r.loop_drives(k))
    r.layer.worker.held = False
    r.layer.worker.step()
    run_until(r, lambda rec: moving(r.loop_drives(len(r.transport.sent) - 1)), limit=200)
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_box_before_the_pallet_face_stands_the_approach_before_the_exemption_opens():
    """Restored source-plan stop test, with its boundary (Codex PR-c1 impl round 3): before the D5 exemption is
    installed, and outside it, the layer stops -- a separate box 10 cm in front of the pallet face, on the approach
    line, stands the approach with no exemption installed; the box gone, the transport completes. While the exemption
    is active, its rectangle (the pallet grown by BYPASS_BAND_ALONG_M 0.60 and BYPASS_BAND_ACROSS_M 0.20, real safety
    wiring design 7.2; on the operating run the rectangle the operator confirmed on screen) is the operator's
    confirmation, not the layer's: a box 1 cm in front of the face or beside the pallet inside it is not stopped."""
    from real_loop_rig import PALLET

    r = rig()
    px, py, _ = PALLET
    box = (px - 0.3 - 0.10 - 0.03, py, 0.03, 0.03)
    r.extra_boxes = (box,)
    run_until(r, lambda rec: r.core.ms.phase == "approach" and abs(r.loop.speed.signed_mps) > 0.02, limit=30000)
    r.tick(1500)
    assert r.core.ms.phase == "approach"
    assert r.layer.exempt is None  # the stand is the layer's: no D5 exemption installed yet
    assert box[0] - box[2] - (r.loop.odom_pose[0] + r.layer.body.front_m) >= 0.05
    r.extra_boxes = ()
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")


def test_a_scan_across_the_loading_transition_is_placed_unsuppressed_and_stands_the_transport_while_occupied():
    """Stop test (the loading transition, Codex PR-c1 impl rounds 3-5 P2): the revolution across extract -> transport
    (first beam before the change, last after) is refused by the real gate (off:segment: a span across a change) and
    still placed whole -- on the tick whose installed result first holds it, the permission's zero is that tick's
    (``cap[0] == rec.t``) for its occupied cells (the cap_zero row of that tick names them) and no DRIVE written moves;
    later revolutions without the box clear them, a revolution wholly inside the transport is ``on`` (the same gate
    frees an approvable scan), and the transport completes. (A reflection of the carried pallet itself lies under the
    loaded body, which the permission does not check, and the rig's transport moves away from it: no stop is expected
    for that.)"""
    r = rig()
    real_gate(r)
    run_until(r, lambda rec: r.core.ms.phase == "transport", limit=30000)
    t_change = r.loop._t(r.now)  # noqa: SLF001
    box = behind(r, 0.45)
    r.extra_boxes = (box,)
    nxt = r._next_scan_ns  # noqa: SLF001
    run_until(r, lambda rec: r._next_scan_ns != nxt, limit=50)  # noqa: SLF001 -- one revolution across the change
    r.scan_on = False  # no later revolution until this one is installed
    r.extra_boxes = ()
    t_scan = r.loop._t(r.now) - 0.1  # noqa: SLF001 -- its first beam
    assert t_scan < t_change, (t_scan, t_change)
    rec, drives = install_tick(r, t_scan)
    verdicts = [e for e in rows(r, "inside_free") if abs(e["first_s"] - t_scan) < 1e-6]
    assert verdicts and verdicts[-1]["verdict"] == "off:segment", rows(r, "inside_free")[-3:]
    cap = r.core.obstacle.get("permission_cap")
    assert cap is not None and cap[1] == 0.0 and cap[0] == rec.t, (cap, rec.t)
    assert drives and not moving(drives), drives
    row = [e for e in rows(r, "cap_zero") if e["time"] == cap[0]]
    assert row and "occupied" in row[-1]["reason"], (row, rows(r, "cap_zero")[-3:])
    r._next_scan_ns = None  # noqa: SLF001
    r.scan_on = True
    run_until(r, lambda rec: any(e["verdict"] == "on" and e["first_s"] > t_change for e in rows(r, "inside_free")),
              limit=3000)
    run_until(r, lambda rec: r.core.commands.status in ENDED, limit=30000)
    assert (r.core.commands.status, r.core.commands.end_reason) == ("done", "complete")
