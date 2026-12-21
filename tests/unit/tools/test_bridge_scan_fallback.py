"""Drive to a spot (a): the scan permit's survey fallback in the bridge (docs/plans/
2026-12-22-goto-permit-survey-fallback.md 2-3). The truck stands at the origin; its forward half-scan (the rear half
masked as the A2 behind the body) never sees the strip behind it, so a strict reverse is refused on ``unknown``."""

from __future__ import annotations

import math

import numpy as np
from test_bridge_scan import CONFIG, MOUNT, VEH, World, bs
from test_bridge_scan_degrade import DWorld

from forklift_core.perception.obstacle_grid import OCCUPIED, UNKNOWN
from forklift_core.survey import permit_fallback as pf
from forklift_core.survey.goto import DriveMap

REAR_MASK = [(-180.0, -100.0), (100.0, 180.0)]  # beams behind the mount: the body hides them
CFG = pf.FallbackConfig(enabled=True, band_m=0.10, m0_m=0.05, theta0_rad=math.radians(1.5), bias_inv_m=0.028,
                        margin_max_m=0.15, path_max_m=1.5, free_ok=True)


def survey(walls=()):
    """The survey map in the same frame as the odometry (the fix's corr is the identity): free, walls at 100."""
    res, origin, n = 0.05, (-8.0, -8.0), 320
    d = np.zeros((n, n), dtype=np.int8)
    cx = origin[0] + (np.arange(n) + 0.5) * res
    cy = origin[1] + (np.arange(n) + 0.5) * res
    for x0, x1, y0, y1 in walls:
        d[np.ix_((cy >= y0) & (cy <= y1), (cx >= x0) & (cx <= x1))] = 100
    return DriveMap(d, (origin[0], origin[1], 0.0), res, (-7.5, 7.5, -7.5, 7.5))


def fix(p, look="L1", status="accepted"):
    """The goto client's fix at the bridge's own wheel odometry (map <- wheel = identity)."""
    w = p.wheel_pose.view()
    return {"look_id": look, "status": status, "corr": [0.0, 0.0, 0.0] if status == "accepted" else None,
            "restarts": w["restarts"], "driven_m": w["driven_m"]}


def goto_world(cls=World, walls=(), cfg=CFG, **kw):
    w = cls(mask=REAR_MASK, **kw) if cls is World else cls(**kw)
    if cls is not World:
        w.permit.mask = [(math.radians(a), math.radians(b)) for a, b in REAR_MASK]
    w.permit.set_fallback(cfg, survey(walls))
    w.step(5) if cls is World else w.dstep(5)
    w.permit.set_strict(True)
    (w.step if cls is World else w.dstep)(35)
    return w


def test_a_blind_rear_refused_unknown_opens_on_the_survey_free_and_counts():
    w = goto_world()
    lim, why = w.ask(-1)
    assert lim == 0.0 and why == "unknown"  # no fix yet: nothing substituted
    assert w.permit.fallback_view()["off"] == "no_fix"
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    lim, why = w.ask(-1)
    assert lim > 0.0, (why, w.permit.fallback_view())
    v = w.permit.fallback_view()
    assert v["free"] > 0 and v["off"] is None
    assert w.permit.snapshot.state[w.permit.snapshot.state != UNKNOWN].size  # the source keeps what it saw
    assert w.ask(1)[0] > 0.0


def test_a_survey_wall_behind_keeps_reverse_blocked_and_says_the_cells_came_from_the_map():
    w = goto_world(walls=[(-0.40, -0.25, -0.6, 0.6)])  # 0.08-0.23 m behind the rear face (-0.17)
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    lim, why = w.ask(-1)
    assert lim == 0.0 and why == "occupied", (why, w.permit.fallback_view())
    assert w.permit.fallback_view()["occupied"] > 0
    rec = w.permit.answers[-1][2]
    assert rec["blocked"] == "occupied" and rec.get("map_cells", 0) > 0


def test_a_refused_look_turns_free_off_until_the_next_accepted_one():
    w = goto_world()
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    assert w.ask(-1)[0] > 0.0
    w.permit.put_fix(fix(w.permit, "L2", "refused"))
    w.step(1, scans=False)
    assert w.ask(-1) == (0.0, "unknown") and w.permit.fallback_view()["off"] == "look_refused"
    w.permit.put_fix(fix(w.permit, "L3"))
    w.step(1, scans=False)
    assert w.ask(-1)[0] > 0.0


def test_past_the_path_cap_nothing_is_freed():
    w = goto_world(cfg=pf.FallbackConfig(**{**CFG.__dict__, "path_max_m": 0.05}))
    w.permit.put_fix(fix(w.permit))
    w.step(30, speed=0.2)  # about 0.1 m of path since the fix (the counts step coarsely)
    assert w.permit.wheel_pose.view()["driven_m"] > 0.05
    assert w.permit.fallback_view()["off"] == "path"
    assert w.ask(-1)[0] == 0.0  # (moving at 0.2 m/s the scans are not placed either: any refusal)


def test_unmeasured_bounds_substitute_only_occupied():
    w = goto_world(walls=[(-0.40, -0.25, 0.2, 0.6)], cfg=pf.FallbackConfig(**{**CFG.__dict__, "free_ok": False}))
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    v = w.permit.fallback_view()
    assert v["off"] == "unmeasured" and v["free"] == 0 and v["occupied"] > 0
    assert w.ask(-1)[0] == 0.0


def test_a_hold_and_then_a_coast_void_the_fix_until_a_new_look():
    w = goto_world(DWorld)
    w.permit.put_fix(fix(w.permit))
    w.dstep(1, scans=False)
    assert w.permit.fallback_view()["off"] is None
    w.frozen = {0, 1}
    w.dstep(5, speed=0.1, duty=(400, 400))  # counts stand under duty: a hold
    assert w.permit.hold and w.permit.fallback_view()["off"] == "hold"
    w.dstep(60, duty=(0, 0))  # past t_coast: a coast, a new layer
    assert not w.permit.hold and w.permit.fallback_view()["off"] in ("coast", "no_snapshot")
    w.frozen = set()
    w.dstep(35)
    assert w.permit.fallback_view()["off"] == "coast"
    w.permit.put_fix(fix(w.permit, "L2"))
    w.dstep(1, scans=False)
    assert w.permit.fallback_view()["off"] is None


def hall_ij(mem, x, y):
    return int((x - mem.x0) / mem.res), int((y - mem.y0) / mem.res)


def test_the_memory_is_gathered_by_the_worker_kept_through_a_coast_and_never_freed():
    box = (1.6, 1.9, -0.2, 0.2)  # ahead, in view
    w = goto_world(DWorld, boxes=[box])
    mem = w.permit.fb_seen
    i, j = hall_ij(mem, 1.62, 0.0)
    assert mem.cells[i - 2:i + 3, j - 2:j + 3].any()
    w.frozen = {0, 1}
    w.dstep(5, speed=0.1, duty=(400, 400))
    w.dstep(60, duty=(0, 0))
    assert w.permit.fb_seen is mem and mem.cells[i - 2:i + 3, j - 2:j + 3].any()  # the coast kept it
    # a remembered cell in the band behind the truck is never freed by the survey
    bi, bj = hall_ij(mem, w.permit.pose[0] - 0.22, 0.0)
    mem.cells[bi, bj] = True
    w.frozen = set()
    w.dstep(35)
    w.permit.put_fix(fix(w.permit, "L2"))
    w.dstep(1, scans=False)
    fb, src = w.permit.fb_snap, w.permit.snapshot
    assert fb is not None and w.permit.fallback_view()["free"] > 0
    si = int(round((mem.x0 + bi * mem.res - src.origin_x_m) / src.resolution_m))
    sj = int(round((mem.y0 + bj * mem.res - src.origin_y_m) / src.resolution_m))
    assert src.state[si, sj] == UNKNOWN and fb.state[si, sj] == UNKNOWN


def test_a_lost_lease_or_strict_off_uses_the_source_snapshot_and_the_twin_agrees():
    a = goto_world()
    b = goto_world(cfg=pf.FallbackConfig(**{**CFG.__dict__, "enabled": False}))
    for w in (a, b):
        w.permit.put_fix(fix(w.permit))
        w.step(1, scans=False)
    a.permit.fb_lease_ok = lambda: False
    assert a.ask(-1) == b.ask(-1) == (0.0, "unknown")
    a.permit.fb_lease_ok = lambda: True
    assert a.ask(-1)[0] > 0.0
    for w in (a, b):
        w.permit.set_strict(False)
        w.step(10)
    assert a.permit.fb_snap is None and a.permit.fallback_view() is None
    for d in (1, -1):
        assert a.ask(d) == b.ask(d)


def test_an_unchanged_substitution_keeps_the_same_snapshot_object():
    w = goto_world()
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    first = w.permit.fb_snap
    w.step(1, scans=False)
    assert first is not None and w.permit.fb_snap is first


def test_a_release_counts_only_when_the_cycle_drives_that_way():
    w = goto_world()
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    assert w.ask(-1)[0] > 0.0
    w.permit.note_applied(0.0)
    w.permit.note_applied(0.05)  # forward: not the released direction
    assert w.permit.fallback_view()["released"] == 0
    w.permit.note_applied(-0.05)
    assert w.permit.fallback_view()["released"] == 1


def test_no_fallback_without_a_drive_map():
    w = World(mask=REAR_MASK)
    w.step(5)
    w.permit.set_strict(True)
    w.step(35)
    assert w.permit.fallback_view() is None and w.permit.fb_seen is None
    assert w.ask(-1) == (0.0, "unknown")


def test_the_unused_names_stay_importable():
    assert bs.ScanPermit and CONFIG and MOUNT and VEH and OCCUPIED
