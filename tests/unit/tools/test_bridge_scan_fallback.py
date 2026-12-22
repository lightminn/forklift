"""Drive to a spot (a): the scan permit's survey fallback in the bridge (docs/plans/
2026-12-22-goto-permit-survey-fallback.md 2-3). The truck stands at the origin; its forward half-scan (the rear half
masked as the A2 behind the body) never sees the strip behind it, so a strict reverse is refused on ``unknown``."""

from __future__ import annotations

import math
from dataclasses import replace

import numpy as np
import pytest
from test_bridge_scan import BOX_AHEAD, REPO, VEH, World
from test_explore_unknown_shown import far_unseen
from test_bridge_scan_degrade import DWorld

from forklift_core.perception.obstacle_grid import UNKNOWN
from forklift_core.safety.teleop_drive import BundlePermit
from forklift_core.plant import steer_link
from forklift_core.survey import permit_fallback as pf
from forklift_core.survey.goto import DriveMap

REAR_MASK = [(-180.0, -100.0), (100.0, 180.0)]  # beams behind the mount: the body hides them
CFG = pf.FallbackConfig(enabled=True, band_m=0.10, m0_m=0.05, theta0_rad=math.radians(1.5), bias_inv_m=0.028,
                        margin_max_m=0.15, path_max_m=1.5, memory_path_m=5.0)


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
            "restarts": w["restarts"], "driven_m": w["driven_m"], "stamp_s": w["stamp_s"], "ambiguous": False}


def goto_world(cls=World, walls=(), cfg=CFG, advisory=None, **kw):
    w = cls(mask=REAR_MASK, **kw) if cls is World else cls(**kw)
    if cls is not World:
        w.permit.mask = [(math.radians(a), math.radians(b)) for a, b in REAR_MASK]
    if advisory is not None:
        w.permit.advisory_only = w.permit.place_any_motion = advisory
    w.permit.set_link(steer_link.load(use="loose"), VEH.steering.wheelbase_m)  # as the bridge does with a drive map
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


def test_the_side_that_keeps_a_standing_truck_from_starting_is_told_after_two_seconds():
    p = goto_world().permit
    ahead, behind = (0, 0.051, None), (0, 0.019, {"blocked": "unknown", "cells_xy_m": [[-0.3, 0.38]]})
    p.answers = {1: ahead, -1: behind}
    p.note_held(0, 0.0, 0.028)
    assert p.held_view() is None  # not yet
    p.note_held(2_100_000_000, 0.0, 0.028)
    assert p.held_view() == {"side": "behind", "blocked": "unknown"}
    p.answers = {1: ahead}
    p.note_held(2_500_000_000, 0.0, 0.028)
    assert p.held_view() is not None  # a moment between two tries
    p.answers = {1: ahead, -1: behind}
    p.note_held(3_600_000_000, 0.0, 0.028, asked=False)
    assert p.held_view() is None  # nothing asked for a second: the wheels turn first
    p.answers = {1: ahead, -1: behind}
    p.note_held(4_000_000_000, 0.0, 0.028), p.note_held(7_000_000_000, 0.0, 0.028)
    p.note_held(7_020_000_000, 0.03, 0.028)
    assert p.held_view() is None  # it moves


def test_a_survey_wall_behind_keeps_reverse_blocked_and_says_the_cells_came_from_the_map():
    w = goto_world(walls=[(-0.40, -0.25, -0.6, 0.6)])  # 0.08-0.23 m behind the rear face (-0.17)
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    lim, why = w.ask(-1)
    assert lim == 0.0 and why == "occupied", (why, w.permit.fallback_view())
    assert w.permit.fallback_view()["occupied"] > 0
    rec = w.permit.answers[-1][2]
    assert rec["blocked"] == "occupied" and rec.get("map_cells", 0) > 0


def test_a_refused_look_turns_free_off_at_once_until_the_next_accepted_one():
    """The fix is judged in the cycle it arrives in, before any new poll (Codex impl r1 P2-5)."""
    w = goto_world()
    w.permit.put_fix(fix(w.permit))
    assert w.ask(-1)[0] > 0.0
    w.permit.put_fix(fix(w.permit, "L2", "refused"))
    assert w.ask(-1) == (0.0, "unknown") and w.permit.fallback_view()["off"] == "look_refused"
    w.permit.put_fix(fix(w.permit, "L3"))
    assert w.ask(-1)[0] > 0.0


def test_past_the_path_cap_nothing_is_freed():
    w = goto_world(cfg=pf.FallbackConfig(**{**CFG.__dict__, "path_max_m": 0.05}))
    w.permit.put_fix(fix(w.permit))
    w.step(30, speed=0.2)  # about 0.1 m of path since the fix (the counts step coarsely)
    assert w.permit.wheel_pose.view()["driven_m"] > 0.05
    assert w.permit.fallback_view()["off"] == "path"
    assert w.ask(-1)[0] == 0.0  # (moving at 0.2 m/s the scans are not placed either: any refusal)


def test_the_real_trucks_estimated_bounds_open_the_band_and_say_so():
    """Lead decision 2026-12-22: not measured is a warning and a record, never a refusal."""
    w = goto_world(cfg=replace(pf.load_config(REPO / "config" / "real" / "goto_permit_fallback.yaml", real=True),
                               unseen_blocks=True))
    w.permit.put_fix(fix(w.permit))
    v = w.permit.fallback_view()
    assert v["off"] is None and v["free"] > 0 and v["refused"] == 0 and v["estimated"] is True
    assert w.ask(-1)[0] > 0.0
    said = w.permit.fallback_settings()
    assert said["bounds"]["which"] == "real" and said["bounds"]["m0_m"]["source"]


def test_the_stand_before_a_wheel_starts_keeps_the_survey_free():
    """Laptop and ws1 HIL 2026-12-22 [turned]: the duty is on a STATE or two before the wheels turn, at every start.
    Taken for a break of the odometry it closed FREE for the whole goal; closed during the stand alone, a truck held on
    the band could never start. The layer keeps its frame through it (plan 2.6), and so does the fix."""
    w = goto_world(DWorld)
    w.permit.put_fix(fix(w.permit))
    w.frozen = {0, 1}
    w.dstep(5, speed=0.05, duty=(400, 400))
    assert w.permit.hold and w.permit.fallback_view()["off"] is None and w.ask(-1)[0] > 0.0
    w.frozen = set()
    for v in (0.01, 0.02, 0.03, 0.04):
        w.dstep(1, speed=v, duty=(400, 400))
    w.dstep(10, speed=0.05, duty=(400, 400))
    assert not w.permit.hold and w.permit.fallback_view()["off"] is None and w.ask(-1)[0] > 0.0


def test_a_long_stand_under_duty_voids_the_fix_until_a_new_look():
    """Longer than the permit's own evidence age no scan was placed on what the wheels say: where the truck is is not
    known until it looks again."""
    w = goto_world(DWorld)
    w.permit.put_fix(fix(w.permit))
    w.frozen = {0, 1}
    w.dstep(35, speed=0.05, duty=(400, 400))
    assert w.permit.hold and w.permit.fallback_view()["off"] == "hold"
    w.frozen = set()
    w.dstep(35, speed=0.05, duty=(400, 400))
    assert not w.permit.hold and w.permit.fallback_view()["off"] == "hold" and w.ask(-1)[0] == 0.0
    w.permit.put_fix(fix(w.permit, "L2"))
    assert w.permit.fallback_view()["off"] is None


def test_a_hold_and_then_a_coast_void_the_fix_until_a_new_look():
    w = goto_world(DWorld)
    w.permit.put_fix(fix(w.permit))
    w.dstep(1, scans=False)
    assert w.permit.fallback_view()["off"] is None
    w.frozen = {0, 1}
    w.dstep(5, speed=0.1, duty=(400, 400))  # counts stand under duty: a hold
    assert w.permit.hold
    w.dstep(60, duty=(0, 0))  # past t_coast: a coast, a new layer
    assert not w.permit.hold and w.permit.fallback_view()["off"] in ("coast", "no_snapshot")
    w.frozen = set()
    w.dstep(35)
    assert w.permit.fallback_view()["off"] == "coast"
    late = fix(w.permit, "L2")
    late["stamp_s"] = w.permit._fb_void_s - 0.1  # a look taken before the coast, its match done after
    w.permit.put_fix(late)
    assert w.permit.fallback_view()["off"] == "coast"
    w.permit.put_fix(fix(w.permit, "L3"))
    assert w.permit.fallback_view()["off"] is None


def test_one_wheels_dropout_turns_free_off_for_the_rest_of_the_goto():
    """Codex impl r1 P1-2: the layer's odometry goes on with the other wheel, the wheel pose the fix rests on starts
    again -- a new accepted look does not open FREE in this goto; the next goto does."""
    w = goto_world(DWorld)
    w.permit.put_fix(fix(w.permit))
    assert w.ask(-1)[0] > 0.0
    w.parts = {"steering_unknown": False, "mt_missing": (True, False)}
    w.dstep(1)
    w.parts = {"steering_unknown": False, "mt_missing": (False, False)}
    w.dstep(35)
    w.permit.put_fix(fix(w.permit, "L2"))
    assert w.permit.fallback_view()["off"] == "continuity" and w.ask(-1)[0] == 0.0
    w.permit.set_strict(False)
    w.permit.set_strict(True)
    w.dstep(35)
    w.permit.put_fix(fix(w.permit, "L3"))
    assert w.permit.fallback_view()["off"] is None and w.ask(-1)[0] > 0.0


def mem_ij(mem, x, y):
    return math.floor((x - mem.x0) / mem.res), math.floor((y - mem.y0) / mem.res)


def near(mem, i, j):
    return mem.occ_s[i - 2:i + 3, j - 2:j + 3].any()


def test_the_memory_is_gathered_by_the_worker_kept_through_a_coast_and_never_freed():
    box = (1.6, 1.9, -0.2, 0.2)  # ahead, in view
    w = goto_world(DWorld, boxes=[box])
    mem = w.permit.fb_seen
    i, j = mem_ij(mem, 1.62, 0.0)
    assert near(mem, i, j)
    w.frozen = {0, 1}
    w.dstep(5, speed=0.1, duty=(400, 400))
    w.dstep(60, duty=(0, 0))
    assert w.permit.fb_seen is mem and near(mem, i, j)  # the coast kept it
    w.frozen = set()
    w.dstep(35)
    w.permit.put_fix(fix(w.permit, "L2"))
    assert w.ask(-1)[0] > 0.0
    # a remembered cell in the band behind the truck is never freed by the survey
    bi, bj = mem_ij(mem, w.permit.pose[0] - 0.22, 0.0)
    mem.occ_s[bi, bj], mem.occ_path[bi, bj] = 1.0, w.permit.driven_m
    w.permit._fb_step()
    fb, src = w.permit.fb_snap, w.permit.snapshot
    assert fb is not None and w.permit.fallback_view()["free"] > 0
    si, sj = (int(round((mem.x0 + bi * mem.res - src.origin_x_m) / src.resolution_m)),
              int(round((mem.y0 + bj * mem.res - src.origin_y_m) / src.resolution_m)))
    assert src.state[si, sj] == UNKNOWN and fb.state[si, sj] == UNKNOWN
    assert w.ask(-1)[0] == 0.0


BEHIND = (-0.45, -0.20, -0.10, 0.10)  # 3 cm behind the rear face


def handed_over(manual=0, speed=0.0):
    """A person drives with the LiDAR seeing a thing 3 cm behind the truck (put there after the survey, whose map is
    free there); then its returns are gone (``manual`` more steps at ``speed``), and the goto takes the truck."""
    w = World(boxes=[BEHIND])  # the whole round in view
    w.permit.set_fallback(CFG, survey())
    w.step(25)
    assert w.ask(-1) == (0.0, "occupied")
    w.permit.mask = [(math.radians(a), math.radians(b)) for a, b in REAR_MASK]
    w.boxes = [b for b in w.boxes if b != BEHIND]
    w.step(manual, speed=speed)
    w.permit.set_strict(True)
    w.step(35)
    w.permit.put_fix(fix(w.permit))
    return w


def test_what_was_seen_behind_before_the_goto_took_the_truck_is_not_freed():
    """Codex impl r2 P1-2, a collision: the goto began with an empty memory and reversed into it."""
    w = handed_over()
    assert w.permit.fallback_view()["off"] is None and w.permit.fallback_view()["free"] > 0
    assert w.ask(-1) == (0.0, "unknown") and w.permit.fb_aged == []


def test_a_long_drive_by_hand_lets_go_of_what_it_saw_long_ago():
    """The lead's check 2026-12-22: the encoders drift, so marks kept for ever would block free places. Back at the
    same odometry pose after more than the memory's path, the band opens again."""
    w = handed_over()
    m = w.permit.fb_seen
    assert w.ask(-1)[0] == 0.0
    w.permit.driven_m += CFG.memory_path_m + 0.01  # the path of a long manual drive that came back here
    w.permit._fb_step()
    assert w.ask(-1)[0] > 0.0 and m.occ_s.any()
    # said once in the record, with where the marks lie and how long ago they were seen (lead 2026-12-22)
    (row,) = w.permit.fb_aged
    assert row["n"] > 0 and all(-0.6 < x < 0.0 and abs(y) < 0.3 and d > CFG.memory_path_m for x, y, d in row["marks"])
    w.step(5)
    assert len(w.permit.fb_aged) == 1


def test_a_look_that_holds_at_two_places_frees_nothing_until_one_is_left():
    """Codex impl r2 P1-1, a collision: with the wrong place's free cells the truck reversed into a post."""
    w = goto_world()
    w.permit.put_fix({**fix(w.permit), "ambiguous": True})
    assert w.permit.fallback_view()["off"] == "ambiguous" and w.ask(-1) == (0.0, "unknown")
    w.permit.put_fix(fix(w.permit, "L2"))
    assert w.ask(-1)[0] > 0.0


def start(p_world, sign=1.0, top=0.08):
    """A start as the truck's: the duty on two STATEs before the wheels turn, then the axle's acceleration at most."""
    duty = (int(400 * sign),) * 2
    p_world.dstep(2, duty=duty)
    for k in range(1, 8):
        p_world.dstep(1, speed=sign * min(top, 0.6 * 0.02 * k), duty=duty)


@pytest.mark.parametrize("gone", [{0, 1}])
@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_counts_gone_at_speed_turn_free_off_until_the_next_look(gone, sign):
    """Codex impl r3 P1-1: 80 ms of the left counts gone at 0.08 m/s turned the frame 0.7 deg, the hold ended as
    "moved" and a cell beside a wall was freed on the wrong bearing. A start or a stop loses nothing."""
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    start(w, sign)
    assert p.fallback_view()["off"] is None
    duty = (int(400 * sign),) * 2
    w.frozen = gone
    w.dstep(1, speed=0.08 * sign, duty=duty)
    assert p.fallback_view()["off"] == "counts_lost"  # at the first STATE without them, not when they come back
    w.frozen = set()
    w.dstep(3, speed=0.08 * sign, duty=duty)
    assert not p.hold and p.fallback_view()["off"] == "counts_lost" and p.fallback_view()["free"] == 0
    p.put_fix(fix(p, "L2"))
    assert p.fallback_view()["off"] is None


def test_a_stop_under_duty_keeps_the_fix():
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    start(w)
    for v in (0.06, 0.04, 0.02, 0.01):
        w.dstep(1, speed=v, duty=(200, 200))
    w.dstep(3, duty=(100, 100))
    assert p.fallback_view()["off"] is None


@pytest.mark.parametrize("steps", [(), (0.001, 0.001)])
def test_counts_gone_from_the_start_are_told_by_the_speed_they_come_back_at(steps):
    """Codex impl r4 P1-1, r5 P1-1: both wheels' counts gone from the start, back at once or in steps."""
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    w.frozen = {0, 1}
    w.dstep(8, speed=-0.08, duty=(-400, -400))
    assert p.fallback_view()["off"] is None  # a stand before a start, as far as anyone can tell
    w.frozen = set()
    for v in steps:
        w.dstep(1, speed=-v, duty=(-400, -400))
    w.dstep(1, speed=-0.08, duty=(-400, -400))
    assert p.fallback_view()["off"] == "counts_lost"


@pytest.mark.parametrize("sign", [1.0, -1.0])
def test_one_wheels_counts_gone_from_the_start_are_told_by_the_other_wheel(sign):
    """Codex impl r6 P1-1: the left counts gone from rest. Up to 30 mm the margins widen by the heading it costs (the
    truck's own starts roll one wheel 22 mm past the other, 2026-12-22), past it the fix waits for a look."""
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    w.frozen = {0}
    for v in (0.02, 0.04):
        w.dstep(1, speed=v * sign, duty=(int(400 * sign),) * 2)
    for v in (0.06, 0.08, 0.10):
        w.dstep(1, speed=v * sign, duty=(int(400 * sign),) * 2)
    assert p.fallback_view()["off"] is None and p._short_top == pytest.approx(0.006, abs=0.002)
    for _ in range(12):
        w.dstep(1, speed=0.12 * sign, duty=(int(400 * sign),) * 2)
    assert p.fallback_view()["off"] == "counts_lost"


def lame(w, left, right, n=1):
    """STATEs in which the left wheel counts at ``left`` m/s and the right (and the truck) at ``right``."""
    for _ in range(n):
        w.counts[0] += left * 0.02 / VEH.wheel_radius_m[0] * VEH.counts_per_wheel_rev[0] / (2 * math.pi)
        w.frozen = {0}
        w.dstep(1, speed=right, duty=(400, 400))
        w.frozen = set()


def test_one_wheels_counts_back_in_part_are_told_too():
    """Codex impl r7 P1-1: gone for 0.1 s of a start (4 mm), then 0.01 m/s of the real speed for 0.2 s: 25 mm short."""
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    lame(w, 0.0, 0.016)
    lame(w, 0.0, 0.03)
    assert p.fallback_view()["off"] is None
    for v in (0.04, 0.06, 0.08, 0.1, *[0.12] * 14):
        lame(w, 0.01, v)
    assert p.fallback_view()["off"] == "counts_lost"


def test_one_wheels_small_losses_add_up():
    """Codex impl r7 P1-1: 0.18 s of one wheel gone at 0.025 m/s, 4.5 mm, again and again under one fix."""
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    start(w)
    w.dstep(1, speed=0.05, duty=(400, 400))
    w.dstep(3, speed=0.025, duty=(400, 400))
    off = []
    for _ in range(9):
        lame(w, 0.0, 0.025, 9)
        w.dstep(32, speed=0.025, duty=(400, 400))
        off.append(p.fallback_view()["off"])
    assert off[0] is None and off[-1] == "counts_lost"


def test_a_turn_within_the_steerings_band_keeps_the_fix():
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    start(w)
    p._curvature_band = lambda s: (0.2, 0.4)  # turning left: the left wheel rolls 0.81-0.90 of the right
    lame(w, 0.085, 0.1, 40)
    assert p.fallback_view()["off"] is None
    p._curvature_band = lambda s: (-0.1, 0.1)  # the same counts with the steering straight
    lame(w, 0.085, 0.1, 200)
    assert p.fallback_view()["off"] == "counts_lost"


def test_counts_gone_turn_free_off_without_degrade_too():
    """Codex impl r6 P1-2: --no-degrade has no scan hold, the fix still waits for the next look."""
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.degrade = False
    p.put_fix(fix(p))
    start(w)
    assert p.fallback_view()["off"] is None
    w.frozen = {0, 1}
    w.dstep(1, speed=0.08, duty=(400, 400))
    assert not p.hold and p.fallback_view()["off"] == "counts_lost"


@pytest.mark.parametrize("leg", ["leg1", "leg2", "leg3"])
def test_the_trucks_own_starts_keep_the_fix(leg):
    """The first real goto (2026-12-22): one wheel broke loose before the other, both rules took it for lost counts, and
    three legs stood 30 s each. Its STATEs, through the rule: kept, the heading's margin wider by what one wheel led."""
    import json
    from pathlib import Path
    from types import SimpleNamespace

    from forklift_core.plant import steer_link as sl
    from forklift_core.plant.real_vehicle import load_real_vehicle

    rows = json.loads((Path(__file__).parent / "data" / "goto_first_starts_2026-12-22.json").read_text())[leg]
    p = goto_world(DWorld, advisory=False).permit
    p.vehicle = load_real_vehicle(REPO / "config" / "real" / "vehicle.yaml")
    p.set_link(sl.load(), p.vehicle.steering.wheelbase_m)
    p._count_prev, lost = None, []
    p._short, p._short_top = [0.0, 0.0], 0.0
    for t, left, right, dl, dr, q in rows:
        lost.append(p._count_step(SimpleNamespace(boot_id=1, mcu_time_us=t, wheel_count_left=left, wheel_count_right=right,
                                                  duty_e4=(dl, dr), steering_rad=q, fault_flags=0)))
    assert not any(lost) and 0.004 < p._short_top < 0.030


def test_one_wheels_lead_widens_the_margins(monkeypatch):
    w = goto_world()
    p = w.permit
    p.put_fix(fix(p))
    was, real, seen = p.fallback_view()["free"], pf.substitute, []
    monkeypatch.setattr(pf, "substitute", lambda *a, **k: seen.append(a[4].theta0_rad) or real(*a, **k))
    p._short_top = 0.029
    p._fb_step()
    assert was > 0 and seen[-1] == pytest.approx(CFG.theta0_rad + 0.029 / p.vehicle.track_m)
    p.put_fix(fix(p, "L2"))  # the look has it
    assert p._short_top == 0.0 and seen[-1] == pytest.approx(CFG.theta0_rad)


def test_an_older_look_after_a_newer_one_is_not_taken():
    """Codex impl r4 P2-3."""
    w = goto_world()
    old = fix(w.permit)
    w.permit.put_fix(old)
    w.step(10)
    new = fix(w.permit, "L2")
    w.permit.put_fix(new)
    w.permit.put_fix({**old})
    assert w.permit.fb_corr is new and w.permit.fallback_view()["off"] == "look_refused"
    assert w.ask(-1) == (0.0, "unknown")
    w.permit.put_fix(fix(w.permit, "L3"))
    assert w.ask(-1)[0] > 0.0


def moving(p, look="m1"):
    return {**fix(p, look), "moving": True}


def test_a_fix_matched_on_the_way_keeps_what_a_wheel_lost_after_its_scan():
    """Review of the live-fix plan, 2026-12-22: the scan is some tenths of a second old when its answer comes. A wheel
    that fell short before it is in the match, one that fell short after it is not."""
    w = goto_world(DWorld, advisory=False)
    p = w.permit
    p.put_fix(fix(p))
    start(w)
    w.dstep(1, speed=0.05, duty=(400, 400))
    lame(w, 0.0, 0.05, 6)
    at_scan, before = moving(p), max(p._short)
    lame(w, 0.0, 0.05, 6)
    both = max(p._short)
    assert before > 0.003 and both > before + 0.003
    p.put_fix(at_scan)
    assert max(p._short) == pytest.approx(both - before) and p._short_top == pytest.approx(both - before)
    p.put_fix(fix(p, "L2"))  # a standing look: all of it
    assert max(p._short) == 0.0


def test_what_a_wheel_lost_after_the_scan_is_summed_anew_not_subtracted():
    """Codex r2 P1-2: 20 mm at the scan, 0 between, 18 mm at the answer: 18 mm, not 0."""
    w = goto_world()
    p = w.permit
    at_scan = moving(p)
    t = at_scan["stamp_s"]
    p._short_log.clear()
    p._short_log.extend([(t, [0.020, 0.0]), (t + 0.1, [-0.025, 0.0]), (t + 0.2, [0.018, 0.0]), (t + 0.3, [-0.004, 0.0])])
    p._short, p._short_top = [0.014, 0.0], 0.020
    p.put_fix(at_scan)
    assert p._short == pytest.approx([0.014, 0.0]) and p._short_top == pytest.approx(0.018)
    p.put_fix({**at_scan, "look_id": "m2", "stamp_s": t + 0.25})  # the next one, over the same log
    assert p._short == [0.0, 0.0] and p._short_top == 0.0


def test_an_older_match_on_the_way_is_as_if_it_had_not_come():
    w = goto_world()
    old = moving(w.permit)
    w.step(10)
    new = fix(w.permit, "L2")
    w.permit.put_fix(new)
    w.permit.put_fix(old)
    assert w.permit.fb_corr is new and w.permit.fallback_view()["off"] is None


def test_the_map_walls_move_with_a_match_on_the_way():
    w = shown_world(walls=[(3.0, 3.1, -3.0, 3.0)])
    before = w.permit.fb_snap
    w.permit.put_fix({**moving(w.permit), "corr": [0.5, 0.0, 0.0]})
    assert w.permit.fallback_view()["off"] is None and w.permit.fb_snap is not before
    assert not np.array_equal(w.permit.fb_snap.state, before.state)


OFF = pf.FallbackConfig(**{**CFG.__dict__, "enabled": False})


def test_a_lost_lease_uses_the_source_snapshot():
    a, b = goto_world(), goto_world(cfg=OFF)
    for w in (a, b):
        w.permit.put_fix(fix(w.permit))
    a.permit.fb_lease_ok = lambda: False
    assert a.ask(-1) == b.ask(-1) == (0.0, "unknown")
    a.permit.fb_lease_ok = lambda: True
    a.permit.explorer = True  # never both in one session; if they were, the goto's grid is taken first
    assert a.permit._grid_for_answer()[0] is a.permit.fb_snap
    a.permit.explorer = False
    assert a.ask(-1)[0] > 0.0


@pytest.mark.parametrize("advisory", [False, True])  # --obstacle-stop, and the DEGRADE console's default
def test_the_truck_given_back_is_judged_as_if_the_fallback_had_never_been(advisory):
    """The lead's pass criterion: a DEGRADE session after the goto against a twin whose fallback is disabled, the same
    history -- from the very first question after the switch, before any new scan (Codex impl r1 P2-8)."""
    twins = [goto_world(DWorld, advisory=advisory), goto_world(DWorld, cfg=OFF, advisory=advisory)]
    for w in twins:
        w.permit.put_fix(fix(w.permit))
        w.ask(-1), w.ask(1)
        w.dstep(3, scans=False, speed=0.17, duty=(400, 400))  # about 1 cm on with the arcs installed
        w.ask(-1), w.ask(1)
    a, b = twins
    assert a.permit.fb_snap is not None and b.permit.fb_snap is None
    for w in twins:
        w.permit.set_strict(False)
    assert a.permit.fb_snap is None and a.permit.fallback_view() is None
    assert a.permit.advisory_only == b.permit.advisory_only == advisory
    assert a.permit.place_any_motion == b.permit.place_any_motion == advisory
    for n in range(12):
        for d in (-1, 1):
            assert a.ask(d) == b.ask(d), (n, d)
        said = [w.permit.status() for w in twins]
        for st in said:
            st["layer"].pop("refresh_ms_max")  # the wall clock
        assert said[0] == said[1]
        for w in twins:
            w.dstep(5, speed=0.0 if n < 6 else -0.1, duty=(0, 0) if n < 6 else (-300, -300))


def test_an_unchanged_substitution_keeps_the_same_snapshot_object():
    w = goto_world()
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    first = w.permit.fb_snap
    w.step(1, scans=False)
    assert first is not None and w.permit.fb_snap is first


def test_every_new_substitution_has_its_own_cache_key():
    """The bundle's key is the substitution's own number: an id is used again once its snapshot is gone."""
    w = goto_world()
    seen = []
    for k in range(4):
        w.permit.put_fix(fix(w.permit, f"L{k}"))
        assert w.ask(-1)[0] > 0.0
        seen.append(w.permit._fb_ver)
        w.permit.put_fix(fix(w.permit, f"R{k}", "refused"))
        assert w.ask(-1) == (0.0, "unknown")
        w.step(5)  # a new scan: a new source snapshot
    assert len(set(seen)) == 4


def test_a_measurement_keeps_each_question_the_survey_let_go_and_operation_keeps_none():
    """The source's own answer to it is asked after the run (HIL): inside a cycle it cost 3 ms a cycle and slowed the
    loop it measured."""
    w = goto_world()
    w.permit.put_fix(fix(w.permit))
    assert w.permit.fb_asked is None and w.ask(-1)[0] > 0.0  # operation: nothing kept
    w.permit.fb_asked = []
    assert w.ask(-1)[0] > 0.0
    (ns, sign, src, last_s, args), = w.permit.fb_asked
    assert (ns, sign) == (w.permit.now_ns, -1) and src is w.permit.snapshot and args["pose"] == w.permit.pose
    assert BundlePermit(w.permit.layer.permission.config).limit(src, "now", ns / 1e9, last_s, **args) == (0.0, "unknown")
    w.permit.put_fix(fix(w.permit, "L2", "refused"))
    w.ask(-1)
    assert len(w.permit.fb_asked) == 1  # held: nothing let go


def test_no_fallback_without_a_drive_map():
    w = World(mask=REAR_MASK)
    w.step(5)
    w.permit.set_strict(True)
    w.step(35)
    assert w.permit.fallback_view() is None and w.permit.fb_seen is None
    assert w.ask(-1) == (0.0, "unknown")


# ------------------------------------------------------------------ what was not seen is shown (lead 2026-12-22)
SHOWN = replace(CFG, unseen_blocks=False)


def shown_world(boxes=(), walls=(), *, fixed=True, override=far_unseen):
    """As the truck in its room: nothing past 3 m returns, the rear masked."""
    w = World(boxes, mask=REAR_MASK)
    w.override = override
    w.permit.set_link(steer_link.load(), VEH.steering.wheelbase_m)
    w.permit.set_fallback(SHOWN, survey(walls))
    w.step(5)
    w.permit.set_strict(True)
    w.step(35)
    if fixed:
        w.permit.put_fix(fix(w.permit))
        w.step(1, scans=False)
    return w


def test_the_shipped_setting_lets_a_goto_past_what_was_not_seen():
    cfg = pf.load_config(REPO / "config" / "real" / "goto_permit_fallback.yaml", real=True)
    assert cfg.enabled and cfg.unseen_blocks is False


@pytest.mark.parametrize("fixed", [True, False])
def test_what_was_not_seen_does_not_hold_a_goto(fixed):
    """With a fix or without one: a look refused, or the fix gone, is a warning."""
    w = shown_world(fixed=fixed)
    for d in (1, -1):
        lim, why = w.ask(d)
        assert lim >= 0.13 and why == "ok", (d, lim, why)
    v = w.permit.fallback_view()
    assert v["unseen_blocks"] is False and v["off"] == (None if fixed else "no_fix")


def test_a_seen_obstacle_holds_a_goto_also_after_its_returns_are_gone():
    w = shown_world([BOX_AHEAD], fixed=False)
    assert w.ask(1) == (0.0, "occupied") and w.ask(-1)[0] > 0.0
    w.override = lambda a, r: np.where(np.abs(a) < 0.52, np.nan, far_unseen(a, r))
    w.step(100)
    assert w.ask(1) == (0.0, "occupied")


def test_an_obstacle_seen_past_unseen_floor_is_not_hidden_by_it():
    clear, held = shown_world().ask(1, 0.5)[0], shown_world([(2.0, 2.3, -0.2, 0.2)]).ask(1, 0.5)[0]
    assert 0.0 < held < clear


def test_an_obstacle_seen_while_a_person_drove_holds_the_goto():
    w = World([BOX_AHEAD], mask=REAR_MASK)
    w.permit.set_link(steer_link.load(), VEH.steering.wheelbase_m)
    w.permit.set_fallback(SHOWN, survey())
    w.step(35)
    w.override = lambda a, r: np.where(np.abs(a) < 0.52, np.nan, far_unseen(a, r))
    w.permit.set_strict(True)
    w.step(35)
    assert w.ask(1) == (0.0, "occupied")


def test_a_survey_wall_the_lidar_does_not_see_holds_only_with_a_fix():
    wall = [(1.33, 1.45, -0.6, 0.6)]  # just ahead of the fork tips (1.29): glass
    blind = lambda a, r: np.where(np.abs(a) < 0.9, np.nan, far_unseen(a, r))  # noqa: E731
    w = shown_world(walls=wall, override=blind)
    assert w.ask(1) == (0.0, "occupied") and w.permit.answers[1][2]["map_cells"] > 0
    assert w.permit.fallback_view()["occupied"] > 0 and w.ask(-1)[0] > 0.0
    w.permit.put_fix(fix(w.permit, "L2", status="refused"))
    w.step(1, scans=False)
    assert w.ask(1)[0] >= 0.13 and w.permit.fallback_view()["off"] == "look_refused"


def test_a_survey_wall_drawn_under_the_standing_truck_does_not_hold_it():
    w = shown_world(walls=[(1.05, 1.15, -0.6, 0.6)], override=lambda a, r: np.where(np.abs(a) < 0.9, np.nan, r))
    under = w.permit.fallback_view()["occupied"]
    assert under > 0  # the part beside the outline stays a wall
    assert w.ask(1)[0] > 0.0


def test_a_silent_scan_still_holds_a_goto():
    w = shown_world()
    assert w.ask(1)[0] > 0.0
    w.step(40, scans=False)
    lim, why = w.ask(1)
    assert lim == 0.0 and why.startswith("sensor_silent")


def test_the_grid_goes_back_to_the_sessions_own_after_the_goto():
    w = shown_world()
    w.permit.set_strict(False)
    assert not w.permit.unseen_shown and w.permit.fallback_view() is None


def test_a_missed_count_does_not_throw_a_gotos_scans_away():
    """goto_run3, 2026-12-22: a wheel that counted nothing over one STATE at a small duty started a scan hold, whose end
    cleared the pose history -- 0.3 s without a placed scan, and the target at zero a dozen times over 5.5 m."""
    w = goto_world(DWorld, cfg=SHOWN)
    w.permit.put_fix(fix(w.permit))
    used, restarts = w.permit.status()["scans_used"], w.permit.restarts
    for _ in range(20):
        w.dstep(4, speed=0.1, duty=(400, 400))
        w.dstep(1, duty=(400, 400))
    s = w.permit.status()
    assert not s["hold"] and w.permit.restarts == restarts
    assert s["scans_used"] - used >= 15 and not s["dropped"].get("hold")


def test_what_was_seen_stays_through_a_coast():
    """Codex truck r1 P1-1: a stop whose last STATE counts nothing under a duty holds the scans and ends in a coast; the
    odometry goes on in its frame, so the obstacle it saw still holds the goto that follows."""
    w = goto_world(DWorld, cfg=SHOWN, boxes=[BOX_AHEAD])
    w.permit.set_strict(False)
    w.dstep(1, duty=(200, 200))
    assert w.permit.hold
    w.permit.set_strict(True)
    w.override = lambda a, r: np.where(np.abs(a) < 0.52, np.nan, far_unseen(a, r))  # its returns drop out
    w.dstep(90)
    assert not w.permit.hold and w.ask(1) == (0.0, "occupied")


def test_a_one_cell_pillar_is_found_at_any_turn_between_the_grids():
    """Codex truck r1 P1-3: at 45 degrees no centre of the permit's grid may lie on a one-cell pillar of the map."""
    w = shown_world(override=lambda a, r: np.full_like(np.asarray(r, float), np.nan))
    snap, fp = w.permit.snapshot, w.permit.layer.footprints(False)[0]
    data = np.zeros((320, 320), dtype=np.int8)
    data[166, 196] = 100  # centre (1.825, 0.325)
    dmap = replace(survey(), data=data)
    for deg in range(0, 91, 5):
        for dx in (0.0, 0.0125, 0.025, 0.0375):
            a = math.radians(deg)
            got = pf.map_walls(snap, (0.0, 0.0, 0.0), fp, dmap, (dx, dx / 2, a))
            assert got.any(), (deg, dx)


@pytest.mark.parametrize(("res", "cell", "axle", "kept"), [
    (0.05, (1.305, 0.15), 0.009, True),  # the tips 1.299, then 1.301: the wall from 1.305 on is ahead of both
    (0.05, (1.305, 0.15), 0.011, True),
    (0.02, (1.329, 0.18), 0.034, True),  # r3: ahead of the tips at 1.324 and 1.326
    (0.02, (1.329, 0.18), 0.036, True),
    (0.05, (1.265, 0.15), 0.026, False),  # r3: all of it under the forks -- the position's error, no wall
    (0.05, (1.265, 0.15), 0.036, False),
    (0.05, (0.85, 0.40), 0.0, True),  # r4: 4 cm beside the outline, in no cell it runs through -- a turn reaches it
    (0.05, (0.85, 0.35), 0.0, False),  # the cell the side runs through
    (0.05, (0.85, 0.34), 0.0, False),  # r5: over the cell the side runs through and the one within the outline
])
def test_a_map_wall_at_the_outline_is_judged_where_the_map_draws_it(res, cell, axle, kept):
    """Codex truck r2 P1-2, r3 P1-1 and P2-1, r4 P1."""
    w = shown_world(override=lambda a, r: np.full_like(np.asarray(r, float), np.nan))
    snap, fp = w.permit.snapshot, w.permit.layer.footprints(False)[0]
    n = int(round(16.0 / res))
    data = np.zeros((n, n), dtype=np.int8)
    data[n // 2, n // 2] = 100
    dmap = DriveMap(data, (cell[0] - n // 2 * res, cell[1] - n // 2 * res, 0.0), res, (-7.5, 7.5, -7.5, 7.5))
    assert pf.map_walls(snap, (axle, 0.0, 0.0), fp, dmap, (0.0, 0.0, 0.0)).any() == kept


def test_the_permit_checks_the_loaded_trucks_outline_while_it_is_set():
    """What the forks carry past the truck is part of it: the permit ahead ends that much sooner, the body's own cells and the
    empty truck's outline afterwards are as they were."""
    w = goto_world(cfg=SHOWN, boxes=[(1.62, 1.85, -0.2, 0.2)])
    w.permit.put_fix(fix(w.permit))
    w.step(1, scans=False)
    empty, _ = w.ask(1)
    fp, own = w.permit._footprints()
    w.permit.set_outline([1.50, 0.10, 0.30])
    loaded, own_after = w.permit._footprints()
    assert (loaded.front_m, loaded.rear_m, loaded.half_width_m) == (1.50, fp.rear_m, fp.half_width_m) and own_after == own
    w.step(40)
    assert empty > 0.0 and w.ask(1)[0] < empty
    w.permit.set_outline(None)
    assert w.permit._footprints() == (fp, own)
