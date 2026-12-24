"""A pallet picked by hand on the map (docs/plans/2026-12-17-pallet-pick-range.md): the range placed again while the run
goes on, every object listed, the approach kept clear of what was observed and not of the search, the guide."""

from __future__ import annotations

import math

import pytest

from forklift_core.live import pick_guide as pg
from forklift_core.live import real_recognition_feed as feed
from forklift_core.perception import bundled_decision as bd

from test_real_loop_console import ask
from test_real_loop_recognition import DEPTH, PID, b_registered, candidate, rig, status

KW = dict(pallet_id="P", half_m=0.15, half_deg=15.0, deck_depth_m=0.30, b_observe_distance_m=1.75,
          camera_xy=(0.6, 0.0), rear_offset_m=0.34, map_id="m", pick_half_m=0.5, pick_half_deg=45.0,
          deck_width_m=0.455, distances_m=(1.5, 2.0))


def test_a_pick_is_a_wider_range_with_a_new_revision_each_time():
    r = feed.PlacementRanges(centre=(3.0, 0.0, 0.0), **KW)
    site = r.recognition_range("P")
    assert (site[0].half_m, site[0].half_deg, site[0].picked, r.source) == (0.15, 15.0, False, "site")
    a = r.place("P", (3.2, 0.4, 0.3), source="map")
    rng, rev, rear = r.recognition_range("P")
    assert (rng.x, rng.y, rng.yaw, rng.half_m, rng.half_deg, rng.picked) == (3.2, 0.4, 0.3, 0.5, 45.0, True)
    assert rev == a != site[1]
    assert math.dist(rear[:2], (3.2, 0.4)) == pytest.approx(0.15 + pg.PICK_OBSERVE_M + 0.6 + 0.34) and rear[2] == 0.3
    assert r.place("P", (3.2, 0.4, 0.3), source="map") != a  # the same pose again is a new pick
    r.clear("P")
    assert r.recognition_range("P") is None and r.guide("P", (0.0, 0.0, 0.0)) is None
    r.place("P", (3.0, 0.0, 0.0), source="site")
    assert r.recognition_range("P")[0] == site[0] and r.recognition_range("P")[1] != site[1]


def test_a_bad_pick_changes_nothing_and_a_run_may_start_without_a_placement():
    r = feed.PlacementRanges(centre=None, **KW)
    assert r.recognition_range("P") is None
    rev = r.place("P", (1.0, 0.0, 0.0), source="map")
    for bad in (("Q", (1.0, 0.0, 0.0), "map"), ("P", (math.nan, 0.0, 0.0), "map"), ("P", (1.0, 0.0), "map"),
                ("P", (1.0, 0.0, 0.0), "hand")):
        with pytest.raises(ValueError):
            r.place(bad[0], bad[1], source=bad[2])
    assert r.revision == rev


def test_a_first_placement_keeps_the_revision_it_had():
    """The S10-A placement's revision is what it was before runtime placement (records name it)."""
    r = feed.PlacementRanges(centre=(3.0, 0.5, 0.1), **{k: v for k, v in KW.items() if k not in (
        "pick_half_m", "pick_half_deg", "deck_width_m", "distances_m")})
    assert r.revision == 188192981532312  # origin/main e41adff7a


# --- every object listed ---------------------------------------------------------------------------------------------
DEC = {"n_b_frames": 4, "b_vote_share": 0.5, "b_cluster_m": 0.05, "b_cluster_deg": 5.0, "b_distance_min_m": 1.5,
       "b_distance_max_m": 2.0}


def entry(x, y, *, yaw=0.0, confirmed=True, lens=1.75):
    return bd.Entry(x, y, yaw, "confirmed_shape" if confirmed else "unconfirmed", () if confirmed else ("deck_scale",),
                    True, lens)


def stage(entries, picked, half=0.6, frames=None):
    reads = [bd.FrameRead(tuple(e)) for e in (frames or [entries] * 4)]
    return bd.range_stage(reads, bd.Range(1.9, 0.0, 0.0, half, 45.0, picked=picked), DEC, deck_depth_m=0.30)


def test_a_pick_lists_the_unconfirmed_pallet_beside_the_confirmed_one_and_suggests_neither():
    seen = [entry(1.75, 0.0), entry(1.75, 0.5, confirmed=False)]
    plain = stage(seen, False)
    assert plain.status == "candidate" and len(plain.clusters) == 1 and plain.clusters[0].suggested
    got = stage(seen, True)
    assert got.status == "several" and sorted(round(c.y, 1) for c in got.clusters) == [0.0, 0.5]
    assert all(c.registrable and not c.suggested for c in got.clusters)


def test_two_readings_of_one_pallet_in_different_frames_are_one_row():
    a, b = entry(1.75, 0.0), entry(1.85, 0.02, yaw=0.15, confirmed=False)
    got = stage(None, True, frames=[[a], [a], [a], [b]])
    assert got.status == "candidate" and len(got.clusters) == 1 and got.clusters[0].suggested
    assert got.clusters[0].confidence == "high" and got.dropped["same_object"] == 1


def test_two_readings_in_one_frame_are_two_objects_however_near():
    got = stage([entry(1.75, 0.0), entry(1.94, 0.0)], True)
    assert got.status == "several" and len(got.clusters) == 2 and not any(c.suggested for c in got.clusters)


def test_a_second_pallet_seen_only_beside_weak_readings_of_the_first_stays():
    one = [entry(1.75, 0.0)]
    both = [entry(1.75, 0.0, confirmed=False), entry(1.94, 0.0, confirmed=False)]
    got = stage(None, True, frames=[one, one, both, both])
    assert any(abs(c.x - 1.94) < 1e-6 for c in got.clusters) and not any(c.suggested for c in got.clusters)


def test_two_pallets_read_together_stay_when_their_rows_drift_apart():
    weak = lambda x: entry(x, 0.0, confirmed=False)  # noqa: E731
    one, drift, both = [entry(1.75, 0.0)], [weak(1.72)], [weak(1.75), weak(1.94)]
    reads = [bd.FrameRead(tuple(e)) for e in [one] * 5 + [drift] * 3 + [both] * 2]
    got = bd.range_stage(reads, bd.Range(1.9, 0.0, 0.0, 0.6, 45.0, picked=True), {**DEC, "n_b_frames": 10},
                         deck_depth_m=0.30)
    assert any(abs(c.x - 1.94) < 1e-6 for c in got.clusters) and not any(c.suggested for c in got.clusters)


def test_a_pallet_outside_the_pick_is_listed_but_not_to_be_registered():
    got = stage([entry(1.75, 0.0), entry(1.75, 0.8)], True)
    row = next(c for c in got.clusters if c.y > 0.5)
    assert not row.registrable and "outside_recognition_range" in row.flags
    assert next(c for c in got.clusters if c.y < 0.5).suggested  # one to choose from


# --- the loop --------------------------------------------------------------------------------------------------------
def pick(r, dx=0.0, dy=0.0, half=0.5):
    rng, rev, rear = r.ranges.rows[PID]
    r.ranges.rows[PID] = (bd.Range(rng.x + dx, rng.y + dy, rng.yaw, half, 45.0, picked=True), rev + 1,
                          (rear[0] + dx, rear[1] + dy, rear[2]))
    r.loop.recognition.placement_changed(PID)


def test_a_new_pick_ends_the_open_observation_and_drops_what_was_seen():
    r = rig()
    c = candidate(r)
    pick(r)
    assert status(r)["candidates"] == []
    assert ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])[0]["reason"] == "candidate_unknown"
    assert ask(r, "recognize", stage="B", pallet_id=PID)[0]["t"] == "ack" and r.loop.recognition.busy()
    pick(r)
    assert not r.loop.recognition.busy() and status(r)["observe"]["status"] == "placement_changed"
    rec = r.loop.recognition
    rec.handoff = {"pallet_id": PID}
    rec.placement_changed("other")
    assert rec.handoff is not None
    rec.placement_changed(PID)
    assert rec.handoff is None
    from types import SimpleNamespace

    rec.registration, gen = SimpleNamespace(pallet_id=PID), rec.handoff_gen
    rec.placement_changed(PID)  # a B end not published yet (the loop's ``_b_done``) is dropped by its generation
    assert rec.handoff_gen == gen + 1
    rec.placement_changed("other")
    assert rec.handoff_gen == gen + 1


def test_b_starts_where_the_truck_stood_and_stays_clear_of_the_observed_pallet_not_the_search():
    r = rig()
    pick(r, dx=0.35, dy=-0.30)  # the pallet itself has not moved: the pick is off
    reg = b_registered(r)
    rec, pose = r.loop.recognition, r.loop.recognition.registration.pose
    truck = r.loop.recognition._rear_map(r.loop._rec_view(r.now))  # noqa: SLF001
    assert rec.b_start_rear(PID) == pytest.approx(truck, abs=1e-6)
    assert reg and math.dist(pose[:2], truck[:2]) < 3.5
    r.loop.recognition.s.camera_xy = (0.62, 0.0)
    got = r.loop._b_inputs_for(PID)  # noqa: SLF001
    assert got["hull"][:2] == pytest.approx(pose[:2])
    bounds = rec.s.b_bounds
    from forklift_core.planning import b_approach as ba

    along, lateral = ba.b_clearance(bounds, axle_to_fork_tip_m=r.core.geometry.axle_to_fork_tip_m)
    shape = r.core.targets.shapes[r.core.targets.pallets[PID].kind]
    want = ba.range_rectangle(pose, 0.10, 15.0, *shape, grow_m=along, grow_lateral_m=lateral)
    assert got["hull"][2:4] == pytest.approx((want.length_m, want.width_m))


def test_a_moved_drop_off_keeps_the_registration_under_the_new_revision():
    r = rig()
    b_registered(r)
    rec = r.loop.recognition
    reg, was = rec.registration, rec.registration.targets_revision
    rec.targets_moved(PID, was + 3)
    assert rec.registration is reg and reg.targets_revision == rec.origin[PID].targets_revision == was + 3
    rec.targets_moved("other", 99)
    assert reg.targets_revision == was + 3


def test_a_taped_pallet_keeps_the_taped_range_as_its_hull():
    r = rig()
    b_registered(r)
    r.loop.recognition.s.camera_xy = (0.62, 0.0)
    rng = r.ranges.rows[PID][0]
    assert r.loop._b_inputs_for(PID)["hull"][:2] == pytest.approx((rng.x, rng.y))  # noqa: SLF001


def test_c_is_judged_around_bs_pallet_under_any_correction():
    from types import SimpleNamespace

    from forklift_core.live import recognition_worker as rw

    fz = SimpleNamespace(range_map=bd.Range(2.4, 0.4, 0.0, 0.5, 45.0, picked=True), deck_depth_m=0.30,
                         relook_window=None,
                         handoff=rw.Handoff((0, 0, 0), True, 1, b_face_odom=(1.75, 0.0, 0.0)),
                         decision={"range_half_m": 0.15, "range_half_deg": 15.0})
    for corr in ((0.0, 0.0, 0.0), (0.3, -0.2, 0.5)):
        rng = rw.c_range(fz, corr)
        assert (rng.x, rng.y, rng.yaw) == pytest.approx(rw.compose(corr, (1.90, 0.0, 0.0))) and rng.half_m == 0.15
    fz.range_map = bd.Range(2.4, 0.4, 0.0, 0.15, 15.0)
    assert rw.c_range(fz, (0.3, 0.0, 0.0)) is fz.range_map


def test_a_picked_pallets_stand_is_nearer_than_the_taped_ones():
    r = feed.PlacementRanges(centre=(3.0, 0.0, 0.0), **KW)
    taped = r.guide("P", (0.0, 0.0, 0.0))["stand"][0]
    r.place("P", (3.0, 0.0, 0.0), source="map")
    picked = r.guide("P", (0.0, 0.0, 0.0))["stand"][0]
    assert picked - taped == pytest.approx(KW["b_observe_distance_m"] - pg.PICK_OBSERVE_M)
    assert r.b_observe_rear[0] == pytest.approx(picked)


# --- the guide -------------------------------------------------------------------------------------------------------
G = dict(deck_depth_m=0.30, deck_width_m=0.455, observe_m=1.75, near_m=1.5, far_m=2.0, oblique_deg=45.0,
         camera_xy=(0.6, 0.0), rear_offset_m=0.34)


@pytest.mark.parametrize("rear, state, forward", [((0.16, 0.0, 0.0), "ok", 0.0), ((0.76, 0.0, 0.0), "too_near", -0.6),
                                                  ((-0.44, 0.0, 0.0), "too_far", 0.6),
                                                  ((0.16, 0.0, math.radians(40)), "out_of_view", 0.0),
                                                  ((2.2, -1.9, math.radians(80)), "oblique", None)])
def test_the_guide_says_why_and_which_way(rear, state, forward):
    g = pg.observe_guide(rear, (3.0, 0.0, 0.0), **G)
    assert g["state"] == state and g["stand"] == pytest.approx([0.16, 0.0, 0.0])
    if forward is not None:
        assert g["move"]["forward_m"] == pytest.approx(forward, abs=1e-3)


def test_the_move_is_in_the_trucks_own_axes():
    g = pg.observe_guide((0.16, 1.0, math.pi / 2), (3.0, 0.0, 0.0), **G)
    assert g["move"] == {"forward_m": -1.0, "left_m": pytest.approx(0.0, abs=1e-3), "turn_deg": -90.0}


def test_the_camera_offset_moves_the_stand_sideways():
    g = pg.observe_guide((0.0, 0.0, 0.0), (3.0, 0.0, math.pi / 2), **{**G, "camera_xy": (0.6, 0.1)})
    x, y, yaw = g["stand"]
    lens = (x + 0.94 * math.cos(yaw) - 0.1 * math.sin(yaw), y + 0.94 * math.sin(yaw) + 0.1 * math.cos(yaw))
    assert lens == pytest.approx((3.0, -1.9))


def test_the_status_carries_the_guide_and_each_rows_distance_from_the_pick():
    r = rig()
    pick(r, dx=0.2)
    row = candidate(r)
    assert row["placed_off_m"] == pytest.approx(0.2, abs=0.02) and "guide" not in row
    assert status(r)["guide"] is None  # the rig's ranges know no camera
    real = feed.PlacementRanges(centre=(3.0, 0.0, 0.0), **{**KW, "pallet_id": PID, "deck_depth_m": DEPTH})
    r.loop.recognition.s.ranges = real
    g = status(r)["guide"]
    assert g["pallet_id"] == PID and g["source"] == "site" and g["state"] in pg.STATES


@pytest.mark.parametrize("confidence, half_m, half_deg, want", [
    ("high", 0.15, 20.0, "read"),   # the tape wider than the read's own error: the read
    ("low", 0.15, 20.0, "tape"),    # not a confirmed read: the tape bounds it
    ("high", 0.02, 2.0, "tape"),    # a tight tape stays the smaller
])
def test_a_confirmed_read_keeps_the_approach_to_its_own_error_when_that_is_smaller(confidence, half_m, half_deg, want):
    """Plan 2026-12-21 3.1: B's approach on a taped pallet with a confirmed read stays clear of the read pose +- the
    observation's error rather than the whole tape, whichever is smaller."""
    import dataclasses

    from forklift_core.planning import b_approach as ba

    r = rig()
    b_registered(r)
    rec = r.loop.recognition
    rec.s.camera_xy = (0.62, 0.0)
    rows = r.ranges.rows[PID]
    r.ranges.rows[PID] = (dataclasses.replace(rows[0], half_m=half_m, half_deg=half_deg),) + tuple(rows[1:])
    rec.registration = dataclasses.replace(rec.registration,
                                           candidate=dataclasses.replace(rec.registration.candidate,
                                                                         confidence=confidence))
    got = r.loop._b_inputs_for(PID)  # noqa: SLF001
    assert got["hull_from"] == want
    along, lateral = ba.b_clearance(rec.s.b_bounds, axle_to_fork_tip_m=r.core.geometry.axle_to_fork_tip_m)
    shape = r.core.targets.shapes[r.core.targets.pallets[PID].kind]
    if want == "read":
        pose = rec.registration.pose
        err = (float(rec.s.b_bounds["observed_pose_error_m"]), float(rec.s.b_bounds["observed_pose_error_deg"]))
        exp = ba.range_rectangle(pose, *err, *shape, grow_m=along, grow_lateral_m=lateral)
        assert got["hull"] == pytest.approx((exp.x_m, exp.y_m, exp.length_m, exp.width_m, exp.yaw_rad))
    else:
        assert got["hull"][:2] == pytest.approx((rows[0].x, rows[0].y))
