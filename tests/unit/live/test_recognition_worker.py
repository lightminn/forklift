"""Design docs/design/2026-12-04-real-recognition-bc.md 3: the still-observation candidate worker (pure parts and the
thread). Reads are made by hand (``read`` injected), so nothing renders here."""
import dataclasses
import math

import pytest

from forklift_core.live import recognition_worker as rw
from forklift_core.live.stop_window import StopId
from forklift_core.perception import bundled_decision as bd

DEC = {"n_b_frames": 3, "b_cluster_m": 0.05, "b_cluster_deg": 5.0, "b_vote_share": 0.5, "n_c_frames": 3,
       "c_cluster_m": 0.03, "c_cluster_deg": 3.0, "c_vote_share": 0.6667, "c_spread_lateral_m": 0.010,
       "c_spread_along_m": 0.015, "c_spread_deg": 1.5, "c_ambiguous_share": 0.3333, "c_search_half_m": 0.10,
       "c_search_half_deg": 10.0, "range_half_m": 0.15, "range_half_deg": 15.0, "pick_half_m": 0.5,
       "pick_half_deg": 45.0, "b_distance_min_m": 1.5,
       "b_distance_max_m": 2.0}
SID = StopId("s", 3, (1, 0))
REAR_OFFSET = 0.34


def _e(x, y=0.0, yaw=0.0, dist=None):
    return bd.Entry(x, y, yaw, "confirmed_shape", (), True, x - 0.0 if dist is None else dist)


def _frozen(stage="B", *, odom_rear=(2.0, 1.0, 0.0), corr=(0.0, 0.0, 0.0), rng=None, handoff=None, frames=3):
    base = rw.base_pose(odom_rear, REAR_OFFSET)
    if rng is None:  # faces 1.75 m ahead; the range on their pallet centre (face + depth/2)
        mx, my = rw.compose(corr, base)[:2]
        rng = bd.Range(mx + 1.90, my, 0.0, 0.15, 15.0)
    return rw.Frozen(stage=stage, pallet_id="P1", stop_id=SID, frames=tuple(range(frames)), t_first_ns=10,
                     t_last_ns=20, token=("cam", 5), odom_rear=odom_rear, rear_offset_m=REAR_OFFSET, correction=corr,
                     reloc_key=(1, 0), mount_record="m1", spec=None, spec_hash="sh", config_hash="ch",
                     range_map=rng, range_revision=4, decision=DEC, params=None, handoff=handoff, deck_depth_m=0.30,
                     start_ref_odom=odom_rear)


def _reads(*entries_per_frame):
    return lambda frames, spec, stage, params, through: [bd.FrameRead(tuple(e)) for e in entries_per_frame]


def test_b_candidate_is_stored_in_odom_with_the_base_origin_not_the_rear_axle():
    fz = _frozen()
    res = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)]))
    assert res.status == "candidate"
    (c,) = res.candidates
    # base = rear + 0.34 m: the face is 1.75 m ahead of the base, so 2.0 + 0.34 + 1.75 in odom
    assert c.face_odom == pytest.approx((2.0 + 0.34 + 1.75, 1.0, 0.0))
    assert len(res.proposals_odom) == 3 and res.proposals_odom[0].entries[0].x == pytest.approx(4.09)


def test_mixing_the_rear_axle_in_would_put_the_face_0_34_m_off():
    fz = _frozen()
    res = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)]))
    assert abs(res.candidates[0].face_odom[0] - (2.0 + 1.75)) > 0.3


def test_the_range_stage_reruns_under_a_new_correction():
    fz = _frozen()
    res = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)]))
    same = rw.rerun_range(res, (0.0, 0.0, 0.0), fz.range_map, DEC)
    assert rw.same_conclusion(res, same, (0.0, 0.0, 0.0))
    # a correction 0.2 m sideways puts the face outside the range: the conclusion changed
    off = rw.rerun_range(res, (0.0, 0.2, 0.0), fz.range_map, DEC)
    assert not rw.same_conclusion(res, off, (0.0, 0.2, 0.0))


def test_projection_drift_sees_a_rotation_far_from_the_origin():
    pts = [(3.0, 0.0, 0.0)]
    pos, yaw = rw.projection_drift(pts, (0.0, 0.0, 0.0), (0.0, 0.0, math.radians(0.4)))
    assert pos == pytest.approx(3.0 * math.radians(0.4), rel=1e-3) and pos > 0.02  # 21 mm (design 4.3-2)


@pytest.mark.parametrize("change, why", [
    (dict(covers=False), "stop_changed"),
    (dict(reloc_key=(2, 0)), "relocalized"),
    (dict(mount_record="m2"), "mount_changed"),
    (dict(correction=(0.0, 0.0, math.radians(0.4))), None),  # B: drift is a warning (plan 2026-12-05 1)
    (dict(correction=(0.0, 0.009, 0.0)), None),
])
def test_commit_checks(change, why):
    fz = _frozen()
    res = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)]))
    now = dict(covers=True, reloc_key=(1, 0), mount_record="m1", correction=(0.0, 0.0, 0.0))
    now.update(change)
    assert rw.commit_check(res, **now) == why


def test_commit_does_not_rerun_b_when_the_range_conclusion_would_flip():
    # plan 2026-12-05 1: B's conclusion is frozen with the observation; range_changed is no longer computed
    fz = _frozen()
    edge = bd.Oversize(4.09 + 0.148, 1.0, 0.3)  # odom: just inside the range's far edge
    res = rw.compute(fz, read=lambda *a: [bd.FrameRead((_e(1.75),), ())] * 3)
    res = rw.Result(**{**res.__dict__, "proposals_odom": tuple(
        bd.FrameRead(r.entries, (edge,)) for r in res.proposals_odom)})
    assert rw.commit_check(res, covers=True, reloc_key=(1, 0), mount_record="m1", correction=(0.0, 0.0, 0.0)) is None


def test_c_uses_the_handed_over_b_face_and_stores_in_odom():
    hand = rw.Handoff(b_face_base=(0.80, 0.0, 0.0), b_openings_through=True, parent_serial=7)
    fz = _frozen("C", handoff=hand, rng=bd.Range(2.34 + 0.80 + 0.15, 1.0, 0.0, 0.15, 15.0))  # pallet centre: face + depth/2
    res = rw.compute(fz, read=_reads([_e(0.80)], [_e(0.801)], [_e(0.802)]))
    assert res.status == "c_result"
    assert res.candidates[0].face_odom == pytest.approx((2.0 + 0.34 + 0.801, 1.0, 0.0))
    assert res.candidates[0].parent_serial == 7


@pytest.mark.parametrize("through", [True, False])
def test_c_candidate_carries_the_handoffs_openings_and_its_warning(through):
    """Plan 2026-12-07: a C on an unverified B handoff is built with openings_through False (not a fixed True) and
    warns b_openings_unverified beside the drift and rival warnings."""
    hand = rw.Handoff(b_face_base=(0.80, 0.0, 0.0), b_openings_through=through, parent_serial=7)
    fz = _frozen("C", handoff=hand, rng=bd.Range(2.34 + 0.80 + 0.15, 1.0, 0.0, 0.15, 15.0))
    res = rw.compute(fz, read=_reads([_e(0.80)], [_e(0.801)], [_e(0.802)]))
    (cand,) = res.candidates
    assert cand.openings_through is through
    assert ("b_openings_unverified" in rw.c_warnings(res, (0.0, 0.0, 0.0))) is (not through)


def test_c_face_outside_the_range_now_is_refused():
    hand = rw.Handoff(b_face_base=(0.80, 0.0, 0.0), b_openings_through=True, parent_serial=7)
    fz = _frozen("C", handoff=hand, rng=bd.Range(2.34 + 0.80, 1.0 + 0.2, 0.0, 0.15, 15.0))
    res = rw.compute(fz, read=_reads([_e(0.80)], [_e(0.80)], [_e(0.80)]))
    assert res.status == "outside_recognition_range" and not res.candidates


def test_wrong_direction_reads_are_shown_but_never_registrable():
    fz = _frozen()
    res = rw.compute(fz, read=_reads(*[[_e(1.75, yaw=math.pi)]] * 3))
    assert res.status == "low_confidence" and res.dropped["face_direction"] == 3
    (c,) = res.candidates
    assert rw.b_gate(c, res, fz.correction) == "face_direction"


def test_collector_freezes_when_n_frames_are_in_and_waits_otherwise():
    got = []

    def ring(t0, t1, n, min_n=None):
        got.append((t0, t1, n))
        return list(range(min(n, (t1 - t0) // 10)))

    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=100, requested_ns=100, n=3, timeout_ns=1_000)
    assert col.tick(now_ns=115, covers=lambda *a: True, frames_in=ring) is None
    out = col.tick(now_ns=140, covers=lambda *a: True, frames_in=ring)
    assert out == ("frames", [0, 1, 2]) and got[-1] == (100, 140, 3)  # the upper bound follows now


@pytest.mark.parametrize("covers, now, want", [(False, 120, "stop_ended"), (True, 1_200, "frames_short")])
def test_collector_gives_up(covers, now, want):
    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=100, requested_ns=100, n=3, timeout_ns=1_000)
    assert col.tick(now_ns=now, covers=lambda *a: covers, frames_in=lambda *a, **k: []) == ("failed", want)


def test_candidate_table_expires_and_clears():
    t = rw.CandidateTable(ttl_ns=100)
    c = rw.Candidate("c1", "B", "P1", (1.0, 0.0, 0.0), SID, ("cam", 5), (1, 0), (0.0, 0.0, 0.0), "m1", None, 0)
    t.add(c, now_ns=10)
    assert t.get("c1", now_ns=50) is c
    assert t.get("c1", now_ns=111) == "candidate_expired"
    assert t.get("nope", now_ns=50) == "candidate_unknown"
    t.add(c, now_ns=10)
    t.clear()
    assert t.get("c1", now_ns=20) == "candidate_unknown"


def test_the_worker_thread_returns_results_in_order():
    w = rw.Worker(read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)]))
    try:
        w.submit(_frozen())
        res = w.wait(timeout_s=5.0)
        assert res is not None and res.status == "candidate"
    finally:
        w.close()


def test_the_worker_says_how_long_it_had_a_look_and_its_reads():
    import time

    def slow(*args):
        time.sleep(0.05)
        if fail:
            raise RuntimeError("no camera")

    reads, fail = _reads([_e(1.75)], [_e(1.75)], [_e(1.75)]), False
    w = rw.Worker(read=lambda *args: (slow(), reads(*args))[1])
    try:
        for want in ("candidate", "error:RuntimeError"):  # one that failed too
            w.submit(_frozen())
            res = w.wait(timeout_s=5.0)
            assert res is not None and res.status == want
            total, read = res.took_ns
            assert total >= read >= 50_000_000
            fail = True
    finally:
        w.close()


def test_still_tolerances_match_the_loop():
    from forklift_core.live import real_loop

    assert rw.D5_STILL_M == real_loop.D5_STILL_M and rw.D5_STILL_RAD == real_loop.D5_STILL_RAD


# --- Codex 10a round 1 ----------------------------------------------------------------------------------------------
def test_a_second_cluster_entering_under_a_new_correction_changes_the_conclusion():
    fz = _frozen()
    # odom: the pallet at the range centre, a second one 0.16 m to its left (outside the 0.15 m half width)
    reads = [bd.FrameRead((_e(1.75), _e(1.75, 0.16)))] * 3
    res = rw.compute(fz, read=lambda *a: reads)
    assert res.status == "candidate"
    # the same reads against a range 12 mm to the left (as a correction would carry them): both are inside now
    rng = bd.Range(fz.range_map.x, fz.range_map.y + 0.012, 0.0, 0.15, 15.0)
    fz2 = rw.Frozen(**{**fz.__dict__, "range_map": rng})
    res2 = rw.Result(**{**res.__dict__, "frozen": fz2})
    # plan 2026-12-05 1: nothing is re-clustered -- the stored candidate stays, its own gates decide
    assert rw.recheck(res.candidates[0], res2, (0.0, 0.0, 0.0)) is None


def test_the_drift_includes_the_pallet_centre_and_the_rear_axle():
    hand = rw.Handoff(b_face_base=(0.80, 0.0, 0.0), b_openings_through=True, parent_serial=7)
    fz = _frozen("C", odom_rear=(0.0, 0.0, 0.0), handoff=hand, rng=bd.Range(0.34 + 0.80, 0.0, 0.0, 0.15, 15.0))
    res = rw.compute(fz, read=_reads([_e(0.80)], [_e(0.80)], [_e(0.80)]))
    # 0.5 deg about the odom origin: the face (1.14 m) moves 9.9 mm, the pallet centre (1.29 m) 11.3 mm
    turn = (0.0, 0.0, math.radians(0.499))
    pos, _ = rw.projection_drift([res.candidates[0].face_odom], (0.0, 0.0, 0.0), turn)
    assert pos < rw.D5_STILL_M
    # C's drift is a warning as B's (Codex 10b-3a impl round 1 P2-2): the commit passes, the result warns
    assert rw.commit_check(res, covers=True, reloc_key=(1, 0), mount_record="m1", correction=turn) is None
    assert rw.drift_warnings(res, turn) == ["correction_moved"]


def test_the_collector_deadline_runs_from_the_request():
    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=100, requested_ns=10_000, n=3, timeout_ns=1_000)
    # standing for 10 s before the request: the first tick without frames is not already late
    assert col.tick(now_ns=10_100, covers=lambda *a, **k: True, frames_in=lambda *a, **k: []) is None
    # past the deadline: one query over the fixed span from the request to the deadline (plan 2026-12-05 1)
    asked = []

    def ring(t0, t1, n, min_n=None):
        asked.append((t0, t1, n, min_n))
        return [1, 2]

    assert col.tick(now_ns=11_100, covers=lambda *a: True, frames_in=ring) == ("frames", [1, 2])
    assert asked == [(10_000, 11_000, 3, 1)]


def test_the_frozen_decision_is_a_copy():
    dec = dict(DEC)
    fz = rw.Frozen(**{**_frozen().__dict__, "decision": dec})
    dec["b_vote_share"] = 0.1
    assert fz.decision["b_vote_share"] == 0.5
    with pytest.raises(TypeError):
        fz.decision["b_vote_share"] = 0.1


# --- Codex 10a round 2 ----------------------------------------------------------------------------------------------
def test_two_stored_candidates_on_one_new_cluster_do_not_pass():
    fz = _frozen()
    reads = [bd.FrameRead((_e(1.75, 0.106), _e(1.75, 0.050)))] * 3
    res = rw.compute(fz, read=lambda *a: reads)
    assert res.status == "several" and len(res.candidates) == 2
    # the stored two at 106 and 101 mm: both match the 106 mm cluster, the 50 mm one is left unmatched
    hi = next(c for c in res.candidates if c.face_odom[1] > 1.1)
    moved = rw.Candidate(**{**hi.__dict__, "face_odom": (hi.face_odom[0], 1.101, hi.face_odom[2])})
    res2 = rw.Result(**{**res.__dict__, "candidates": (hi, moved)})
    assert not rw.same_conclusion(res2, rw.rerun_range(res2, (0.0, 0.0, 0.0), fz.range_map, DEC), (0.0, 0.0, 0.0))


def test_the_deck_depth_comes_from_the_spec_or_is_refused():
    class Spec:
        deck_depth_m = 0.30

    fz = _frozen()
    with pytest.raises(ValueError):
        rw.Frozen(**{**fz.__dict__, "deck_depth_m": None, "spec": None})
    assert rw.Frozen(**{**fz.__dict__, "deck_depth_m": None, "spec": Spec()}).deck_depth_m == 0.30


def test_the_start_reference_is_in_the_drift_check():
    hand = rw.Handoff(b_face_base=(0.80, 0.0, 0.0), b_openings_through=True, parent_serial=7)
    fz = _frozen("C", odom_rear=(0.0, 0.0, 0.0), handoff=hand, rng=bd.Range(0.34 + 0.80, 0.0, 0.0, 0.15, 15.0))
    fz = rw.Frozen(**{**fz.__dict__, "deck_depth_m": 0.001})  # keep the pallet centre out of it
    res = rw.compute(fz, read=_reads([_e(0.80)], [_e(0.80)], [_e(0.80)]))
    turn = (0.0, 0.0, math.radians(0.45))  # the face (1.14 m) moves 9.0 mm
    ok = dict(covers=True, reloc_key=(1, 0), mount_record="m1", correction=turn)
    assert rw.commit_check(res, **ok) is None and rw.drift_warnings(res, turn) == []
    far = rw.Frozen(**{**fz.__dict__, "start_ref_odom": (1.30, 0.0, 0.0)})  # 1.30 m out: 10.2 mm
    far_res = rw.Result(**{**res.__dict__, "frozen": far})
    assert rw.commit_check(far_res, **ok) is None and rw.drift_warnings(far_res, turn) == ["correction_moved"]


# --- Codex 10a round 3 ----------------------------------------------------------------------------------------------
def test_the_match_finds_an_assignment_the_greedy_one_misses():
    # A is near both new clusters (0 and 8.5 mm), B only near cluster 1 (4 mm; 12.5 mm from 2): greedy A->1 leaves B
    # unmatched, A->2 and B->1 is the assignment (Codex 10a round 3 P2-1)
    fz = _frozen()
    cand = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)])).candidates[0]
    x = cand.face_odom[0]
    dec = bd.BDecision("several", (bd.Cluster(x, 1.0, 0.0, 3, True), bd.Cluster(x, 1.0085, 0.0, 3, True)))
    a = rw.Candidate(**{**cand.__dict__, "face_odom": (x, 1.0, 0.0)})
    b = rw.Candidate(**{**cand.__dict__, "face_odom": (x, 0.996, 0.0)})
    assert rw.same_conclusion(rw.Result(fz, "several", (a, b), ()), dec, (0.0, 0.0, 0.0))
    far = rw.Candidate(**{**cand.__dict__, "face_odom": (x, 0.9895, 0.0)})  # 10.5 mm from cluster 1, B too
    assert not rw.same_conclusion(rw.Result(fz, "several", (far, b), ()), dec, (0.0, 0.0, 0.0))


@pytest.mark.parametrize("ref", [None, (math.nan, 0.0, 0.0), (0.0, 0.0)])
def test_a_missing_start_reference_is_refused(ref):
    fz = _frozen()
    with pytest.raises(ValueError):
        rw.Frozen(**{**fz.__dict__, "start_ref_odom": ref})


def test_seven_identical_clusters_are_the_same_conclusion():
    fz = _frozen()
    cand = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)])).candidates[0]
    x = cand.face_odom[0]
    ys = [1.0 + 0.02 * k for k in range(-3, 4)]
    dec = bd.BDecision("several", tuple(bd.Cluster(x, y, 0.0, 5, True) for y in ys))
    cands = tuple(rw.Candidate(**{**cand.__dict__, "face_odom": (x, y, 0.0)}) for y in reversed(ys))
    assert rw.same_conclusion(rw.Result(fz, "several", cands, ()), dec, (0.0, 0.0, 0.0))


def test_a_nan_point_or_correction_counts_as_drift():
    assert rw.projection_drift([(math.nan, 0.0, 0.0)], (0.0, 0.0, 0.0), (0.001, 0.0, 0.0))[0] == math.inf
    assert rw.projection_drift([(1.0, 0.0, 0.0)], (0.0, 0.0, 0.0), (0.0, 0.0, math.nan))[1] == math.inf


# --- Codex 10b-3a impl round 1 / plan check ---------------------------------------------------------------------------
def _c_fz(**kw):
    hand = rw.Handoff(b_face_base=(0.80, 0.0, 0.0), b_openings_through=True, parent_serial=7, **kw)
    return _frozen("C", odom_rear=(0.0, 0.0, 0.0), handoff=hand, rng=bd.Range(0.34 + 0.80 + 0.15, 0.0, 0.0, 0.15, 15.0))


def test_the_c_window_is_bs_face_frozen_in_odom_not_the_current_base():
    """P2-4: B's face frozen in odom 9 mm behind where the frozen base would put it; a face 95 mm past that base
    point is 104 mm from B's face -- outside the 100 mm window."""
    fz = _c_fz(b_face_odom=(0.34 + 0.80 - 0.009, 0.0, 0.0))
    res = rw.compute(fz, read=_reads([_e(0.895)], [_e(0.895)], [_e(0.895)]))
    assert res.status == "c_unresolved"
    near = rw.compute(_c_fz(), read=_reads([_e(0.895)], [_e(0.895)], [_e(0.895)]))
    assert near.status == "c_result"  # the same reads against the frozen base's own point


def test_c_rivals_are_frozen_in_odom_and_judged_again_at_a_later_correction():
    """Plan check P1-2: a rival 160 mm to the side is outside the range at the freeze; a 20 mm correction brings its
    pallet centre inside -- the stored candidate is c_ambiguous at commit and register."""
    fz = _c_fz()
    res = rw.compute(fz, read=_reads([_e(0.80), _e(0.80, 0.16)], [_e(0.80), _e(0.80, 0.16)], [_e(0.80)]))
    assert res.status == "c_result"
    (cand,) = res.candidates
    assert sorted(rv.frame for rv in cand.rivals) == [0, 1]
    assert rw.recheck(cand, res, (0.0, 0.0, 0.0)) is None
    assert rw.recheck(cand, res, (0.0, -0.02, 0.0)) == "c_ambiguous"
    assert rw.commit_check(res, covers=True, reloc_key=(1, 0), mount_record="m1", correction=(0.0, -0.02, 0.0)) \
        == "c_ambiguous"
    # one frame of it is the warning at that correction, the same verdict (impl round 2 P2-2)
    once = rw.compute(fz, read=_reads([_e(0.80), _e(0.80, 0.16)], [_e(0.80)], [_e(0.80)]))
    assert rw.c_warnings(once, (0.0, 0.0, 0.0)) == [] and rw.c_warnings(once, (0.0, -0.02, 0.0)) == ["c_competitor_seen"]


def test_c_candidate_carries_its_shortfalls_and_blockage():
    fz = _c_fz()
    blocked = bd.Entry(0.80, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 0.80, blocked=True)
    res = rw.compute(fz, read=_reads([_e(0.80)], [_e(0.80), blocked], [_e(0.80, 0.012)]))
    (cand,) = res.candidates
    assert cand.blocked == 1 and rw.c_gate(cand) is None  # one read of them (plan 2026-12-21 2.3)
    most = rw.compute(fz, read=_reads([blocked], [_e(0.80), blocked], [_e(0.80, 0.012)])).candidates[0]
    assert most.blocked == 2 and rw.c_gate(most) == "opening_blocked"
    assert "c_spread_wide" in cand.flags and cand.confidence == "low" and cand.spread[0] == pytest.approx(0.012)


# --- Codex 10b-3a impl round 4 ---------------------------------------------------------------------------------------
def test_a_same_face_tie_picks_the_same_odom_fit_under_any_correction():
    """P2: two equally scored fits 29 mm apart in every frame; the freeze correction +-1 mrad does not change which
    one votes (the tie is broken in B's face frame: the one nearer B's face)."""
    picks = []
    for yaw in (-0.001, 0.001):
        fz = rw.Frozen(**{**_c_fz().__dict__, "correction": (0.0, 0.0, yaw)})
        frame = [_e(0.80, 0.004), _e(0.80, -0.025)]
        res = rw.compute(fz, read=_reads(frame, frame, frame))
        assert res.status == "c_result"
        picks.append(res.candidates[0].face_odom)
    assert picks[0] == pytest.approx(picks[1]) and picks[0][1] == pytest.approx(0.004)


@pytest.mark.parametrize("turn, taken", [(15.0, True), (30.0, True), (-40.0, True), (50.0, False)])
def test_a_pallet_standing_turned_from_its_place_on_the_map_is_taken(turn, taken):
    """docs/validation/2026-12-29-made-looks.md: read right at 25 and 30 deg, and thrown away as out of the window."""
    fz = _c_fz(b_face_odom=(0.34 + 0.80, 0.05, 0.0))
    x, y, w = bd.pallet_centre((0.80, 0.05, 0.0), fz.deck_depth_m)
    a = math.radians(turn)  # turned about its middle
    face = _e(x - math.cos(a) * fz.deck_depth_m / 2, y - math.sin(a) * fz.deck_depth_m / 2, a)
    fz = dataclasses.replace(fz, relook_window=rw.MAP_WINDOW, frames=tuple(range(3)))
    res = rw.compute(fz, read=lambda *a: [bd.FrameRead((face,))] * 3)
    assert (res.status == "c_result") is taken


def test_a_records_window_about_the_map_keeps_the_turn_it_was_looked_at_with():
    fz = dataclasses.replace(_c_fz(), relook_window=(0.30, 20.0))
    assert rw.c_range(fz, (0.0, 0.0, 0.0)).half_m == 0.30 and rw.c_range(fz, (0.0, 0.0, 0.0)).half_deg == 20.0
    assert rw.c_range(dataclasses.replace(fz, relook_window=rw.MAP_WINDOW), (0.0, 0.0, 0.0)).half_deg == 45.0


@pytest.mark.parametrize("stage, whole, at", [("C", 3, True), ("C", 0, False), ("B", 3, False)])
def test_cs_whole_read_is_told_where_its_window_is_in_the_trucks_own_frame(stage, whole, at):
    """``look_at``: B's face in base_link and the window's half sizes."""
    from forklift_core.perception.bundled_recognition import BundledParams

    seen = {}

    def read(frames, spec, stage, params, through):
        seen.update(params=params, frames=frames)
        return [bd.FrameRead((_e(0.80 if stage == "C" else 1.75),))] * 15

    fz = _c_fz(b_face_odom=(0.34 + 0.80, 0.05, 0.1)) if stage == "C" else _frozen()
    fz = dataclasses.replace(fz, params=BundledParams(whole_frames=whole), frames=tuple(range(15)),
                             decision=DEC | {"n_c_frames": 15, "n_b_frames": 15}, relook_window=rw.MAP_WINDOW if stage == "C" else None)
    res = rw.compute(fz, read=read)
    got = seen["params"].look_at
    assert (got is not None) == at and len(seen["frames"]) == 15
    if at:
        assert got == pytest.approx((0.80, 0.05, 0.1, 0.30, 20.0))
    assert fz.params.look_at is None  # the observation's own record keeps the site's values
    assert res.status in ("c_result", "candidate")
    if stage == "C":
        assert res.candidates[0].votes == 15 and "c_low_votes" not in res.candidates[0].flags

