"""Design docs/design/2026-12-04-real-recognition-bc.md 3.3 (and the P8b design 5): the operating path's B and C
decisions over a still window's frames. The per-frame reads are made by hand here (fast); one test renders."""
import inspect
import math

import pytest

from forklift_core.perception import bundled_decision as bd

DEC = {"n_b_frames": 4, "b_cluster_m": 0.05, "b_cluster_deg": 5.0, "b_vote_share": 0.5, "n_c_frames": 6,
       "c_cluster_m": 0.03, "c_cluster_deg": 3.0, "c_vote_share": 0.6667, "c_spread_lateral_m": 0.010,
       "c_spread_along_m": 0.015, "c_spread_deg": 1.5, "c_ambiguous_share": 0.3333, "c_search_half_m": 0.10,
       "c_search_half_deg": 10.0, "range_half_m": 0.15, "range_half_deg": 15.0, "b_distance_min_m": 1.5,
       "b_distance_max_m": 2.0}
DEPTH = 0.30  # the deck depth: the range holds the pallet centre, half of it behind the face (design 3.3, 10th ed.)
RNG = bd.Range(1.90, 0.0, 0.0, 0.15, 15.0)  # base frame: faces about 1.75 m ahead, their pallet centres at 1.90


def _stage(reads, rng, dec):
    return bd.range_stage(reads, rng, dec, deck_depth_m=DEPTH)


def _e(x, y=0.0, yaw_deg=0.0, *, ok=True, dist=None, through=True):
    return bd.Entry(x, y, math.radians(yaw_deg), "confirmed_shape" if ok else "unconfirmed",
                    () if ok else ("opening_blocked",), through, x if dist is None else dist)


def _f(*entries, oversize=()):
    return bd.FrameRead(tuple(entries), tuple(oversize))


# --- B -------------------------------------------------------------------------------------------------------------
def test_b_one_cluster_with_half_the_votes_is_the_candidate_at_its_median():
    reads = [_f(_e(1.75)), _f(_e(1.76, 0.01)), _f(_e(1.74, -0.01)), _f()]
    got = _stage(reads, RNG, DEC)
    assert got.status == "candidate" and len(got.clusters) == 1
    c = got.clusters[0]
    assert c.votes == 3 and abs(c.x - 1.75) < 1e-9 and abs(c.y) < 1e-9 and c.openings_through


def test_b_one_frame_gives_one_cluster_one_vote():
    reads = [_f(_e(1.75), _e(1.76)), _f(), _f(), _f()]
    got = _stage(reads, RNG, DEC)  # strict: nothing; low pass (plan 2026-12-05): one vote, vote_short
    assert got.status == "low_confidence" and got.clusters[0].votes == 1 and "vote_short" in got.clusters[0].flags


def test_b_two_clusters_are_both_shown():
    reads = [_f(_e(1.75, -0.10), _e(1.75, 0.10))] * 2 + [_f(), _f()]
    got = _stage(reads, RNG, DEC)
    assert got.status == "several" and len(got.clusters) == 2


def test_b_out_of_range_unconfirmed_and_wrong_direction_do_not_vote():
    reads = [_f(_e(1.75, 0.20), _e(1.75, ok=False), _e(1.75, yaw_deg=180.0))] * 4
    got = _stage(reads, RNG, DEC)
    assert got.status == "low_confidence"  # the strict pass gave nothing; its dropped counts stand
    assert got.dropped["outside_range"] == 4 and got.dropped["unconfirmed"] == 4 and got.dropped["face_direction"] == 4


def test_b_oversize_inside_the_range_is_unresolved():
    reads = [_f(_e(1.75), oversize=[bd.Oversize(1.80, 0.05, 0.4)])] + [_f(_e(1.75))] * 3
    assert "oversize_in_range" in _stage(reads, RNG, DEC).clusters[0].flags
    far = [_f(_e(1.75), oversize=[bd.Oversize(3.0, 1.0, 0.4)])] + [_f(_e(1.75))] * 3
    assert _stage(far, RNG, DEC).status == "candidate"


def test_b_distance_outside_the_b_cells_gives_no_candidate():
    reads = [_f(_e(1.62, dist=1.45))] * 4
    got = _stage(reads, RNG, DEC)
    assert got.status == "low_confidence" and "distance" in got.clusters[0].flags


def test_the_range_stage_moves_with_the_correction_not_the_proposals():
    # the same odom reads, two corrections 5 mm apart: an oversize at the range's edge flips (design 3.3, P2-2)
    reads = [_f(_e(1.75), oversize=[bd.Oversize(RNG.x + 0.148, 0.0, 0.001)])] + [_f(_e(1.75))] * 3
    assert "oversize_in_range" in _stage(reads, RNG, DEC).clusters[0].flags
    moved = [bd.moved(r, (0.005, 0.0, 0.0)) for r in reads]
    assert _stage(moved, RNG, DEC).status == "candidate"


# --- C -------------------------------------------------------------------------------------------------------------
B_FACE = (0.80, 0.0, 0.0)
WIN = (0.10, 10.0)


def test_c_two_thirds_in_one_tight_cluster_is_the_result():
    reads = [_f(_e(0.80 + 0.002 * k, 0.001 * k)) for k in range(5)] + [_f()]
    got = bd.c_decide(reads, B_FACE, WIN, DEC)
    assert got.status == "c_result" and got.votes == 5 and abs(got.face[0] - 0.804) < 1e-9


def test_c_outside_the_window_is_ignored():
    reads = [_f(_e(0.80 + 0.15))] * 6
    assert bd.c_decide(reads, B_FACE, WIN, DEC).status == "c_unresolved"


def test_c_two_in_the_window_in_a_third_of_the_frames_is_ambiguous():
    two = _f(_e(0.80, -0.06), _e(0.80, 0.06))
    reads = [two, two, two] + [_f(_e(0.80, -0.06))] * 3
    assert bd.c_decide(reads, B_FACE, WIN, DEC).status == "c_ambiguous"


def test_c_spread_beyond_the_limits_is_a_warning():
    """Codex 10b-3a impl round 1 P2-1 (user principle 2026-12-05): the spread warns and is carried, not refused."""
    reads = [_f(_e(0.80, 0.0)), _f(_e(0.80, 0.012)), _f(_e(0.80, 0.024)), _f(_e(0.80, 0.0)), _f(_e(0.80, 0.0)), _f()]
    got = bd.c_decide(reads, B_FACE, WIN, DEC)
    assert got.status == "c_result" and "c_spread_wide" in got.flags


def test_c_range_check_is_the_chosen_face_only():
    rng = bd.Range(1.00, 0.0, 0.0, 0.15, 15.0)  # a face at 0.85 m has its pallet centre at 1.00 m
    assert bd.range_check_c((0.85, 0.10, 0.0), rng, deck_depth_m=DEPTH) is None
    assert bd.range_check_c((0.85, 0.16, 0.0), rng, deck_depth_m=DEPTH) == "outside_recognition_range"
    assert bd.range_check_c((0.85, 0.0, math.pi), rng, deck_depth_m=DEPTH) == "face_direction"


def test_the_range_holds_the_pallet_centre_not_the_face():
    """10b plan independent review P1-1: depth 0.30 m, half width 0.15 m. A face 0.10 m beyond the range centre (along
    the insertion) is inside the box by itself but its pallet centre lies 0.25 m beyond -- outside; a face 0.15 m short
    of the range centre puts the pallet centre on it."""
    rng = bd.Range(2.0, 0.0, 0.0, 0.15, 15.0)
    assert bd.range_check_c((2.10, 0.0, 0.0), rng, deck_depth_m=DEPTH) == "outside_recognition_range"
    assert bd.range_check_c((1.85, 0.0, 0.0), rng, deck_depth_m=DEPTH) is None
    # the same in B's vote: the 2.10 m faces are dropped as outside, the 1.85 m ones are the candidate
    near = [_f(_e(2.10, dist=1.80)) for _ in range(4)]
    got = bd.range_stage(near, rng, DEC, deck_depth_m=DEPTH)
    assert got.status == "low_confidence" and not got.clusters[0].registrable
    ok = [_f(_e(1.85)) for _ in range(4)]
    assert bd.range_stage(ok, rng, DEC, deck_depth_m=DEPTH).status == "candidate"


def test_the_c_window_stays_face_to_face():
    """The C search window compares the C face with the handed-over B face (design 5.2): no depth shift there."""
    b_face = (0.80, 0.0, 0.0)
    reads = [_f(_e(0.80)) for _ in range(DEC["n_c_frames"])]
    assert bd.c_decide(reads, b_face, (0.10, 10.0), DEC).status == "c_result"


# --- frames, centre, signatures -------------------------------------------------------------------------------------
def test_moved_applies_a_pose_to_faces_and_oversize():
    r = bd.moved(_f(_e(1.0, 0.0, 0.0), oversize=[bd.Oversize(2.0, 0.0, 0.3)]), (1.0, 2.0, math.pi / 2))
    e, o = r.entries[0], r.oversize[0]
    assert (round(e.x, 9), round(e.y, 9), round(e.yaw, 9)) == (1.0, 3.0, round(math.pi / 2, 9))
    assert (round(o.x, 9), round(o.y, 9)) == (1.0, 4.0)
    assert e.lens_to_face_m == 1.0  # frame independent


def test_pallet_centre_is_half_the_deck_depth_along_the_insertion():
    assert bd.pallet_centre((1.0, 1.0, math.pi / 2), 0.30) == pytest.approx((1.0, 1.15, math.pi / 2))


def test_the_judges_take_no_truth():
    for fn in (bd.judge_b, bd.judge_c, bd.read_frame, bd.range_stage, bd.c_decide):
        names = set(inspect.signature(fn).parameters)
        assert not names & {"truth", "roi", "setup", "placement"}, (fn.__name__, names)


def test_judge_b_on_rendered_frames_finds_the_pallet_at_the_nominal_b_distance():
    from test_bundled_layered_front import _scene, _spec

    spec = _spec()
    scenes = [_scene(spec, face_x=1.75, y=0.03, yaw_deg=4.0, seed=s) for s in range(3)]
    dec = dict(DEC, n_b_frames=3)
    got = bd.judge_b(scenes, spec, RNG, dec)
    assert got.status == "candidate", got
    c = got.clusters[0]
    assert abs(c.x - 1.75) < 0.02 and abs(c.y - 0.03) < 0.02 and abs(math.degrees(c.yaw) - 4.0) < 2.0
    assert c.openings_through
    res = bd.judge_c([_scene(spec, face_x=0.80, y=0.01, seed=s) for s in range(3)], spec, (0.80, 0.0, 0.0), WIN,
                     dict(DEC, n_c_frames=3), b_openings_through=True)
    assert res.status == "c_result" and abs(res.face[0] - 0.80) < 0.01


# --- Codex 10a round 1 ----------------------------------------------------------------------------------------------
def test_an_oversize_reaching_into_the_range_blocks_b():
    # its centre 100 mm beyond the range's edge, its extent 300 mm: it covers part of the range
    reads = [_f(_e(1.75), oversize=[bd.Oversize(RNG.x + 0.15 + 0.10, 0.0, 0.30)])] + [_f(_e(1.75))] * 3
    assert "oversize_in_range" in _stage(reads, RNG, DEC).clusters[0].flags
    short = [_f(_e(1.75), oversize=[bd.Oversize(RNG.x + 0.15 + 0.10, 0.0, 0.05)])] + [_f(_e(1.75))] * 3
    assert _stage(short, RNG, DEC).status == "candidate"


def test_the_b_median_does_not_depend_on_the_map_axes():
    # three asymmetric votes in one cluster: a per-axis median in rotated axes would mix different votes
    pts = [(1.75, 0.0, 0.0), (1.79, 0.012, 2.0), (1.76, 0.040, -1.0)]
    reads = [_f(_e(x, y, t)) for x, y, t in pts] + [_f()]
    a = _stage(reads, RNG, DEC).clusters[0]
    assert a.votes == 3
    pose = (3.0, -1.0, math.radians(45.0))
    rr = bd.moved(_f(_e(RNG.x, RNG.y)), pose).entries[0]
    rng2 = bd.Range(rr.x, rr.y, rr.yaw, RNG.half_m, RNG.half_deg)
    b = _stage([bd.moved(r, pose) for r in reads], rng2, DEC).clusters[0]
    back = bd.moved(_f(_e(a.x, a.y, math.degrees(a.yaw))), pose).entries[0]
    assert b.votes == 3 and math.hypot(back.x - b.x, back.y - b.y) < 1e-9 and abs(back.yaw - b.yaw) < 1e-9


def test_a_wall_beyond_the_range_does_not_block_b_by_its_extent():
    # a 3 m wall 1.3 m behind the pallet: its circle would reach the range, its cells do not
    wall = tuple((3.07, -1.5 + 0.02 * k) for k in range(151))
    reads = [_f(_e(1.75), oversize=[bd.Oversize(3.07, 0.0, 1.5, wall)])] + [_f(_e(1.75))] * 3
    assert _stage(reads, RNG, DEC).status == "candidate"
    near = tuple((1.88, -1.5 + 0.02 * k) for k in range(151))  # inside the range's far edge (1.90)
    reads = [_f(_e(1.75), oversize=[bd.Oversize(1.88, 0.0, 1.5, near)])] + [_f(_e(1.75))] * 3
    assert "oversize_in_range" in _stage(reads, RNG, DEC).clusters[0].flags


def test_the_vote_counts_against_the_configured_frame_count():
    with pytest.raises(ValueError):
        _stage([_f(_e(1.75))], RNG, DEC)          # 1 frame where 4 are configured
    with pytest.raises(ValueError):
        bd.c_decide([_f(_e(0.80))], B_FACE, WIN, DEC)


def test_c_vote_boundaries_are_exact_thirds():
    dec = dict(DEC, n_c_frames=15)
    ten = [_f(_e(0.80))] * 10 + [_f()] * 5
    assert bd.c_decide(ten, B_FACE, WIN, dec).status == "c_result"          # exactly 2/3
    nine = [_f(_e(0.80))] * 9 + [_f()] * 6
    got = bd.c_decide(nine, B_FACE, WIN, dec)                               # under 2/3: a warning since 10b-3a
    assert got.status == "c_result" and "c_low_votes" in got.flags
    # a second face in the window seen in two or more frames is a competing identity whatever the share (Codex
    # 10b-3a plan check P1-1); the old one-third share no longer lets five such frames through
    two = _f(_e(0.80, -0.06), _e(0.80, 0.06))
    five = [two] * 5 + [_f(_e(0.80, -0.06))] * 10
    assert bd.c_decide(five, B_FACE, WIN, dec).status == "c_ambiguous"


def test_a_rendered_wall_behind_the_pallet_leaves_b_its_candidate():
    from test_bundled_layered_front import CAM, NOISE_K, _spec

    from forklift_core.perception import bundled_pallet as bp
    from tools import scene_rig as R

    spec = _spec()
    pallet = R.place([R.Box(b.centre_m, b.size_m) for b in bp.bundled_boxes(spec)],
                     x_m=1.75 + spec.deck_depth_m / 2, y_m=0.0, yaw_rad=0.0)
    wall = [R.Box((3.12, 0.0, 0.40), (0.10, 3.0, 0.80))]  # its front at 3.07 m
    scenes = [R.render(pallet + wall, camera=CAM, noise_k=NOISE_K, noise_seed=s, min_range_m=0.28) for s in range(2)]
    reads = [bd.read_frame(s, spec, stage="B") for s in scenes]
    assert any(r.oversize for r in reads)  # the wall is an oversize object ...
    assert all(o.cells for r in reads for o in r.oversize)  # ... with its observed cells
    got = _stage(reads, RNG, dict(DEC, n_b_frames=2))
    assert got.status == "candidate", got


# --- C after Codex 10b-3a impl round 1: identity refuses, shortfalls warn, blockage refuses ---------------------------
C_RNG = bd.Range(0.95, 0.0, 0.0, 0.15, 15.0)  # the placement range: B's face at 0.80 has its pallet centre at 0.95


def _u(x, *reasons, y=0.0, blocked=False, evidence_only=False):
    return bd.Entry(x, y, 0.0, "unconfirmed", tuple(reasons), True, x, blocked=blocked, evidence_only=evidence_only)


def _c(reads, dec=DEC, **kw):
    return bd.c_decide(reads, B_FACE, WIN, dec, rng=C_RNG, deck_depth_m=DEPTH, **kw)


def test_c_a_blocked_read_of_the_chosen_face_counts_into_blocked():
    """P1-1: two clean reads and one blocked read of the same face; the blocked one is no vote but is evidence."""
    blocked = bd.Entry(0.80, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 0.80, blocked=True)
    reads = [_f(_e(0.80))] * 4 + [_f(blocked), _f()]
    got = _c(reads)
    assert got.status == "c_result" and got.blocked == 1
    # an evidence-only blocked read counts too
    ev = bd.Entry(0.801, 0.0, 0.0, "unconfirmed", ("fit:x",), False, 0.80, blocked=True, evidence_only=True)
    assert _c([_f(_e(0.80))] * 4 + [_f(ev), _f()]).blocked == 1
    # a blocked read far from the chosen face does not
    far = bd.Entry(0.80, 0.08, 0.0, "unconfirmed", ("opening_blocked",), True, 0.80, blocked=True)
    assert _c([_f(_e(0.80))] * 4 + [_f(far), _f()]).blocked == 0


def test_c_a_persistent_competitor_in_the_placement_range_outside_the_window_is_ambiguous():
    """P1-2: a second face 140 mm from the window centre, its pallet centre inside the range, in every frame."""
    reads = [_f(_e(0.80), _e(0.80, 0.14))] * 6
    assert _c(reads).status == "c_ambiguous"
    # the same competitor in a sixth of the frames (under c_ambiguous_share) is a warning
    few = [_f(_e(0.80), _e(0.80, 0.14))] + [_f(_e(0.80))] * 5
    got = _c(few)
    assert got.status == "c_result" and "c_competitor_seen" in got.flags
    # a face whose pallet centre is outside the range is no competitor
    out = [_f(_e(0.80), _e(0.80, 0.30))] * 6
    assert _c(out).status == "c_result" and "c_competitor_seen" not in _c(out).flags


def test_c_a_second_cluster_inside_the_window_past_the_share_is_ambiguous():
    reads = [_f(_e(0.80, -0.06))] * 3 + [_f(_e(0.80, 0.06))] * 3
    assert _c(reads).status == "c_ambiguous"


@pytest.mark.parametrize("yaws, votes", [
    ((-3.1, -1.8, -0.8, 2.8, 4.5), 9), ((-3.0, -3.0, 0.5, 4.0, 4.0), 6), ((-2.0, -2.0, -2.0, 2.0, 2.0), 9)])
def test_c_one_place_read_turned_two_ways_is_one_pallet_to_look_at_again(yaws, votes):
    """The truck's looks of 2026-12-22 and 23 from 1.4-1.8 m: five turns of one pallet, its place the same to 10 mm, were
    called two pallets, which is a person's to settle."""
    reads = [_f(_e(0.80 + 0.002 * i, 0.001 * i, y)) for i, y in enumerate(yaws) for _ in range(3)]
    got = _c(reads, {**DEC, "n_c_frames": 15})
    assert got.status == "c_result" and got.rivals == () and got.votes == votes
    assert {"c_low_votes"} <= set(got.flags) and "c_competitor_seen" not in got.flags and got.confidence == "low"


@pytest.mark.parametrize("order", [(0, 1, 2), (1, 0, 2), (2, 1, 0)])
def test_c_the_same_pallet_read_turned_still_says_its_openings_are_blocked(order):
    """Codex P1: six clear frames at 0 deg, six blocked at +4 and three at -4; which came first must not settle it."""
    def shut(yaw):
        return bd.Entry(0.80, 0.0, math.radians(yaw), "unconfirmed", ("opening_blocked",), True, 0.80, blocked=True)
    parts = ([_f(_e(0.80))] * 6, [_f(shut(4.0))] * 6, [_f(shut(-4.0))] * 3)
    got = _c([f for i in order for f in parts[i]], {**DEC, "n_c_frames": 15}, openings_apart=True)
    assert got.status == "c_result" and got.blocked == 9 and bd.mostly_blocked(got.blockage)


@pytest.mark.parametrize("order", [(0, 1, 2), (1, 0, 2), (2, 1, 0)])
def test_c_a_failed_fits_evidence_of_a_blocked_opening_counts_however_it_is_turned(order):
    """Codex round 2 P1: six blocked at 0 deg, six clear at +4, three failed fits at +4 that saw the opening blocked."""
    shut = bd.Entry(0.80, 0.0, 0.0, "unconfirmed", ("opening_blocked",), True, 0.80, blocked=True)
    seen = bd.Entry(0.80, 0.0, math.radians(4.0), "unconfirmed", ("material_fill",), False, 0.80, blocked=True,
                    evidence_only=True)
    parts = ([_f(shut)] * 6, [_f(_e(0.80, 0.0, 4.0))] * 6, [_f(seen)] * 3)
    got = _c([f for i in order for f in parts[i]], {**DEC, "n_c_frames": 15}, openings_apart=True)
    assert got.blocked == 9 and bd.mostly_blocked(got.blockage)


@pytest.mark.parametrize("order", [(0, 1, 2), (1, 0, 2), (2, 1, 0)])
def test_c_a_turn_between_two_does_not_hide_the_farther_one(order):
    """Codex round 2 P2: nine frames at 0 deg, three at 1.4 and three at 4.3."""
    parts = ([_f(_e(0.80))] * 9, [_f(_e(0.80, 0.0, 1.4))] * 3, [_f(_e(0.80, 0.0, 4.3))] * 3)
    got = _c([f for i in order for f in parts[i]], {**DEC, "n_c_frames": 15})
    assert got.status == "c_result" and "c_spread_wide" in got.flags and got.spread[2] == pytest.approx(4.3)


@pytest.mark.parametrize("n, wide", [(5, True), (3, True), (2, True), (1, False)])
def test_c_a_turn_read_otherwise_more_than_once_is_a_wide_spread(n, wide):
    """Codex P2: 0 deg against 8 deg, 15 mm aside: looked at again, not gone into on the majority's word."""
    got = _c([_f(_e(0.80))] * (15 - n) + [_f(_e(0.80, 0.015, 8.0))] * n, {**DEC, "n_c_frames": 15})
    assert got.status == "c_result" and got.rivals == () and got.votes == 15 - n
    assert ("c_spread_wide" in got.flags) is wide and got.confidence == ("low" if wide else "high")


@pytest.mark.parametrize("other", [_e(0.80, 0.05, 4.0), _e(0.80, 0.0, 180.0)])
def test_c_another_place_or_a_face_the_other_way_is_still_another_pallet(other):
    reads = [_f(_e(0.80))] * 4 + [_f(other)] * 2
    got = _c(reads)
    assert got.votes in (0, 4) and (got.status == "c_ambiguous" or got.rivals)


def test_c_shortfalls_are_warnings_on_a_unique_link():
    """P2-1: a 12 mm lateral spread, a vote share under 2/3, an unconfirmed pool -- each a low-confidence c_result."""
    wide = [_f(_e(0.80, 0.0)), _f(_e(0.80, 0.012)), _f(_e(0.80, 0.0)), _f(_e(0.80, 0.0)), _f(_e(0.80, 0.0)), _f()]
    got = _c(wide)
    assert got.status == "c_result" and got.confidence == "low" and "c_spread_wide" in got.flags
    assert got.spread[0] == pytest.approx(0.012)
    low = [_f(_e(0.80))] * 3 + [_f()] * 3
    got = _c(low)
    assert got.status == "c_result" and "c_low_votes" in got.flags and got.votes == 3
    unconf = [_f(_u(0.80, "spec_provisional"))] * 6
    got = _c(unconf)
    assert got.status == "c_result" and "c_unconfirmed" in got.flags and got.confidence == "low"
    assert got.reasons == {"spec_provisional": 6}
    # nothing in the window is still unresolved
    assert _c([_f(_e(0.95))] * 6).status == "c_unresolved"


def test_c_a_window_cut_at_the_deadline_counts_the_frames_got():
    reads = [_f(_e(0.80))] * 4
    got = _c(reads, frames_wanted=6)
    assert got.status == "c_result" and "frames_short" in got.flags and got.frames == (4, 6)
    assert got.confidence == "low"


def test_c_a_clean_window_is_high_confidence_without_flags():
    got = _c([_f(_e(0.80))] * 6)
    assert got.status == "c_result" and got.confidence == "high" and got.flags == () and got.frames == (6, 6)


# --- Codex 10b-3a plan check -----------------------------------------------------------------------------------------
def test_c_a_provisional_rival_beside_a_confirmed_face_is_ambiguous():
    """P1-1: rivals are judged whatever their identity; one whose only shortfall is spec_provisional, in two frames."""
    reads = [_f(_e(0.80), _u(0.80, "spec_provisional", y=0.14))] * 2 + [_f(_e(0.80))] * 4
    assert _c(reads).status == "c_ambiguous"


def test_c_a_rival_group_spanning_the_window_edge_counts_once_per_frame():
    """P1-1: a rival at 95 mm (inside) and 105 mm (outside) of the window centre is one group of two frames."""
    reads = [_f(_e(0.80), _e(0.80, 0.095))] + [_f(_e(0.80), _e(0.80, 0.105))] + [_f(_e(0.80))] * 4
    got = _c(reads)
    assert got.status == "c_ambiguous"
    assert sorted(rv.frame for rv in got.rivals) == [0, 1]


def test_c_rivals_are_frozen_for_a_later_correction():
    """P1-2: a rival 160 mm from the range centre is outside at the freeze; moved 20 mm toward it, it is inside."""
    reads = [_f(_e(0.80), _e(0.80, 0.16))] * 2 + [_f(_e(0.80))] * 4
    got = _c(reads)
    assert got.status == "c_result" and sorted(rv.frame for rv in got.rivals) == [0, 1]
    win = bd.Range(*B_FACE, *WIN)
    kw = dict(cluster_m=DEC["c_cluster_m"], cluster_deg=DEC["c_cluster_deg"])
    assert bd.rival_status(got.rivals, win, C_RNG, DEPTH, **kw) is None
    moved_rng = bd.Range(0.95, 0.02, 0.0, 0.15, 15.0)
    assert bd.rival_status(got.rivals, win, moved_rng, DEPTH, **kw) == "c_ambiguous"


def test_c_a_read_with_a_physical_contradiction_never_votes():
    """P1-3: what shows no pallet is observed, not missing: no fallback vote, nothing registrable. A floor off the
    stated one is no such thing (plan 2026-12-21 2.3): the pallet stands where it was read, unconfirmed."""
    assert _c([_f(_u(0.80, "material_fill"))] * 6).status == "c_unresolved"
    got = _c([_f(_u(0.80, "floor_mismatch"))] * 6)
    assert got.status == "c_result" and "c_unconfirmed" in got.flags and got.reasons == {"floor_mismatch": 6}
    assert _c([_f(_u(0.80, "spec_provisional", "c_too_far"))] * 6).status == "c_result"


def test_c_a_blocked_read_near_a_member_counts_though_far_from_the_median():
    """P1-3: votes at 0 and 25 mm (median 12.5 mm... one vote at 25 mm) and a blocked read at 50 mm: 25 mm from that
    member, 37.5 mm or more from the median face."""
    reads = [_f(_e(0.80, 0.0))] * 3 + [_f(_e(0.80, 0.025))] + [_f(_u(0.80, "opening_blocked", y=0.05, blocked=True))]
    reads += [_f()]
    got = _c(reads)
    assert got.status == "c_result" and got.blocked == 1
    assert abs(got.face[1] - 0.05) > 0.03


# --- Codex 10b-3a impl round 2 ---------------------------------------------------------------------------------------
def test_c_an_out_of_range_rival_read_first_does_not_hide_two_in_range():
    """P1: rival reads at 174, 145 and 141 mm in successive frames (range +-150 mm): the 145 and 141 mm ones are two
    frames in the range whatever comes first."""
    for order in ((0.174, 0.145, 0.141), (0.141, 0.145, 0.174), (0.145, 0.174, 0.141)):
        reads = [_f(_e(0.80), _e(0.80, y)) for y in order] + [_f(_e(0.80))] * 3
        assert _c(reads).status == "c_ambiguous", order


def test_c_duplicate_fits_of_one_face_in_a_frame_are_one_face():
    """P2-3: two unconfirmed fits 1 mm apart in every frame are the same face -- the fallback still votes."""
    reads = [_f(_u(0.80, "spec_provisional"), _u(0.801, "spec_provisional", "c_too_far"))] * 6
    got = _c(reads)
    assert got.status == "c_result" and got.ambiguous == 0 and got.reasons == {"spec_provisional": 6}


# --- Codex 10b-3a impl round 3 ---------------------------------------------------------------------------------------
def test_c_fits_that_chain_through_a_middle_one_are_two_faces_in_any_order():
    """P2: fits at 0, 20 and 40 mm in every frame: 0 and 40 disagree past 30 mm whichever fit comes first."""
    for order in ((0.0, 0.02, 0.04), (0.02, 0.0, 0.04), (0.04, 0.02, 0.0)):
        reads = [_f(*(_e(0.80, y) for y in order))] * 6
        assert _c(reads).status == "c_ambiguous", order


# --- Codex 10b-3a impl round 5 ---------------------------------------------------------------------------------------
def test_c_a_tie_of_equal_and_opposite_yaws_is_the_same_vote_in_either_order():
    """P2: two equally scored fits at the same place, 1.4 deg either side of B's face: the same one votes."""
    lo, hi = _e(0.80, 0.0, -1.4), _e(0.80, 0.0, 1.4)
    a = _c([_f(lo, hi)] * 6)
    b = _c([_f(hi, lo)] * 6)
    assert a.status == b.status == "c_result" and a.face == pytest.approx(b.face)
    assert a.face[2] == pytest.approx(math.radians(-1.4))


# --- C's relook window (docs/design/2026-12-22-c-relook-mission-path.md 2.1, 2.5) -----------------------------------
def test_c_relook_window_on_the_centres_reads_what_the_face_window_misses():
    # B's centre 12 cm aside of the true one and 15 deg off (the configured B error): outside +-0.10 m / 10 deg on the
    # face, inside +-0.15 m / 15 deg on the centre (plan 3.2)
    yaw = math.radians(15.0)
    centre = bd.pallet_centre(B_FACE, DEPTH)
    face = (centre[0] - math.cos(yaw) * DEPTH / 2, 0.12 - math.sin(yaw) * DEPTH / 2)
    reads = [_f(_e(face[0], face[1], 15.0))] * 6
    assert bd.c_decide(reads, B_FACE, WIN, DEC).status == "c_unresolved"
    got = bd.c_decide(reads, B_FACE, (0.15, 15.0), DEC, centre_depth_m=DEPTH)
    assert got.status == "c_result" and abs(got.face[1] - face[1]) < 1e-9  # the face is still the face


def test_c_a_read_held_for_not_a_pallet_marks_the_unresolved_window():
    fill = bd.Entry(0.80, 0.0, 0.0, "unconfirmed", ("material_fill",), True, 0.80)
    got = bd.c_decide([_f(fill)] * 6, B_FACE, WIN, DEC)
    assert got.status == "c_unresolved" and got.non_pallet
    assert not bd.c_decide([_f()] * 6, B_FACE, WIN, DEC).non_pallet  # nothing read: a relook may read it
    far = bd.Entry(0.80 + 0.5, 0.0, 0.0, "unconfirmed", ("material_fill",), True, 1.3)
    assert not bd.c_decide([_f(far)] * 6, B_FACE, WIN, DEC).non_pallet  # outside the window: not about this pallet


def test_rivals_are_judged_on_the_same_centre_window():
    yaw = math.radians(15.0)
    face = (bd.pallet_centre(B_FACE, DEPTH)[0] - math.cos(yaw) * DEPTH / 2, 0.12 - math.sin(yaw) * DEPTH / 2, yaw)
    rv = [bd.Rival(face, k) for k in (0, 1)]
    win = bd.Range(*B_FACE, 0.10, 10.0)
    assert bd.rival_status(rv, win, None, None, cluster_m=0.05, cluster_deg=5.0) is None
    centre = bd.Range(*bd.pallet_centre(B_FACE, DEPTH), 0.15, 15.0)
    assert bd.rival_status(rv, centre, None, None, cluster_m=0.05, cluster_deg=5.0,
                           centre_depth_m=DEPTH) == "c_ambiguous"


def test_on_the_centre_window_ties_and_rivals_are_judged_centre_to_centre():
    """Codex c-relook impl round 1 P2-1, P2-2: a face 0.13 m behind B's with a same-frame fit 0.02 m nearer, and a
    rival 0.24 m behind -- the vote is the nearer centre to B's, the rival out of the centre window is no rival."""
    near = _e(B_FACE[0] + 0.11, 0.0, 0.0)
    far = _e(B_FACE[0] + 0.13, 0.0, 0.0)
    rival = _e(B_FACE[0] + 0.24, 0.0, 0.0)
    reads = [_f(near, far)] * 3 + [_f(rival)] * 3
    got = bd.c_decide(reads, B_FACE, (0.15, 15.0), DEC, centre_depth_m=DEPTH)
    assert got.status == "c_result" and abs(got.face[0] - near.x) < 1e-9, got


# --- the place apart from the openings (docs/plans/2026-12-23-c-near-read.md 4) -------------------------------------
def _said(*reasons, x=0.80, blocked=False):
    return bd.Entry(x, 0.0, 0.0, "unconfirmed" if reasons else "confirmed_shape", reasons, True, x, blocked=blocked)


@pytest.mark.parametrize("why", ["b_openings_unverified", "opening_unobserved", "lane_unobserved", "opening_blocked"])
def test_what_is_said_of_the_openings_does_not_unsettle_the_place(why):
    reads = [_f(_said(why, blocked=why == "opening_blocked"))] * 6
    was, got = bd.c_decide(reads, B_FACE, WIN, DEC), bd.c_decide(reads, B_FACE, WIN, DEC, openings_apart=True)
    assert was.status == ("c_unresolved" if why == "opening_blocked" else "c_result")
    assert was.status == "c_unresolved" or "c_unconfirmed" in was.flags
    assert got.status == "c_result" and got.votes == 6 and got.confidence == "high" and "c_unconfirmed" not in got.flags
    assert bd.mostly_blocked(got.blockage) is (why == "opening_blocked")
    assert ("openings_unseen" in got.flags) is (why in ("opening_unobserved", "lane_unobserved"))


def test_what_is_said_of_the_place_still_does():
    for why in ("floor_mismatch", "c_too_far", "exterior_unobserved"):
        got = bd.c_decide([_f(_said(why, "b_openings_unverified"))] * 6, B_FACE, WIN, DEC, openings_apart=True)
        assert got.status == "c_result" and "c_unconfirmed" in got.flags and got.confidence == "low"
    got = bd.c_decide([_f(_said("material_fill"))] * 6, B_FACE, WIN, DEC, openings_apart=True)
    assert got.status == "c_unresolved" and got.non_pallet
    three = [_f(_said("b_openings_unverified"))] * 3 + [_f()] * 3
    assert "c_low_votes" in bd.c_decide(three, B_FACE, WIN, DEC, openings_apart=True).flags


def _legs(*more, x=0.80, blocked=False):
    return bd.Entry(x, 0.0, 0.0, "unconfirmed", ("setback_mismatch", *more), True, x, blocked=blocked, evidence_only=True)


def test_reads_that_doubt_the_legs_depth_alone_place_the_pallet():
    """The truck's looks of 2026-12-23 evening (docs/validation/2026-12-25-operating-near-read.md): 9-12 of 12 frames
    say only that and one or none is sure -- the round tool went in on them, the operating run called a person."""
    sure = _f(_said("b_openings_unverified", x=0.803))
    for reads in ([_f(_legs("b_openings_unverified"))] * 5 + [sure], [_f(_legs())] * 3 + [_f()] * 3):
        got = bd.c_decide(reads, B_FACE, WIN, DEC, openings_apart=True)
        assert got.status == "c_result" and got.confidence == "high" and got.flags == ("c_legs_unseen",), got
        assert abs(got.face[0] - 0.80) < 1e-3
        assert bd.c_decide(reads, B_FACE, WIN, DEC).status != "c_result" or "c_low_votes" in bd.c_decide(
            reads, B_FACE, WIN, DEC).flags  # a run without the near look: as it was


def test_the_legs_doubt_does_not_stand_in_for_anything_else():
    few = [_f(_legs())] * 2 + [_f()] * 4
    assert bd.c_decide(few, B_FACE, WIN, DEC, openings_apart=True).status == "c_unresolved"
    for why in ("material_fill", "floor_mismatch", "exterior"):
        got = bd.c_decide([_f(_legs(why))] * 6, B_FACE, WIN, DEC, openings_apart=True)
        assert got.status == "c_unresolved", why
    # two sure reads say where it is: the doubtful ones add nothing
    got = bd.c_decide([_f(_said("b_openings_unverified"))] * 5 + [_f(_legs(x=0.86))], B_FACE, WIN, DEC, openings_apart=True)
    assert got.votes == 5 and "c_legs_unseen" not in got.flags
    # a frame that also sees the openings blocked, or not at all, fills no half (the round tool counts neither)
    for more in (_legs("opening_blocked", blocked=True), _legs("lane_unobserved")):
        got = bd.c_decide([_f(_legs())] * 2 + [_f(more)] + [_f()] * 3, B_FACE, WIN, DEC, openings_apart=True)
        assert got.status == "c_unresolved", got


def test_two_places_seen_that_way_are_two():
    """20 mm to either side, 40 mm apart: which of the two is the pallet is not known."""
    left, right = (bd.Entry(0.80, y, 0.0, "unconfirmed", ("setback_mismatch",), True, 0.80, evidence_only=True)
                   for y in (-0.02, 0.02))
    got = bd.c_decide([_f(left)] * 3 + [_f(right)] * 3, B_FACE, WIN, DEC, openings_apart=True)
    assert got.status != "c_result" or got.rivals, got
    if got.status == "c_result":
        win = bd.Range(*B_FACE, *WIN)
        assert bd.rival_status(got.rivals, win, None, None, cluster_m=DEC["c_cluster_m"],
                               cluster_deg=DEC["c_cluster_deg"]) == "c_ambiguous"


def test_reads_unsure_of_the_floor_do_not_stand_before_them():
    reads = [_f(_said("floor_mismatch"))] * 2 + [_f(_legs())] * 4
    got = bd.c_decide(reads, B_FACE, WIN, DEC, openings_apart=True)
    assert got.status == "c_result" and got.votes == 4 and got.flags == ("c_legs_unseen",), got


def test_openings_unseen_in_a_few_frames_are_no_warning():
    reads = [_f(_said("opening_unobserved"))] * 2 + [_f(_said("b_openings_unverified"))] * 4
    got = bd.c_decide(reads, B_FACE, WIN, DEC, openings_apart=True)
    assert got.votes == 6 and "openings_unseen" not in got.flags
