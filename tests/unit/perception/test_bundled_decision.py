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


def test_c_spread_beyond_the_limits_is_unresolved():
    reads = [_f(_e(0.80, 0.0)), _f(_e(0.80, 0.012)), _f(_e(0.80, 0.024)), _f(_e(0.80, 0.0)), _f(_e(0.80, 0.0)), _f()]
    assert bd.c_decide(reads, B_FACE, WIN, DEC).status == "c_unresolved"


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
    two = _f(_e(0.80, -0.06), _e(0.80, 0.06))
    five = [two] * 5 + [_f(_e(0.80, -0.06))] * 10
    assert bd.c_decide(five, B_FACE, WIN, dec).status == "c_result"        # exactly 1/3 ambiguous is not over
    six = [two] * 6 + [_f(_e(0.80, -0.06))] * 9
    assert bd.c_decide(six, B_FACE, WIN, dec).status == "c_ambiguous"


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
