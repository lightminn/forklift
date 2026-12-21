"""Plan docs/plans/2026-12-05-recognition-attempt.md 1 and 3 (test_bundled_decision): the strict pass unchanged, a
low-confidence pass when it gives nothing, ranking, flags, members and the registration blockage. Reads by hand."""
import math

import pytest

from forklift_core.perception import bundled_decision as bd

DEC = {"n_b_frames": 4, "b_cluster_m": 0.05, "b_cluster_deg": 5.0, "b_vote_share": 0.5, "n_c_frames": 6,
       "c_cluster_m": 0.03, "c_cluster_deg": 3.0, "c_vote_share": 0.6667, "c_spread_lateral_m": 0.010,
       "c_spread_along_m": 0.015, "c_spread_deg": 1.5, "c_ambiguous_share": 0.3333, "c_search_half_m": 0.10,
       "c_search_half_deg": 10.0, "range_half_m": 0.15, "range_half_deg": 15.0, "b_distance_min_m": 1.5,
       "b_distance_max_m": 2.0}
DEPTH = 0.30
RNG = bd.Range(1.90, 0.0, 0.0, 0.15, 15.0)


def _stage(reads, dec=DEC, rng=RNG, **kw):
    return bd.range_stage(reads, rng, dec, deck_depth_m=DEPTH, **kw)


def _e(x, y=0.0, yaw_deg=0.0, *, reasons=(), dist=None, through=True, blocked=False, evidence_only=False):
    ok = not reasons
    return bd.Entry(x, y, math.radians(yaw_deg), "confirmed_shape" if ok else "unconfirmed", tuple(reasons), through,
                    x if dist is None else dist, blocked=blocked, evidence_only=evidence_only)


def _f(*entries, oversize=(), counts=None):
    return bd.FrameRead(tuple(entries), tuple(oversize), dict(counts or {}))


# --- the strict pass stays -------------------------------------------------------------------------------------------
def test_the_strict_candidate_is_unchanged_and_high_confidence():
    reads = [_f(_e(1.75)), _f(_e(1.76, 0.01)), _f(_e(1.74, -0.01)), _f()]
    got = _stage(reads)
    assert got.status == "candidate"
    c = got.clusters[0]
    assert (c.votes, round(c.x, 6), round(c.y, 6)) == (3, 1.75, 0.0)
    assert c.confidence == "high" and c.flags == () and c.registrable and c.suggested and c.rank == 0


# --- the low-confidence pass -----------------------------------------------------------------------------------------
@pytest.mark.parametrize("reads, flag", [
    ([_f(_e(1.75, reasons=("material_fill",)))] * 4, "unconfirmed"),
    ([_f(_e(1.75, reasons=("opening_unobserved",)))] * 4, "opening_unobserved"),
    ([_f(_e(1.62, dist=1.45))] * 4, "distance"),
    ([_f(_e(1.75)), _f(), _f(), _f()], "vote_short"),
    ([_f(_e(1.75, reasons=("spec_provisional",)))] * 4, "spec_provisional"),
])
def test_a_missed_accuracy_rule_is_a_low_confidence_candidate_with_its_flag(reads, flag):
    got = _stage(reads)
    assert got.status == "low_confidence", got
    c = got.clusters[0]
    assert c.confidence == "low" and flag in c.flags and c.registrable, c


def test_spec_only_counts_as_shape_evidence_but_an_unconfirmed_one_does_not():
    spec_only = [_f(_e(1.75, 0.10, reasons=("spec_provisional",)), _e(1.75, -0.02, reasons=("material_fill",)))] * 4
    got = _stage(spec_only)
    assert got.status == "low_confidence" and len(got.clusters) == 2
    first = got.clusters[0]
    # the spec-only cluster ranks first by shape evidence although the other is nearer the range centre
    assert first.shape and abs(first.y - 0.10) < 1e-9 and not got.clusters[1].shape


@pytest.mark.parametrize("y, yaw, gate", [(0.30, 0.0, "outside_recognition_range"), (0.0, 180.0, "face_direction")])
def test_outside_and_face_direction_are_candidates_shown_but_not_registrable(y, yaw, gate):
    got = _stage([_f(_e(1.75, y, yaw))] * 4)
    assert got.status == "low_confidence"
    c = got.clusters[0]
    assert gate in c.flags and not c.registrable and not c.suggested


def test_no_entry_is_none_and_oversize_alone_is_counted_not_a_candidate():
    assert _stage([_f()] * 4).status == "none"
    big = bd.Oversize(1.80, 0.05, 0.4)
    got = _stage([_f(oversize=[big])] + [_f()] * 3)
    assert got.status == "none" and got.counts.get("oversize") == 1 and got.clusters == ()


def test_an_oversize_in_the_range_sends_the_strict_to_the_low_pass():
    reads = [_f(_e(1.75), oversize=[bd.Oversize(1.80, 0.05, 0.4)])] + [_f(_e(1.75))] * 3
    got = _stage(reads)
    assert got.status == "low_confidence" and got.counts["oversize"] == 1 and got.counts["oversize_in_range"] == 1
    assert "oversize_in_range" in got.clusters[0].flags and got.clusters[0].registrable


def test_several_are_ranked_by_the_pallet_centre_distance_and_the_first_registrable_is_suggested():
    reads = [_f(_e(1.75, 0.08), _e(1.75, -0.02))] * 4
    got = _stage(reads)
    assert got.status == "several"
    a, b = got.clusters
    assert abs(a.y + 0.02) < 1e-9 and a.rank == 0 and a.suggested and not b.suggested and b.rank == 1


def test_a_frames_confirmed_entry_is_kept_over_its_unconfirmed_one():
    # one cluster, every frame has a confirmed and an unconfirmed entry 2 cm apart; the low pass keeps the confirmed
    reads = [_f(_e(1.77, reasons=("material_fill",)), _e(1.75))] * 2 + [_f(), _f()]
    got = _stage(reads, dict(DEC, b_vote_share=0.75))
    assert got.status == "low_confidence"
    c = got.clusters[0]
    assert c.votes == 2 and abs(c.x - 1.75) < 1e-9 and "unconfirmed" not in c.flags


def test_a_cluster_with_confirmed_votes_takes_its_pose_from_them():
    reads = [_f(_e(1.75))] + [_f(_e(1.78, reasons=("material_fill",)))] * 3
    got = _stage(reads, dict(DEC, b_vote_share=0.75))
    c = got.clusters[0]
    assert got.status == "low_confidence" and c.votes == 4 and abs(c.x - 1.75) < 1e-9


def test_the_yaw_median_is_taken_around_the_first_vote():
    reads = [_f(_e(1.75, 0.0, 179.0)), _f(_e(1.75, 0.0, -179.0)), _f(_e(1.75, 0.0, 179.5)), _f()]
    got = _stage(reads)
    c = got.clusters[0]
    assert abs(abs(math.degrees(c.yaw)) - 179.5) < 1e-6, math.degrees(c.yaw)


# --- members and the registration blockage ---------------------------------------------------------------------------
def test_a_blocked_member_outvoted_by_confirmed_ones_warns_and_hands_over_unverified():
    """Plan 2026-12-07 B openings unverified (lead (i-b)): B covers the approach only, so a member's blockage is the
    warning b_opening_blocked, not a gate; the cluster then hands over openings_through False (Codex plan round 2 P1:
    nine confirmed votes and one blocked member must not hand C a verified opening)."""
    dec = dict(DEC, n_b_frames=10)
    reads = [_f(_e(1.75, 0.0))] + [_f(_e(1.75, -0.04))] * 8 + [_f(_e(1.75, 0.04, reasons=("opening_blocked",),
                                                                 blocked=True))]
    got = _stage(reads, dec)
    assert got.status == "candidate"
    c = got.clusters[0]
    assert abs(c.y + 0.04) < 1e-9 and c.blocked == 1 and c.registrable and c.suggested
    assert {"b_opening_blocked", "b_openings_unverified"} <= set(c.flags) and "opening_blocked" not in c.flags
    assert not c.openings_through and c.confidence == "high"


def test_a_b_cluster_whose_votes_were_not_seen_through_is_registrable_and_says_so():
    reads = [_f(_e(1.75, reasons=("opening_not_through",), through=False))] * 4
    c = _stage(reads).clusters[0]
    assert c.registrable and not c.openings_through and "b_openings_unverified" in c.flags
    clean = _stage([_f(_e(1.75))] * 4).clusters[0]
    assert clean.openings_through and clean.flags == ()


def test_outside_the_range_and_the_wrong_direction_still_refuse_b():
    far = _stage([_f(_e(1.75, 0.40, reasons=("opening_not_through",), through=False))] * 4)
    assert all(not c.registrable for c in far.clusters)


def test_the_blocked_member_flags_the_low_confidence_cluster_too():
    reads = [_f(_e(1.75, reasons=("material_fill",)))] * 3 + [_f(_e(1.76, reasons=("material_fill",), blocked=True))]
    c = _stage(reads).clusters[0]
    assert "b_opening_blocked" in c.flags and c.blocked == 1 and c.registrable and not c.openings_through


def test_an_evidence_only_read_never_votes_but_flags_its_neighbours():
    ev_only = _e(1.76, reasons=("deck_span_long",), blocked=True, evidence_only=True)
    reads = [_f(_e(1.75))] * 3 + [_f(ev_only)]
    got = _stage(reads)
    assert got.status == "candidate" and got.clusters[0].votes == 3 and got.clusters[0].blocked == 1
    alone = _stage([_f(ev_only)] * 4)
    assert alone.status == "none" and alone.clusters == ()


def test_fit_failures_are_counted_never_candidates():
    reads = [_f(counts={"fit:deck_scale": 1})] * 4
    got = _stage(reads)
    assert got.status == "none" and got.counts["fit:deck_scale"] == 4


@pytest.mark.parametrize("y, registrable", [(0.14, True), (0.18, False)])
def test_a_cluster_straddling_the_range_edge_is_judged_on_its_pose(y, registrable):
    # votes either side of the edge (0.15): the representative pose decides, the outside votes are counted
    reads = [_f(_e(1.75, y - 0.02))] * 2 + [_f(_e(1.75, y + 0.02))] * 2
    got = _stage(reads, dict(DEC, b_cluster_m=0.05))
    c = got.clusters[0]
    assert c.registrable is registrable, c
    assert dict(c.range_votes)["outside_recognition_range"] >= 1


def test_the_actual_frame_count_is_the_denominator():
    dec = dict(DEC, n_b_frames=10)
    reads = [_f(_e(1.75))] * 5 + [_f()] * 4
    got = _stage(reads, dec, frames_wanted=10)
    c = got.clusters[0]
    assert got.status == "low_confidence" and "frames_short" in c.flags and "vote_short" not in c.flags
    assert got.frames == (9, 10)


# --- read_frame: fit failures and evidence-only entries --------------------------------------------------------------
def test_read_frame_counts_a_failed_fit_and_keeps_its_blocked_evidence(monkeypatch):
    """A ``deck_span_long`` read with a finite pose and a dense blockage is counted and kept as an evidence-only entry
    (blocked); it then flags the strict candidate of the other frames. A failed fit without a pose is only counted."""
    from types import SimpleNamespace

    from forklift_core.perception import bundled_recognition as br
    from forklift_core.perception import geometric_proposals as G
    from forklift_core.perception import instance_fit

    dense = {"openings": [{"observed": 6, "blocked": 0.6, "lane": [], "blocked_cluster": 5}]}
    cands = [
        br.BundledCandidate("p1", "B", "unconfirmed", ("deck_span_long",), ("deck_span_long",),
                            br.LayeredFront(False, "deck_span_long", 0.0, (1.76, 0.0)), dense),
        br.BundledCandidate("p2", "B", "unconfirmed", ("deck_scale",), ("deck_scale",),
                            br.LayeredFront(False, "deck_scale"), None),
    ]
    monkeypatch.setattr(G, "propose", lambda *a, **k: SimpleNamespace(proposals=(), failures=()))
    monkeypatch.setattr(bd, "bundled_candidates", lambda *a, **k: cands)
    monkeypatch.setattr(instance_fit, "camera_xyz", lambda scene: (0.0, 0.0, 0.5))
    r = bd.read_frame(object(), object(), stage="B", params=br.BundledParams(floor_refit=False))
    assert r.counts == {"fit:deck_span_long": 1, "fit:deck_scale": 1}
    (e,) = r.entries
    assert e.evidence_only and e.blocked and abs(e.x - 1.76) < 1e-9
    got = _stage([_f(_e(1.75))] * 9 + [r], dict(DEC, n_b_frames=10))
    c = got.clusters[0]
    assert got.status == "candidate" and c.votes == 9 and c.blocked == 1 and c.registrable
    assert "b_opening_blocked" in c.flags and not c.openings_through
    assert got.counts["fit:deck_scale"] == 1 and got.counts["evidence_only"] == 1


def test_an_entry_the_one_vote_rule_dropped_still_links_its_neighbours_blockage():
    """Codex bundle-3 impl round 1 P1: frame 0 holds 0 and +40 mm (the +40 dropped by one vote per frame); a blocked
    entry at +80 mm in frame 2 is 40 mm from the dropped one, so it is a member: its blockage warns and the cluster
    hands over unverified (plan 2026-12-07)."""
    reads = [_f(_e(1.75, 0.0), _e(1.75, 0.04)), _f(_e(1.75, 0.0)),
             _f(_e(1.75, 0.08, reasons=("opening_blocked",), blocked=True)), _f()]
    got = _stage(reads)
    c = got.clusters[0]
    assert c.blocked == 1 and "b_opening_blocked" in c.flags and c.registrable and not c.openings_through
    assert dict(c.reasons)["blocked"] == 1 and c.members == 4


@pytest.mark.parametrize("strict", [True, False])
def test_a_neighbours_blockage_does_not_cross_an_evidence_entry(strict):
    """Codex bundle-3 impl round 2 P2-2: candidates at 0 and +90 mm, a weak entry at +45 mm, the second one's blocked
    evidence at +120 mm -- only the second carries the blockage (and hands over unverified)."""
    reason = () if strict else ("material_fill",)
    a = [_e(1.75, 0.0, reasons=reason), _e(1.75, 0.09, reasons=reason)]
    reads = [_f(*a, _e(1.75, 0.045, reasons=("material_fill",))), _f(*a),
             _f(*a, _e(1.75, 0.12, reasons=("opening_blocked",), blocked=True)), _f(*a)]
    got = _stage(reads)
    assert got.status == ("several" if strict else "low_confidence"), got
    by_y = {round(c.y, 3): c for c in got.clusters}
    assert by_y[0.0].blocked == 0 and by_y[0.0].registrable and by_y[0.0].suggested
    assert by_y[0.0].openings_through
    assert by_y[0.09].blocked == 1 and by_y[0.09].registrable and not by_y[0.09].openings_through
    assert "b_opening_blocked" in by_y[0.09].flags and "b_opening_blocked" not in by_y[0.0].flags


def test_every_reads_own_reasons_are_counted():
    reads = [_f(_e(1.75), _e(1.75, 0.12, reasons=("material_fill",)))] * 4
    got = _stage(reads)
    assert got.status == "candidate" and got.counts["reason:material_fill"] == 4
