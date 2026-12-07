"""Plan docs/plans/2026-12-05-recognition-attempt.md 1 (the judge_evidence row): a registration blockage computed from
the same evidence as ``judge_evidence``, independently of any unobserved reason. ``judge_evidence`` itself is unchanged
(its own tests stand); these evidence dicts are made by hand."""
from forklift_core.perception import bundled_recognition as br
from forklift_core.perception.bundled_pallet import BundledPalletSpec  # noqa: F401  (the evidence's owner)

P = br.BundledParams()
N_LANE = 8


def _lane(expect=8, used=8, blocked=0):
    return [(expect, used, blocked, 4, 2)] * N_LANE


def _opening(observed=60, blocked=0.0, lane=None, cluster=0):
    return {"observed": observed, "blocked": blocked, "lane": lane if lane is not None else _lane(),
            "blocked_cluster": cluster, "through_px": 10, "through_cover": 1.0, "through_depth_m": 0.3}


def _ev(right, left):
    return {"material_fill": 1.0, "seen_through": 0.0, "openings": [right, left],
            "exterior": [{"observed": 20, "share": 0.0}] * 2, "floor_height_m": 0.0, "floor_tilt_deg": 0.0}


def test_clear_openings_are_not_blocked():
    assert not br.registration_blocked(_ev(_opening(), _opening()), P)


def test_no_evidence_is_not_blocked():
    assert not br.registration_blocked(None, P)


def test_an_unobserved_pocket_does_not_hide_a_dense_blockage_in_the_other():
    ev = _ev(_opening(cluster=P.lane_blocked_cluster), _opening(observed=3, lane=_lane(8, 0, 0)))
    assert br.registration_blocked(ev, P)


def test_six_returns_with_four_in_one_block_are_blocked_however_few_rays():
    ev = _ev(_opening(observed=6, blocked=4 / 6, lane=_lane(1, 1, 1), cluster=4), _opening())
    assert br.registration_blocked(ev, P)


def test_a_dropout_lane_does_not_hide_the_other_lanes_dense_blockage():
    ev = _ev(_opening(lane=_lane(8, 0, 0)), _opening(cluster=5))
    assert br.registration_blocked(ev, P)


def test_one_stray_blocked_return_in_a_thin_bin_is_not_a_blockage():
    # a lane bin with one of four expected rays, that one blocked: today's opening_blocked reason, not a blockage
    lane = [(4, 1, 1, 4, 2)] + [(8, 8, 0, 4, 2)] * (N_LANE - 1)
    ev = _ev(_opening(observed=60, blocked=1 / 60, lane=lane, cluster=1), _opening())
    assert br.registration_blocked(ev, P) is False
    reasons, _, _ = br.judge_evidence("B", br.LayeredFront(True, None, 0.0, (1.0, 0.0), floor=(0, 0, 0)), ev,
                                      _spec_measured(), P)
    assert "opening_blocked" in reasons


def test_the_share_rules_apply_with_enough_samples():
    # an opening share over the bar with enough rays, and a lane bin over its share with enough rays
    assert br.registration_blocked(_ev(_opening(blocked=0.2), _opening()), P)
    lane = [(8, 8, 3, 4, 2)] + [(8, 8, 0, 4, 2)] * (N_LANE - 1)
    assert br.registration_blocked(_ev(_opening(lane=lane), _opening()), P)
    # the opening share with too few rays does not decide
    assert not br.registration_blocked(_ev(_opening(observed=10, blocked=0.5, lane=_lane(1, 1, 0)), _opening()), P)


def _spec_measured():
    from test_bundled_layered_front import _spec

    return _spec()


def _rule_from_record(op):
    """``registration_blocked`` read back from one opening's ``opening_blockage`` record (design 6.5)."""
    observed, share, cluster, lanes = op
    return (cluster >= P.lane_blocked_cluster
            or (observed >= P.opening_min_pixels and share is not None and share > P.opening_blocked_max)
            or any(u >= P.lane_bin_min_px and b > P.lane_blocked_max * u for u, b in lanes))


def test_the_blockage_record_keeps_what_the_gate_read():
    """Design 6.5 (user 2026-12-07, Codex review P2): the record is full precision -- 201 / 2009 is past 0.10 and
    refuses, a rounded 0.1000 would not show it -- an opening with no ray records None (strict JSON), and the gate's
    verdict follows from the recorded numbers alone."""
    import json

    just_past = _ev(_opening(observed=2009, blocked=201 / 2009), _opening())
    unseen = _ev(_opening(observed=0, blocked=float("nan"), lane=_lane(8, 0, 0)), _opening())
    lane_hit = _ev(_opening(lane=[(8, 8, 3, 4, 2)] + _lane()[1:]), _opening())
    dense = _ev(_opening(cluster=P.lane_blocked_cluster), _opening())
    for ev in (just_past, unseen, lane_hit, dense, _ev(_opening(), _opening())):
        rec = br.opening_blockage(ev)
        assert len(rec) == 2 and all(len(op[3]) == N_LANE for op in rec)
        assert any(_rule_from_record(op) for op in rec) == br.registration_blocked(ev, P)
        json.dumps(rec, allow_nan=False)
    assert br.opening_blockage(just_past)[0][1] == 201 / 2009 > P.opening_blocked_max
    assert br.opening_blockage(unseen)[0][1] is None
    assert br.opening_blockage(None) == ()
