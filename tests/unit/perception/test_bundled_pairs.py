"""Plan 2026-12-07 B openings unverified, section 3 (c): synthetic B -> C pairs on the registration path. B's frames go
through the worker (``recognition_worker.compute`` -> ``range_stage``) and its gate; a registrable B hands its face and
``openings_through`` over as the live handoff does, and C's frames go through the worker under that handoff
(``c_decide``, the range check, ``c_gate``). An insertion registration is a ``c_result`` C with no blocked member.

Since B no longer gates on the openings, the stands with a blocking plate register the approach (with the warnings)
and the refusal is C's. The residual risks the lead accepted are asserted as they are, so a change shows: a full-width
170 mm plate passes C at 0.5 m (C at 0.8 m refuses it), a bar at the blades' height 170 mm in passes C at both
distances (lead decision 2026-12-07 (i-b), (가)); since C judges the blades' way (plan 2026-12-21 2.2) a full-width
plate 120 mm in passes at 0.5 m and the narrow 170 mm plate at both distances. C insertion here is ``c_gate`` and
the adoption's blade-way judgement together."""
import functools
import json

import pytest

from forklift_core.live import recognition_worker as rw
from forklift_core.live.stop_window import StopId
from forklift_core.perception import bundled_decision as bd
from forklift_core.perception import bundled_pallet as bp
from forklift_core.perception.bundled_recognition import BundledParams
from test_bundled_evidence import _stand, _stand_boxes
from test_bundled_layered_front import CAM, NOISE_K, _scene, _spec
from tools import scene_rig as R

REAR = 0.34
B_X = 1.6
DEC = {"n_b_frames": 3, "b_cluster_m": 0.05, "b_cluster_deg": 5.0, "b_vote_share": 0.5, "n_c_frames": 3,
       "c_cluster_m": 0.03, "c_cluster_deg": 3.0, "c_vote_share": 0.6667, "c_spread_lateral_m": 0.010,
       "c_spread_along_m": 0.015, "c_spread_deg": 1.5, "c_ambiguous_share": 0.3333, "c_search_half_m": 0.10,
       "c_search_half_deg": 10.0, "range_half_m": 0.15, "range_half_deg": 15.0, "b_distance_min_m": 1.5,
       "b_distance_max_m": 2.0}
SPEC = _spec()


def _frozen(stage, frames, face_x, handoff=None):
    """base_link at the odom origin (rear axle REAR behind), so a face in base_link is its face in odom."""
    return rw.Frozen(stage=stage, pallet_id="P1", stop_id=StopId("s", 3, (1, 0)), frames=tuple(frames), t_first_ns=10,
                     t_last_ns=20, token=("cam", 5), odom_rear=(-REAR, 0.0, 0.0), rear_offset_m=REAR,
                     correction=(0.0, 0.0, 0.0), reloc_key=(1, 0), mount_record="m1", spec=SPEC, spec_hash="sh",
                     config_hash="ch", range_map=bd.Range(face_x + SPEC.deck_depth_m / 2, 0.0, 0.0, 0.15, 15.0),
                     range_revision=4, decision=DEC, params=None, handoff=handoff, deck_depth_m=SPEC.deck_depth_m,
                     start_ref_odom=(-REAR, 0.0, 0.0))


def _bar(depth):
    """Codex rounds 6 P1-1 / 7 P1's bar: 55 mm wide, 10 mm tall, 35-45 mm up, ``depth`` behind the deck's front edge at
    the right blade."""
    def make(x, seed):
        from tools.bundled_scenes import INTRINSICS_848
        boxes = _stand_boxes(setback=0.0125, x=x) + [R.Box((x + depth + 0.005, -0.095, 0.040), (0.01, 0.055, 0.010))]
        return R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28,
                        intrinsics=INTRINSICS_848)
    return make


def _mixed(kind):
    """tools/bundled_scenes.py's BX: the pallet with a flat-front stand 0.60 m beside it (``beside``), or with a box
    25 cm ahead of its face covering one half (``hidden``)."""
    def make(x, seed):
        boxes = R.place([R.Box(b.centre_m, b.size_m) for b in bp.bundled_boxes(SPEC)],
                        x_m=x + SPEC.deck_depth_m / 2, y_m=0.0, yaw_rad=0.0)
        if kind == "beside":
            boxes += [R.Box((b.centre_m[0], b.centre_m[1] + 0.60, b.centre_m[2]), b.size_m)
                      for b in _stand_boxes(setback=0.0, x=x)]
        else:
            boxes.append(R.Box((x - 0.25, 0.12, 0.15), (0.10, 0.25, 0.30)))
        return R.render(boxes, camera=CAM, noise_k=NOISE_K, noise_seed=seed, min_range_m=0.28)
    return make


CASES = {
    "pallet": lambda x, s: _scene(SPEC, face_x=x, seed=s),
    "plate30": lambda x, s: _stand(setback=0.0125, plate=0.03, x=x, seed=s),
    "plate60": lambda x, s: _stand(setback=0.0125, plate=0.06, x=x, seed=s),
    "plate120": lambda x, s: _stand(setback=0.0125, plate=0.12, x=x, seed=s),
    "plate170": lambda x, s: _stand(setback=0.0125, plate=0.17, x=x, seed=s),
    "narrow170": lambda x, s: _stand(setback=0.0125, plate=0.17, plate_width=0.018, x=x, seed=s),
    "bar50": _bar(0.05),
    "bar170": _bar(0.17),
    "beside": _mixed("beside"),
    "hidden": _mixed("hidden"),
}
STANDS = ["plate30", "plate60", "plate120", "plate170", "narrow170", "bar50", "bar170"]


@functools.lru_cache(maxsize=None)
def _b(case):
    res = rw.compute(_frozen("B", [CASES[case](B_X, s) for s in range(3)], B_X))
    return res, [c for c in res.candidates if rw.b_gate(c, res, (0.0, 0.0, 0.0)) is None]


def _c(case, c_x):
    """C at ``c_x`` on the handoff of B's one registrable row: (C result, inserts?)."""
    _, ok = _b(case)
    (b,) = ok
    hand = rw.Handoff(b_face_base=(b.face_odom[0] - (B_X - c_x), b.face_odom[1], b.face_odom[2]),
                      b_openings_through=b.openings_through, parent_serial=1)
    res = rw.compute(_frozen("C", [CASES[case](c_x, s + 10) for s in range(3)], c_x, hand))
    inserts = res.status == "c_result" and all(rw.c_gate(k) is None and _way_clear(k, c_x) for k in res.candidates)
    return res, inserts


def _way_clear(k, c_x):
    """The adoption's blade-way judgement (plan 2026-12-21 2.2) on a straight insert: the tips 2 cm short of the face
    at the stand, carried to the insert's depth."""
    from forklift_core.live.fork_trial import NOMINAL_REAL_FORK
    from forklift_core.perception import blade_way as bw

    tip = REAR + c_x - 0.02  # in the rear axle's frame, the rear axle at -REAR
    rears = [(-REAR, 0.0, 0.0), (-REAR + 0.02 + 0.33, 0.0, 0.0)]
    return bw.judge(bw.in_the_way(list(k.low), rears, blades=NOMINAL_REAL_FORK["blades"], tip_m=tip), seen=k.low_seen)["why"] \
        is None


def test_the_pallet_registers_b_verified_and_c_inserts_high():
    res, ok = _b("pallet")
    assert res.status == "candidate" and len(ok) == 1 and ok[0].openings_through and ok[0].flags == ()
    for c_x in (0.5, 0.8):
        c, inserts = _c("pallet", c_x)
        assert inserts and c.candidates[0].confidence == "high" and c.candidates[0].openings_through


@pytest.mark.parametrize("case", STANDS)
def test_a_blocked_stand_registers_the_approach_with_the_warnings(case):
    """B covers the approach only: every stand here is a registrable, low-confidence B row that hands over unverified
    (the refusal is C's, below)."""
    res, ok = _b(case)
    assert res.status == "low_confidence" and len(ok) == 1, (res.status, [c.flags for c in res.candidates])
    assert not ok[0].openings_through and {"b_opening_blocked", "b_openings_unverified"} <= set(ok[0].flags)


@pytest.mark.parametrize("case", ["plate30", "plate60", "bar50"])
@pytest.mark.parametrize("c_x", [0.5, 0.8])
def test_c_refuses_the_insertion_where_it_sees_the_blockage(case, c_x):
    c, inserts = _c(case, c_x)
    assert not inserts, (c.status, [k.flags for k in c.candidates])


@pytest.mark.parametrize("case, c_x, inserts", [
    ("plate120", 0.8, False), ("plate120", 0.5, True),
    ("plate170", 0.8, False), ("plate170", 0.5, True),
    ("narrow170", 0.8, True), ("narrow170", 0.5, True),
    ("bar170", 0.8, True), ("bar170", 0.5, True),
])
def test_the_residual_risks_are_as_stated(case, c_x, inserts):
    """Lead decision 2026-12-07 (i-b) / (가): a plate or bar deep at the blades' height that C cannot see still
    registers for insertion -- at low confidence with b_openings_unverified. A change here changes the stated risk.
    Since C judges the blades' way (plan 2026-12-21 2.2) a plate 120 mm in at 0.5 m and the narrow plate at 0.8 m pass
    too: C sees at most the plate's lowest centimetre past the deck, and from the truck day's 0.34 m lens none of it,
    neither did the dense rule it replaces (Codex 2026-12-22 round 4)."""
    c, got = _c(case, c_x)
    assert got is inserts, (c.status, [k.flags for k in c.candidates])
    if got:
        (k,) = c.candidates
        assert k.confidence == "low" and not k.openings_through
        assert "b_openings_unverified" in rw.c_warnings(c, (0.0, 0.0, 0.0))


def test_a_stand_beside_the_pallet_never_becomes_the_registration():
    """BX visible (Codex impl round 4 P2-4): only the pallet's B row is registrable, and C inserts the pallet."""
    res, ok = _b("beside")
    assert len(ok) == 1 and abs(ok[0].face_odom[1]) < 0.05, [(c.face_odom, c.flags) for c in res.candidates]
    for c_x in (0.5, 0.8):
        c, inserts = _c("beside", c_x)
        assert inserts and abs(c.candidates[0].face_odom[1]) < 0.05


def test_a_half_hidden_pallet_gets_no_insertion_registration():
    """BX hidden: what cannot be told apart is never registered for insertion (no B row, or C refuses)."""
    res, ok = _b("hidden")
    if ok:
        for c_x in (0.5, 0.8):
            c, inserts = _c("hidden", c_x)
            assert not inserts, (c.status, [k.flags for k in c.candidates])


def _blocked_by_record(op, params):
    """``registration_blocked``'s rule read back from one opening's record (design 6.5's distribution)."""
    observed, share, cluster, lanes = op
    return (cluster >= params.lane_blocked_cluster
            or (observed >= params.opening_min_pixels and share is not None and share > params.opening_blocked_max)
            or any(u >= params.lane_bin_min_px and b > params.lane_blocked_max * u for u, b in lanes))


@pytest.mark.parametrize("case, c_x", [("pallet", 0.5), ("pallet", 0.8)])
def test_c_records_each_members_blocked_share_per_opening_and_lane(case, c_x):
    """Design 6.5 (user 2026-12-07): every member of the C face carries its frame, the gate's blocked verdict and, per
    opening, the observed rays, the blocked share, the densest block and each lane bin's (returned, blocked) -- read
    from real evidence on the worker path. (The blocked stands here end c_unresolved, so the blocked member's record
    is pinned on the loop's record and on hand-made evidence in test_bundled_registration_blockage.)"""
    c, _ = _c(case, c_x)
    assert c.status == "c_result", c.status
    (cand,) = c.candidates
    params = BundledParams()
    assert cand.blockage and all(isinstance(k, int) for k, _, _ in cand.blockage)
    for _, blocked, ops in cand.blockage:
        assert len(ops) == 2 and all(len(op[3]) == 8 and (op[1] is None or 0.0 <= op[1] <= 1.0) for op in ops)
        if ops:  # the gate's verdict is the rule read back from the recorded numbers
            assert blocked == any(_blocked_by_record(op, params) for op in ops)
    assert sum(b for _, b, _ in cand.blockage) == cand.blocked
    assert cand.blocked == 0
    rec = bd.blockage_record(cand.blockage)
    assert len(rec) == len(cand.blockage) and rec[0]["frame"] == cand.blockage[0][0]
    assert set(rec[0]) == {"frame", "blocked", "openings"}
    assert set(rec[0]["openings"][0]) == {"observed", "share", "cluster", "lanes"}
    json.dumps(rec, allow_nan=False)
