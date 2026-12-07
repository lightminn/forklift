"""Plan docs/plans/2026-12-05-recognition-attempt.md 1 and 3 (test_recognition_worker, the collector with a real
FrameRing): low-confidence candidates, the frozen identity, per-row gates on the projected face, drift as a warning,
the deadline window."""
import math

import pytest

from forklift_core.live import recognition_worker as rw
from forklift_core.perception import bundled_decision as bd
from test_recognition_worker import DEC, SID, _e, _frozen, _reads


def _weak(x, y=0.0, yaw=0.0):
    return bd.Entry(x, y, yaw, "unconfirmed", ("material_fill",), True, x)


def test_low_confidence_makes_candidates_with_their_flags():
    fz = _frozen()
    res = rw.compute(fz, read=_reads([_weak(1.75)], [_weak(1.75)], [_weak(1.76)]))
    assert res.status == "low_confidence"
    (c,) = res.candidates
    assert c.confidence == "low" and "unconfirmed" in c.flags and rw.b_gate(c, res, fz.correction) is None


def test_drift_alone_is_a_warning_and_keeps_the_candidate():
    fz = _frozen()
    res = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [_e(1.75)]))
    turn = (0.0, 0.0, math.radians(0.4))
    assert rw.commit_check(res, covers=True, reloc_key=(1, 0), mount_record="m1", correction=turn) is None
    assert rw.drift_warnings(res, turn) == ["correction_moved"]
    assert rw.drift_warnings(res, (0.0, 0.005, 0.0)) == []


def test_a_correction_moving_one_frozen_face_out_holds_that_row_only():
    fz = _frozen()
    reads = [bd.FrameRead((_e(1.75, -0.12), _e(1.75, 0.0)))] * 3
    res = rw.compute(fz, read=lambda *a: reads)
    assert res.status == "several"
    lo = next(c for c in res.candidates if c.face_odom[1] < 0.95)
    mid = next(c for c in res.candidates if c is not lo)
    shift = (0.0, -0.05, 0.0)  # the map 5 cm to the right: the -0.12 face leaves the 0.15 m half width
    assert rw.b_gate(lo, res, shift) == "outside_recognition_range"
    assert rw.b_gate(mid, res, shift) is None


def test_the_pose_does_not_move_without_a_correction():
    dec = dict(DEC, n_b_frames=10)
    fz = rw.Frozen(**{**_frozen(frames=10).__dict__, "decision": dec})
    reads = [bd.FrameRead((_e(1.995 - 0.15 + 0.15),))] * 5 + [bd.FrameRead((_weak(2.035 - 0.15 + 0.15),))] * 5
    res = rw.compute(fz, read=lambda *a: reads)
    (c,) = res.candidates
    base_x = rw.base_pose(fz.odom_rear, fz.rear_offset_m)[0]
    assert abs(c.face_odom[0] - (base_x + 1.995)) < 1e-9
    # projected again under the same correction: the same pose (no re-estimate)
    assert rw.compose(fz.correction, c.face_odom) == pytest.approx(c.face_odom)


def test_two_strict_candidates_keep_their_ids_with_a_weak_entry_between_them():
    fz = _frozen()
    reads = [bd.FrameRead((_e(1.75, -0.04), _weak(1.75, 0.0), _e(1.75, 0.06)))] * 3
    res = rw.compute(fz, read=lambda *a: reads)
    ids = sorted(c.candidate_id for c in res.candidates)
    assert res.status == "several" and len(ids) == 2
    assert rw.commit_check(res, covers=True, reloc_key=(1, 0), mount_record="m1", correction=(0.0, 0.003, 0.0)) is None
    assert sorted(c.candidate_id for c in res.candidates) == ids
    assert all(rw.b_gate(c, res, (0.0, 0.003, 0.0)) is None for c in res.candidates)


def test_new_ranks_keep_the_ids():
    fz = _frozen()
    reads = [bd.FrameRead((_e(1.75, -0.05), _e(1.75, 0.07)))] * 3
    res = rw.compute(fz, read=lambda *a: reads)
    before = rw.b_ranked(res, fz.correction)
    near = next(cid for cid, (r, _) in before.items() if r == 0)
    after = rw.b_ranked(res, (0.0, -0.08, 0.0))  # the map moves: the other face is now nearer the range centre
    assert set(after) == set(before) and next(cid for cid, (r, _) in after.items() if r == 0) != near
    assert sum(1 for _, s in after.values() if s) == 1


def test_a_short_window_is_projected_later_without_a_revote():
    dec = dict(DEC, n_b_frames=10)
    fz = rw.Frozen(**{**_frozen(frames=9).__dict__, "decision": dec, "frames_wanted": 10})
    res = rw.compute(fz, read=lambda *a: [bd.FrameRead((_e(1.75),))] * 9)
    (c,) = res.candidates
    assert res.status == "low_confidence" and "frames_short" in c.flags and res.frames == (9, 10)
    assert rw.commit_check(res, covers=True, reloc_key=(1, 0), mount_record="m1", correction=(0.0, 0.004, 0.0)) is None
    assert "frames_short" in c.flags and rw.b_gate(c, res, (0.0, 0.004, 0.0)) is None


def test_a_blocked_b_candidate_passes_its_gate_with_the_warning_and_unverified_openings():
    """Plan 2026-12-07: B's registration covers the approach only; the blockage is a warning, never B's gate."""
    fz = _frozen()
    blk = bd.Entry(1.76, 0.0, 0.0, "unconfirmed", ("opening_blocked",), False, 1.76, blocked=True)
    res = rw.compute(fz, read=_reads([_e(1.75)], [_e(1.75)], [blk]))
    (c,) = res.candidates
    assert c.blocked == 1 and rw.b_gate(c, res, fz.correction) is None
    assert "b_opening_blocked" in c.flags and "b_openings_unverified" in c.flags and not c.openings_through


# --- the collector with a real FrameRing -------------------------------------------------------------------------------
# (tests/unit/sensors/test_frame_ring.py's ring, kept here: a test directory is not importable from another one)
from forklift_core.sensors.frame_ring import FrameRing  # noqa: E402

MS = 1_000_000
HW = "hardware_clock"


def ring():
    return FrameRing(depth_bound_ns=40 * MS, color_bound_ns=None, receive_gap_ns=300 * MS, capacity=8, queue_max=8,
                     color_pair_max_ns=67 * MS, camera_generation=3, profile_sha256="p" * 64,
                     mount_record="0123456789ab")


def depth_payload(i):
    return {"z16": f"z{i}", "depth_scale": 0.001, "intrinsics": {"fx": 388.8, "coeffs": [0.0] * 5},
            "meta": {"frame_emitter_mode": 1}}


def _ring_in(r, *, now_ref):
    def frames_in(t0, t1, n, min_n=None):
        w = r.window(int(t0), int(t1), int(n), now_ref[0], min_n=min_n)
        return () if w is None else w.frames
    return frames_in


def _push(r, k, fn):
    r.push("depth", (1000 + k * 67) * MS, fn, 1000.0 + k * 67, HW, depth_payload(k))


def test_the_first_tick_after_the_deadline_takes_a_full_window_when_the_last_frame_came_just_before():
    r = ring()
    for k in range(3):
        _push(r, k, 100 + k)
    t_last = (1000 + 2 * 67) * MS
    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=0, requested_ns=0, n=3, timeout_ns=t_last + 1)
    now = [t_last + 5 * MS]
    got = col.tick(now_ns=now[0], covers=lambda *a: True, frames_in=_ring_in(r, now_ref=now))
    assert got[0] == "frames" and [f["frame_number"] for f in got[1]] == [100, 101, 102]


def test_the_longest_run_is_taken_at_the_deadline():
    r = ring()
    for k, fn in enumerate((100, 101, 103, 104, 105)):
        _push(r, k, fn)
    t_last = (1000 + 4 * 67) * MS
    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=0, requested_ns=0, n=5, timeout_ns=t_last)
    now = [t_last + 1]
    got = col.tick(now_ns=now[0], covers=lambda *a: True, frames_in=_ring_in(r, now_ref=now))
    assert got[0] == "frames" and [f["frame_number"] for f in got[1]] == [103, 104, 105]


def test_no_frame_by_the_deadline_is_frames_short():
    r = ring()
    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=0, requested_ns=0, n=3, timeout_ns=10 * MS)
    now = [20 * MS]
    assert col.tick(now_ns=now[0], covers=lambda *a: True, frames_in=_ring_in(r, now_ref=now)) == \
        ("failed", "frames_short")


def test_past_the_deadline_nothing_yet_is_waited_for_within_the_grace():
    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=0, requested_ns=0, n=3, timeout_ns=10 * MS,
                       grace_ns=5 * MS)
    empty = lambda *a, **k: ()  # noqa: E731
    assert col.tick(now_ns=12 * MS, covers=lambda *a: True, frames_in=empty) is None
    assert col.tick(now_ns=16 * MS, covers=lambda *a: True, frames_in=empty) == ("failed", "frames_short")


def test_a_frame_copying_at_the_deadline_is_judged_with_the_others():
    r = ring()
    for k in range(2):
        _push(r, k, 100 + k)
    t2 = (1000 + 2 * 67) * MS
    r.begin("depth", t2)
    col = rw.Collector(stage="B", stop_id=SID, t_start_ns=0, requested_ns=0, n=3, timeout_ns=t2 + 1,
                       grace_ns=300 * MS)
    now = [t2 + 5 * MS]
    assert col.tick(now_ns=now[0], covers=lambda *a: True, frames_in=_ring_in(r, now_ref=now)) is None
    _push(r, 2, 102)
    now[0] += 5 * MS
    got = col.tick(now_ns=now[0], covers=lambda *a: True, frames_in=_ring_in(r, now_ref=now))
    assert got[0] == "frames" and [f["frame_number"] for f in got[1]] == [100, 101, 102]
