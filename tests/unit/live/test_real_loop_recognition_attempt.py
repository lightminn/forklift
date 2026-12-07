"""Plan docs/plans/2026-12-05-recognition-attempt.md 1-3 in the rig: several candidates registered by the operator's
id, a blocked member refusing its row, a deadline window cut short judged on the frames got, and the two record
events."""

import pytest

from forklift_core.live import recognition_worker as rw
from forklift_core.perception import bundled_decision as bd

from test_real_loop_console import ask
from test_real_loop_recognition import DEPTH, MS, PID, REAR, Reads, observe, rig, status


class TwoFaces(Reads):
    """Two confirmed faces 10 cm apart side by side (two clusters), optionally the second one's opening blocked."""

    def __init__(self, blocked=False):
        super().__init__()
        self.blocked = blocked

    def __call__(self, frames, spec, stage, params, through):
        a = bd.Entry(1.75, -0.04, 0.0, "confirmed_shape", (), True, 1.75)
        b = bd.Entry(1.75, 0.06, 0.0, "confirmed_shape", (), True, 1.75, blocked=self.blocked)
        return [bd.FrameRead((a, b)) for _ in frames]


def _events(r):
    got = []
    r.loop.events = got.append
    return got


def test_several_candidates_are_registered_by_the_operators_id():
    r = rig(reads=TwoFaces())
    got = _events(r)
    _, st = observe(r)
    assert st["observe"]["status"] == "several"
    rows = st["candidates"]
    assert len(rows) == 2 and all(c["registrable"] for c in rows)
    assert sum(c["suggested"] for c in rows) == 1
    other = next(c for c in rows if not c["suggested"])  # the operator picks the one not suggested
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=other["candidate_id"])
    assert reply["t"] == "ack" and reply["candidate_id"] == other["candidate_id"], reply
    pose = r.core.targets.pallets[PID].pose
    base = rw.base_pose(r.loop.odom_pose, REAR)
    assert (pose.x_m, pose.y_m) == pytest.approx((other["face_map"][0] + DEPTH / 2, other["face_map"][1]))
    assert abs(pose.y_m - base[1]) in (pytest.approx(0.04), pytest.approx(0.06))
    observed = [e for e in got if e.get("t") == "recognition_observed"]
    registered = [e for e in got if e.get("t") == "recognition_registered"]
    assert len(observed) == 1 and observed[0]["status"] == "several" and len(observed[0]["clusters"]) == 2
    assert observed[0]["range_revision"] == 4 and observed[0]["frames"] == [3, 3]
    assert len(registered) == 1 and registered[0]["candidate_id"] == other["candidate_id"]
    assert registered[0]["register_serial"] == reply["register_serial"] and registered[0]["warnings"] == []


def test_a_blocked_opening_warns_on_its_row_and_registers_the_approach():
    """Plan 2026-12-07 B openings unverified: B covers the approach only, so its row stays registrable with the
    warnings b_opening_blocked / b_openings_unverified; the clear row is still the suggestion."""
    r = rig(reads=TwoFaces(blocked=True))
    _, st = observe(r)
    rows = {c["face_map"][1] > rw.base_pose(r.loop.odom_pose, REAR)[1]: c for c in st["candidates"]}
    blocked, clear = rows[True], rows[False]
    assert blocked["registrable"] and blocked["why"] is None and not blocked["suggested"]
    assert {"b_opening_blocked", "b_openings_unverified"} <= set(blocked["warnings"])
    assert clear["registrable"] and clear["suggested"] and "b_opening_blocked" not in clear["warnings"]
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=blocked["candidate_id"])
    assert reply["t"] == "ack" and reply["scope"] == "approach", reply
    assert {"b_opening_blocked", "b_openings_unverified"} <= set(reply["warnings"])
    assert not r.loop.recognition.registration.candidate.openings_through


def test_a_window_cut_short_at_the_deadline_is_judged_on_the_frames_got():
    r = rig()
    got = _events(r)
    t_req = r.now
    r.ring.since = t_req + 2_000 * MS - 50 * MS  # frames only in the last 50 ms before the 2 s deadline
    observe(r, ticks=2)
    r.tick(100)
    st = status(r)
    o = st["observe"]
    assert o["status"] == "low_confidence" and 1 <= o["frames"][0] < 3 and o["frames"][1] == 3, o
    (c,) = st["candidates"]
    assert "frames_short" in c["flags"] and "frames_short" in c["warnings"] and c["registrable"]
    (ev,) = [e for e in got if e.get("t") == "recognition_observed"]
    assert ev["frames"] == o["frames"] and ev["clusters"][0]["flags"] == c["flags"]


def test_the_registered_event_names_the_observation_that_made_the_candidate():
    """Codex bundle-3 impl round 1 P3: another pallet observed in between does not lend its observe id."""
    from forklift_core.mission.targets import Pose as TargetPose
    from real_loop_rig import PALLET

    r = rig()
    got = _events(r)
    reply1, st = observe(r)
    (c,) = st["candidates"]
    r.core.targets.add_pallet("P2", r.core.targets.pallets[PID].kind, TargetPose(*PALLET))
    r.ranges.rows["P2"] = r.ranges.rows[PID]
    reply2, _ = ask(r, "recognize", stage="B", pallet_id="P2")
    assert reply2["t"] == "ack"
    r.tick(8)
    reply, _ = ask(r, "pallet_register", pallet_id=PID, candidate_id=c["candidate_id"])
    assert reply["t"] == "ack", reply
    (ev,) = [e for e in got if e.get("t") == "recognition_registered"]
    assert ev["observe_id"] == reply1["observe_id"] != reply2["observe_id"]
    assert ev["reasons"] == {} and ev["votes"] == 3


def test_an_observation_lost_at_the_apply_still_records_its_frames_and_range():
    """Codex bundle-3 impl round 1 P2-3: the camera lost between the read and the apply is camera_changed, with the
    frames and the range revision in its record."""
    r = rig()
    got = _events(r)

    def lose():
        r.ring.valid = False

    r.reads.hook = lose
    _, st = observe(r)
    assert st["observe"]["status"] == "camera_changed" and st["candidates"] == []
    (ev,) = [e for e in got if e.get("t") == "recognition_observed"]
    assert ev["status"] == "camera_changed" and ev["frames"] == [3, 3] and ev["range_revision"] == 4
    # what it found is recorded (round 2 P2-3), none of it a candidate
    (cl,) = ev["clusters"]
    assert cl["candidate_id"] is None and not cl["registrable"] and not cl["suggested"]
    assert cl["why"] == "camera_changed" and cl["votes"] == 3
