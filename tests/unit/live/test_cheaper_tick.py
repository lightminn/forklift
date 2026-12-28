"""docs/plans/2026-12-28-cheaper-tick.md: what a control cycle asks many times, answered with less work and the same answer as
before (each compared with the plain form it had), and a slow cycle's row that says where its time went."""
import math
import random
from collections import deque
from types import SimpleNamespace

import numpy as np
import pytest

from forklift_core.control.path_tracking import RearAxlePathTracker, TrackerConfig
from forklift_core.live import recovery_record as rrec
from forklift_core.live.real_loop import TickRecord
from forklift_core.live.real_run import tick_row
from forklift_core.live.real_teleop import DelayBound
from forklift_core.mcu_link import build_policy, framing
from forklift_core.mcu_link.messages import StateFlag
from forklift_core.planning import b_approach as ba
from forklift_core.safety import real_watch as rw


# --- the frames received -----------------------------------------------------------------------------------------------
def plain_decode(data):
    out, index = bytearray(), 0
    while index < len(data):
        code = data[index]
        index += 1
        end = index + code - 1
        if code == 0 or end > len(data) or 0 in data[index:end]:
            raise framing.FrameError("bad")
        out += data[index:end]
        index = end
        if code != 0xFF and index < len(data):
            out.append(0)
    return bytes(out)


class PlainFeed:
    def __init__(self):
        self.errors, self.buffer, self.overflow = 0, bytearray(), False

    def feed(self, data):
        bodies = []
        for byte in data:
            if byte:
                if len(self.buffer) > framing.BODY_MAX + 1:
                    self.overflow = True
                else:
                    self.buffer.append(byte)
                continue
            encoded, overflow = bytes(self.buffer), self.overflow
            self.buffer.clear()
            self.overflow = False
            if encoded or overflow:
                try:
                    if overflow:
                        raise framing.FrameError("long")
                    bodies.append(framing._checked_body(encoded))  # noqa: SLF001
                except framing.FrameError:
                    self.errors += 1
        return bodies


def outcome(fn, data):
    try:
        return fn(data)
    except framing.FrameError:
        return "error"


def test_a_frame_decodes_as_before_whole_or_broken():
    rng = random.Random(1)
    for _ in range(4000):
        data = bytes(rng.choice((0, 1, 2, 3, 5, 255, rng.randrange(256))) for _ in range(rng.randrange(0, 300)))
        assert outcome(framing.cobs_decode, data) == outcome(plain_decode, data)
        assert framing.cobs_decode(framing.cobs_encode(data)) == data


def test_a_stream_in_any_pieces_gives_the_frames_and_errors_as_before():
    rng = random.Random(2)
    for _ in range(300):
        stream = bytearray()
        for _ in range(12):
            body = bytes(rng.choice((0, rng.randrange(256))) for _ in range(rng.randrange(4, 116)))
            frame = bytearray(framing.cobs_encode(body + framing.crc16_ccitt_false(body).to_bytes(2, "little")))
            kind = rng.randrange(6)
            if kind == 0:
                frame[rng.randrange(len(frame))] ^= rng.randrange(1, 256)
            elif kind == 1:
                frame = bytearray(rng.randrange(1, 256) for _ in range(rng.choice((118, 119, 120, 400))))
            stream += frame + bytes(rng.randrange(0, 3))
        new, old, at = framing.FrameDecoder(), PlainFeed(), 0
        while at < len(stream):
            n = rng.choice((1, 7, 64, 119, 512))
            assert new.feed(bytes(stream[at:at + n])) == old.feed(stream[at:at + n]) and new.errors == old.errors
            at += n
        assert (bytes(new._buffer), new._overflow) == (bytes(old.buffer), old.overflow)  # noqa: SLF001


# --- what is asked of the same geometry ---------------------------------------------------------------------------------
def plain_distance(pa, pb):
    def apart(poly, other):
        for i in range(len(poly)):
            e = poly[(i + 1) % len(poly)] - poly[i]
            n = np.array((-e[1], e[0]))
            a, b = poly @ n, other @ n
            if a.max() < b.min() or b.max() < a.min():
                return True
        return False

    if not apart(pa, pb) and not apart(pb, pa):
        return 0.0
    return min(ba._seg_dist(v, q[i], q[(i + 1) % len(q)]) for p, q in ((pa.tolist(), pb.tolist()), (pb.tolist(), pa.tolist()))  # noqa: SLF001
               for v in p for i in range(len(q)))


def test_the_distance_of_two_outlines_is_as_before():
    rng, over = random.Random(3), 0
    for _ in range(3000):
        a, b = (ba._rect_corners(ba.Rectangle(rng.uniform(-1, 1), rng.uniform(-1, 1), rng.uniform(0.1, 1.5), rng.uniform(0.1, 1.0),  # noqa: SLF001
                                              rng.uniform(-3, 3))) for _ in range(2))
        got = ba.polygon_distance(a, b)
        assert got == plain_distance(a, b)
        over += got == 0.0
    assert 300 < over < 2700


def test_two_outlines_that_just_touch_are_judged_as_before():
    zero = 0
    for i in range(3000):
        t = i * 1e-3
        a = ba._corners((1.0, 2.0, t), ba.Footprint(0.5, 0.5, 0.3))  # noqa: SLF001
        b = ba._rect_corners(ba.Rectangle(1 + math.cos(t), 2 + math.sin(t), 1.0, 0.6, t))  # noqa: SLF001
        got = ba.polygon_distance(a, b)
        assert got == plain_distance(a, b)
        zero += got == 0.0
    assert 0 < zero < 3000  # the last bit says, one way and the other


def test_a_board_is_refused_by_the_kind_of_the_client_whoever_asked_before():
    for refusal in (build_policy.connect_refusal, build_policy.drive_refusal):
        refusal.cache_clear()
        refusal(StateFlag.HIL_PLANT, "real")
        assert refusal(StateFlag.HIL_PLANT, build_policy.Client.REAL) == refusal.__wrapped__(
            StateFlag.HIL_PLANT, build_policy.Client.REAL) == "hil_board"


def test_the_leg_ahead_is_as_new_after_every_step_and_no_caller_can_change_it():
    poses = np.array([(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (1.0, 0.0, 0.0), (0.6, 0.0, 0.0), (0.2, 0.0, 0.0)])
    args = (poses, np.array([1, 1, 1, -1, -1]), np.zeros(5), TrackerConfig(cruise_speed_mps=0.2, max_curvature_inv_m=0.9))
    t, x, v = RearAxlePathTracker(*args), 0.0, 0.0
    for _ in range(400):
        first, way = t.leg_ahead()
        kept = first.copy()
        first[:] = 9.0
        again, way2 = t.leg_ahead()
        t._ahead = None  # noqa: SLF001 -- worked out anew
        anew, way3 = t.leg_ahead()
        assert np.array_equal(again, kept) and np.array_equal(anew, kept) and way == way2 == way3
        v = t.update((x, 0.0, 0.0), v, 0.02).speed_mps
        x += v * 0.02
    assert way == -1  # it went over the gear change


# --- the watches ---------------------------------------------------------------------------------------------------------
def test_the_imu_watch_judges_as_when_it_went_over_every_sample():
    cfg = rw.ImuConfig(limit_deg=8.0, hold_s=0.1, max_age_s=0.1, gap_max_s=0.05, baseline_min=10, baseline_spread_deg=2.0,
                       baseline_wait_s=0.5, norm_tol_frac=0.30)

    class Whole(rw.ImuWatch):
        """Judged with nothing skipped: the samples before are taken off the list first."""

        def judge(self, now_ns):
            if self._baseline is None or self._trip is not None:
                return super().judge(now_ns)
            serial, _lo, hi = self._prev
            kept, self.samples = self.samples, [s for s in self.samples if (s[4] > serial if serial is not None else s[0] > hi)]
            try:
                return super().judge(now_ns)
            finally:
                self.samples = kept

    ends = set()
    for seed in range(200):
        rng, new, old, now = random.Random(seed), rw.ImuWatch(cfg), Whole(cfg), 1_000_000_000
        for i in range(400):
            now += rng.choice((5, 5, 5, 5, 6, 60 if rng.random() < 0.01 else 5)) * 1_000_000
            a = math.radians(20.0 if (i // 40) % 3 == 2 and seed % 2 else rng.choice((0.0, 0.5)))
            for w in (new, old):
                w.add(now, (9.81 * math.sin(a), 0.0, 9.81 * math.cos(a)), now)
            if i == 30:
                for w in (new, old):
                    w.arm(w.baseline(0)[0] or ((0.0, 0.0, 1.0), now))
                    w.settled(now)
            if i > 30 and rng.random() < 0.5:
                assert new.judge(now) == old.judge(now) and new._prev == old._prev and new.lost_from_ns == old.lost_from_ns  # noqa: SLF001
        ends.add(new.judge(now))
    assert {"watch_tilt", "watch_imu_gap"} <= ends


def test_the_delay_bound_is_the_smallest_over_the_anchors_as_before():
    rng, bound = random.Random(5), DelayBound()
    k = bound.drift_max / (1.0 - bound.drift_max)
    for _ in range(2000):
        now = 10**12
        bound._anchors = [(rng.randrange(10**7), now - rng.randrange(2 * bound.anchor_max_age_ns), rng.randrange(10**12),  # noqa: SLF001
                           rng.randrange(10**7), rng.choice((7, 7, 7, 8))) for _ in range(rng.randrange(0, 12))]
        mcu_us = (now - rng.randrange(10**7)) // 1000
        rows = [b + (now - mcu_us * 1000 - o) + k * abs(mcu_us * 1000 - m) for o, rx, m, b, boot in bound._anchors  # noqa: SLF001
                if boot == 7 and abs(now - rx) <= bound.anchor_max_age_ns]
        got = bound.delay_s(SimpleNamespace(host_ns=now, state=SimpleNamespace(mcu_time_us=mcu_us, boot_id=7)))
        assert got == (None if not rows else max(0.0, min(rows)) / 1e9)


def test_the_state_locks_folder_is_made_when_it_is_not_there(tmp_path):
    paths = rrec.RecordPaths(record=tmp_path / "a" / "b" / "record", lock=tmp_path / "a" / "b" / "lock")
    for _ in range(2):
        rrec._release(paths, rrec._acquire(paths, 0.0))  # noqa: SLF001
    assert paths.lock.exists()


# --- a slow cycle says where its time went ----------------------------------------------------------------------------------
@pytest.mark.parametrize("last_ms, said", [(19.0, None), (45.0, {"head": 4.0, "control": 9.0, "send": 32.0})])
def test_a_slow_cycles_row_has_its_parts(last_ms, said):
    rec = TickRecord(1.0, 0.02)
    rec.marks = [("start", 0), ("head", 1_000_000), ("control", 4_000_000), ("head", 7_000_000), ("control", 13_000_000),
                 ("send", int(last_ms * 1e6))]
    rec.parts_ms = rec.slow_parts(0.020)
    assert rec.parts_ms == said
    assert tick_row(rec, 5).get("parts_ms") == said


def test_the_loops_own_cycle_marks_its_parts():
    from real_loop_rig import Rig

    from forklift_core.live import real_loop as rl

    r, got = Rig(), []
    r.loop.events = got.append
    was, rl.PARTS_TICK_S = rl.PARTS_TICK_S, 0.0
    try:
        r.tick()
    finally:
        rl.PARTS_TICK_S = was
    parts = r.loop.records[-1].parts_ms
    assert {"receive", "head", "control", "send", "after", "cpu"} <= set(parts) and isinstance(r.loop.records, (list, deque))
    shown = [e for e in got if e.get("t") == "tick_shown"]
    assert len(shown) == 1 and shown[0]["tick"] == r.loop.records[-1].t and shown[0]["ms"] >= 0.0
    r.tick()
    assert r.loop.records[-1].marks == []
