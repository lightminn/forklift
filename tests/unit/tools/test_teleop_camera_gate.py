"""Teleop console (e) design 1 (docs/plans/2026-12-07-teleop-video-mode.md): a camera frame is registered with the
arbiter by the control cycle before the worker may publish it -- the page can never echo a frame the vehicle does not
know. Ids grow within the session; the acquisition time is the callback entry on the bridge's monotonic clock."""

from __future__ import annotations

import io
import sys
from pathlib import Path

import numpy as np

from forklift_core.plant.record_writer import InlineRecord

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_bridge as tb  # noqa: E402
import teleop_camera as tc  # noqa: E402
from console.live.server import MediaStore  # noqa: E402

S = 1_000_000_000
MS = 1_000_000


def _rgb(v=7):
    return np.full((4, 6, 3), v, dtype=np.uint8)


class Ledger:
    def __init__(self, fail=False):
        self.frames, self.fail = [], fail

    def register_frame(self, frame_id, acquired_mono, pixel_mono=None):
        if self.fail:
            raise RuntimeError("ledger broke")
        self.frames.append((frame_id, acquired_mono))


def gated(store):
    d = tc.CameraDisplay(store, epoch=1)
    d.gated = True
    return d


def test_a_gated_display_puts_nothing_the_cycle_has_not_registered():
    store = MediaStore()
    d = gated(store)
    d.tap(10 * S, _rgb())
    d.step(10 * S + 40 * MS)
    assert store.get("camera_rgb") is None and d.counts["put"] == 0


def test_the_tick_registers_the_frame_with_its_callback_time_then_the_worker_puts_that_id():
    store, arb = MediaStore(), Ledger()
    d = gated(store)
    d.tap(10 * S, _rgb())
    d.tick(arb)
    assert arb.frames == [(1, 10.0)]
    d.step(10 * S + 40 * MS)
    seq, item = store.get("camera_rgb")
    assert seq == 1 and item["head"]["frame_id"] == 1 and item["stamp_ns"] == 10 * S
    assert d.counts["registered"] == 1


def test_one_registration_per_new_frame_and_ids_only_grow():
    store, arb = MediaStore(), Ledger()
    d = gated(store)
    d.tap(10 * S, _rgb())
    d.tick(arb)
    d.tick(arb)  # no new frame: nothing more
    d.tap(10 * S + 33 * MS, _rgb(1))
    d.tick(arb)
    d.tap(10 * S + 66 * MS, _rgb(2))
    d.tick(arb)
    assert [f for f, _ in arb.frames] == [1, 2, 3]
    d.step(10 * S + 100 * MS)  # the worker takes the latest released frame, once
    d.step(10 * S + 200 * MS)
    seq, item = store.get("camera_rgb")
    assert seq == 3 and item["head"]["frame_id"] == 3 and d.counts["put"] == 1


def test_a_failed_registration_turns_only_this_display_off():
    store = MediaStore()
    d = gated(store)
    d.tap(10 * S, _rgb())
    d.tick(Ledger(fail=True))  # never raises into the 20 ms cycle
    assert d.off is not None and d.off.startswith("RuntimeError")
    (ev,) = d.take_events()
    assert ev["what"] == "camera_rgb"
    arb = Ledger()
    d.tap(10 * S + 33 * MS, _rgb())
    d.tick(arb)
    assert arb.frames == []  # off for the session


def test_an_ungated_display_keeps_b_s_own_numbering():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, _rgb())
    d.step(10 * S + 40 * MS)
    assert store.get("camera_rgb")[0] == 1


class NoDevice:
    def receive(self, host, now_ns):
        return []

    def transmit(self, host, now_ns):
        return []


def test_the_bridge_gates_the_camera_and_registers_its_frame_in_the_cycle_before_the_decision():
    b = tb.Bridge(NoDevice(), safety_watch=False, record=InlineRecord(io.StringIO()))
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=b.epoch)
    b.attach_display(d)
    assert d.gated is True
    d.tap(5 * S, _rgb())
    b.cycle(5 * S + 10 * MS)
    assert b.arbiter.frames.acquired_mono(1) == 5.0
    d.step(5 * S + 20 * MS)
    assert store.get("camera_rgb")[1]["head"]["frame_id"] == 1
    src = (REPO / "tools" / "teleop_bridge.py").read_text(encoding="utf-8")
    body = src[src.index("    def cycle(self, now_ns: int) -> dict:"):]
    assert body.index("self._register_frames(") < body.index("rec = self.core.cycle(now_ns)")


class NoTick:
    def take_events(self):
        return []


def test_a_display_without_a_tick_is_left_as_it_is():
    b = tb.Bridge(NoDevice(), safety_watch=False, record=InlineRecord(io.StringIO()))
    d = NoTick()
    b.attach_display(d)
    assert not hasattr(d, "gated")
    b.cycle(1 * S)
