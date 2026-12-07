"""Teleop console (d): the D435i depth picture on the console (plan docs/plans/2026-12-07-teleop-camera-depth.md).

The owner's depth callback only replaces one slot; a worker colours and puts about 5 frames a second; old frames are
not put and a picture with no new frame is dropped; the owner's loss, a device restart or a worker failure turns this
display off (one event), never the drive."""

from __future__ import annotations

import io
import math
import sys
import threading
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_depth as td  # noqa: E402
from console.live.server import MediaStore, media_head  # noqa: E402

S = 1_000_000_000
MS = 1_000_000
SCALE = 0.001  # the D435i's usual depth unit: 1 mm


def _z(h=4, w=6, mm=1000):
    return np.full((h, w), mm, dtype=np.uint16)


def _decoded(item):
    from PIL import Image

    return np.asarray(Image.open(io.BytesIO(item["body"])).convert("RGB")).astype(int)


def test_a_fresh_frame_is_put_coloured_as_camera_depth_with_its_stamp_and_age_at_send():
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=3)
    d.tap(10 * S, _z(), 7, 500.0, SCALE)
    d.step(10 * S + 40 * MS)
    seq, item = store.get("camera_depth")
    head = item["head"]
    assert seq == 1 and head["t"] == "depth" and head["session_epoch"] == 3 and head["frame_id"] == 1
    assert (head["width"], head["height"], head["format"], head["range_m"]) == (6, 4, "jpeg", [0.2, 4.0])
    assert item["body"][:2] == b"\xff\xd8" and item["stamp_ns"] == 10 * S
    assert math.isclose(media_head(item, 11 * S)["age_s"], 1.0)


def test_no_return_is_black_and_the_range_runs_from_one_end_colour_to_the_other():
    z = np.zeros((8, 24), dtype=np.uint16)
    z[:, 8:16] = 200    # 0.2 m: the near end
    z[:, 16:] = 9000    # past 4 m: the far end colour
    rgb = td.colour_depth(z, SCALE)
    assert (rgb[:, :8] == 0).all()
    assert (rgb[:, 8:16] == td.LUT[0]).all() and (rgb[:, 16:] == td.LUT[-1]).all()
    assert tuple(td.LUT[0]) != tuple(td.LUT[-1]) and not (td.LUT == 0).all(axis=1).any()  # black means no return


def test_the_ring_s_frame_is_never_written():
    """Codex plan review P2: the z16 the display reads is the ring's own array (recognition reads it too)."""
    z = np.array([[0, 100, 2000, 60000]], dtype=np.uint16)
    keep = z.copy()
    z.setflags(write=False)
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, z, 1, 1.0, SCALE)
    d.step(10 * S + 10 * MS)
    assert d.off is None and store.get("camera_depth") is not None and (z == keep).all()


def test_only_the_latest_frame_is_put_once_per_step():
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    for k in range(5):
        d.tap(10 * S + k * 33 * MS, _z(mm=500 + 500 * k), k + 1, 33.0 * (k + 1), SCALE)
    d.step(10 * S + 180 * MS)
    d.step(10 * S + 380 * MS)  # no new frame: nothing new
    seq, item = store.get("camera_depth")
    assert seq == 1 and d.counts["put"] == 1
    want = td.colour_depth(_z(mm=2500), SCALE)[0, 0]
    assert np.abs(_decoded(item)[0, 0] - want).max() <= 12  # the latest frame (JPEG off by a few counts)


def test_a_frame_too_old_when_read_is_not_put_and_a_silent_picture_is_dropped():
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, _z(), 1, 1.0, SCALE)
    d.step(10 * S + 600 * MS)
    assert store.get("camera_depth") is None and d.counts["stale"] == 1
    d.tap(11 * S, _z(), 2, 2.0, SCALE)
    d.step(11 * S + 50 * MS)
    assert store.get("camera_depth") is not None
    d.step(12 * S + 100 * MS)
    assert store.get("camera_depth") is None and d.counts["dropped"] == 1
    assert d.take_events() == [] and d.off is None


def test_the_owners_loss_turns_the_display_off_once_and_for_good():
    store = MediaStore()
    lost = {"why": None}
    d = td.DepthDisplay(store, epoch=1, loss_probe=lambda: lost["why"])
    d.tap(10 * S, _z(), 1, 1.0, SCALE)
    d.step(10 * S + 10 * MS)
    lost["why"] = "device_disconnected"
    d.step(10 * S + 210 * MS)
    assert store.get("camera_depth") is None and d.off == "camera_lost: device_disconnected"
    assert d.take_events() == [{"t": "display_off", "what": "camera_depth", "why": "camera_lost: device_disconnected"}]
    lost["why"] = None
    d.tap(10 * S + 300 * MS, _z(), 2, 2.0, SCALE)
    d.step(10 * S + 310 * MS)
    assert store.get("camera_depth") is None and d.take_events() == []


def test_a_device_frame_going_back_is_a_restart_and_turns_the_display_off():
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, _z(), 100, 5000.0, SCALE)
    d.step(10 * S + 10 * MS)
    later = 10 * S + int(td.START_RESET_S * S)  # past the start window (#45)
    d.tap(later, _z(), 2, 40.0, SCALE)
    d.step(later + 10 * MS)
    assert store.get("camera_depth") is None and d.off.startswith("camera_restart")


def test_a_worker_failure_turns_only_this_display_off():
    store = MediaStore()
    store.put("camera_rgb", 1, {"jpeg": b"x", "head": {"t": "camera"}})
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, np.zeros((4, 6, 3), dtype=np.uint8), 1, 1.0, SCALE)  # not z16
    d.step(10 * S + 10 * MS)
    (ev,) = d.take_events()
    assert ev["what"] == "camera_depth" and ev["why"].startswith("ValueError") and d.off is not None
    assert store.get("camera_depth") is None and store.get("camera_rgb") is not None


def test_the_tap_takes_no_lock_while_the_store_is_held():
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    done = threading.Event()
    with store._lock:  # noqa: SLF001
        t = threading.Thread(target=lambda: (d.tap(10 * S, _z(), 1, 1.0, SCALE), done.set()))
        t.start()
        assert done.wait(1.0)
    t.join()


def test_the_worker_thread_starts_and_stops():
    import time

    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.start(period_s=0.01)
    d.tap(time.monotonic_ns(), _z(), 1, 1.0, SCALE)
    for _ in range(100):
        if store.get("camera_depth") is not None:
            break
        time.sleep(0.01)
    d.stop()
    assert store.get("camera_depth") is not None and not d._thread.is_alive()  # noqa: SLF001


def test_a_frame_encoded_after_the_stop_is_not_put(monkeypatch):
    """Codex depth r1 P3: an encode outlasting the stop's 1 s join puts nothing after the media stop returned."""
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    real = td.encode_jpeg

    def slow(rgb):
        d.stop()  # the stop arrives while this frame is being encoded
        return real(rgb)

    monkeypatch.setattr(td, "encode_jpeg", slow)
    d.tap(10 * S, _z(), 1, 1.0, SCALE)
    d.step(10 * S + 40 * MS)
    assert store.get("camera_depth") is None and d.off is None


def test_a_frame_number_reset_in_the_start_window_rebases_and_keeps_the_display():
    """#45 (Jetson survey teleop 2026-12-07): right after the camera opened, the depth stream's frame number went back
    ``3 -> 1`` while colour kept going. A reset while the last frame number seen is still inside the start window is the
    device starting, not a restart: the display takes the new numbering and keeps showing."""
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, _z(), 3, 100.0, SCALE)
    d.step(10 * S + 10 * MS)
    d.tap(10 * S + 200 * MS, _z(), 1, 33.0, SCALE)
    d.step(10 * S + 210 * MS)
    assert d.off is None and d.counts["start_reset"] == 1 and d.counts["put"] == 2
    assert store.get("camera_depth") is not None and d.take_events() == []
    d.tap(10 * S + 400 * MS, _z(), 7, 233.0, SCALE)
    d.step(10 * S + 410 * MS)
    assert d.off is None and d.counts["put"] == 3



def test_past_the_start_window_a_frame_number_going_back_still_turns_the_display_off():
    """The window is host time from the first frame read, not a frame number (Codex #45 round 1 P2: at a high fps
    the number passes any count within a fraction of a second)."""
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, _z(), 18, 200.0, SCALE)
    d.step(10 * S + 10 * MS)
    d.tap(10 * S + 200 * MS, _z(), 36, 400.0, SCALE)
    d.step(10 * S + 210 * MS)
    d.tap(10 * S + 400 * MS, _z(), 14, 150.0, SCALE)  # back, 0.4 s after the first frame: the device starting
    d.step(10 * S + 410 * MS)
    assert d.off is None and d.counts["start_reset"] == 1
    late = 10 * S + int(td.START_RESET_S * S)
    d.tap(late, _z(), 60, 2150.0, SCALE)
    d.step(late + 10 * MS)
    d.tap(late + 200 * MS, _z(), 2, 66.0, SCALE)  # back, past the window: a restart
    d.step(late + 210 * MS)
    assert store.get("camera_depth") is None
    assert d.off == "camera_restart: frame 60 -> 2, device ms 2150.000 -> 66.000"


def test_the_same_frame_again_in_the_start_window_is_skipped_and_the_picture_still_goes_stale():
    """Codex #45 round 1 P2: a frame repeated with new callback times must not keep a frozen picture fresh."""
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, _z(), 3, 100.0, SCALE)
    d.step(10 * S + 10 * MS)
    for k in range(1, 8):  # 1.4 s of the same device frame
        d.tap(10 * S + k * 200 * MS, _z(), 3, 100.0, SCALE)
        d.step(10 * S + k * 200 * MS + 10 * MS)
    assert d.off is None and d.counts["put"] == 1 and d.counts["start_dup"] == 7
    assert store.get("camera_depth") is None and d.counts["dropped"] == 1


def test_the_start_window_runs_from_the_first_callback_not_the_first_read():
    store = MediaStore()
    d = td.DepthDisplay(store, epoch=1)
    d.tap(10 * S, _z(), 1, 66.0, SCALE)  # the first callback, never read
    late = 10 * S + int(td.START_RESET_S * S)
    d.tap(late, _z(), 30, 2000.0, SCALE)
    d.step(late + 10 * MS)
    d.tap(late + 200 * MS, _z(), 2, 132.0, SCALE)
    d.step(late + 210 * MS)
    assert d.off is not None and d.off.startswith("camera_restart: frame 30 -> 2")
