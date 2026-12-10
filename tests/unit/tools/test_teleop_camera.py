"""Teleop console (b): the D435i colour picture on the console (plan docs/plans/2026-12-07-teleop-camera-rgb.md).

The owner's colour callback only replaces one slot; a worker puts about 10 frames a second; old frames are not put
and a picture with no new frame is dropped; the owner's loss or a worker failure turns this display off (one event),
never the drive."""

from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_camera as tc  # noqa: E402
from console.live.server import MediaStore, media_head  # noqa: E402

S = 1_000_000_000
MS = 1_000_000


def _rgb(h=4, w=6, v=7):
    return np.full((h, w, 3), v, dtype=np.uint8)


def test_a_fresh_frame_is_put_as_camera_rgb_with_its_stamp_and_age_at_send():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=3)
    d.tap(10 * S, _rgb())
    d.step(10 * S + 40 * MS)
    seq, item = store.get("camera_rgb")
    head = item["head"]
    assert seq == 1 and head["t"] == "camera" and head["session_epoch"] == 3 and head["frame_id"] == 1
    assert (head["width"], head["height"], head["format"]) == (6, 4, "jpeg")
    assert item["jpeg"][:2] == b"\xff\xd8" and item["stamp_ns"] == 10 * S  # encoded here, not in the server
    assert math.isclose(media_head(item, 11 * S)["age_s"], 1.0)


def test_only_the_latest_frame_is_put_once_per_step():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    for k in range(5):  # a 30 fps callback between two 10 Hz steps: the slot keeps the latest
        d.tap(10 * S + k * 33 * MS, _rgb(v=k))
    d.step(10 * S + 140 * MS)
    d.step(10 * S + 240 * MS)  # no new frame: nothing new
    seq, item = store.get("camera_rgb")
    assert seq == 1 and d.counts["put"] == 1
    from PIL import Image
    import io

    assert abs(int(np.asarray(Image.open(io.BytesIO(item["jpeg"])))[0, 0, 0]) - 4) <= 2  # the latest frame


def test_a_frame_too_old_when_read_is_not_put_and_a_silent_picture_is_dropped():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, _rgb())
    d.step(10 * S + 600 * MS)
    assert store.get("camera_rgb") is None and d.counts["stale"] == 1
    d.tap(11 * S, _rgb())
    d.step(11 * S + 50 * MS)
    assert store.get("camera_rgb") is not None
    d.step(11 * S + 900 * MS)
    assert store.get("camera_rgb") is not None  # within the second
    d.step(12 * S + 100 * MS)
    assert store.get("camera_rgb") is None and d.counts["dropped"] == 1
    assert d.take_events() == [] and d.off is None  # silence is not a failure


def test_the_owners_loss_turns_the_display_off_once_and_for_good():
    store = MediaStore()
    lost = {"why": None}
    d = tc.CameraDisplay(store, epoch=1, loss_probe=lambda: lost["why"])
    d.tap(10 * S, _rgb())
    d.step(10 * S + 10 * MS)
    lost["why"] = "device_disconnected"
    d.tap(10 * S + 100 * MS, _rgb())
    d.step(10 * S + 110 * MS)
    assert store.get("camera_rgb") is None and d.off == "camera_lost: device_disconnected"
    assert d.take_events() == [{"t": "display_off", "what": "camera_rgb", "why": "camera_lost: device_disconnected"}]
    lost["why"] = None  # the owner never comes back in a run; neither does the display
    d.tap(10 * S + 200 * MS, _rgb())
    d.step(10 * S + 210 * MS)
    assert store.get("camera_rgb") is None and d.take_events() == []


def test_a_worker_failure_turns_only_this_display_off():
    store = MediaStore()
    store.put("scan", 1, {"head": {"t": "scan"}, "body": b""})
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, np.zeros((4, 6), dtype=np.uint16))  # not rgb8
    d.step(10 * S + 10 * MS)
    (ev,) = d.take_events()
    assert ev["what"] == "camera_rgb" and ev["why"].startswith("ValueError") and d.off is not None
    assert store.get("camera_rgb") is None and store.get("scan") is not None


def test_the_tap_takes_no_lock_while_the_store_is_held():
    """The SDK thread's tap never waits on the store or the worker (the owner's callbacks must not stall)."""
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    done = threading.Event()
    with store._lock:  # noqa: SLF001 -- the worker would wait here; the tap must not
        t = threading.Thread(target=lambda: (d.tap(10 * S, _rgb()), done.set()))
        t.start()
        assert done.wait(1.0)
    t.join()


def test_the_worker_thread_starts_and_stops():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.start(period_s=0.01)
    import time

    d.tap(time.monotonic_ns(), _rgb())
    for _ in range(100):
        if store.get("camera_rgb") is not None:
            break
        time.sleep(0.01)
    d.stop()
    assert store.get("camera_rgb") is not None and not d._thread.is_alive()  # noqa: SLF001


def test_a_device_frame_going_back_is_a_restart_and_turns_the_display_off():
    """An RSUSB-style restart the removal notice did not report: the device's frame number or time goes back or
    repeats -- final, as in the owner's ring (Codex plan review P2)."""
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, _rgb(), 100, 5000.0)
    d.step(10 * S + 10 * MS)
    d.tap(10 * S + 100 * MS, _rgb(), 103, 5100.0)
    d.step(10 * S + 110 * MS)
    assert d.off is None and d.counts["put"] == 2
    later = 10 * S + int(tc.START_RESET_S * S)  # past the start window (#45)
    d.tap(later, _rgb(), 2, 40.0)  # the device started again
    d.step(later + 10 * MS)
    assert store.get("camera_rgb") is None and d.off.startswith("camera_restart")
    assert [e["what"] for e in d.take_events()] == ["camera_rgb"]


def test_a_jpeg_failure_is_this_displays_own(monkeypatch):
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)

    def boom(rgb):
        raise OSError("encoder gone")

    monkeypatch.setattr(tc, "encode_jpeg", boom)
    d.tap(10 * S, _rgb())
    d.step(10 * S + 10 * MS)
    (ev,) = d.take_events()
    assert ev["why"] == "OSError: encoder gone" and store.get("camera_rgb") is None


# ---------------------------------------------------------------- opening, with a deadline
class _Src:
    color_intr = {"width": 640, "height": 480, "fx": 600.0, "fy": 601.0, "ppx": 320.5, "ppy": 240.5}
    color_extr = None


class _Owner:
    serial = "123"

    def __init__(self):
        self.src, self.color_tap, self.started = _Src(), None, False
        self.missing, self.first_wait = [], None

    def loss_probe(self):
        return None

    def wait_first(self, timeout_s):
        if self.first_wait is not None:
            time.sleep(self.first_wait)
        return list(self.missing)


class _Hold:
    def __init__(self, start_wait=None, start_error=None):
        self.owner, self.closed, self.start_wait, self.start_error = _Owner(), threading.Event(), start_wait, start_error
        self.order = []

    def start(self):
        self.order.append(("start", self.owner.color_tap is not None))
        if self.start_wait is not None:
            self.start_wait.wait(5.0)
        if self.start_error is not None:
            raise self.start_error

    def close(self):
        self.closed.set()


def test_the_camera_opens_with_the_tap_set_before_the_start_and_its_model():
    hold = _Hold()
    got = tc.open_camera(MediaStore(), epoch=2, hold_factory=lambda: hold, model_of=lambda o: {"m": o.serial})
    assert hold.order == [("start", True)] and hold.owner.color_tap == got.display.tap
    assert (got.width, got.model, got.model_why, got.hold) == (640, {"m": "123"}, None, hold)
    assert not hold.closed.is_set()


def test_the_depth_display_is_tapped_before_the_start_and_its_failure_keeps_the_colour_picture():
    """Teleop console (d): the depth display is made and tapped before the owner starts; a failure making it is the
    depth picture's only (Codex plan review P2)."""
    made = []

    def depth_of(owner):
        d = SimpleNamespace(tap=lambda *a: None)
        made.append(d)
        return d

    hold = _Hold()
    seen = []
    start = hold.start
    hold.start = lambda: (seen.append(hold.owner.depth_tap), start())
    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=lambda: hold, depth_of=depth_of)
    assert got.depth is made[0] and seen == [made[0].tap] and got.depth_why is None

    def bad(_owner):
        raise ImportError("teleop_depth")

    hold2 = _Hold()
    got2 = tc.open_camera(MediaStore(), epoch=1, hold_factory=lambda: hold2, depth_of=bad)
    assert got2.depth is None and got2.depth_why == "ImportError: teleop_depth" and got2.display is not None
    assert getattr(hold2.owner, "depth_tap", None) is None and not hold2.closed.is_set()


def test_a_model_failure_keeps_the_picture_without_the_overlay():
    def bad(_o):
        raise KeyError("mount")

    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=_Hold, model_of=bad)
    assert got.model is None and got.model_why.startswith("KeyError")


def test_a_failed_start_closes_what_it_opened_and_gives_the_reason():
    hold = _Hold(start_error=RuntimeError("no colour profile"))
    import pytest

    with pytest.raises(tc.CameraUnavailable, match="RuntimeError: no colour profile"):
        tc.open_camera(MediaStore(), epoch=1, hold_factory=lambda: hold)
    assert hold.closed.is_set()
    with pytest.raises(tc.CameraUnavailable, match="CameraBusy"):
        tc.open_camera(MediaStore(), epoch=1, hold_factory=lambda: (_ for _ in ()).throw(type("CameraBusy", (Exception,), {})("x")))


def test_past_the_deadline_the_start_goes_on_and_a_started_late_open_waits_for_the_session_cleanup():
    """Codex plan review P2: a stalled camera start never holds up the console; Codex impl r2 P2: the late thread
    never stops the camera itself while the truck may drive -- the session's cleanup does, after the DISARM."""
    gate = threading.Event()
    hold = _Hold(start_wait=gate)
    hold.started = True
    import pytest
    import time

    t0 = time.monotonic()
    with pytest.raises(tc.CameraUnavailable, match="open_timeout") as e:
        tc.open_camera(MediaStore(), epoch=1, hold_factory=lambda: hold, deadline_s=0.1)
    assert time.monotonic() - t0 < 1.0 and not hold.closed.is_set()
    gate.set()  # the SDK comes back late
    end = time.monotonic() + 2.0
    while e.value.late.hold is None and time.monotonic() < end:
        time.sleep(0.01)
    assert e.value.late.hold is hold and not hold.closed.is_set()
    e.value.late.close()
    assert hold.closed.is_set()


def test_past_the_deadline_a_hold_not_yet_started_is_let_go_and_never_started():
    gate = threading.Event()
    hold = _Hold()
    hold.started = False
    import pytest

    def slow_factory():
        gate.wait(5.0)
        return hold

    with pytest.raises(tc.CameraUnavailable, match="open_timeout") as e:
        tc.open_camera(MediaStore(), epoch=1, hold_factory=slow_factory, deadline_s=0.1)
    gate.set()
    assert hold.closed.wait(2.0) and hold.order == [] and e.value.late.hold is None


def test_a_depth_tap_that_runs_past_the_deadline_never_starts_the_owner():
    """Codex depth r1 P2: the deadline passing while the depth picture is being tapped -- the hold is let go, never
    started after the console went on without the camera."""
    gate = threading.Event()
    hold = _Hold()
    hold.started = False
    import pytest

    def slow_depth(_owner):
        gate.wait(5.0)
        return SimpleNamespace(tap=lambda *a: None)

    with pytest.raises(tc.CameraUnavailable, match="open_timeout"):
        tc.open_camera(MediaStore(), epoch=1, hold_factory=lambda: hold, depth_of=slow_depth, deadline_s=0.1)
    gate.set()
    assert hold.closed.wait(2.0) and hold.order == []


def test_the_bridge_makes_the_depth_display_before_the_opening_thread_and_only_binds_it_there():
    """Codex depth r1 P2: the console's depth_of is an attribute bind -- the display is made before the open's
    deadline starts; a display that could not be made is the depth reason only."""
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import teleop_bridge
    import teleop_depth

    made = []
    real = teleop_depth.DepthDisplay
    try:
        teleop_depth.DepthDisplay = lambda *a, **k: made.append(real(*a, **k)) or made[-1]
        depth_of = teleop_bridge._depth_binder(MediaStore(), 3)
        assert len(made) == 1  # made now, not in the opening thread
        owner = _Owner()
        assert depth_of(owner) is made[0] and made[0].loss_probe == owner.loss_probe and made[0].epoch == 3

        def broken(*a, **k):
            raise MemoryError("no room")
        teleop_depth.DepthDisplay = broken
        failing = teleop_bridge._depth_binder(MediaStore(), 3)
    finally:
        teleop_depth.DepthDisplay = real
    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=_Hold, depth_of=failing)
    assert got.depth is None and got.depth_why == "MemoryError: no room" and got.display is not None


def test_no_thread_to_open_in_is_a_reason_not_a_crash(monkeypatch):
    import pytest

    class NoThread:
        def __init__(self, *a, **k):
            pass

        def start(self):
            raise RuntimeError("can't start new thread")

    monkeypatch.setattr(tc.threading, "Thread", NoThread)
    with pytest.raises(tc.CameraUnavailable, match="RuntimeError: can't start new thread"):
        tc.open_camera(MediaStore(), epoch=1, hold_factory=_Hold)


# ---------------------------------------------------------------- camera_model
class _Mount:
    def __init__(self, transform, *, base_z=0.05, rides=True, ref="lower_stop", ref_m=-0.004):
        self.transform, self.base_z_m, self.rides_lift, self.lift_ref, self.lift_ref_m = (
            np.asarray(transform, float), base_z, rides, ref, ref_m)


def _forward_mount(xyz):
    m = np.eye(4)
    m[:3, :3] = tc._OPTICAL_FROM_LINK.T  # noqa: SLF001 -- optical looking along base x, level
    m[:3, 3] = xyz
    return m


def test_the_camera_model_places_the_colour_camera_from_the_rear_axle_on_the_floor_at_lift_zero():
    intr = _Src.color_intr
    model = tc.colour_camera_model(intr, None, _Mount(_forward_mount([0.30, 0.01, 0.20])), rear_offset_m=0.12)
    b = model["base_from_camera"]
    assert (model["width"], model["height"], model["cx"], model["cy"]) == (640, 480, 320.5, 240.5)
    assert np.allclose(b["xyz_m"], [0.42, 0.01, 0.20 + 0.05 + 0.004])  # + base_z, - the lower stop's reading
    assert np.allclose(b["quaternion_xyzw"], [0, 0, 0, 1]) and model["rides_lift"] is True


def test_the_depth_to_colour_extrinsics_move_the_camera():
    """librealsense: p_colour = R p_depth + t, R column-major; the colour camera 15 mm to the depth camera's +x
    (optical, i.e. to the truck's right) -> t = (-0.015, 0, 0)."""
    extr = {"rotation": [1, 0, 0, 0, 1, 0, 0, 0, 1], "translation": [-0.015, 0.0, 0.0]}
    model = tc.colour_camera_model(_Src.color_intr, extr, _Mount(_forward_mount([0.30, 0.0, 0.20]), rides=False),
                                   rear_offset_m=0.0)
    assert np.allclose(model["base_from_camera"]["xyz_m"], [0.30, -0.015, 0.25])


def test_a_late_open_kept_after_the_session_ended_is_closed_then():
    late = tc.LateOpen()
    late.close()
    hold = _Hold()
    late.keep(hold)
    assert hold.closed.is_set() and late.hold is None


def test_a_frame_number_reset_in_the_start_window_rebases_and_keeps_the_display():
    """#45: the depth stream's ``3 -> 1`` right after opening; the colour display takes the same start window."""
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, _rgb(), 3, 100.0)
    d.step(10 * S + 10 * MS)
    d.tap(10 * S + 100 * MS, _rgb(), 1, 33.0)
    d.step(10 * S + 110 * MS)
    assert d.off is None and d.counts["start_reset"] == 1 and d.counts["put"] == 2
    assert store.get("camera_rgb") is not None and d.take_events() == []


def test_past_the_start_window_a_frame_number_going_back_still_turns_the_display_off():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, _rgb(), 3, 100.0)
    d.step(10 * S + 10 * MS)
    late = 10 * S + int(tc.START_RESET_S * S)
    d.tap(late, _rgb(), 33, 2100.0)
    d.step(late + 10 * MS)
    d.tap(late + 100 * MS, _rgb(), 2, 66.0)
    d.step(late + 110 * MS)
    assert store.get("camera_rgb") is None and d.off == "camera_restart: frame 33 -> 2, device ms 2100.000 -> 66.000"


def test_a_repeated_device_time_in_the_start_window_also_rebases():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, _rgb(), 2, 66.0)
    d.step(10 * S + 10 * MS)
    d.tap(10 * S + 100 * MS, _rgb(), 3, 66.0)  # number forward, device time repeated: still the device starting
    d.step(10 * S + 110 * MS)
    assert d.off is None and d.counts["start_reset"] == 1


def test_the_same_frame_again_in_the_start_window_is_skipped_not_put():
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    d.tap(10 * S, _rgb(), 3, 100.0)
    d.step(10 * S + 10 * MS)
    d.tap(10 * S + 100 * MS, _rgb(), 3, 100.0)
    d.step(10 * S + 110 * MS)
    assert d.off is None and d.counts["put"] == 1 and d.counts["start_dup"] == 1 and d.counts["start_reset"] == 0


def test_the_start_window_runs_from_the_first_callback_not_the_first_read():
    """Codex #45 round 2 P2: a display first read 3 s after the stream started (a gated display's late first tick)
    must not open the start window then -- the reset there is a restart, as before #45."""
    store = MediaStore()
    d = tc.CameraDisplay(store, epoch=1)
    for k in range(46):  # 15 fps for 3 s, never read
        d.tap(10 * S + k * 66 * MS, _rgb(), k + 1, 66.0 * (k + 1))
    d.step(10 * S + 45 * 66 * MS + 10 * MS)
    assert d.off is None and d.counts["put"] == 1
    d.tap(10 * S + 46 * 66 * MS, _rgb(), 2, 66.0)
    d.step(10 * S + 46 * 66 * MS + 10 * MS)
    assert d.off == "camera_restart: frame 46 -> 2, device ms 3036.000 -> 66.000"


# --- #27: one hardware reset when a stream never starts -------------------------------------------------------------
class _Lock:
    def __init__(self, log):
        self.log = log

    def release(self):
        self.log.append("release")


class _ROwner(_Owner):
    def __init__(self, log, missing, lost=None, close_fails=False):
        super().__init__()
        self.log, self.missing, self.lost, self.close_fails = log, list(missing), lost, close_fails

    def loss_probe(self):
        return self.lost

    def close(self):
        self.log.append("owner_close")
        if self.close_fails:
            raise OSError("stuck")


class _RHold:
    """As OwnerHold: started on start, close = the owner's close then the lock's release."""

    def __init__(self, log, owner, lock):
        self.log, self.owner, self.lock, self.started, self.order = log, owner, lock, False, []
        self.closed = threading.Event()

    def start(self):
        self.started = True
        self.order.append(("start", self.owner.color_tap is not None))
        self.log.append("start")

    def close(self):
        if self.started:
            self.owner.close()
        if self.lock is not None:
            self.lock.release()
        self.closed.set()


def _rfactory(log, plan, **owner_kw):
    it = iter(plan)
    made = []

    def make(keep=None):
        log.append(("lock", "kept") if keep is not None else "lock")
        h = _RHold(log, _ROwner(log, next(it), **owner_kw), keep[1] if keep is not None else _Lock(log))
        made.append(h)
        return h
    make.made = made
    return make


def _issue(issue_ok):
    import d435i_owner as d4

    if issue_ok is not None and not issue_ok():  # as reset_device: asked right before the command goes out
        raise d4.ResetSkipped("past_deadline")


def _reset(log, info=None, before=None):
    def reset(serial, issue_ok=None):
        if before is not None:
            before()
        _issue(issue_ok)
        log.append(("reset", serial))
        return dict(info or {"gone_s": 0.5, "back_s": 3.0})
    return reset


def test_a_silent_stream_resets_the_device_once_under_the_kept_lock_and_opens_it_afresh():
    log = []
    f = _rfactory(log, [["g", "a"], []])
    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=f, reset=_reset(log))
    a, b = f.made
    assert log == ["lock", "start", "owner_close", ("reset", "123"), ("lock", "kept"), "start"]  # no release between
    assert got.hold is b and b.lock is not None and a.lock is None  # the one lock handed on to the fresh hold
    assert b.owner.color_tap == got.display.tap
    assert got.reset == {"missing": ["g", "a"], "gone_s": 0.5, "back_s": 3.0, "still_missing": []}


def test_no_reset_when_every_stream_came():
    log = []
    f = _rfactory(log, [[]])
    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=f, reset=_reset(log))
    assert log == ["lock", "start"] and got.reset is None and got.hold is f.made[0]


def test_a_reported_loss_is_never_reset():
    log = []
    f = _rfactory(log, [["g"]], lost="device_removed")
    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=f, reset=_reset(log))
    assert log == ["lock", "start"] and got.reset is None


def test_colour_still_silent_after_the_reset_keeps_what_does_come_and_says_so():
    log = []
    depths = []

    def depth_of(owner):
        d = SimpleNamespace(tap=lambda *a: None)
        depths.append(d)
        return d

    f = _rfactory(log, [["color"], ["color"]])
    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=f, reset=_reset(log), depth_of=depth_of)
    assert got.hold is f.made[1] and got.reset["still_missing"] == ["color"]
    assert len(depths) == 2 and got.depth is depths[1]  # the fresh owner's own depth display


def test_a_failed_reset_is_no_picture_with_its_reason_and_the_lock_released():
    import d435i_owner as d4

    log = []

    def reset(serial, issue_ok=None):
        _issue(issue_ok)
        log.append(("reset", serial))
        raise d4.CameraResetFailed("camera_reset_failed: 123 not back within 15 s")

    f = _rfactory(log, [["g"], []])
    with pytest.raises(tc.CameraUnavailable, match="camera_reset:CameraResetFailed.*not back within"):
        tc.open_camera(MediaStore(), epoch=1, hold_factory=f, reset=reset)
    assert log == ["lock", "start", "owner_close", ("reset", "123"), "release"] and len(f.made) == 1


def test_an_owner_that_will_not_close_is_not_reset_and_is_kept_for_the_end():
    log = []
    f = _rfactory(log, [["g"]], close_fails=True)
    with pytest.raises(tc.CameraUnavailable, match="camera_reset:OSError") as err:
        tc.open_camera(MediaStore(), epoch=1, hold_factory=f, reset=_reset(log))
    assert ("reset", "123") not in log
    # handed to the session's late close with its lock (Codex #27 r2 P2-3): the bridge closes it at the end
    assert err.value.late is not None and err.value.late.hold is f.made[0] and f.made[0].lock is not None


def test_past_the_deadline_no_reset_is_made_and_the_started_hold_is_kept_for_the_end():
    log = []
    f = _rfactory(log, [["g"]])
    f_slow = lambda **kw: _slow(f(**kw))  # noqa: E731

    def _slow(h):
        h.owner.first_wait = 0.4
        return h

    with pytest.raises(tc.CameraUnavailable, match="open_timeout") as err:
        tc.open_camera(MediaStore(), epoch=1, hold_factory=f_slow, deadline_s=0.1, reset=_reset(log))
    time.sleep(0.6)
    assert ("reset", "123") not in log and not f.made[0].closed.is_set() and err.value.late.hold is f.made[0]


def test_a_reset_under_way_holds_the_start_even_past_the_soft_extension():
    """Codex #27 r1 P2-1: the console never starts while an issued reset runs (capped at twice the extension)."""
    log = []

    def slow_reset(serial, issue_ok=None):
        _issue(issue_ok)
        time.sleep(0.5)  # issued: the start waits for it past the soft extension
        log.append(("reset", serial))
        return {}

    f = _rfactory(log, [["g"], []])
    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=f, deadline_s=0.05, reset_extra_s=0.3, reset=slow_reset)
    assert got.hold is f.made[1] and got.reset["missing"] == ["g"]


def test_a_loss_reported_while_the_owner_closes_is_not_reset():
    """Codex #27 r2 P2-4: the loss callback can run during the close; checked again before the reset is issued."""
    log = []
    f = _rfactory(log, [["g"]])

    def make(**kw):
        h = f(**kw)
        real = h.owner.close

        def close():
            real()
            h.owner.lost = "device_removed"  # reported during the stop
        h.owner.close = close
        return h

    with pytest.raises(tc.CameraUnavailable, match="ResetSkipped: lost:device_removed"):
        tc.open_camera(MediaStore(), epoch=1, hold_factory=make, reset=_reset(log))
    assert ("reset", "123") not in log and log[-1] == "release"


def test_the_fresh_owner_gets_the_extension_after_a_reset_that_ended_before_the_deadline():
    """Codex #27 r2 P2-2: a quick reset, then a slow fresh start past the first deadline -- still waited for."""
    log = []
    f = _rfactory(log, [["g"], []])

    def make(**kw):
        h = f(**kw)
        if kw.get("keep") is not None:
            h.owner.first_wait = 0.3  # the fresh owner's first frames come late
        return h

    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=make, deadline_s=0.1, reset_extra_s=2.0,
                         reset=_reset(log))
    assert got.hold is f.made[1]


def test_a_start_that_gave_up_before_the_command_went_out_sends_no_reset():
    """Codex #27 r3 P2-1: a slow device lookup before the command, the start gives up meanwhile -- nothing is sent."""
    log = []
    f = _rfactory(log, [["g"], []])
    with pytest.raises(tc.CameraUnavailable, match="open_timeout"):
        tc.open_camera(MediaStore(), epoch=1, hold_factory=f, deadline_s=0.05, reset_extra_s=0.2,
                       reset=_reset(log, before=lambda: time.sleep(0.5)))
    time.sleep(0.6)
    assert ("reset", "123") not in log and log[-1] == "release"


def test_after_the_reset_only_the_fresh_owner_s_deadline_counts():
    """Codex #27 r3 P2-2: a reset that took long, then the fresh owner within reset_extra_s of its end -- opened."""
    log = []
    f = _rfactory(log, [["g"], []])

    def make(**kw):
        h = f(**kw)
        if kw.get("keep") is not None:
            h.owner.first_wait = 0.25
        return h

    got = tc.open_camera(MediaStore(), epoch=1, hold_factory=make, deadline_s=0.05, reset_extra_s=0.4,
                         reset=_slow_issued(log, 0.35))  # 0.35 s issued + 0.25 s fresh start > the old 2x cap
    assert got.hold is f.made[1]


def _slow_issued(log, s):
    def reset(serial, issue_ok=None):
        _issue(issue_ok)
        time.sleep(s)
        log.append(("reset", serial))
        return {}
    return reset
