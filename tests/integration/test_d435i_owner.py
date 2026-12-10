"""tools/d435i_owner.py (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1, 5a): motion and depth on one device
object under the per-serial lock, and the stationary calibration face -- an unbroken take or a refusal."""

from __future__ import annotations

import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
sys.path.insert(0, str(REPO / "tests" / "unit" / "station"))
import d435i_owner as own  # noqa: E402
from test_calibration import INTR, _floor_depth  # noqa: E402
from test_depth_device import Profile, Stereo, _busy, fake_rs  # noqa: E402

from forklift_core.sensors.depth_cfg import load_depth_config  # noqa: E402
from forklift_core.sensors.device_lock import CameraBusy, DeviceLock  # noqa: E402
from forklift_core.sensors.stationary import StationaryRefused  # noqa: E402

G = (0.0, -9.2, -3.4)


class _Streamer:
    """Calls the SDK callback from its own thread every ``period_s`` until stopped; ``pause_at`` holds back once."""

    def __init__(self, make_frame, period_s, *, pause_at=None, pause_s=0.0, backwards_at=None):
        self.make, self.period, self.pause_at, self.pause_s, self.back = make_frame, period_s, pause_at, pause_s, backwards_at
        self._stop = threading.Event()
        self.thread = None

    def start(self, cb):
        def run():
            n = 0
            while not self._stop.is_set():
                if n == self.pause_at:
                    time.sleep(self.pause_s)
                cb(self.make(n - 2 if self.back is not None and n >= self.back else n))
                n += 1
                time.sleep(self.period)

        self._stop.clear()
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def stop(self):
        self._stop.set()
        if self.thread is not None:
            self.thread.join(1.0)


class FloorProfile(Profile):
    """The 64 x 48 depth profile of the floor frames, with their intrinsics (test_calibration.INTR)."""

    def get_intrinsics(self):
        return type("i", (), {**INTR, "model": "distortion.brown_conrady"})


class DepthFrame:
    def __init__(self, n, buf):
        self.n, self.buf = n, buf

    def as_depth_frame(self):
        return self

    def get_data(self):
        return self.buf

    def get_units(self):
        return 0.001

    def get_frame_number(self):
        return self.n

    def get_timestamp(self):
        return 1000.0 + self.n * 66.7

    def get_frame_timestamp_domain(self):
        return "timestamp_domain.hardware_clock"

    def supports_frame_metadata(self, k):
        return False


class MotionFrame:
    step_ms = 5.0
    domain = "timestamp_domain.hardware_clock"

    def __init__(self, n):
        self.n = n

    def as_motion_frame(self):
        return self

    def get_motion_data(self):
        return type("v", (), {"x": G[0], "y": G[1], "z": G[2]})

    def supports_frame_metadata(self, k):
        return False

    def get_profile(self):
        return Profile("stream.accel", "format.motion_xyz32f", fps=200)

    def get_timestamp(self):
        return 1000.0 + self.n * self.step_ms

    def get_frame_timestamp_domain(self):
        return self.domain


class StreamingStereo(Stereo):
    def __init__(self, profiles, streamer, **kw):
        super().__init__(profiles, **kw)
        self.streamer = streamer

    def start(self, cb):
        super().start(cb)
        self.streamer.start(cb)

    def stop(self):
        self.streamer.stop()
        super().stop()


class StreamingMotion(StreamingStereo):
    def get_info(self, key):
        return "Motion Module"

    def open(self, profiles):
        self.events.append(("open", len(profiles)))


def make_owner(tmp_path, *, depth_kw=None, motion_kw=None, lock=None, motion_frame=None):
    import yaml

    raw = yaml.safe_load((REPO / "config/real/depth.yaml").read_text())
    raw["stream"].update(width=64, height=48, fps=15)
    p = tmp_path / "depth.yaml"
    p.write_text(yaml.safe_dump(raw))
    floor = _floor_depth(0.30, 20.0)
    frame = motion_frame or MotionFrame
    stereo = StreamingStereo([FloorProfile("stream.depth", w=64, h=48, fps=15)],
                             _Streamer(lambda n: DepthFrame(n, floor), 0.01, **(depth_kw or {})))
    motion = StreamingMotion([Profile("stream.gyro", "format.motion_xyz32f", fps=200),
                              Profile("stream.accel", "format.motion_xyz32f", fps=200)],
                             # sent at the device time's own pace (a device clock outrunning the host is refused)
                             _Streamer(frame, frame.step_ms / 1000.0, **(motion_kw or {})))
    rs = fake_rs(stereo, motion)
    return own.D435iOwner(depth_cfg=load_depth_config(p), rs=rs, lock=lock, accel_gap_s=0.05, depth_gap_s=0.3), rs


def test_a_stationary_take_from_both_streams_on_one_device(tmp_path):
    owner, _ = make_owner(tmp_path)
    assert owner.serial == "SN1"
    owner.start()
    try:
        accel = owner.stationary_samples("accel", 50, timeout_s=2.0)
        depth = owner.stationary_samples("depth", 3, timeout_s=2.0)
    finally:
        owner.close()
    assert accel.shape == (50, 3) and np.allclose(accel[0], G)
    assert len(depth) == 3 and depth[0].shape == (48, 64)
    assert owner.depth_intrinsics["width"] == 64 and owner.depth_scale == 0.001
    assert not _busy()


def test_a_receive_gap_throws_the_take_away(tmp_path):
    owner, _ = make_owner(tmp_path, motion_kw={"pause_at": 10, "pause_s": 0.2})
    owner.start()
    try:
        with pytest.raises(StationaryRefused) as e:
            owner.stationary_samples("accel", 100, timeout_s=2.0)
    finally:
        owner.close()
    assert e.value.code == "receive_gap"


def test_a_device_time_going_back_throws_the_take_away(tmp_path):
    owner, _ = make_owner(tmp_path, depth_kw={"backwards_at": 2})
    owner.start()
    try:
        with pytest.raises(StationaryRefused) as e:
            owner.stationary_samples("depth", 5, timeout_s=2.0)
    finally:
        owner.close()
    assert e.value.code == "clock_anomaly"


def test_the_device_lost_throws_the_take_away(tmp_path):
    owner, rs = make_owner(tmp_path, motion_kw={"pause_at": 3, "pause_s": 0.5})
    owner.start()

    class Info:
        def was_removed(self, dev):
            return True

    threading.Timer(0.05, lambda: rs.context.cb(Info())).start()
    try:
        with pytest.raises(StationaryRefused) as e:
            owner.stationary_samples("accel", 100, timeout_s=2.0)
    finally:
        owner.close()
    assert e.value.code == "device_lost"


def test_too_few_samples_in_time_is_refused(tmp_path):
    owner, _ = make_owner(tmp_path)
    owner.start()
    try:
        with pytest.raises(StationaryRefused) as e:
            owner.stationary_samples("depth", 1000, timeout_s=0.2)
    finally:
        owner.close()
    assert e.value.code == "too_few_samples"


def test_a_lock_held_by_the_caller_stays_held_after_close(tmp_path):
    lock = DeviceLock("SN1").acquire()
    try:
        owner, _ = make_owner(tmp_path, lock=lock)
        owner.start()
        owner.stationary_samples("accel", 5, timeout_s=2.0)
        owner.close()
        assert lock.held and _busy()  # the caller writes the configuration still under it
    finally:
        lock.release()
    assert not _busy()


def test_a_lock_for_another_serial_is_refused_before_anything_is_written(tmp_path):
    lock = DeviceLock("SN2").acquire()
    try:
        owner, rs = make_owner(tmp_path, lock=lock)
        with pytest.raises(own.CameraLockRefused) as e:
            owner.start()
        assert e.value.code == "camera_lock_other_serial"
    finally:
        lock.release()


def test_another_holder_is_busy(tmp_path):
    lock = DeviceLock("SN1").acquire()
    try:
        owner, _ = make_owner(tmp_path)
        with pytest.raises(CameraBusy):
            owner.start()
    finally:
        lock.release()


# --- Codex round 1 P2-4: loss, close and the success return decided under one lock --------------------------------------
def test_a_loss_after_the_take_filled_but_before_it_returned_refuses(tmp_path, monkeypatch):
    owner, _ = make_owner(tmp_path)
    owner.start()
    real_wait = own.StationaryCollector.wait

    def wait_then_lose(self, timeout_s):
        done = real_wait(self, timeout_s)
        owner._on_lost("unplugged")  # the loss is decided after the last sample and before the return
        return done

    monkeypatch.setattr(own.StationaryCollector, "wait", wait_then_lose)
    try:
        with pytest.raises(StationaryRefused) as e:
            owner.stationary_samples("accel", 20, timeout_s=2.0)
    finally:
        owner.close()
    assert e.value.code == "device_lost"


def test_no_sample_is_taken_once_the_loss_is_decided(tmp_path):
    owner, _ = make_owner(tmp_path)
    c = own.StationaryCollector(n=2, gap_s=1.0)
    owner._running = True
    owner._active["accel"] = c
    owner._on_lost("unplugged")
    owner._route("accel", 1.0, (0.0, 0.0, 9.8), "d")
    owner._route("accel", 1.005, (0.0, 0.0, 9.8), "d")
    with pytest.raises(StationaryRefused) as e:
        c.result()
    assert e.value.code == "device_lost"


def test_close_wakes_a_running_take(tmp_path):
    owner, _ = make_owner(tmp_path, motion_kw={"pause_at": 3, "pause_s": 5.0})
    owner.start()
    out = {}

    def take():
        try:
            owner.stationary_samples("accel", 100, timeout_s=10.0)
        except StationaryRefused as e:
            out["code"] = e.code

    t = threading.Thread(target=take)
    t.start()
    time.sleep(0.1)
    t0 = time.monotonic()
    owner.close()
    t.join(2.0)
    assert not t.is_alive() and time.monotonic() - t0 < 2.0
    assert out["code"] == "owner_closed"


def test_a_time_domain_change_throws_the_take_away(tmp_path):
    class Switching(MotionFrame):
        def get_frame_timestamp_domain(self):
            return "timestamp_domain.global_time" if self.n >= 5 else "timestamp_domain.hardware_clock"

    owner, _ = make_owner(tmp_path, motion_frame=Switching)
    owner.start()
    try:
        with pytest.raises(StationaryRefused) as e:
            owner.stationary_samples("accel", 50, timeout_s=2.0)
    finally:
        owner.close()
    assert e.value.code == "clock_anomaly"


# --- Codex round 1 P2-5: a stand judged by its device-time span and the opened rate ------------------------------------
def test_a_window_take_spans_the_device_time_and_counts_against_the_opened_rate(tmp_path):
    class Fast(MotionFrame):
        step_ms = 4.0  # 250 Hz: a count of 200 Hz x span would end early

    owner, _ = make_owner(tmp_path, motion_frame=Fast)
    owner.start()
    try:
        a, span = owner.stationary_window("accel", span_s=0.5, min_share=0.9, timeout_s=3.0)
    finally:
        owner.close()
    assert owner.accel_hz == 200 and span >= 0.5 and len(a) >= 0.9 * 0.5 * 200


def test_a_window_with_too_few_samples_for_the_opened_rate_is_refused(tmp_path):
    class Sparse(MotionFrame):
        step_ms = 20.0  # 50 Hz on a 200 Hz profile

    owner, _ = make_owner(tmp_path, motion_frame=Sparse)
    owner.start()
    try:
        with pytest.raises(StationaryRefused) as e:
            owner.stationary_window("accel", span_s=0.5, min_share=0.9, timeout_s=3.0)
    finally:
        owner.close()
    assert e.value.code == "too_few_samples"


# --- #27: the start's wait for every stream, and the one hardware reset ----------------------------------------------
class GyroAccelFrame(MotionFrame):
    """Gyro and accel by turns, as the real motion module sends both."""

    def get_profile(self):
        return Profile("stream.gyro" if self.n % 2 else "stream.accel", "format.motion_xyz32f", fps=200)


def test_every_stream_s_first_arrival_is_waited_for(tmp_path):
    owner, _ = make_owner(tmp_path, motion_frame=GyroAccelFrame)
    assert owner.missing_first() == ["g", "a", "depth"]  # nothing before the start
    owner.start()
    try:
        assert owner.wait_first(2.0) == []
    finally:
        owner.close()


def test_a_stream_that_never_starts_is_named_after_the_wait(tmp_path):
    owner, _ = make_owner(tmp_path)  # the plain fake sends accel only: the gyro never comes
    owner.start()
    try:
        t0 = time.monotonic()
        assert owner.wait_first(0.5) == ["g"]
        assert time.monotonic() - t0 >= 0.5
    finally:
        owner.close()


class _Dev:
    def __init__(self, bus, serial):
        self.bus, self.serial = bus, serial

    def get_info(self, key):
        return self.serial

    def hardware_reset(self):
        self.bus.reset_at = self.bus.clock()
        if self.bus.notify and self.bus.cb is not None:  # the SDK's devices-changed callback: this device removed
            self.bus.cb(type("info", (), {"was_removed": lambda _s, d: d.serial == self.serial})())


class _Bus:
    """A device list in time: after a reset the serial is gone from ``gone`` s to ``back`` s (None: never back;
    ``gone`` None: never leaves); ``notify`` sends the removal by the devices-changed callback at the reset."""

    def __init__(self, serial="SN1", gone=0.6, back=2.0, notify=False):
        self.serial, self.gone, self.back, self.notify = serial, gone, back, notify
        self.t, self.reset_at, self.cb, self.contexts = 0.0, None, None, 0
        bus = self

        def context():
            bus.contexts += 1
            return bus

        self.rs = type("rs", (), {"camera_info": type("ci", (), {"serial_number": "sn"}),
                                  "context": staticmethod(context)})

    def clock(self):
        return self.t

    def sleep(self, s):
        self.t += s

    def set_devices_changed_callback(self, cb):
        self.cb = cb

    def query_devices(self):
        if self.reset_at is not None and self.gone is not None:
            dt = self.t - self.reset_at
            if dt >= self.gone and (self.back is None or dt < self.back):
                return []
        return [_Dev(self, self.serial)]


def test_reset_device_waits_for_the_device_to_leave_and_come_back_on_one_context():
    bus = _Bus()
    info = own.reset_device("SN1", rs=bus.rs, clock=bus.clock, sleep=bus.sleep, poll_s=0.1)
    assert bus.reset_at == 0.0 and info["gone_s"] == pytest.approx(0.6) and info["back_s"] == pytest.approx(2.0)
    assert bus.contexts == 1  # one context for the list, the callback and every poll (Codex #27 r1 P2-4)


def test_a_removal_the_poll_misses_is_seen_by_the_callback():
    bus = _Bus(gone=None, notify=True)  # back before any poll could see it gone
    info = own.reset_device("SN1", rs=bus.rs, clock=bus.clock, sleep=bus.sleep, poll_s=0.1)
    assert info["gone_s"] == 0.0


def test_a_device_never_seen_leaving_is_no_reset():
    bus = _Bus(gone=None)
    with pytest.raises(own.CameraResetFailed, match="never seen leaving"):
        own.reset_device("SN1", rs=bus.rs, clock=bus.clock, sleep=bus.sleep, poll_s=0.1, gone_s=1.0)


def test_reset_device_refuses_a_device_that_does_not_come_back_or_is_not_listed():
    bus = _Bus(back=None)
    with pytest.raises(own.CameraResetFailed, match="not back within"):
        own.reset_device("SN1", rs=bus.rs, clock=bus.clock, sleep=bus.sleep, poll_s=0.1, back_s=3.0)
    with pytest.raises(own.CameraResetFailed, match="not listed"):
        own.reset_device("OTHER", rs=_Bus().rs)


def test_an_sdk_error_during_the_reset_is_the_reset_s():
    bus = _Bus()

    def boom():
        raise RuntimeError("usb")

    bus.query_devices = boom
    with pytest.raises(own.CameraResetFailed, match="query_devices RuntimeError: usb"):
        own.reset_device("SN1", rs=bus.rs)


class _L:
    def __init__(self, log):
        self.log = log

    def release(self):
        self.log.append("release")


def _old(log, close_fails=False):
    def close():
        log.append("owner_close")
        if close_fails:
            raise OSError("stuck")

    h = own.OwnerHold(type("O", (), {"serial": "SN1", "close": staticmethod(close)})(), _L(log))
    h.started = True
    return h


def test_reset_and_rehold_keeps_the_lock_across_the_reset_and_hands_it_on():
    log = []
    old = _old(log)
    lock = old.lock
    new, info = own.reset_and_rehold(old, lambda serial, lk: log.append(("build", serial, lk is lock)) or "fresh",
                                     reset=lambda serial: log.append(("reset", serial)) or {"back_s": 1})
    assert log == ["owner_close", ("reset", "SN1"), ("build", "SN1", True)] and new == "fresh"
    assert old.lock is None and not old.started
    old.close()  # the old hold releases nothing more
    assert "release" not in log


def test_a_failed_reset_releases_the_lock_and_a_failed_close_resets_nothing():
    log = []
    with pytest.raises(own.CameraResetFailed):
        own.reset_and_rehold(_old(log), lambda s, lk: None,
                             reset=lambda s: (_ for _ in ()).throw(own.CameraResetFailed("camera_reset_failed: x")))
    assert log == ["owner_close", "release"]
    log2 = []
    stuck = _old(log2, close_fails=True)
    with pytest.raises(OSError):
        own.reset_and_rehold(stuck, lambda s, lk: None, reset=lambda s: log2.append("reset"))
    assert log2 == ["owner_close"] and stuck.lock is not None and stuck.started


def test_a_rehold_opens_the_same_serial_and_releases_the_kept_lock_when_it_is_gone():
    log = []
    with pytest.raises(RuntimeError, match="OTHER not listed after the reset"):
        own.hold_d435i(None, None, accel_hz=200, gyro_hz=200, accel_gap_s=0.05, rs=_Bus().rs,
                       keep=("OTHER", _L(log)))
    assert log == ["release"]


def test_a_rehold_builds_the_owner_on_the_kept_serial_under_the_kept_lock(tmp_path):
    lock = DeviceLock("SN1").acquire()
    owner, rs = make_owner(tmp_path)  # its fake_rs lists SN1
    try:
        hold = own.hold_d435i(owner.depth_cfg, None, accel_hz=200, gyro_hz=200, accel_gap_s=0.05, rs=rs,
                              keep=("SN1", lock))
        assert hold.lock is lock and hold.owner.serial == "SN1"
        hold.close()  # never started: releases the kept lock
        assert not _busy()
    finally:
        if lock.held:
            lock.release()


def test_go_after_the_close_can_stop_the_reset_and_releases_the_lock():
    log = []
    with pytest.raises(own.ResetSkipped, match="lost:device_removed"):
        own.reset_and_rehold(_old(log), lambda s, lk: None, reset=lambda s: log.append("reset"),
                             go=lambda owner: "lost:device_removed")
    assert log == ["owner_close", "release"]


def test_a_rebuild_that_fails_releases_the_kept_lock_and_reset_done_runs_once():
    log = []

    def rehold(serial, lk):
        raise TypeError("unexpected keyword argument 'keep'")

    with pytest.raises(TypeError):
        own.reset_and_rehold(_old(log), rehold, reset=lambda s: log.append("reset") or {},
                             reset_done=lambda: log.append("reset_done"))
    assert log == ["owner_close", "reset", "reset_done", "release"]


def test_an_empty_device_list_on_the_rehold_releases_the_kept_lock():
    log = []
    bus = _Bus()
    bus.query_devices = lambda: []
    with pytest.raises(RuntimeError, match="no RealSense device"):
        own.hold_d435i(None, None, accel_hz=200, gyro_hz=200, accel_gap_s=0.05, rs=bus.rs, keep=("SN1", _L(log)))
    assert log == ["release"]


def test_issue_ok_is_asked_right_before_the_command_and_can_stop_it():
    bus = _Bus()
    with pytest.raises(own.ResetSkipped, match="past_deadline"):
        own.reset_device("SN1", rs=bus.rs, clock=bus.clock, sleep=bus.sleep, issue_ok=lambda: False)
    assert bus.reset_at is None  # nothing sent
