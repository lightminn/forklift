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
        return 1000.0 + self.n * 5.0

    def get_frame_timestamp_domain(self):
        return "timestamp_domain.hardware_clock"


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


def make_owner(tmp_path, *, depth_kw=None, motion_kw=None, lock=None):
    import yaml

    raw = yaml.safe_load((REPO / "config/real/depth.yaml").read_text())
    raw["stream"].update(width=64, height=48, fps=15)
    p = tmp_path / "depth.yaml"
    p.write_text(yaml.safe_dump(raw))
    floor = _floor_depth(0.30, 20.0)
    stereo = StreamingStereo([FloorProfile("stream.depth", w=64, h=48, fps=15)],
                             _Streamer(lambda n: DepthFrame(n, floor), 0.01, **(depth_kw or {})))
    motion = StreamingMotion([Profile("stream.gyro", "format.motion_xyz32f", fps=200),
                              Profile("stream.accel", "format.motion_xyz32f", fps=200)],
                             _Streamer(MotionFrame, 0.002, **(motion_kw or {})))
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
