# tests/unit/test_capture_d435i_noise.py
"""The parts of the D435i noise capture that run without a camera: frame checks and the saved record."""
import json

import numpy as np
import pytest
from PIL import Image

from tools import capture_d435i_noise as cap

SETUP = {"label": "wall_2m", "distance_m": 2.003, "distance_method": "laser rangefinder", "surface": "wall",
         "reference_flat": False, "roi": [200, 150, 440, 330], "notes": ""}
DEVICE = {"name": "Intel RealSense D435I", "serial_sha256": "ab", "firmware": "5.16", "sdk": "2.55",
          "depth_scale_m": 0.001, "stream": {"width": 640, "height": 480, "fps": 30, "format": "z16"},
          "intrinsics": {"fx": 385.0, "fy": 385.0, "ppx": 320.0, "ppy": 240.0, "model": "brown_conrady",
                         "coeffs": [0, 0, 0, 0, 0]},
          "options": {"visual_preset": 1, "enable_auto_exposure": 0, "exposure": 8500, "gain": 16,
                      "emitter_enabled": 1, "laser_power": 150}, "aligned_to_color": False,
          "post_processing": []}


def _frames(n=3):
    return [cap.Frame(np.full((480, 640), 2003 + i, np.uint16), 100 + i, 1000.0 + 33.3 * i, "global_time")
            for i in range(n)]


def test_the_record_keeps_raw_z16_and_every_setting(tmp_path):
    cap.write_capture(tmp_path / "wall_2m", _frames(), DEVICE, SETUP, warmup_s=300.0)
    meta = json.loads((tmp_path / "wall_2m" / "capture.json").read_text())
    assert meta["device"]["depth_scale_m"] == 0.001 and meta["setup"]["distance_m"] == 2.003
    assert [f["number"] for f in meta["frames"]] == [100, 101, 102] and meta["warmup_s"] == 300.0
    raw = np.asarray(Image.open(tmp_path / "wall_2m" / "z16_000000.png"))
    assert raw.dtype == np.uint16 and raw[0, 0] == 2003


def test_dropped_or_repeated_frames_are_reported():
    frames = _frames(4)
    frames[2] = frames[1]
    report = cap.frame_report(frames)
    assert report["repeated"] == 1 and report["gaps"] == [{"after": 101, "missing": 1}]


@pytest.mark.parametrize("change", [{"distance_m": None}, {"label": ""}, {"roi": [10, 10, 5, 20]}])
def test_the_setup_must_say_what_was_measured(change):
    with pytest.raises(ValueError):
        cap.check_setup({**SETUP, **change}, width=640, height=480)


def test_post_processing_must_be_off():
    with pytest.raises(ValueError, match="post-processing"):
        cap.write_capture("unused", _frames(), {**DEVICE, "post_processing": ["spatial"]}, SETUP, warmup_s=300.0)


# --- the device lock before the start (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1) -------------------------
class _FakeRs:
    """Just enough of pyrealsense2 to see the order: the device chosen, then the pipeline started on that serial."""

    def __init__(self, serial="SN7", *, start_ok=False, stop_ok=True):
        self.serial, self.events = serial, []
        self.start_ok, self.stop_ok = start_ok, stop_ok
        rs = self

        class Dev:
            def get_info(self, key):
                return rs.serial if key == "serial" else "x"

        class Ctx:
            def query_devices(self):
                return [Dev()]

        class Config:
            def enable_stream(self, *a):
                rs.events.append(("enable_stream",))

            def enable_device(self, serial):
                rs.events.append(("enable_device", serial))

        class Pipeline:
            def start(self, config):
                from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

                try:
                    DeviceLock(rs.serial).acquire().release()
                    held = False
                except CameraBusy:
                    held = True
                rs.events.append(("start", held))
                if rs.start_ok:  # started; the capture body then breaks on the profile
                    return type("profile", (), {"get_device": lambda self: (_ for _ in ()).throw(
                        RuntimeError("capture broke"))})()
                raise RuntimeError("stop here")  # the rest of the capture needs a camera

            def stop(self):
                rs.events.append(("stop",))
                if not rs.stop_ok:
                    raise RuntimeError("stop failed")

        self.context, self.config, self.pipeline = Ctx, Config, Pipeline
        self.camera_info = type("ci", (), {"serial_number": "serial"})
        self.stream = type("st", (), {"depth": "depth"})
        self.format = type("fm", (), {"z16": "z16"})


def _args():
    import argparse

    return argparse.Namespace(width=640, height=480, fps=30)


def test_the_capture_locks_the_serial_before_it_starts_that_device():
    from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

    rs = _FakeRs()
    with pytest.raises(RuntimeError, match="stop here"):
        cap.capture(_args(), rs=rs)
    assert ("enable_device", "SN7") in rs.events
    assert ("start", True) in rs.events  # started under the lock, on the serial it locked
    DeviceLock("SN7").acquire().release()  # released once the pipeline is stopped
    held = DeviceLock("SN7").acquire()
    try:
        rs2 = _FakeRs()
        with pytest.raises(CameraBusy):
            cap.capture(_args(), rs=rs2)
        assert not any(e[0] == "start" for e in rs2.events)  # never started while another holds it
    finally:
        held.release()



def _locked(serial="SN7"):
    from forklift_core.sensors.device_lock import CameraBusy, DeviceLock

    try:
        DeviceLock(serial).acquire().release()
    except CameraBusy:
        return True
    return False


def test_a_start_that_fails_and_a_stop_that_fails_keep_the_lock():
    """Codex round 1 P2-1: a partial start then a failed stop may still stream -- the lock is not released."""
    with pytest.raises(RuntimeError):
        cap.capture(_args(), rs=_FakeRs(stop_ok=False))
    assert _locked()


def test_a_capture_that_fails_after_a_clean_stop_releases_the_lock():
    rs = _FakeRs(start_ok=True)
    with pytest.raises(RuntimeError, match="capture broke"):
        cap.capture(_args(), rs=rs)
    assert ("stop",) in rs.events and not _locked()


def test_a_capture_that_fails_and_a_stop_that_fails_keep_the_lock():
    with pytest.raises(RuntimeError):
        cap.capture(_args(), rs=_FakeRs(start_ok=True, stop_ok=False))
    assert _locked()
