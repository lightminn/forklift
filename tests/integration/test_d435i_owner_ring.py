"""tools/d435i_owner.py 5b-1 (docs/design/2026-12-03-p3-calibrate-d435i-owner.md 2.1-2.2, 2.5): the colour stream on
the same device object, t1 stamped on the callback's entry, the capture's fingerprint, and the frame ring fed by the
owner -- diagnostic until camera_owner.yaml approves the opened capture."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
import d435i_owner as own  # noqa: E402
from test_depth_device import Frame, Motion, Profile, Stereo, _busy, fake_rs  # noqa: E402

from forklift_core.sensors import camera_owner_cfg as co  # noqa: E402
from forklift_core.sensors.depth_cfg import load_depth_config  # noqa: E402

MS = 1_000_000
CAPTURE_KEYS = co.DEPTH_APPLIES


class Clock:
    def __init__(self):
        self.t = 5_000 * MS

    def __call__(self):
        return self.t


class Extr:
    rotation = [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]
    translation = [0.015, 0.0, 0.0]


class DepthProfile(Profile):
    def get_extrinsics_to(self, other):
        return Extr()


class ColourFrame:
    def __init__(self, n, clock):
        self.n, self.clock = n, clock

    def as_video_frame(self):
        return self

    def get_data(self):
        self.clock.t += 3 * MS  # the copy takes time: t1 must be read before it
        return np.zeros((4, 4, 3), np.uint8)

    def get_frame_number(self):
        return 500 + self.n

    def get_timestamp(self):
        return 2000.0 + self.n * 66.7

    def get_frame_timestamp_domain(self):
        return "timestamp_domain.hardware_clock"

    def supports_frame_metadata(self, k):
        return False


class Rgb(Stereo):
    def get_info(self, key):
        return "RGB Camera"


class MotionPair(Motion):
    def open(self, profiles):
        self.events.append(("open", len(profiles)))


def rig(*, colour=True, rgb_readback=None, rgb_profiles=None):
    stereo = Stereo([DepthProfile("stream.depth")])
    motion = MotionPair([Profile("stream.gyro", fmt="format.motion_xyz32f", fps=200),
                         Profile("stream.accel", fmt="format.motion_xyz32f", fps=200)])
    rgb = Rgb(rgb_profiles if rgb_profiles is not None else [Profile("stream.color", fmt="format.rgb8")],
              readback=rgb_readback)
    rs = fake_rs(stereo, motion)
    rs.dev.query_sensors = lambda: [stereo, motion, rgb]
    rs.stream.color = "stream.color"
    rs.format.rgb8 = "format.rgb8"
    return rs, stereo, motion, rgb


def owner_cfg(**timing):
    raw = yaml.safe_load((REPO / "config/real/camera_owner.yaml").read_text())
    raw.update(timing)
    return co.camera_owner_from(raw)


def depth_cfg_bound(tmp_path, capture):
    raw = yaml.safe_load((REPO / "config/real/depth.yaml").read_text())
    raw["timing"].update({"delay_bound_s": 0.04, "basis": "engineering", "decision_id": "d", "basis_doc": "x.md",
                          "applies_to": {k: capture[k] for k in CAPTURE_KEYS}})
    p = tmp_path / "depth.yaml"
    p.write_text(yaml.safe_dump(raw))
    return load_depth_config(p)


def make_owner(rs, clock, *, depth_cfg=None, cam=None, colour=True):
    return own.D435iOwner(depth_cfg=depth_cfg or load_depth_config(), accel_gap_s=0.05, depth_gap_s=0.3, rs=rs,
                          now_ns=clock, camera=cam if cam is not None else owner_cfg(),
                          colour=colour, host_id="m" * 32, image_id="img", mount_record="0123456789ab")


def stream(stereo, rgb, clock, frames=4):
    """One depth then one colour frame per 67 ms (54 + 10 + the colour copy's 3), as the fake device times run."""
    for k in range(frames):
        clock.t += 54 * MS
        stereo.cb(Frame(k, np.zeros((4, 4), np.uint16)))
        clock.t += 10 * MS
        rgb.cb(ColourFrame(k, clock))


def test_the_colour_stream_opens_on_the_same_device_after_depth_with_its_exact_profile():
    rs, stereo, motion, rgb = rig()
    o = make_owner(rs, Clock())
    o.start()
    assert ("open", 640, 480, 15) in rgb.events and ("start",) in rgb.events
    assert rgb.opts.get("option.global_time_enabled") == 0.0
    o.close()
    assert ("stop",) in rgb.events and ("close",) in rgb.events
    assert not _busy()


def test_no_exact_colour_profile_refuses_and_nothing_stays_streaming():
    rs, stereo, motion, rgb = rig(rgb_profiles=[Profile("stream.color", fmt="format.rgb8", w=1280, h=720)])
    o = make_owner(rs, Clock())
    with pytest.raises(RuntimeError, match="colour"):
        o.start()
    assert stereo.events[-2:] == [("stop",), ("close",)]
    assert not _busy()


def test_a_colour_option_read_back_differently_refuses():
    rs, stereo, motion, rgb = rig(rgb_readback={"global_time_enabled": 1.0})
    o = make_owner(rs, Clock())
    with pytest.raises(RuntimeError, match="colour options"):
        o.start()
    assert not _busy()


def test_without_an_approval_every_ring_frame_is_diagnostic():
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    stream(stereo, rgb, clock)
    assert o.ring.window(0, clock.t, 1, clock.t) is None
    assert o.ring.counts["diagnostic"] == 8
    o.close()


def test_an_approved_capture_gives_windows_with_colour_t1_read_before_the_copy(tmp_path):
    rs, stereo, motion, rgb = rig()
    probe = make_owner(rs, Clock())
    probe.start()
    profile, capture = probe.profile_sha256, probe.depth_capture()
    probe.close()
    dcfg = depth_cfg_bound(tmp_path, capture)
    cam = owner_cfg(concurrent_applies_to={"profile_sha256": profile,
                                           "depth_timing_sha256": co.depth_timing_sha256(dcfg)})
    raw = yaml.safe_load((REPO / "config/real/camera_owner.yaml").read_text())
    raw["concurrent_applies_to"] = cam.concurrent_applies_to
    raw["color"]["timing"].update({"delay_bound_s": 0.03, "basis": "engineering", "decision_id": "c",
                                   "basis_doc": "c.md", "applies_to": {"profile_sha256": profile}})
    cam = co.camera_owner_from(raw)
    clock = Clock()
    o = make_owner(rs, clock, depth_cfg=dcfg, cam=cam)
    o.start()
    assert o.profile_sha256 == profile
    stream(stereo, rgb, clock)
    w = o.ring.window(0, clock.t, 3, clock.t)
    assert [f["frame_number"] for f in w.frames] == [1, 2, 3]
    assert w.profile_sha256 == profile and w.mount_record == "0123456789ab"
    c = w.frames[-1]["color"]
    assert c is not None and c["frame_number"] == 503
    assert c["t1_ns"] == w.frames[-1]["t1_ns"] + 10 * MS  # read on entry, before the 3 ms copy
    assert c["extrinsics"]["translation"] == [0.015, 0.0, 0.0] and c["intrinsics"]["fx"] == 388.8
    o.close()


def test_one_option_read_back_differently_is_another_fingerprint():
    """``auto_exposure_limit`` is left at the device's value (null in depth.yaml) but still read back: a device that
    has another value there opens another capture, with the same fps and the same device."""
    prints = []
    for limit in (8500.0, 9000.0):
        rs, stereo, *_ = rig()
        rs.option.auto_exposure_limit = "option.auto_exposure_limit"
        stereo.readback["auto_exposure_limit"] = limit
        o = make_owner(rs, Clock())
        o.start()
        prints.append(o.profile_sha256)
        o.close()
    assert prints[0] != prints[1]


def test_the_device_lost_makes_the_ring_final():
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    stream(stereo, rgb, clock, frames=2)
    rs.context.cb(type("info", (), {"was_removed": lambda self, d: True})())
    assert o.ring.window(0, clock.t, 1, clock.t) is None and o.ring.final == "lost:device_removed"
    o.close()


def test_without_colour_the_owner_is_as_before():
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock, colour=False)
    o.start()
    assert rgb.events == []
    stream_depth_only = [stereo.cb(Frame(k, np.zeros((4, 4), np.uint16))) for k in range(2)]
    assert len(stream_depth_only) == 2 and o.ring.counts["diagnostic"] == 2
    o.close()
    assert not _busy()
