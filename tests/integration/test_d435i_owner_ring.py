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
    rs.camera_info.physical_port = "camera_info.physical_port"  # a known port (backend "libusb"): approvable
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


# --- Codex 5b-1 round 1 -------------------------------------------------------------------------------------------


def test_closing_ends_the_ring_and_the_owner_starts_once():
    """P2-4: a closed owner's token never commits, late callbacks go nowhere, a second start is refused."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    token = o.ring.token
    o.close()
    assert o.ring.final == "lost:owner_closed"
    assert o.ring.commit_if_valid(token, clock.t, lambda: None) is False
    with pytest.raises(RuntimeError, match="once"):
        o.start()


def test_a_fingerprint_failure_after_the_start_stops_everything():
    """P2-5: building the ring is part of the start; its failure stops all three streams and frees the lock."""
    rs, stereo, motion, rgb = rig()
    o = make_owner(rs, Clock())

    def broken():
        raise RuntimeError("readback failed")

    o.capture_facts = broken
    with pytest.raises(RuntimeError, match="readback failed"):
        o.start()
    assert ("stop",) in rgb.events and ("stop",) in stereo.events
    assert not _busy() and o.ring is None


def test_a_failed_cleanup_after_a_partial_start_is_reported_with_the_start_error():
    """P2-5: the start error stays the one raised; the failed cleanup rides with it and the lock stays."""
    rs, stereo, motion, rgb = rig(rgb_profiles=[Profile("stream.color", fmt="format.rgb8", w=1280, h=720)])

    def stuck():
        raise RuntimeError("stereo stuck")

    stereo.stop = stuck
    o = make_owner(rs, Clock())
    with pytest.raises(RuntimeError, match="colour profile") as ei:
        o.start()
    assert any("camera_close_failed" in n for n in getattr(ei.value, "__notes__", []))
    assert _busy()
    stereo.stop = lambda: stereo.events.append(("stop",))
    o.src.stop()
    assert not _busy()


def test_the_colour_module_runs_at_a_fixed_rate_and_its_reception_options_are_in_the_fingerprint():
    """P2-6: auto exposure priority off (the frame rate does not follow the light) and read back; another
    auto-exposure setting on the colour module is another capture."""
    prints = []
    for ae in (1.0, 0.0):
        rs, stereo, motion, rgb = rig()
        rs.option.auto_exposure_priority = "option.auto_exposure_priority"
        rgb.readback["enable_auto_exposure"] = ae
        o = make_owner(rs, Clock())
        o.start()
        assert rgb.opts.get("option.auto_exposure_priority") == 0.0
        prints.append(o.profile_sha256)
        o.close()
    assert prints[0] != prints[1]


def test_a_capture_without_a_known_host_sdk_or_image_cannot_be_approved(monkeypatch):
    """P2-6: in a container the host is the launcher's verified one; an unknown image leaves the fingerprint
    unapprovable (the ring stays diagnostic whatever the files say)."""
    monkeypatch.setattr(own, "in_container", lambda: True)
    monkeypatch.setenv("FORKLIFT_HOST_ID", "abc123/boot456")
    rs, *_ = rig()
    o = own.D435iOwner(depth_cfg=load_depth_config(), accel_gap_s=0.05, depth_gap_s=0.3, rs=rs, now_ns=Clock(),
                       camera=owner_cfg(), colour=True)
    o.start()
    facts = o.capture_facts()
    assert facts["host"] == "abc123" and facts["image"] is None
    assert o.approvable is False
    assert o.ring._streams["depth"].bound_ns is None and o.ring._streams["color"].bound_ns is None
    o.close()


def test_a_frame_entered_before_the_ring_existed_is_left_out():
    """P3: judged by its entry time, not by when its copy finished."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    o._on_depth(7, 1000.0, "hardware_clock", {}, 0.001, {}, np.zeros((2, 2), np.uint16),
                t1_ns=o.ring_start_ns - 1)
    assert o.before_ring == 1 and o.ring.counts["frames"] == 0
    o.close()


def test_the_mount_record_comes_from_depth_yaml_when_not_given(tmp_path):
    """P3: the window's mount record is depth.yaml mount.record.sha12."""
    raw = yaml.safe_load((REPO / "config/real/depth.yaml").read_text())
    raw["mount"]["record"] = {"serial": "SN1", "sha12": "abcdef012345"}
    p = tmp_path / "depth.yaml"
    p.write_text(yaml.safe_dump(raw))
    rs, *_ = rig()
    o = own.D435iOwner(depth_cfg=load_depth_config(p), accel_gap_s=0.05, depth_gap_s=0.3, rs=rs, now_ns=Clock(),
                       camera=owner_cfg(), colour=True, host_id="m" * 32, image_id="img")
    o.start()
    assert o.ring.mount_record == "abcdef012345"
    o.close()


# --- Codex 5b-1 round 2 -------------------------------------------------------------------------------------------


class BadFrame(Frame):
    def as_depth_frame(self):
        raise RuntimeError("copy failed")


def test_a_failed_depth_copy_is_no_reception_for_the_ring():
    """P2-1: the callback that entered and failed tells the ring at once; the gap counts from the last reception."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    stereo.cb(Frame(0, np.zeros((4, 4), np.uint16)))
    token = o.ring.token
    clock.t += 100 * MS
    stereo.cb(BadFrame(1, None))
    clock.t += o.ring.gap_ns - 50 * MS  # 50 ms past the gap from the last reception, inside the failed entry's
    assert o.src.depth_cb_errors == 1
    assert o.ring.still_valid(token, clock.t) is False
    o.close()


def test_a_depth_copy_longer_than_the_receive_gap_is_left_out():
    rs, stereo, motion, rgb = rig()
    clock = Clock()

    class SlowFrame(Frame):
        def get_data(self):
            clock.t += 301 * MS
            return self.buf

    o = make_owner(rs, clock)
    o.start()
    stereo.cb(SlowFrame(0, np.zeros((4, 4), np.uint16)))
    assert o.ring.counts["late_copy"] == 1
    o.close()


def test_a_frame_entered_while_the_ring_was_being_published_is_left_out(monkeypatch):
    """P3: the ring's start is read after it is published, so an entry before that is never in it."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    seen, real = {}, own.FrameRing

    def building(**kw):
        clock.t += 1 * MS
        seen["t1"] = o._entry("depth")
        clock.t += 1 * MS
        return real(**kw)

    monkeypatch.setattr(own, "FrameRing", building)
    o.start()
    o._on_depth(7, 1000.0, "hardware_clock", {}, 0.001, {}, np.zeros((2, 2), np.uint16), t1_ns=seen["t1"])
    assert o.before_ring == 1 and o.ring.counts["frames"] == 0
    o.close()


def test_manual_colour_exposure_is_in_the_fingerprint_and_auto_exposure_values_are_not():
    """P2-3: with auto exposure off the exposure and gain read back decide the capture; with it on they move with
    the light and are left out (the frame rate is held by auto_exposure_priority = 0)."""
    def print_of(ae, exposure):
        rs, stereo, motion, rgb = rig()
        rs.option.exposure, rs.option.gain = "option.exposure", "option.gain"
        rgb.readback.update({"enable_auto_exposure": ae, "exposure": exposure})
        o = make_owner(rs, Clock())
        o.start()
        p = o.profile_sha256
        o.close()
        return p

    assert print_of(0.0, 100.0) != print_of(0.0, 200.0)
    assert print_of(1.0, 100.0) == print_of(1.0, 200.0)


def test_a_depth_entry_is_read_and_registered_in_one_ring_step(monkeypatch):
    """Codex 5b-1 round 4 P2-1: with the ring up the entry time comes from ring.enter (one step), not from the
    owner's clock followed by begin."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    calls = []
    monkeypatch.setattr(o.ring, "begin", lambda *a: calls.append(a))
    clock.t += 5 * MS
    t1 = o._entry("depth")
    assert t1 == clock.t and o.ring._entering == [t1] and calls == []
    o.close()


def test_closing_stops_the_streams_even_if_ending_the_ring_fails():
    """Codex 5b-1 round 5 P2: the ring's end raising does not skip the sensor stop; the error is still raised."""
    rs, stereo, motion, rgb = rig()
    o = make_owner(rs, Clock())
    o.start()

    def broken(*a):
        raise RuntimeError("ring end failed")

    o.ring.lost = broken
    with pytest.raises(RuntimeError, match="ring end failed"):
        o.close()
    assert ("stop",) in stereo.events and ("stop",) in rgb.events and not _busy()


def test_a_close_or_a_loss_ends_the_ring_even_when_the_clock_fails():
    """Codex 5b-1 round 6 P2: the loss time is optional; the token dies either way."""
    for how in ("close", "lost"):
        rs, stereo, motion, rgb = rig()
        clock = Clock()
        o = make_owner(rs, clock)
        o.start()
        token = o.ring.token
        ring = o.ring

        def boom():
            raise RuntimeError("clock")

        o._now = boom
        if how == "close":
            o.close()
        else:
            o._on_lost("device_removed")
        o._now = clock
        assert ring.final is not None and ring.commit_if_valid(token, clock.t, lambda: None) is False
        if how == "lost":
            o.close()


def test_an_interrupt_while_ending_the_ring_still_stops_the_sensors():
    """Codex 5b-1 round 6 P3."""
    rs, stereo, motion, rgb = rig()
    o = make_owner(rs, Clock())
    o.start()

    def interrupted(*a):
        raise KeyboardInterrupt

    o.ring.lost = interrupted
    with pytest.raises(KeyboardInterrupt):
        o.close()
    assert ("stop",) in stereo.events and not _busy()


def test_an_interrupt_reading_the_close_time_still_kills_the_token_and_stops():
    """Codex 5b-1 round 7 P2."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    o.start()
    ring, token = o.ring, o.ring.token

    def interrupted():
        raise KeyboardInterrupt

    o._now = interrupted
    with pytest.raises(KeyboardInterrupt):
        o.close()
    o._now = clock
    assert ("stop",) in stereo.events and not _busy()
    assert ring.commit_if_valid(token, clock.t, lambda: None) is False


def test_manual_depth_exposure_is_in_the_fingerprint_but_not_in_the_six_depth_keys(tmp_path):
    """Codex 5b-1 round 3 P2-3: depth auto exposure off -- the exposure and gain read back are capture facts of the
    concurrent fingerprint; depth.yaml's settings_sha256 (its six-key contract) is unchanged."""
    raw = yaml.safe_load((REPO / "config/real/depth.yaml").read_text())
    raw["sensor"]["enable_auto_exposure"] = None
    p = tmp_path / "depth.yaml"
    p.write_text(yaml.safe_dump(raw))

    def run(ae, exposure):
        rs, stereo, motion, rgb = rig()
        rs.option.exposure, rs.option.gain = "option.exposure", "option.gain"
        stereo.readback.update({"enable_auto_exposure": ae, "exposure": exposure})
        o = own.D435iOwner(depth_cfg=load_depth_config(p), accel_gap_s=0.05, depth_gap_s=0.3, rs=rs,
                           now_ns=Clock(), camera=owner_cfg(), colour=True, host_id="m" * 32, image_id="img")
        o.start()
        out = (o.profile_sha256, o.depth_capture()["settings_sha256"])
        o.close()
        return out

    manual_a, manual_b = run(0.0, 100.0), run(0.0, 200.0)
    assert manual_a[0] != manual_b[0] and manual_a[1] == manual_b[1]
    assert run(1.0, 100.0)[0] == run(1.0, 200.0)[0]


def test_outside_a_container_the_image_is_the_host_install_whatever_the_environment(monkeypatch):
    """P3: each run kind has one source for the image; an inherited FORKLIFT_IMAGE_ID does not name a host run."""
    monkeypatch.setattr(own, "in_container", lambda: False)
    monkeypatch.setenv("FORKLIFT_IMAGE_ID", "sha256:abc")
    assert own._image_id() == "host"


def test_in_a_container_an_unknown_launcher_id_is_no_identity(monkeypatch):
    monkeypatch.setattr(own, "in_container", lambda: True)
    monkeypatch.setenv("FORKLIFT_HOST_ID", "unknown/boot")
    monkeypatch.setenv("FORKLIFT_IMAGE_ID", "unknown")
    assert own._host_id() is None and own._image_id() is None
    monkeypatch.setenv("FORKLIFT_IMAGE_ID", "sha256:abc")
    assert own._image_id() == "sha256:abc"


def test_the_colour_tap_gets_each_frame_after_the_ring_and_its_failure_stays_its_own():
    """Teleop console (b): the display's tap is called last in the colour callback with (t1, pixels); a tap that
    raises changes nothing for the ring or the owner; after the loss the tap is not called."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    got = []
    o.color_tap = lambda t1, px, *_: got.append((t1, px.shape))
    o.start()
    stream(stereo, rgb, clock, frames=2)
    assert len(got) == 2 and all(isinstance(t1, int) for t1, _ in got)

    def boom(t1, px, *_):
        raise RuntimeError("display failed")

    o.color_tap = boom
    stream(stereo, rgb, clock, frames=2)
    assert o.stream_counts()["color"]["frames"] == 4 and o.ring.counts["diagnostic"] == 8
    o.color_tap = lambda t1, px, *_: got.append((t1, px.shape))
    rs.context.cb(type("info", (), {"was_removed": lambda self, d: True})())
    stream(stereo, rgb, clock, frames=1)
    assert len(got) == 2
    o.close()


def test_the_depth_tap_gets_each_frame_and_its_scale_after_the_ring_and_its_failure_stays_its_own():
    """Teleop console (d): the depth display's tap is called after the ring with (t1, z16, n, ts, scale); a tap that
    raises changes nothing for the ring, the owner's counts or the frame the ring holds; after the loss it is not
    called."""
    rs, stereo, motion, rgb = rig()
    clock = Clock()
    o = make_owner(rs, clock)
    got = []
    o.depth_tap = lambda t1, z, n, ts, scale: got.append((t1, z.dtype, scale))
    o.start()
    stream(stereo, rgb, clock, frames=2)
    assert len(got) == 2 and all(isinstance(t1, int) and s == o.depth_scale for t1, _, s in got)

    def boom(*_):
        raise RuntimeError("display failed")

    o.depth_tap = boom
    stream(stereo, rgb, clock, frames=2)
    assert o.stream_counts()["depth"]["frames"] == 4 and o.ring.counts["diagnostic"] == 8
    o.depth_tap = lambda t1, z, n, ts, scale: got.append((t1, z.dtype, scale))
    rs.context.cb(type("info", (), {"was_removed": lambda self, d: True})())
    stream(stereo, rgb, clock, frames=1)
    assert len(got) == 2
    o.close()
