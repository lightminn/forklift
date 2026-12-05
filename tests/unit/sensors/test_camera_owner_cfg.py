"""camera_owner.yaml and the ring's per-stream bounds (P3 design 2.2, 2.5, tests in 3; 5b-1)."""

from __future__ import annotations

import copy
from pathlib import Path

import pytest
import yaml

from forklift_core.sensors import camera_owner_cfg as co
from forklift_core.sensors.depth_cfg import load_depth_config

ROOT = Path(__file__).resolve().parents[3]
FACTS = {"streams": {"depth": {"width": 640, "height": 480, "fps": 15, "format": "z16"},
                     "accel": {"fps": 200, "format": "motion_xyz32f"}, "gyro": {"fps": 200, "format": "motion_xyz32f"},
                     "color": {"width": 640, "height": 480, "fps": 15, "format": "rgb8"}},
         "device": {"serial": "123", "firmware": "5.16.0.1", "usb": "3.2", "backend": "v4l2"},
         "options": {"stereo": {"emitter_enabled": 1.0, "laser_power": 150.0, "global_time_enabled": 0.0},
                     "rgb": {"global_time_enabled": 0.0}, "motion": {"global_time_enabled": 0.0}},
         "librealsense": "2.56.3", "host": "m" * 32, "image": "sha256:" + "i" * 64}
CAPTURE = {"serial": "123", "firmware": "5.16.0.1", "usb": "3.2", "backend": "v4l2", "profile": "640x480@15",
           "settings_sha256": "s" * 64}


def depth_cfg(tmp_path, *, bound=0.04, basis="engineering"):
    raw = yaml.safe_load((ROOT / "config/real/depth.yaml").read_text())
    raw["timing"].update({"delay_bound_s": bound, "basis": basis, "decision_id": "d1", "basis_doc": "docs/x.md",
                          "applies_to": dict(CAPTURE) if basis else None})
    p = tmp_path / "depth.yaml"
    p.write_text(yaml.safe_dump(raw))
    return load_depth_config(p)


def owner_raw(**over):
    raw = yaml.safe_load((ROOT / "config/real/camera_owner.yaml").read_text())
    for k, v in over.items():
        raw[k] = v
    return raw


def approved(tmp_path, dcfg):
    raw = owner_raw()
    raw["concurrent_applies_to"] = {"profile_sha256": co.profile_sha256(FACTS),
                                    "depth_timing_sha256": co.depth_timing_sha256(dcfg)}
    raw["color"]["timing"].update({"delay_bound_s": 0.03, "basis": "engineering", "decision_id": "c1",
                                   "basis_doc": "docs/c.md", "applies_to": {"profile_sha256": co.profile_sha256(FACTS)}})
    return co.camera_owner_from(raw)


def test_the_shipped_file_loads_with_nothing_approved():
    cfg = co.load_camera_owner(ROOT / "config/real/camera_owner.yaml")
    assert cfg.concurrent_applies_to is None and cfg.color_timing["delay_bound_s"] is None
    assert cfg.color_pair_max_s > 0 and cfg.ring_capacity > 0 and cfg.color["fps"] > 0


def test_no_file_means_no_owner_config():
    assert co.load_camera_owner(Path("/nonexistent/camera_owner.yaml")) is None


def test_the_fingerprint_changes_with_one_option_read_back():
    f2 = copy.deepcopy(FACTS)
    f2["options"]["stereo"]["laser_power"] = 149.0
    assert co.profile_sha256(FACTS) != co.profile_sha256(f2)
    assert co.profile_sha256(FACTS) == co.profile_sha256(copy.deepcopy(FACTS))


@pytest.mark.parametrize("key", sorted(co.FACT_KEYS))
def test_the_fingerprint_needs_every_fact(key):
    f2 = copy.deepcopy(FACTS)
    del f2[key]
    with pytest.raises(ValueError):
        co.profile_sha256(f2)


def test_an_approved_concurrent_capture_gives_the_depth_bound(tmp_path):
    d = depth_cfg(tmp_path)
    o = approved(tmp_path, d)
    assert co.depth_bound_ns(d, o, CAPTURE, co.profile_sha256(FACTS)) == 40_000_000
    assert co.color_bound_ns(o, co.profile_sha256(FACTS)) == 30_000_000


def test_without_the_owner_file_the_depth_ring_is_diagnostic(tmp_path):
    d = depth_cfg(tmp_path)
    assert co.depth_bound_ns(d, None, CAPTURE, co.profile_sha256(FACTS)) is None
    assert co.color_bound_ns(None, co.profile_sha256(FACTS)) is None


def test_the_depth_six_keys_match_but_the_fingerprint_differs(tmp_path):
    d = depth_cfg(tmp_path)
    o = approved(tmp_path, d)
    f2 = copy.deepcopy(FACTS)
    f2["options"]["rgb"]["global_time_enabled"] = 1.0
    assert co.depth_bound_ns(d, o, CAPTURE, co.profile_sha256(f2)) is None
    assert co.color_bound_ns(o, co.profile_sha256(f2)) is None


def test_a_depth_capture_other_than_the_bound_was_taken_on(tmp_path):
    d = depth_cfg(tmp_path)
    o = approved(tmp_path, d)
    assert co.depth_bound_ns(d, o, {**CAPTURE, "usb": "2.1"}, co.profile_sha256(FACTS)) is None


def test_changing_only_the_depth_bound_or_its_basis_drops_the_concurrent_approval(tmp_path):
    d = depth_cfg(tmp_path)
    o = approved(tmp_path, d)
    (tmp_path / "b").mkdir()
    d2 = depth_cfg(tmp_path / "b", bound=0.045)
    assert co.depth_bound_ns(d2, o, CAPTURE, co.profile_sha256(FACTS)) is None
    raw = yaml.safe_load((tmp_path / "depth.yaml").read_text())
    raw["timing"]["decision_id"] = "d2"
    (tmp_path / "c.yaml").write_text(yaml.safe_dump(raw))
    assert co.depth_bound_ns(load_depth_config(tmp_path / "c.yaml"), o, CAPTURE, co.profile_sha256(FACTS)) is None


def test_an_unbounded_depth_config_stays_diagnostic(tmp_path):
    d = depth_cfg(tmp_path, bound=None, basis=None)
    o = approved(tmp_path, d)
    assert co.depth_bound_ns(d, o, CAPTURE, co.profile_sha256(FACTS)) is None


@pytest.mark.parametrize("mutate, why", [
    (lambda r: r.update(schema="camera_owner/0"), "schema"),
    (lambda r: r["color"].update(fps=0), "color.fps"),
    (lambda r: r.update(color_pair_max_s=-1), "color_pair_max_s"),
    (lambda r: r.update(ring_capacity=0), "ring_capacity"),
    (lambda r: r["color"]["timing"].update(delay_bound_s=0.03), "go together"),
    (lambda r: r["color"]["timing"].update(delay_bound_s=0.03, basis="engineering"), "decision_id"),
    (lambda r: r["color"]["timing"].update(delay_bound_s=0.03, basis="engineering", decision_id="c",
                                           basis_doc="d", applies_to={"serial": "1"}), "applies_to"),
    (lambda r: r.update(concurrent_applies_to={"profile_sha256": "x"}), "concurrent_applies_to"),
    (lambda r: r.update(extra=1), "keys"),
])
def test_malformed_files_are_refused(mutate, why):
    raw = owner_raw()
    mutate(raw)
    with pytest.raises(ValueError, match=why):
        co.camera_owner_from(raw)
