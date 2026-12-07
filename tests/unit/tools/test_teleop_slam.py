"""Teleop console (f-1): ``state.slam_pose`` and why the SLAM pose is off at the start (tools/teleop_slam.py)."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_slam as ts  # noqa: E402


def _lidar(usable: bool):
    return lambda: SimpleNamespace(bound_usable=usable)


def _status(**kw):
    base = {"surveying": False, "no_site_map": False, "check_map": False, "bundle_root": "/root", "load_lidar": _lidar(True)}
    return ts.start_status(**{**base, **kw})


@pytest.mark.parametrize("kw, why", [
    ({"surveying": True, "no_site_map": True, "check_map": True, "bundle_root": None}, "surveying"),
    ({"no_site_map": True, "check_map": True, "bundle_root": None}, "no_site_map"),
    ({"check_map": True, "bundle_root": None}, "check_map"),
    ({"bundle_root": None}, "no_site"),
    ({"bundle_root": ""}, "no_site"),
    ({"load_lidar": _lidar(False)}, "lidar_timing_unmeasured"),
    ({}, "live_path_pending"),
])
def test_the_start_names_the_first_reason_the_slam_pose_is_off(kw, why):
    assert _status(**kw) == {"state": "off", "why": why}
    assert why in ts.WHY


def test_an_unreadable_lidar_file_is_a_reason_not_a_stop():
    def broken():
        raise ValueError("lidar config: timing.basis needs timing.first_beam_err_s")

    assert _status(load_lidar=broken) == {"state": "off", "why": "lidar_unreadable"}

    def yaml_error():
        import yaml

        raise yaml.YAMLError("bad")

    assert _status(load_lidar=yaml_error) == {"state": "off", "why": "lidar_unreadable"}


def test_the_lidar_file_is_read_only_when_the_earlier_reasons_do_not_hold():
    def never():
        raise AssertionError("read")

    assert _status(check_map=True, load_lidar=never)["why"] == "check_map"


def test_the_default_reader_is_the_repository_lidar_file():
    """With no reader given the repository's lidar.yaml decides (first_beam_err_s null until 7a-3's bench)."""
    from forklift_core.sensors.lidar_cfg import load_lidar_config

    want = "live_path_pending" if load_lidar_config().bound_usable else "lidar_timing_unmeasured"
    assert _status(load_lidar=None) == {"state": "off", "why": want}


def test_the_page_has_words_for_every_reason():
    text = (REPO / "console/web/js/sitemap.js").read_text(encoding="utf-8")
    block = text[text.index("export const SLAM_POSE_WHY"):]
    block = block[:block.index("};")]
    for why in ts.WHY:
        assert f"  {why}:" in block, why
