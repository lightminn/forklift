"""Teleop console (f-1): ``state.slam_pose`` and why the SLAM pose is off at the start (tools/teleop_slam.py)."""

from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))

import teleop_slam as ts  # noqa: E402


MOUNT = (0.1, 0.0, 0.25, 0.0)


def _lidar(usable: bool, measured: bool = True, mount=MOUNT):
    return lambda: SimpleNamespace(bound_usable=usable, mount_measured=measured, mount=mount)


def _status(**kw):
    base = {"surveying": False, "no_site_map": False, "check_map": False, "bundle_root": "/root", "record": True,
            "lidar_mount": None, "load_lidar": _lidar(True)}
    return ts.start_status(**{**base, **kw})


@pytest.mark.parametrize("kw, why", [
    ({"surveying": True, "no_site_map": True, "check_map": True, "bundle_root": None}, "surveying"),
    ({"no_site_map": True, "check_map": True, "bundle_root": None}, "no_site_map"),
    ({"check_map": True, "bundle_root": None}, "check_map"),
    ({"bundle_root": None, "record": False}, "no_site"),
    ({"bundle_root": ""}, "no_site"),
    ({"record": False, "load_lidar": _lidar(False)}, "no_record"),
    ({"load_lidar": _lidar(False, measured=False)}, "lidar_timing_unmeasured"),
    ({"load_lidar": _lidar(True, measured=False), "lidar_mount": MOUNT}, "mount_unmeasured"),
    ({"lidar_mount": (0.1, 0.0, 0.25, 0.01)}, "mount_override"),
])
def test_the_start_names_the_first_reason_the_slam_pose_is_off(kw, why):
    assert _status(**kw) == {"state": "off", "why": why}
    assert why in ts.WHY


@pytest.mark.parametrize("mount", [None, MOUNT, (0.1, 0.0, 0.25, 1e-12)])
def test_with_every_gate_clear_the_live_path_starts(mount):
    """f-2 plan 3: an override equal to lidar.yaml's mount is no reason (the bridge's laser is lidar.yaml's)."""
    assert _status(lidar_mount=mount) == {"state": "starting", "why": None}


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
    """With no reader given the repository's lidar.yaml decides (first_beam_err_s null until 7a-3's bench, the mount
    until S7)."""
    from forklift_core.sensors.lidar_cfg import load_lidar_config

    lid = load_lidar_config()
    want = ("lidar_timing_unmeasured" if not lid.bound_usable else "mount_unmeasured" if not lid.mount_measured
            else None)
    got = _status(load_lidar=None)
    assert got == ({"state": "starting", "why": None} if want is None else {"state": "off", "why": want})


def test_the_page_has_words_for_every_reason():
    text = (REPO / "console/web/js/sitemap.js").read_text(encoding="utf-8")
    block = text[text.index("export const SLAM_POSE_WHY"):]
    block = block[:block.index("};")]
    for why in ts.WHY:
        assert f"  {why}:" in block, why
    assert "live_path_pending" not in ts.WHY  # f-2 is the live path


def test_every_reason_the_live_path_sets_is_named():
    """Each literal status code in teleop_slam is in WHY (the page has words for it); ``launch:<reason>`` is the
    child's own refusal, shown with its code."""
    import re

    text = (REPO / "tools/teleop_slam.py").read_text(encoding="utf-8")
    calls = re.findall(r'\b(?:off|_set)\(([^\n]*)\)', text)
    codes = {c for call in calls for c in re.findall(r'"([a-z_]+)"', call)} - set(ts.STATES) - {"why"}
    assert codes and codes <= set(ts.WHY), codes - set(ts.WHY)


# --- f-2: the live path's pure parts (plan f-2 5-7) --------------------------------------------------------------
import math  # noqa: E402

from forklift_core.localization.slam_pose import compose  # noqa: E402
from forklift_core.localization.start_reloc import base_from_rear  # noqa: E402


def _close(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_the_hello_pose_is_cs_placement_of_the_newest_permit_pose_as_base_link():
    place, rear = (2.0, -1.0, 0.3), (0.5, 0.2, -0.1)
    assert _close(ts.hello_pose(place, rear, 0.24), base_from_rear(compose(place, rear), 0.24))


def test_the_slam_place_carries_the_correction_into_the_permit_frame():
    """compose(place, permit_rear_k) is SLAM's map pose of the same STATE k (plan f-2 6)."""
    map_from_odom, slam_rear, permit_rear = (1.0, 2.0, 0.7), (3.0, -0.5, 0.2), (-0.4, 1.1, -1.3)
    place = ts.slam_place(map_from_odom, slam_rear, permit_rear)
    assert _close(compose(place, permit_rear), compose(map_from_odom, slam_rear))
    later = (0.1, 0.05, 0.02)  # the same motion after k in both frames lands on the same map pose
    assert _close(compose(compose(place, permit_rear), later), compose(compose(map_from_odom, slam_rear), later))


def test_stillness_needs_one_second_of_continuous_poses_within_the_seed_limits():
    w = ts.StillWatch(window_s=1.0)
    for i in range(11):
        w.add(i * 0.1, (0.0, 0.0, 0.0), True)
    assert w.still()
    w.add(1.1, (0.02, 0.0, 0.0), True)  # 2 cm: past SEED_STILL_M
    assert not w.still()
    for i in range(1, 11):
        w.add(1.1 + i * 0.1, (0.02, 0.0, 0.0), True)
    assert w.still()
    w.add(2.2, (0.02, 0.0, 0.0), False)  # a break starts it again
    assert not w.still()
    w.add(2.3, (0.02, 0.0, math.radians(0.5)), True)
    assert not w.still()


def test_the_inputs_number_every_item_and_a_full_queue_shows_as_a_gap():
    q = ts.SlamInputs(maxlen=3)
    for i in range(5):
        q.put_state(f"s{i}", delay_b=0.01, conn=1, permit_rear=(0, 0, 0), restarts=0)
    items = q.take()
    assert [it.seq for it in items] == [2, 3, 4] and ts.SlamInputs.gap(None, items) is True
    q.put_break("hold")
    (b,) = q.take()
    assert b.kind == "break" and b.why == "hold" and ts.SlamInputs.gap(items[-1].seq, [b]) is False
