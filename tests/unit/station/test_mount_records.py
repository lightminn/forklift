"""The two new keys read back (P3 design 6, 5a): depth.yaml mount.record and safety_watch.yaml imu.level_ref_for --
both null (unmeasured), or both a serial and a 12-hex record; anything else refuses. ImuConfig itself is unchanged,
so recorded configurations replay as before."""

from pathlib import Path

import pytest
import yaml

from forklift_core.safety.real_watch import imu_level_ref_for
from forklift_core.sensors.depth_cfg import mount_record

REPO = Path(__file__).resolve().parents[3]


def test_the_shipped_files_say_what_is_measured():
    """No camera mount is; the level reference is the stand's of 2026-12-28, which says so."""
    assert mount_record(yaml.safe_load((REPO / "config/real/depth.yaml").read_text())) is None
    assert imu_level_ref_for(yaml.safe_load((REPO / "config/real/safety_watch.yaml").read_text()))[1] == "unmeasured"


def test_a_measured_pair_reads_back():
    assert mount_record({"mount": {"record": {"serial": "123622270334", "sha12": "0a1b2c3d4e5f"}}}) == \
        ("123622270334", "0a1b2c3d4e5f")
    assert imu_level_ref_for({"imu": {"level_ref_for": {"serial": "SN", "mount_record": "0a1b2c3d4e5f"}}}) == \
        ("SN", "0a1b2c3d4e5f")


BAD_PAIRS = [("SN", None), (None, "0a1b2c3d4e5f"), ("SN", "xyz"), (12, "0a1b2c3d4e5f"), ("", "0a1b2c3d4e5f")]


@pytest.mark.parametrize("serial,sha", BAD_PAIRS)
def test_half_or_malformed_mount_records_refuse(serial, sha):
    with pytest.raises(ValueError, match="mount.record"):
        mount_record({"mount": {"record": {"serial": serial, "sha12": sha}}})


@pytest.mark.parametrize("serial,sha", BAD_PAIRS)
def test_half_or_malformed_level_references_refuse(serial, sha):
    with pytest.raises(ValueError, match="level_ref_for"):
        imu_level_ref_for({"imu": {"level_ref_for": {"serial": serial, "mount_record": sha}}})


@pytest.mark.parametrize("bad", [{"serial": "SN"}, "SN", ["SN", "0a1b2c3d4e5f"]])
def test_other_shapes_refuse(bad):
    with pytest.raises(ValueError, match="mount.record"):
        mount_record({"mount": {"record": bad}})
    with pytest.raises(ValueError, match="level_ref_for"):
        imu_level_ref_for({"imu": {"level_ref_for": bad}})


def test_an_older_file_without_the_key_reads_as_unmeasured():
    assert mount_record({"mount": {"measured": False}}) is None
    assert imu_level_ref_for({"imu": {"level_ref": [0, 0, 1]}}) is None
