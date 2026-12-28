"""Bundle 5a (lead 2026-12-06): the real LiDAR's placeholder mount (the rear axle, 0, 0, 0) is replaced by the model's
nominal one, and since 2026-12-21 by the mount measured on the truck -- in lidar.yaml, in the real layer file the HIL
casts from, and in the rig; the synthetic HIL's hello carries all four parts."""

import math
from pathlib import Path

import pytest
import yaml

from forklift_core.live.real_run import chassis_reference, hil_laser_xyz_yaw
from forklift_core.plant.real_vehicle import chassis_model_path
from forklift_core.sensors.lidar_cfg import load_lidar_config

from real_loop_rig import Rig

YAW = math.radians(178.8)
ROOT = Path(__file__).resolve().parents[3]


def _rear_offset():
    return chassis_reference(chassis_model_path(ROOT / "config/real/vehicle.yaml").parent / "forklift.urdf")[1]


def test_lidar_yaml_and_the_layer_file_carry_the_measured_mount():
    """By tape on the truck, 2026-12-21, turned round; the direction from the scans of 2026-12-28 (lidar.yaml says how)."""
    lid = load_lidar_config(ROOT / "config/real/lidar.yaml")
    assert lid.mount == pytest.approx((0.21, 0.0, 1.05, YAW)) and lid.mount_measured is True
    layer = yaml.safe_load((ROOT / "config/real/obstacle_layer_real.yaml").read_text())
    [s] = [s for s in layer["sensors"] if s["name"] == "lidar"]
    assert (*s["xyz"], math.radians(s["yaw_deg"])) == pytest.approx(lid.mount)


def test_the_hil_hello_carries_the_layer_mount_in_base_link_with_its_height():
    layer = yaml.safe_load((ROOT / "config/real/obstacle_layer_real.yaml").read_text())
    assert hil_laser_xyz_yaw(layer, _rear_offset()) == pytest.approx((-0.13, 0.0, 1.05, YAW))
    # every part read: a yawed, raised, offset mount comes through as such
    odd = {"sensors": [{"name": "lidar", "xyz": [0.5, 0.1, 0.7], "yaw_deg": 90.0}]}
    assert hil_laser_xyz_yaw(odd, 0.3) == pytest.approx((0.2, 0.1, 0.7, math.pi / 2))


def test_the_rig_casts_from_the_layer_files_mount():
    r = Rig(frames=True, operator=[(1, "confirm")], real_layer=True)
    assert r.lidar_mount == pytest.approx((0.21, 0.0, YAW))
    assert r.layer.sensors["lidar"][0] == pytest.approx((0.21, 0.0, YAW))
