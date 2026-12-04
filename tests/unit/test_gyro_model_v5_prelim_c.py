"""Gyro plan v5 preliminary (pre-G4) C (docs/plans/2026-12-03-gyro-c-prelim.md): the model is the 10-27 fit's numbers
with the v5 arm's four fields, its age table passes the runner's own table contract, and its obstacle layer differs
from the steering arm's only in the age table (plan 9.3 A0)."""

import json
from dataclasses import asdict
from pathlib import Path

import yaml

from forklift_core.localization.encoders import odometry_table_problem
from forklift_core.localization.gyro import GyroModel

ROOT = Path(__file__).resolve().parents[2]
MODEL = ROOT / "config/gyro_model_d435i_v5_prelim_c.yaml"
LAYER = ROOT / "config/obstacle_layer_single_team_spec_gyro_v5_prelim_c.yaml"


def test_the_model_is_the_1027_fit_with_the_v5_arms_fields():
    prelim, _ = GyroModel.load(MODEL)
    fit, _ = GyroModel.load(ROOT / "config/gyro_model_d435i_static_20261023.yaml")
    changed = {k: v for k, v in asdict(prelim).items() if asdict(fit)[k] != v}
    assert changed == {"rate_source": "pose_delta", "warm_up": "exponential", "bias_estimator": "E2"}
    assert prelim.warm_up_powered_s == 0.0  # the cold start, stage C's main condition


def test_the_layer_table_and_model_match_for_a_team_spec_gyro_run():
    model, sha = GyroModel.load(MODEL)
    layer = yaml.safe_load(LAYER.read_text())
    table = json.loads((ROOT / layer["odometry_age"]).read_text())
    assert odometry_table_problem(
        table, encoder_model="team_spec_quantized", wheel_radius_m=table["odometry_wheel_radius_m"],
        geometric_radius=True, odometry_heading="gyro", gyro_model_sha256=sha, gyro_mount="carriage_low_measured",
    ) is None
    old = json.loads((ROOT / "config/obstacle_odometry_age_team_spec_gyro_d435i_static.json").read_text())
    assert old["noise"]["gyro_model_sha256"] != sha


def test_the_layer_differs_from_the_steering_arms_only_in_its_age_table():
    strip = lambda p: {k: v for k, v in yaml.safe_load(p.read_text()).items() if k != "odometry_age"}  # noqa: E731
    assert strip(LAYER) == strip(ROOT / "config/obstacle_layer_single_team_spec.yaml")
