"""The bench-measured A2 range noise (plan 2026-12-10-insert-depth-lidar-check 3b, lead 2026-12-10): sigma = 3 mm + 0.5 %
of the true range -- the envelope over the standing A2M12's per-beam spread on the bench recordings (every range bin's
median at its far edge) -- cut at max(0.02, 3 sigma); the grid's bound read at the farthest true range a measurement
can come from. The A2 spec model stays as the stress layer; the default layers are unchanged."""

import numpy as np
import pytest
import yaml

from forklift_core.perception.obstacle_grid import (
    AgeErrorTable,
    GridConfig,
    a2_bench_cut_m,
    a2_bench_sigma_m,
)
from forklift_core.planning.geometry import Bounds, Footprint
import importlib.util
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
MODULE = sys.modules.get("obstacle_layer")  # one module object per session (see test_isaac_obstacle_layer_a2.py)
if MODULE is None:
    SPEC = importlib.util.spec_from_file_location("obstacle_layer", ROOT / "sim/isaac/obstacle_layer.py")
    MODULE = importlib.util.module_from_spec(SPEC)
    sys.modules["obstacle_layer"] = MODULE
    SPEC.loader.exec_module(MODULE)


def layer(name, seed=1):
    cfg = MODULE.load_layer_config(ROOT / f"config/{name}.yaml")
    age = json.loads((ROOT / cfg["odometry_age_table"]).read_text()) if "odometry_age_table" in cfg else json.loads(
        (ROOT / "config/obstacle_odometry_age.json").read_text())
    table = AgeErrorTable(tuple(age["ages_s"]), tuple(age["cumulative_position_m"]), tuple(age["cumulative_yaw_rad"]))
    return MODULE.ObstacleLayer(cfg, hall=Bounds(-5, 10, -5, 5), error_table=table,
                                unloaded=Footprint(1.29, 0.17, 0.36), loaded=Footprint(1.53, 0.17, 0.40),
                                body_front_m=0.944, rear_axle_x_in_base_m=-0.34, noise_seed=seed)

TABLE = AgeErrorTable((0.1, 0.2, 0.3), (0.0241, 0.0315, 0.0421), (0.0144, 0.0219, 0.0260))
NAME = "obstacle_layer_single_team_spec_gyro_v5_prelim_c_a2bench"


def test_the_bench_sigma_and_cut():
    assert a2_bench_sigma_m(np.array(0.0)) == pytest.approx(0.003)
    assert a2_bench_sigma_m(np.array(6.5)) == pytest.approx(0.0355)  # covers the 5-6.5 m bin's median, 35.6 mm
    assert a2_bench_cut_m(np.array(1.0)) == pytest.approx(0.024)  # 3 sigma
    assert a2_bench_cut_m(np.array(0.1)) == pytest.approx(0.02)  # the floor


def test_the_grid_bound_covers_the_farthest_true_range():
    g = GridConfig(-5.0, 5.0, -5.0, 5.0, TABLE, range_bound_model="a2_bench")
    for true_m in (0.5, 2.0, 4.0, 6.0, 8.0):
        sigma = 0.003 + 0.005 * true_m
        measured = true_m - max(0.02, 3 * sigma)  # read short by the whole cut
        assert g.sensor_bound_at(np.array(measured)) >= max(0.02, 3 * sigma) - 1e-12


def test_the_bench_layer_draws_its_model_and_hands_the_grid_the_model():
    lay = layer(NAME, seed=3)
    assert lay.grid_config.range_bound_model == "a2_bench" and lay.range_noise_model == "a2_bench"
    dist = np.repeat([0.5, 2.0, 4.5, 6.5], 4000)
    noise = lay.beam_noise(len(dist), dist)
    assert np.all(np.abs(noise) <= a2_bench_cut_m(dist) + 1e-12)
    for d in (2.0, 4.5, 6.5):
        assert noise[dist == d].std() == pytest.approx(0.003 + 0.005 * d, rel=0.05)
    assert lay.memory.hit_radius_m == pytest.approx(lay.noise_cut_m + 1.5 * np.sqrt(2.0) * 0.05)


def test_the_bench_config_differs_from_the_a2_one_only_in_its_model():
    a = yaml.safe_load((ROOT / "config/obstacle_layer_single_team_spec_gyro_v5_prelim_c_a2.yaml").read_text())
    b = yaml.safe_load((ROOT / f"config/{NAME}.yaml").read_text())
    assert a.pop("range_noise") == {"model": "a2_spec"} and b.pop("range_noise") == {"model": "a2_bench"} and a == b
