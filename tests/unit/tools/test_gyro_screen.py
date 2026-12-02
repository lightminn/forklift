"""tools/gyro_screen.py: the A4 selection rule and the node-stamp errors (gyro plan v5 9.3 A4)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from forklift_core.localization.gyro import GyroModel
from tools import gyro_screen as S

ROOT = Path(__file__).resolve().parents[3]
MODEL = ROOT / "config/gyro_model_d435i_static_20261023.yaml"
SURVEYS = [f"vg2b/gyro_s{i}" for i in range(3)] + [f"vg2c/gyro_s{i}" for i in range(3, 6)]


def results(yaw_by_estimator: dict, *, seeds=range(2000, 2010), walk_zero=False):
    """One replay file per (survey, estimator); yaw_by_estimator[e](survey index, seed) -> heading max."""
    out = []
    for e, f in yaw_by_estimator.items():
        for i, s in enumerate(SURVEYS):
            out.append({"format": S.FORMAT, "survey": s, "estimator": e, "walk_zero": walk_zero,
                        "replays": [{"seed": n, "yaw_max_rad": f(i, n)} for n in seeds]})
    return out


def const(v):
    return lambda i, n: v


def test_the_smallest_median_wins():
    r = S.select(results({"E0": const(0.5), "E1": const(0.4), "E2": const(0.2), "E3": const(0.3)}))
    assert r["choice"] == "E2" and r["medians_rad"]["E2"] == pytest.approx(0.2)


def test_within_five_percent_of_the_smallest_the_simpler_estimator_wins():
    r = S.select(results({"E0": const(0.5), "E1": const(0.209), "E2": const(0.3), "E3": const(0.2)}))
    assert r["choice"] == "E1"  # 0.209 <= 0.2 x 1.05
    r = S.select(results({"E0": const(0.5), "E1": const(0.211), "E2": const(0.3), "E3": const(0.2)}))
    assert r["choice"] == "E3"


def test_a_replay_without_a_first_bias_counts_plus_infinity_in_the_median():
    # E1 is best where it catches a bias but misses it in 31 of 60 replays: its median is +inf
    def e1(i, n):
        return math.inf if i * 10 + (n - 2000) < 31 else 0.01

    r = S.select(results({"E0": const(0.5), "E1": e1, "E2": const(0.4), "E3": const(0.45)}))
    assert r["medians_rad"]["E1"] == math.inf and r["failed_first_bias"]["E1"] == 31 and r["choice"] == "E2"


def test_all_four_medians_infinite_stops():
    r = S.select(results({e: const(math.inf) for e in S.ORDER}))
    assert r["choice"] is None and "stop" in r["reason"]


def test_estimators_on_different_records_or_seeds_are_not_compared():
    rs = results({e: const(0.3) for e in S.ORDER})
    rs = [r for r in rs if not (r["estimator"] == "E2" and r["survey"] == SURVEYS[0])]
    assert S.select(rs)["choice"] is None
    with pytest.raises(ValueError, match="given twice"):
        S.select(results({e: const(0.3) for e in S.ORDER}) + results({"E0": const(0.3)}))


def test_the_walk_zero_sensitivity_and_steering_are_recorded_not_selected():
    rs = results({e: const(0.3 + 0.01 * k) for k, e in enumerate(S.ORDER)})
    rs += results({"E3": const(0.01)}, walk_zero=True)
    rs += [{"format": S.FORMAT, "survey": s, "estimator": "steering", "replays": [{"seed": None, "yaw_max_rad": 0.05}]}
           for s in SURVEYS]
    r = S.select(rs)
    assert r["choice"] == "E0" and r["walk_zero_medians_rad"] == {"E3": pytest.approx(0.01)}
    assert r["steering_median_rad"] == pytest.approx(0.05)


def test_the_screen_model_is_a1_a2_and_the_estimator():
    base, _ = GyroModel.load(MODEL)
    m = S.screen_model(base, "E2")
    assert (m.rate_source, m.warm_up, m.warm_up_powered_s, m.bias_estimator) == ("pose_delta", "exponential", 0.0, "E2")
    assert m.temperature_dps == base.temperature_dps and m.random_walk_dps_rts == base.random_walk_dps_rts
    assert S.screen_model(base, "E0", walk_zero=True).random_walk_dps_rts == 0.0


def test_node_rows_pair_within_half_a_step_and_refuse_otherwise():
    stamps = np.arange(0, 10, 1 / 120)
    assert list(S.node_rows(np.array([0.0, 1.0 + 1e-4, 5.0]), stamps)) == [0, 120, 600]
    with pytest.raises(ValueError, match="half a physics step"):
        S.node_rows(np.array([20.0]), stamps)


def test_errors_at_nodes_and_over_windows():
    stamps = np.arange(0, 100, 1.0)
    truth = np.column_stack((stamps * 0.1, np.zeros_like(stamps), np.zeros_like(stamps)))
    odom = truth.copy()
    odom[:, 2] = 0.001 * stamps  # a heading drifting 1 mrad/s
    odom[:, 1] = 0.02
    e = S.errors(stamps, truth, odom, np.array([10, 50, 99]))
    assert e["position_max_m"] == pytest.approx(0.02) and e["yaw_max_rad"] == pytest.approx(0.099)
    assert e["relative_yaw_max_10s_rad"] == pytest.approx(0.010)
    assert e["relative_yaw_max_60s_rad"] == pytest.approx(0.060)  # only node 99 has a full 60 s window


def test_the_select_report_is_strict_json(tmp_path):
    paths = []
    for k, r in enumerate(results({e: const(math.inf if e == "E0" else 0.3) for e in S.ORDER})):
        p = tmp_path / f"r{k}.json"
        p.write_text(json.dumps(S._jsonable(r), allow_nan=False))
        paths.append(str(p))
    assert S.main(["select", *paths, "--out", str(tmp_path / "s.json")]) == 0
    out = json.loads((tmp_path / "s.json").read_text())
    assert out["choice"] == "E1" and out["medians_rad"]["E0"] == "inf"
