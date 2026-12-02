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


def ident(survey):
    return {"record_sha256": survey.replace("/", "_").ljust(64, "0"), "nodes": 700, "mount": "carriage_low_measured"}


SCREEN = {"rate_source": "pose_delta", "warm_up": "exponential", "warm_up_powered_s": 0.0}


def results(yaw_by_estimator: dict, *, seeds=range(2000, 2010), walk_zero=False, sha="a" * 64, steering=True):
    """One replay file per (survey, estimator), plus the steering replays; yaw_by_estimator[e](survey index, seed)."""
    out = []
    for e, f in yaw_by_estimator.items():
        for i, s in enumerate(SURVEYS):
            out.append({"format": S.FORMAT, "survey": f"/home/x/test_runs/{s}", "estimator": e, "walk_zero": walk_zero,
                        "model_sha256": sha, "preroll": True, **ident(s),
                        "screen_model": {**SCREEN, "bias_estimator": e,
                                         "random_walk_dps_rts": 0.0 if walk_zero else 0.004},
                        "replays": [{"seed": n, "ok": math.isfinite(f(i, n)), "yaw_max_rad": f(i, n)}
                                    for n in seeds]})
    if steering:
        out += [{"format": S.FORMAT, "survey": f"/home/x/test_runs/{s}", "estimator": "steering", **ident(s),
                 "replays": [{"seed": None, "ok": True, "yaw_max_rad": 0.05}]} for s in SURVEYS]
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


def test_only_the_fixed_six_records_and_ten_seeds_are_selected_on():
    full = results({e: const(0.3) for e in S.ORDER})
    assert S.select(full)["choice"] == "E0"
    # one estimator missing a record
    with pytest.raises(ValueError, match="E2: the replays are not exactly"):
        S.select([r for r in full if not (r["estimator"] == "E2" and r["survey"].endswith(SURVEYS[0]))])
    # the same record removed from all four: equal cells, still refused
    with pytest.raises(ValueError, match="not exactly the six records"):
        S.select([r for r in full if not r["survey"].endswith(SURVEYS[5])])
    # a seed short, or a seed outside 2000-2009
    with pytest.raises(ValueError, match="not exactly"):
        S.select(results({e: const(0.3) for e in S.ORDER}, seeds=range(2000, 2009)))
    with pytest.raises(ValueError, match="not exactly"):
        S.select(results({e: const(0.3) for e in S.ORDER}, seeds=range(2001, 2011)))
    with pytest.raises(ValueError, match="given twice"):
        S.select(full + results({"E0": const(0.3)}, steering=False))
    with pytest.raises(ValueError, match="steering"):
        S.select(results({e: const(0.3) for e in S.ORDER}, steering=False))


def test_replays_on_different_models_or_settings_are_not_compared():
    a = results({e: const(0.3) for e in ("E0", "E1", "E2")})
    b = results({"E3": const(0.2)}, sha="b" * 64, steering=False)
    with pytest.raises(ValueError, match="one model"):
        S.select(a + b)
    d = results({"E3": const(0.2)}, steering=False)
    for r in d:
        r["screen_model"]["warm_up"] = "linear"
    with pytest.raises(ValueError, match="one model"):
        S.select(a + d)


def test_replays_without_the_standing_warm_up_or_with_mislabelled_settings_are_refused():
    def altered(fn):
        rs = results({e: const(0.3) for e in S.ORDER})
        for r in rs:
            if r["estimator"] != "steering":
                fn(r)
        return rs

    with pytest.raises(ValueError, match="preroll"):  # all four from the round-1 tool: equal, but not the A4 rule
        S.select(altered(lambda r: r.pop("preroll")))
    with pytest.raises(ValueError, match="model's estimator"):
        S.select(altered(lambda r: r["screen_model"].update(bias_estimator="E0")
                         if r["estimator"] == "E2" else None))
    with pytest.raises(ValueError, match="one model"):  # the main replays on different walks under one model hash
        S.select(altered(lambda r: r["screen_model"].update(random_walk_dps_rts=0.0)
                         if r["estimator"] == "E1" else None))
    # a model whose own walk is 0: its main replays are valid
    assert S.select(altered(lambda r: r["screen_model"].update(random_walk_dps_rts=0.0)))["choice"] == "E0"
    wz = results({e: const(0.2) for e in S.ORDER}, walk_zero=True, steering=False)
    wz[0]["screen_model"]["random_walk_dps_rts"] = 0.004
    with pytest.raises(ValueError, match="walk-zero replay with a random walk"):
        S.select(results({e: const(0.3) for e in S.ORDER}) + wz)
    with pytest.raises(ValueError, match="ok and the score"):  # a failed replay may not carry a finite score
        S.select(altered(lambda r: r["replays"][0].update(ok=False) if r["estimator"] == "E3" else None))


def test_the_record_hash_covers_the_arrays_the_nodes_and_the_geometry():
    n = 4
    arrays = (np.arange(1, n + 1) / 120, {"increments": np.zeros((n, 2)), "steering": np.zeros((n, 2))},
              np.zeros((n, 7)), np.ones(n, bool))
    geometry = {"wheelbase_m": 0.66, "track_m": 0.53, "wheel_radius_m": 0.125, "rear_axle_x_in_base_m": -0.2}
    base = S.record_digest(*arrays, b"stamp_s\n1.0\n", geometry)
    assert S.record_digest(*arrays, b"stamp_s\n1.0\n", dict(geometry)) == base
    assert S.record_digest(*arrays, b"stamp_s\n1.5\n", geometry) != base
    for k in S.GEOMETRY_KEYS:
        assert S.record_digest(*arrays, b"stamp_s\n1.0\n", dict(geometry, **{k: geometry[k] + 0.01})) != base
    turned = (arrays[0], {**arrays[1], "steering": np.full((n, 2), 0.1)}, arrays[2], arrays[3])
    assert S.record_digest(*turned, b"stamp_s\n1.0\n", geometry) != base


def test_one_grid_name_must_be_one_record():
    rs = results({e: const(0.3) for e in S.ORDER})
    moved = [dict(r, survey="/elsewhere/" + "/".join(Path(r["survey"]).parts[-2:])) if r["estimator"] == "E3" else r
             for r in rs]
    assert S.select(moved)["choice"] == "E0"  # the same record restored elsewhere is the same cell
    one = [dict(r, record_sha256="c" * 64) for r in rs]  # one record copied under all six names
    with pytest.raises(ValueError, match="six different records"):
        S.select(one)
    for key, value in (("record_sha256", "f" * 64), ("nodes", 701), ("mount", "other")):
        other = [dict(r, **{key: value}) if r["estimator"] == "E3" and r["survey"].endswith(SURVEYS[3]) else r
                 for r in rs]
        with pytest.raises(ValueError, match="different records"):
            S.select(other)


def test_the_walk_zero_sensitivity_and_steering_are_recorded_not_selected():
    rs = results({e: const(0.3 + 0.01 * k) for k, e in enumerate(S.ORDER)})
    rs += results({"E3": const(0.01)}, walk_zero=True, steering=False)
    r = S.select(rs)
    assert r["choice"] == "E0" and r["walk_zero_medians_rad"] == {"E3": pytest.approx(0.01)}
    assert r["walk_zero_complete"] is False
    full = results({e: const(0.3) for e in S.ORDER}) + results({e: const(0.2) for e in S.ORDER}, walk_zero=True,
                                                                 steering=False)
    assert S.select(full)["walk_zero_complete"] is True
    assert r["steering_median_rad"] == pytest.approx(0.05)


def test_the_screen_model_is_a1_a2_and_the_estimator():
    base, _ = GyroModel.load(MODEL)
    m = S.screen_model(base, "E2")
    assert (m.rate_source, m.warm_up, m.warm_up_powered_s, m.bias_estimator) == ("pose_delta", "exponential", 0.0, "E2")
    assert m.temperature_dps == base.temperature_dps and m.random_walk_dps_rts == base.random_walk_dps_rts
    assert S.screen_model(base, "E0", walk_zero=True).random_walk_dps_rts == 0.0
    # a G4 model's fitted warm-up shape is kept, its powered time reset to t_on 0
    import dataclasses
    g4 = dataclasses.replace(base, warm_up="linear", warm_up_powered_s=120.0)
    m = S.screen_model(g4, "E1")
    assert (m.warm_up, m.warm_up_powered_s) == ("linear", 0.0)


def test_node_rows_pair_within_half_a_step_and_refuse_otherwise():
    stamps = np.arange(0, 10, 1 / 120)
    assert list(S.node_rows(np.array([0.0, 1.0 + 1e-4, 5.0]), stamps)) == [0, 120, 600]
    with pytest.raises(ValueError, match="half a physics step"):
        S.node_rows(np.array([20.0]), stamps)
    with pytest.raises(ValueError, match="not finite"):
        S.node_rows(np.array([1.0, np.nan]), stamps)


def test_a_record_with_a_gap_or_a_bad_value_is_refused_before_replay():
    n = 240
    stamps = np.arange(1, n + 1) / 120
    inputs = {"increments": np.zeros((n, 2)), "steering": np.zeros(n)}
    pose = np.zeros((n, 7))
    S.check_record(stamps, inputs, pose, np.ones(n, bool), "x")
    with pytest.raises(ValueError, match="1/120"):
        S.check_record(np.delete(np.arange(1, n + 2) / 120, 100), inputs, pose, np.ones(n, bool), "x")
    with pytest.raises(ValueError, match="first tick"):  # a record cut after the start: the 60 s limit would be wrong
        S.check_record(stamps + 61.0, inputs, pose, np.ones(n, bool), "x")
    with pytest.raises(ValueError, match="not boolean"):
        S.check_record(stamps, inputs, pose, np.array(["False"] * n), "x")
    bad = dict(inputs, steering=np.where(np.arange(n) == 5, np.nan, 0.0))
    with pytest.raises(ValueError, match="steering is not finite"):
        S.check_record(stamps, bad, pose, np.ones(n, bool), "x")
    with pytest.raises(ValueError, match="rows for"):
        S.check_record(stamps, inputs, pose[:-1], np.ones(n, bool), "x")


def test_errors_at_nodes_and_over_windows():
    stamps = np.arange(0, 100, 1.0)
    truth = np.column_stack((stamps * 0.1, np.zeros_like(stamps), np.zeros_like(stamps)))
    odom = truth.copy()
    odom[:, 2] = 0.001 * stamps  # a heading drifting 1 mrad/s
    odom[:, 1] = 0.02
    e = S.errors(truth, odom, np.array([10, 50, 99]), tick_s=1.0)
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
