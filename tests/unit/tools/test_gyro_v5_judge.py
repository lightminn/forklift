"""tools/gyro_v5_judge.py on synthetic runs (gyro plan v5 9.5, A8)."""

from __future__ import annotations

import json
import math

import pytest

from tools import gyro_v5_judge as J
from tools import t2_drift_judge as T2

CB_SCENES = (("line_1_m", range(30, 35), 45), ("line_2_m", range(35, 40), 46), ("aisle_rack", range(40, 45), 47))
CA_SEEDS, CA_SPARES = range(20, 28), (28, 29)
LAYER = {"grid": {"cell_m": 0.05}, "permission": {"sensor_timeout_s": 0.5}}


@pytest.fixture
def repo(tmp_path):
    root = tmp_path / "snap"
    (root / "config").mkdir(parents=True)
    (root / "config/layer_steer.yaml").write_text(json.dumps({**LAYER, "odometry_age": "config/age_steer.json"}))
    (root / "config/layer_gyro.yaml").write_text(json.dumps({**LAYER, "odometry_age": "config/age_gyro.json"}))
    return root


def _args(arm, out, **over):
    a = {"seed": 30, "layout": "scene", "bottom_deck_check": "structure", "layer_latency_budget": "config/b.yaml",
         "obstacle_layer": f"config/layer_{arm}.yaml", "output": str(out / "run")}
    if arm == "gyro":
        a.update(odometry_heading="gyro", gyro_model="config/g.yaml")
    a.update(over)
    return a


def cb_run(base, name, arm, *, position=0.05, loss=20.0, complete=True, reason=None, contact=False, inserted=True,
           defaults=None, args=None, write=True):
    out = base / name
    (out / "run").mkdir(parents=True)
    d = {"MODE": "slam", "SIDE": "on", "BOTTOM_DECK": "structure", "LAYER_BUDGET": "config/b.yaml",
         "GYRO": "measured" if arm == "gyro" else "off", **(defaults or {})}
    (out / "riib_defaults.txt").write_text(" ".join(f"{k}={v}" for k, v in d.items()) + "\n")
    if not write:
        return out
    r = {"success": complete and reason is None, "phase": "complete" if complete and reason is None else "transport",
         "failure_reason": reason, "slam_summary": {"raw_position_max_m": position},
         "forbidden_pocket_contacts": [{"t": 1}] if contact else [],
         "transitions": [{"to": "insert", "time_s": 50.0}] if inserted else [],
         "arguments": {**_args(arm, out), **(args or {})}}
    if inserted and loss is not None:
        gap = (T2.NOMINAL_GAP_MM - loss) / 1000
        r["lateral_clearance_min_m"] = {"insert": {"left": gap, "right": gap + 0.01}}
    (out / "run" / "result.json").write_text(json.dumps(r))
    return out


def ca_run(base, name, arm, *, position=0.05, yaw=0.02, paired=None, write=True, scene="factory", env=None,
           tour="t" * 64):
    out = base / name
    (out / "bundle").mkdir(parents=True)
    (out / "epoch_1" / "run").mkdir(parents=True)
    e = {"ROOT": "/snap", "JOB": name, "PORT": "8800", "SEED": "20", "ENCODER_MODEL": "team_spec_quantized",
         "GYRO": "measured" if arm == "gyro" else "off", **(env or {})}
    (out / "env.sh").write_text("".join(f"{k}={v}\n" for k, v in e.items()))
    (out / "epoch_1" / "run" / "result.json").write_text(json.dumps({"arguments": _args(arm, out / "epoch_1")}))
    (out / "bundle" / "manifest.json").write_text(json.dumps({"run": {"arguments": {"layout": scene}}}))
    if write:
        (out / "survey_report.json").write_text(json.dumps({
            "tour": {"ok": True}, "bundle_written": True, "coverage": {"ok": True, "tour_sha256": tour},
            "world": {"nodes": 10, "paired": 10 if paired is None else paired, "position_max_m": position,
                      "yaw_max_rad": yaw}}))
    return out


def _entry(scene, seed, spare, steer, gyro, external=None):
    return {"scene": scene, "seed": seed, "spare": spare,
            "attempts": [{"steer": str(steer), "gyro": str(gyro), "external": external or {}}]}


def build(tmp_path, cb=None, ca=None, cb_spares=False, ca_spares=False):
    """cb(scene, seed) / ca(seed) -> (steer kwargs, gyro kwargs); a None return leaves the pair's entry out."""
    base = tmp_path / "runs"
    runs = {"format": J.FORMAT, "cb": [], "ca": []}
    for scene, seeds, spare in CB_SCENES:
        for seed in [*seeds, *([spare] if cb_spares else [])]:
            ks, kg = (cb or (lambda s, n: ({}, {})))(scene, seed)
            name = f"{scene}_s{seed}"
            runs["cb"].append(_entry(scene, seed, seed == spare, cb_run(base, f"st_{name}", "steer", **ks),
                                     cb_run(base, f"gy_{name}", "gyro", **kg)))
    for seed in [*CA_SEEDS, *(CA_SPARES if ca_spares else ())]:
        ks, kg = (ca or (lambda n: ({}, {})))(seed)
        runs["ca"].append(_entry("factory", seed, seed in CA_SPARES, ca_run(base, f"st_{seed}", "steer", **ks),
                                 ca_run(base, f"gy_{seed}", "gyro", **kg)))
    return runs


def better(scene_or_seed, seed=None):
    return {"position": 0.08}, {"position": 0.04}


def test_the_sign_test_thresholds_are_9_5s():
    assert J.sign_p(7, 1) <= 0.05 and J.sign_p(6, 2) > 0.05  # 8 non-tied
    assert J.sign_p(7, 0) <= 0.05 and J.sign_p(6, 1) > 0.05  # 7
    assert J.sign_p(5, 0) <= 0.05 and J.sign_p(4, 1) > 0.05  # 5
    assert J.sign_p(12, 3) <= 0.05 and J.sign_p(11, 4) > 0.05  # 15 pairs
    assert J.sign_p(9, 1) <= 0.05 and J.sign_p(8, 2) > 0.05  # 10 pairs


def test_the_external_list_is_t2s_replaceable_list():
    assert set(J.EXTERNAL_REASONS) == set(T2.REPLACEABLE)


def test_a_gyro_that_is_better_everywhere_passes(tmp_path, repo):
    r = J.judge(build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    assert r["items"] == {k: True for k in ("Ca1", "Ca2", "Ca3", "Cb1", "Cb2", "Cb3", "Cb4")}
    assert r["verdict"] == "자이로가 낫다"


def test_no_joint_completion_is_undecidable_not_a_pass(tmp_path, repo):
    # every steering run fails its mission: Cb2-Cb4 would pass on counts, Cb1 has no joint pair
    runs = build(tmp_path, cb=lambda s, n: ({"reason": "transport_departure"}, {"position": 0.04}),
                 ca=lambda n: ({"position": 0.08}, {"position": 0.04}))
    r = J.judge(runs, repo)
    assert r["cb"]["items"]["Cb1"]["drop"]["pairs"] == 0 and r["items"]["Cb1"] is None
    assert r["items"]["Cb2"] and r["items"]["Cb4"] and r["verdict"] == "판정 불가"


def test_infinities_compare_without_nan():
    assert J._diff(math.inf, math.inf) == math.inf and J._diff(1.0, math.inf) == -math.inf
    assert J.median([math.inf, math.inf]) == math.inf and J.median([1.0, math.inf]) == math.inf
    s = J.paired_sign([math.inf, math.inf, -0.01], J.TIE_M)
    assert (s["gyro_larger"], s["gyro_smaller"], s["ties"]) == (2, 1, 0)


def test_eleven_of_fifteen_pairs_9_mm_worse_fails_the_insertion_item(tmp_path, repo):
    k = iter(range(15))

    def cb(scene, seed):
        return ({"position": 0.08, "loss": 20.0}, {"position": 0.04, "loss": 29.0 if next(k) < 11 else 15.0})

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    cb3 = r["cb"]["items"]["Cb3"]["drop"]
    assert cb3["median_diff_mm"] == pytest.approx(9.0) and cb3["gyro_max_mm"] <= cb3["steer_max_mm"] + 10
    assert r["items"]["Cb3"] is False and r["items"]["Cb1"] is True
    assert r["verdict"] == "나음이 보이지 않음" and r["failed"] == ["Cb3"]


def test_a_map_with_unpaired_nodes_is_not_comparable(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04, "paired": 9 if n < 23 else None}))
    r = J.judge(runs, repo)
    ca = r["ca"]["items"]
    assert ca["Ca3"]["drop"]["comparable_gyro"] == 5 and ca["Ca3"]["drop"]["comparable_steer"] == 8
    assert r["items"]["Ca3"] is False and ca["Ca1"]["drop"]["pairs"] == 5 and r["items"]["Ca1"] is None


def test_a_pair_set_up_differently_is_a_set_up_error_not_judged(tmp_path, repo):
    def cb(scene, seed):
        if seed == 30:
            return {"defaults": {"BOTTOM_DECK": "off"}}, {}
        if seed == 31:
            return {}, {"args": {"layer_latency_budget": "off"}}
        return better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    reasons = dict(r["cb"]["excluded"])
    assert "riib_defaults BOTTOM_DECK" in reasons["line_1_m_s30"]
    assert "argument layer_latency_budget" in reasons["line_1_m_s31"]
    assert r["cb"]["judged_pairs"] == 13


def test_a_layer_differing_beyond_its_age_table_is_a_set_up_error(tmp_path, repo):
    (repo / "config/layer_gyro.yaml").write_text(json.dumps({**LAYER, "grid": {"cell_m": 0.1},
                                                              "odometry_age": "config/age_gyro.json"}))
    r = J.judge(build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    assert all("obstacle layer" in why for _, why in r["cb"]["excluded"]) and r["cb"]["judged_pairs"] == 0
    assert r["cb"]["excluded_over_cap"] and r["verdict"] == "판정 불가"


def test_an_external_failure_is_replaced_by_the_scenes_spare(tmp_path, repo):
    def cb(scene, seed):
        if seed == 31:
            return {"reason": "plan_worker_dead"}, {}
        return better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04}), cb_spares=True), repo)
    assert r["cb"]["excluded"] == [] and r["cb"]["judged_pairs"] == 15 and r["cb"]["reruns_left"] == 5
    assert any("spare run with no external main" in n for n in r["cb"]["notes"])  # line_2_m's and aisle's spares
    assert r["verdict"] == "자이로가 낫다"


def test_a_gyro_first_bias_timeout_is_the_gyros_failure_not_external(tmp_path, repo):
    def cb(scene, seed):
        return ({"position": 0.08}, {"reason": "gyro_first_bias_timeout", "inserted": False} if seed < 33
                else {"position": 0.04})

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    assert r["cb"]["excluded"] == [] and r["cb"]["items"]["Cb2"]["drop"]["complete_gyro"] == 12
    assert r["items"]["Cb2"] is False


def test_more_external_pairs_than_spares_and_the_cap_is_undecidable(tmp_path, repo):
    def cb(scene, seed):
        return ({}, {"reason": "Camera did not produce RGB"}) if seed in (30, 31, 35, 36) else better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04}), cb_spares=True), repo)
    assert len(r["cb"]["excluded"]) == 2  # line_1_m and line_2_m each had one spare for two
    cb_ext = r["cb"]["excluded"]
    assert all(why == "external, no spare left" for _, why in cb_ext)
    # a fourth unreplaced pair would exceed C-b's 3
    runs = build(tmp_path / "b", cb=lambda s, n: ({}, {"reason": "Camera did not produce RGB"}) if n in (30, 31, 32, 33)
                 else better(s, n), ca=lambda n: ({"position": 0.08}, {"position": 0.04}))
    r2 = J.judge(runs, repo)
    assert r2["cb"]["excluded_over_cap"] and r2["verdict"] == "판정 불가"


def test_reruns_beyond_the_cap_are_cut_in_registration_order(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04}))
    for e in runs["cb"][:4]:  # two re-runs each on the first four pairs: 8 > 6
        e["attempts"] = e["attempts"] * 3
    r = J.judge(runs, repo)
    assert [x[0] for x in r["cb"]["excluded"]] == ["line_1_m_s33"]  # the first three use 6; the fourth is cut
    assert r["cb"]["reruns_left"] == 0


def test_an_unknown_missing_run_gives_two_verdicts_and_their_difference_is_undecidable(tmp_path, repo):
    def cb(scene, seed):
        # seven gyro wins and one loss among the complete pairs, two gyro runs missing, five steering failures:
        # (가) has 8 joint pairs (< 10, undecidable), (나) 10 with the two missing as gyro losses (7 of 10: fail)
        if seed in (40, 41, 42, 43, 44):
            return {"reason": "transport_departure"}, {"position": 0.04}
        if seed == 39:
            return {"position": 0.04}, {"position": 0.08}
        if seed in (37, 38):
            return {"position": 0.08}, {"write": False}
        return better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    cb1 = r["cb"]["items"]["Cb1"]
    assert cb1["drop"]["pairs"] == 8 and cb1["drop"]["pass"] is None  # (가): 8 joint pairs < 10
    assert cb1["fill"]["pairs"] == 10 and cb1["fill"]["gyro_larger"] == 3 and cb1["fill"]["pass"] is False
    assert r["items"]["Cb1"] is None and r["verdict"] == "판정 불가"
    assert sorted(x[0] for x in r["cb"]["excluded"]) == ["line_2_m_s37", "line_2_m_s38"]


def test_maps_better_transport_not_worse_is_survey_only(tmp_path, repo):
    k = iter(range(15))

    def cb(scene, seed):  # 8 gyro smaller, 7 larger: Cb1 fails, its reverse test does not show worse
        return ({"position": 0.08}, {"position": 0.04}) if next(k) < 8 else ({"position": 0.04}, {"position": 0.08})

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    assert r["items"]["Cb1"] is False and r["verdict"] == "조사 지도만 낫다"
    k2 = iter(range(15))
    r2 = J.judge(build(tmp_path / "w", cb=lambda s, n: ({"position": 0.08}, {"position": 0.04}) if next(k2) < 2
                       else ({"position": 0.04}, {"position": 0.08}),
                       ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    assert r2["verdict"] == "나음이 보이지 않음(운반 위치 악화)"


def test_a_missing_gyro_survey_is_worst_in_ca2_and_a_missing_steering_one_best(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04, "write": n != 20}))
    r = J.judge(runs, repo)
    ca2 = r["ca"]["items"]["Ca2"]
    assert ca2["fill"]["gyro_position_median_m"] == pytest.approx(0.04) and ca2["drop"]["pass"] is True
    assert r["ca"]["items"]["Ca3"]["fill"]["comparable_gyro"] == 7
    assert r["ca"]["excluded"] == [["factory_s20", "unknown missing: gyro"]]


def test_a_both_arms_expected_refusal_is_a_tie_out_of_every_item(tmp_path, repo):
    def cb(scene, seed):
        if seed == 30:
            return ({"reason": "not_pickable: shelf", "inserted": False},
                    {"reason": "not_pickable: shelf", "inserted": False})
        return better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=lambda n: ({"position": 0.08}, {"position": 0.04})), repo)
    assert r["cb"]["items"]["Cb3"]["drop"]["pairs"] == 14 and r["cb"]["items"]["Cb3"]["drop"]["not_inserted_gyro"] == 0


def test_the_report_is_strict_json(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({}, {"write": False}) if n == 30 else better(s, n),
                 ca=lambda n: ({"position": 0.08}, {"position": 0.04}))
    (tmp_path / "runs.json").write_text(json.dumps(runs))
    assert J.main([str(tmp_path / "runs.json"), "--repo", str(repo), "--out", str(tmp_path / "j.json")]) == 0
    json.loads((tmp_path / "j.json").read_text())


def test_a_survey_pair_on_different_tours_is_a_set_up_error(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04, "tour": "u" * 64 if n == 20
                                                                          else "t" * 64}))
    r = J.judge(runs, repo)
    assert r["ca"]["excluded"] == [["factory_s20", "set-up error: tour file steer=" + "t" * 64 + " gyro=" + "u" * 64]]
