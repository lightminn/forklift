"""tools/gyro_v5_judge.py on synthetic runs (gyro plan v5 9.5, A8)."""

from __future__ import annotations

import json
import math
from decimal import Decimal
from pathlib import Path

import pytest

from tools import gyro_v5_judge as J
from tools import t2_drift_judge as T2

CB_SCENES = (("line_1_m", range(30, 35), 45), ("line_2_m", range(35, 40), 46), ("aisle_rack", range(40, 45), 47))
CA_SEEDS, CA_SPARES = range(20, 28), (28, 29)
LAYER = {"grid": {"cell_m": 0.05}, "permission": {"sensor_timeout_s": 0.5}}
ARM_PORT = {"steer": 8800, "gyro": 8801}


@pytest.fixture
def repo(tmp_path):
    root = tmp_path / "snap"
    (root / "config").mkdir(parents=True)
    (root / "config/layer_steer.yaml").write_text(json.dumps({**LAYER, "odometry_age": "config/age_steer.json"}))
    (root / "config/layer_gyro.yaml").write_text(json.dumps({**LAYER, "odometry_age": "config/age_gyro.json"}))
    return root


def _scene_file(scene):
    return f"/snap/scenes/{scene}{'_side' if scene.startswith('line') else ''}.json"


def _args(arm, out, scene, seed, **over):
    a = {"seed": seed, "layout": "scene", "scene_file": _scene_file(scene), "bottom_deck_check": "structure",
         "layer_latency_budget": "config/b.yaml", "obstacle_layer": f"config/layer_{arm}.yaml",
         "output": str(out / "run"), "live_port": ARM_PORT[arm], "slam_noise_seed": seed,
         "near_capture_redraw": "always"}
    if arm == "gyro":
        a.update(odometry_heading="gyro", gyro_model="config/g.yaml")
    a.update(over)
    return a


def cb_run(base, name, arm, scene, seed, *, position=0.05, loss=20.0, complete=True, reason=None, contact=False,
           inserted=True, defaults=None, args=None, write=True, write_defaults=True):
    out = base / name
    (out / "run").mkdir(parents=True)
    d = {"MODE": "slam", "NEAR": "on", "SIDE": "on", "BOTTOM_DECK": "structure", "LAYER_BUDGET": "config/b.yaml",
         "SCENE_FILE": _scene_file(scene), "GYRO": "measured" if arm == "gyro" else "off", **(defaults or {})}
    if arm == "gyro":
        d.update(GYRO_MODEL="config/g.yaml", GYRO_MODEL_SHA256="a" * 64, GYRO_LAYER="config/layer_gyro.yaml")
    if write_defaults:
        (out / "riib_defaults.txt").write_text(" ".join(f"{k}={v}" for k, v in d.items())
                                               + "\nSLAM=mapping (no bundle)\n")
    if not write:
        return out
    r = {"success": complete and reason is None, "phase": "complete" if complete and reason is None else "transport",
         "failure_reason": reason, "slam_summary": {"raw_position_max_m": position}, "script_sha256": "s" * 64,
         "forbidden_pocket_contacts": [{"t": 1}] if contact else [],
         "transitions": ([{"to": "insert", "time_s": 50.0}] if inserted else [])
         + ([{"to": "home_settle", "time_s": 240.0}] if complete and reason is None else []),
         "arguments": {**_args(arm, out, scene, seed), **(args or {})}}
    if inserted and loss is not None:
        gap = (T2.NOMINAL_GAP_MM - loss) / 1000
        r["lateral_clearance_min_m"] = {"insert": {"left": gap, "right": gap + 0.01}}
    (out / "run" / "result.json").write_text(json.dumps(r))
    return out


def ca_run(base, name, arm, scene, seed, *, position=0.05, yaw=0.02, paired=None, write=True, layout="factory",
           env=None, tour="config/tour_factory.yaml", reason=None, write_result=True, bundle_written=True,
           success=None):
    out = base / name
    (out / "bundle").mkdir(parents=True)
    (out / "epoch_1" / "run").mkdir(parents=True)
    e = {"ROOT": "/snap", "JOB": name, "CPU0": str(ARM_PORT[arm] - 8800), "PORT": str(ARM_PORT[arm]),
         "SEED": str(seed), "ENCODER_MODEL": "team_spec_quantized", "GYRO": "measured" if arm == "gyro" else "off",
         **(env or {})}
    (out / "env.sh").write_text("".join(f"{k}={v}\n" for k, v in e.items()))
    (out / "probe.json").write_text(json.dumps({"tour": {"path": tour}}))
    if write_result:
        (out / "epoch_1" / "run" / "result.json").write_text(json.dumps(
            {"failure_reason": reason, "success": reason is None if success is None else success,
             "script_sha256": "s" * 64, "arguments": _args(arm, out / "epoch_1", scene, seed, layout="factory",
                                                           scene_file=None)}))
    (out / "bundle" / "manifest.json").write_text(json.dumps({"run": {"arguments": {"layout": layout}}}))
    if write:
        (out / "survey_report.json").write_text(json.dumps({
            "tour": {"ok": True, "path": tour}, "bundle_written": bundle_written, "coverage": {"ok": True, "tour_sha256": "t" * 64},
            "world": {"nodes": 10, "paired": 10 if paired is None else paired, "position_max_m": position,
                      "yaw_max_rad": yaw}}))
    return out


def _attempt(kind, base, scene, seed, ks, kg, tag=""):
    make = cb_run if kind == "cb" else ca_run
    ext = {"steer": ks.pop("external", None), "gyro": kg.pop("external", None)}
    name = f"{scene}_s{seed}{tag}"
    return {"steer": str(make(base, f"st_{name}", "steer", scene, seed, **ks)),
            "gyro": str(make(base, f"gy_{name}", "gyro", scene, seed, **kg)), "external": ext}


def build(tmp_path, cb=None, ca=None, cb_spares=(), ca_spares=()):
    """cb(scene, seed) / ca(seed) -> (steer kwargs, gyro kwargs); the spares listed are run too."""
    base = tmp_path / "runs"
    runs = {"format": J.FORMAT, "cb": [], "ca": []}
    for scene, seeds, spare in CB_SCENES:
        for seed in [*seeds, *([spare] if spare in cb_spares else [])]:
            ks, kg = (cb or (lambda s, n: ({}, {})))(scene, seed)
            runs["cb"].append({"scene": scene, "seed": seed,
                               "attempts": [_attempt("cb", base, scene, seed, dict(ks), dict(kg))]})
    for seed in [*CA_SEEDS, *(n for n in CA_SPARES if n in ca_spares)]:
        ks, kg = (ca or (lambda n: ({}, {})))(seed)
        runs["ca"].append({"scene": "factory", "seed": seed,
                           "attempts": [_attempt("ca", base, "factory", seed, dict(ks), dict(kg))]})
    return runs


def rerun(tmp_path, runs, kind, scene, seed, ks=None, kg=None):
    """A pair re-run (_r1, _r2 ...) appended to the row."""
    row = next(e for e in runs[kind] if (e["scene"], e["seed"]) == (scene, seed))
    tag = f"_r{len(row['attempts'])}"
    row["attempts"].append(_attempt(kind, tmp_path / "runs", scene, seed, dict(ks or {}), dict(kg or {}), tag))


def better(scene_or_seed, seed=None):
    return {"position": 0.08}, {"position": 0.04}


def ca_better(seed):
    return {"position": 0.08}, {"position": 0.04}


# ---------------------------------------------------------------- the rules' arithmetic


def test_the_sign_test_thresholds_are_9_5s():
    assert J.sign_p(7, 1) <= 0.05 and J.sign_p(6, 2) > 0.05  # 8 non-tied
    assert J.sign_p(7, 0) <= 0.05 and J.sign_p(6, 1) > 0.05  # 7
    assert J.sign_p(5, 0) <= 0.05 and J.sign_p(4, 1) > 0.05  # 5
    assert J.sign_p(12, 3) <= 0.05 and J.sign_p(11, 4) > 0.05  # 15 pairs
    assert J.sign_p(9, 1) <= 0.05 and J.sign_p(8, 2) > 0.05  # 10 pairs


def test_the_external_list_is_t2s_replaceable_list():
    assert set(J.EXTERNAL_REASONS) == set(T2.REPLACEABLE)


def test_infinities_compare_without_nan():
    assert J.diff_m(J.INF, J.INF) == J.INF and J.diff_m(J.dec(0.001), J.INF) == -J.INF
    assert J.median([J.INF, J.INF]) == J.INF and J.median([J.dec(1.0), J.INF]) == J.INF
    s = J.paired_sign([J.INF, J.INF, Decimal("-0.002")])
    assert (s["gyro_larger"], s["gyro_smaller"], s["ties"]) == (2, 1, 0)


def test_one_mm_counts_and_under_it_is_a_tie():
    d = J.dec
    assert J.diff_m(d(0.009), d(0.008)) == Decimal("0.001")  # 0.009 - 0.008 in floats is 0.000999...
    s = J.paired_sign([J.diff_m(d(0.081), d(0.080)), J.diff_m(d(0.0809), d(0.080)), J.diff_m(d(0.079), d(0.080)),
                       J.diff_m(d(0.00800049), d(0.00899951))])  # 0.99902 mm: a tie, though each rounds to a whole um
    assert (s["gyro_larger"], s["ties"], s["gyro_smaller"]) == (1, 2, 1)


def test_the_insertion_loss_is_exact_at_the_3_mm_bound():
    steer = {"lateral_clearance_min_m": {"insert": {"left": 0.05002, "right": 0.06}}}
    gyro = {"lateral_clearance_min_m": {"insert": {"left": 0.04702, "right": 0.06}}}
    assert J.loss_dec(gyro) - J.loss_dec(steer) == Decimal("3")


# ---------------------------------------------------------------- verdicts


def test_a_gyro_that_is_better_everywhere_passes(tmp_path, repo):
    r = J.judge(build(tmp_path, cb=better, ca=ca_better), repo)
    assert r["items"] == {k: True for k in ("Ca1", "Ca2", "Ca3", "Cb1", "Cb2", "Cb3", "Cb4")}
    assert r["verdict"] == "자이로가 낫다"
    assert r["cb"]["per_scene"]["aisle_rack"]["cb1"]["gyro_smaller"] == 5
    assert {row["cycle_s"] for row in r["cb"]["runs"]} == {240.0}


def test_no_joint_completion_is_undecidable_not_a_pass(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({"reason": "transport_departure"}, {"position": 0.04}), ca=ca_better)
    r = J.judge(runs, repo)
    assert r["cb"]["items"]["Cb1"]["drop"]["pairs"] == 0 and r["items"]["Cb1"] is None
    assert r["items"]["Cb2"] and r["items"]["Cb4"] and r["verdict"] == "판정 불가"


def test_eleven_of_fifteen_pairs_9_mm_worse_fails_the_insertion_item(tmp_path, repo):
    k = iter(range(15))

    def cb(scene, seed):
        return ({"position": 0.08, "loss": 20.0}, {"position": 0.04, "loss": 29.0 if next(k) < 11 else 15.0})

    r = J.judge(build(tmp_path, cb=cb, ca=ca_better), repo)
    cb3 = r["cb"]["items"]["Cb3"]["drop"]
    assert float(cb3["median_diff_mm"]) == pytest.approx(9.0) and cb3["gyro_max_mm"] <= cb3["steer_max_mm"] + 10
    assert r["items"]["Cb3"] is False and r["items"]["Cb1"] is True
    assert r["verdict"] == "나음이 보이지 않음" and r["failed"] == ["Cb3"]


def test_a_map_with_unpaired_nodes_is_not_comparable(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04, "paired": 9 if n < 23 else None}))
    r = J.judge(runs, repo)
    ca = r["ca"]["items"]
    assert ca["Ca3"]["drop"]["comparable_gyro"] == 5 and ca["Ca3"]["drop"]["comparable_steer"] == 8
    assert r["items"]["Ca3"] is False and ca["Ca1"]["drop"]["pairs"] == 5 and r["items"]["Ca1"] is None


def test_maps_better_transport_not_worse_is_survey_only(tmp_path, repo):
    k = iter(range(15))

    def cb(scene, seed):  # 8 gyro smaller, 7 larger: Cb1 fails, its reverse test does not show worse
        return ({"position": 0.08}, {"position": 0.04}) if next(k) < 8 else ({"position": 0.04}, {"position": 0.08})

    r = J.judge(build(tmp_path, cb=cb, ca=ca_better), repo)
    assert r["items"]["Cb1"] is False and r["verdict"] == "조사 지도만 낫다"
    k2 = iter(range(15))
    r2 = J.judge(build(tmp_path / "w", cb=lambda s, n: ({"position": 0.08}, {"position": 0.04}) if next(k2) < 2
                       else ({"position": 0.04}, {"position": 0.08}), ca=ca_better), repo)
    assert r2["verdict"] == "나음이 보이지 않음(운반 위치 악화)"


def test_a_both_arms_expected_refusal_is_a_tie_out_of_every_item(tmp_path, repo):
    def cb(scene, seed):
        if seed == 30:
            return ({"reason": "not_pickable: shelf", "inserted": False},
                    {"reason": "not_pickable: shelf", "inserted": False})
        return better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=ca_better), repo)
    assert r["cb"]["items"]["Cb3"]["drop"]["pairs"] == 14 and r["cb"]["items"]["Cb3"]["drop"]["not_inserted_gyro"] == 0
    assert r["cb"]["items"]["expected_refusals"]["drop"] == {"steer": 1, "gyro": 1}


def test_the_report_is_strict_json(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({}, {"write": False}) if n == 30 else better(s, n), ca=ca_better)
    rerun(tmp_path, runs, "cb", "line_1_m", 30, {}, {"write": False})
    (tmp_path / "runs.json").write_text(json.dumps(runs))
    assert J.main([str(tmp_path / "runs.json"), "--repo", str(repo), "--out", str(tmp_path / "j.json")]) == 0
    json.loads((tmp_path / "j.json").read_text())


# ---------------------------------------------------------------- the run list


def test_a_run_list_short_of_a_main_pair_is_refused(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=ca_better)
    runs["cb"] = [e for e in runs["cb"] if e["seed"] != 37]
    with pytest.raises(J.RunListError, match="line_2_m seed 37"):
        J.judge(runs, repo)


def test_a_run_directory_used_twice_is_refused(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=ca_better)
    runs["cb"][1]["attempts"][0]["gyro"] = runs["cb"][0]["attempts"][0]["gyro"]
    with pytest.raises(J.RunListError, match="used twice"):
        J.judge(runs, repo)


def test_an_unregistered_pair_is_refused(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=ca_better)
    runs["cb"].append({**runs["cb"][0], "seed": 48})
    with pytest.raises(J.RunListError, match="not a registered pair"):
        J.judge(runs, repo)


@pytest.mark.parametrize("kind,arm_kwargs,match", [
    ("cb", {"args": {"seed": 31}}, "ran seed 31"),
    ("cb", {"defaults": {"SCENE_FILE": "/snap/scenes/line_2_m_side.json"}}, "ran scene line_2_m"),
    ("cb", {"args": {"slam_noise_seed": 0}}, "ran slam_noise_seed 0"),
    ("cb", {"args": {"seed": 30.9}}, "ran seed 30.9"),
    ("cb", {"args": {"slam_noise_seed": None}}, "ran slam_noise_seed None"),
    ("ca", {"env": {"SEED": "21"}}, "ran seed 21"),
    ("ca", {"layout": "hall"}, "mapped scene hall"),
])
def test_a_run_whose_own_record_names_another_pair_is_refused(tmp_path, repo, kind, arm_kwargs, match):
    runs = build(tmp_path, cb=lambda s, n: ({}, arm_kwargs) if kind == "cb" and n == 30 else better(s, n),
                 ca=lambda n: ({}, arm_kwargs) if kind == "ca" and n == 20 else ca_better(n))
    with pytest.raises(J.RunListError, match=match):
        J.judge(runs, repo)


# ---------------------------------------------------------------- A0 set-up


def test_a_pair_set_up_differently_is_re_run_while_re_runs_are_left(tmp_path, repo):
    def cb(scene, seed):
        if seed == 30:
            return {"defaults": {"BOTTOM_DECK": "off"}}, {}
        if seed == 31:
            return {}, {"args": {"layer_latency_budget": "off"}}
        return better(scene, seed)

    runs = build(tmp_path, cb=cb, ca=ca_better)
    r = J.judge(runs, repo)
    assert r["verdict"] == "재실행 대기" and set(r["items"].values()) == {None}
    assert r["cb"]["pending"] == ["line_1_m_s30: re-run the pair with the same seed (setup_error)",
                                  "line_1_m_s31: re-run the pair with the same seed (setup_error)"]
    rerun(tmp_path, runs, "cb", "line_1_m", 30, *better(None))
    rerun(tmp_path, runs, "cb", "line_1_m", 31, *better(None))
    r = J.judge(runs, repo)
    assert r["verdict"] == "자이로가 낫다" and r["cb"]["reruns_left"] == 4 and r["cb"]["excluded"] == []
    rerun(tmp_path, runs, "cb", "line_1_m", 32, {"position": 0.08}, {"reason": "slam_gyro_fault"})
    r = J.judge(runs, repo)  # a same-seed re-run of a valid pair is not one 9.5 asks for: not counted
    assert any("line_1_m_s32: attempt 2 and after not counted" in n for n in r["cb"]["notes"])
    assert r["cb"]["items"]["Cb4"]["drop"]["slam_gyro"] == 0 and r["cb"]["reruns_left"] == 4


@pytest.mark.parametrize("arm_kwargs,why", [
    ({"defaults": {"NEAR": "off"}}, "NEAR=off"),
    ({"args": {"near_tracking": True}}, "continuous near tracking"),
    ({"write_defaults": False}, "riib_defaults.txt missing"),
    ({"defaults": {"MODE": "truth"}}, "MODE=truth"),
    ({"args": {"near_capture_redraw": "on"}}, "near_capture_redraw 'on'"),
])
def test_a0s_fixed_conditions_are_checked(tmp_path, repo, arm_kwargs, why):
    runs = build(tmp_path, cb=lambda s, n: ({}, arm_kwargs) if n == 30 else better(s, n), ca=ca_better)
    for _ in range(6):  # use up the cap on the same pair
        rerun(tmp_path, runs, "cb", "line_1_m", 30, {}, arm_kwargs)
    r = J.judge(runs, repo)
    (label, reason), = r["cb"]["excluded"]
    assert label == "line_1_m_s30" and why in reason and "re-run owed past the cap (setup_error)" in reason


def test_a_layer_differing_beyond_its_age_table_is_a_set_up_error(tmp_path, repo):
    (repo / "config/layer_gyro.yaml").write_text(json.dumps({**LAYER, "grid": {"cell_m": 0.1},
                                                              "odometry_age": "config/age_gyro.json"}))
    r = J.judge(build(tmp_path, cb=better, ca=ca_better), repo)
    assert len(r["cb"]["pending"]) == 6 and r["verdict"] == "재실행 대기"  # the cap's six re-runs, in order
    assert r["cb"]["pending"][0].startswith("line_1_m_s30") and r["cb"]["pending"][5].startswith("line_2_m_s35")
    assert all("obstacle layer" in why for _, why in r["cb"]["excluded"]) and len(r["cb"]["excluded"]) == 9


def test_a_survey_pair_on_different_tours_is_a_set_up_error(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04, "tour": "config/other.yaml"
                                                                          if n == 20 else "config/tour_factory.yaml"}))
    r = J.judge(runs, repo)
    assert r["ca"]["pending"] == ["factory_s20: re-run the pair with the same seed (setup_error)"]


def test_a_survey_pair_on_different_tours_without_a_map_is_still_a_set_up_error(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"write": False}, {"write": False, "tour": "config/other.yaml"})
                 if n == 20 else ca_better(n))
    r = J.judge(runs, repo)
    assert r["ca"]["pending"] == ["factory_s20: re-run the pair with the same seed (setup_error)"]


def test_the_arms_console_ports_may_differ(tmp_path, repo):
    # the fixtures give each arm its own PORT / live_port / CPU0 / JOB: not a set-up difference
    r = J.judge(build(tmp_path, cb=better, ca=ca_better), repo)
    assert r["ca"]["excluded"] == [] and r["ca"]["pending"] == [] and r["ca"]["judged_pairs"] == 8


# ---------------------------------------------------------------- external, spares, re-run cap


def test_an_external_failure_is_replaced_by_the_scenes_spare(tmp_path, repo):
    def cb(scene, seed):
        if seed == 31:
            return {"reason": "plan_worker_dead"}, {}
        return better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=ca_better, cb_spares=(45, 46)), repo)
    assert r["cb"]["excluded"] == [] and r["cb"]["judged_pairs"] == 15 and r["cb"]["reruns_left"] == 5
    assert any("line_2_m_s46: a spare run with no external main" in n for n in r["cb"]["notes"])
    assert r["verdict"] == "자이로가 낫다"


def test_an_external_failure_whose_spare_has_not_run_waits_for_it(tmp_path, repo):
    r = J.judge(build(tmp_path, cb=lambda s, n: ({"reason": "plan_worker_dead"}, {}) if n == 31 else better(s, n),
                      ca=ca_better), repo)
    assert r["verdict"] == "재실행 대기"
    assert r["cb"]["pending"] == ["line_1_m_s31: external -- run spare seed 45 for it"]


def test_an_external_flag_is_read_only_for_a_run_without_its_own_result(tmp_path, repo):
    def cb(scene, seed):
        if seed == 30:  # its own record says it failed the mission: that, not the flag, counts
            return {"position": 0.08}, {"reason": "transport_departure", "external": "CANCELLED"}
        if seed == 31:  # no result of its own: the flag counts
            return {"position": 0.08}, {"write": False, "external": "NODE_FAIL"}
        return better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=ca_better, cb_spares=(45,)), repo)
    assert r["cb"]["items"]["Cb2"]["drop"]["complete_gyro"] == 14
    assert any("line_1_m_s31: external ({'gyro': 'NODE_FAIL'})" in n for n in r["cb"]["notes"])


def test_a_gyro_first_bias_timeout_is_the_gyros_failure_not_external(tmp_path, repo):
    def cb(scene, seed):
        return ({"position": 0.08}, {"reason": "gyro_first_bias_timeout", "inserted": False} if seed < 33
                else {"position": 0.04})

    r = J.judge(build(tmp_path, cb=cb, ca=ca_better), repo)
    assert r["cb"]["excluded"] == [] and r["cb"]["items"]["Cb2"]["drop"]["complete_gyro"] == 12
    assert r["items"]["Cb2"] is False


def test_more_external_pairs_than_spares_are_excluded_and_past_the_cap_undecidable(tmp_path, repo):
    def cb(scene, seed):
        return ({}, {"reason": "Camera did not produce RGB"}) if seed in (30, 31, 35, 36) else better(scene, seed)

    r = J.judge(build(tmp_path, cb=cb, ca=ca_better, cb_spares=(45, 46)), repo)
    assert [x[1] for x in r["cb"]["excluded"]] == ["external, no spare left"] * 2  # one spare per scene for two
    assert r["verdict"] == "자이로가 낫다"  # two excluded is within C-b's 3
    runs = build(tmp_path / "b", cb=lambda s, n: ({}, {"reason": "Camera did not produce RGB"})
                 if n in (30, 31, 32, 33) else better(s, n), ca=ca_better, cb_spares=(45,))
    r2 = J.judge(runs, repo)
    assert len(r2["cb"]["excluded"]) == 3 and not r2["cb"]["excluded_over_cap"]
    runs3 = build(tmp_path / "c", cb=lambda s, n: ({}, {"reason": "Camera did not produce RGB"})
                  if n in (30, 31, 32, 33, 34) else better(s, n), ca=ca_better, cb_spares=(45,))
    r3 = J.judge(runs3, repo)
    assert r3["cb"]["excluded_over_cap"] and r3["verdict"] == "판정 불가"


def test_reruns_past_the_cap_are_cut_in_registration_order(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({}, {"write_defaults": False}) if n in (30, 31, 32, 33) else better(s, n),
                 ca=ca_better)
    for seed in (30, 31, 32, 33):  # two re-runs each: 8 > 6; the fourth pair's are past the cap
        rerun(tmp_path, runs, "cb", "line_1_m", seed, {}, {"write_defaults": False})
        rerun(tmp_path, runs, "cb", "line_1_m", seed, *better(None))
    r = J.judge(runs, repo)
    assert [x[0] for x in r["cb"]["excluded"]] == ["line_1_m_s33"] and r["cb"]["reruns_left"] == 0
    assert any("line_1_m_s33: attempt 2 and after past the re-run cap" in n for n in r["cb"]["notes"])


def test_a_spare_swap_is_charged_at_its_main_pairs_place(tmp_path, repo):
    # line_1_m_s30's spare swap comes before line_1_m_s31's re-runs, whichever ran first
    runs = build(tmp_path, cb=lambda s, n: ({"reason": "plan_worker_dead"}, {}) if n == 30
                 else ({}, {"write_defaults": False}) if n == 31 else better(s, n), ca=ca_better, cb_spares=(45,))
    for _ in range(6):
        rerun(tmp_path, runs, "cb", "line_1_m", 31, {}, {"write_defaults": False})
    r = J.judge(runs, repo)
    assert r["cb"]["excluded"][0][0] == "line_1_m_s31" and any("replaced by seed 45" in n for n in r["cb"]["notes"])


# ---------------------------------------------------------------- unknown missing: (가) / (나)


def test_an_unknown_missing_pair_is_re_run_once_first(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({}, {"write": False}) if n == 37 else better(s, n), ca=ca_better)
    r = J.judge(runs, repo)
    assert r["cb"]["pending"] == ["line_2_m_s37: re-run the pair with the same seed (missing)"]
    rerun(tmp_path, runs, "cb", "line_2_m", 37, {}, {"write": False})
    r = J.judge(runs, repo)
    assert r["cb"]["pending"] == [] and r["cb"]["excluded"][0][0] == "line_2_m_s37"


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

    runs = build(tmp_path, cb=cb, ca=ca_better)
    for seed in (37, 38):
        rerun(tmp_path, runs, "cb", "line_2_m", seed, {"position": 0.08}, {"write": False})
    r = J.judge(runs, repo)
    cb1 = r["cb"]["items"]["Cb1"]
    assert cb1["drop"]["pairs"] == 8 and cb1["drop"]["pass"] is None  # (가): 8 joint pairs < 10
    assert cb1["fill"]["pairs"] == 10 and cb1["fill"]["gyro_larger"] == 3 and cb1["fill"]["pass"] is False
    assert r["items"]["Cb1"] is None and r["verdict"] == "판정 불가"
    assert sorted(x[0] for x in r["cb"]["excluded"]) == ["line_2_m_s37", "line_2_m_s38"]


def test_a_missing_steering_position_is_a_gyro_loss_in_cb1(tmp_path, repo):
    # 11 gyro wins of 15; one complete steering run without a position: (가) 10 of 14 (p > .05), (나) 10 of 15
    k = iter(range(15))

    def cb(scene, seed):
        i = next(k)
        if i == 0:
            return {"position": None}, {"position": 0.04}
        return ({"position": 0.08}, {"position": 0.04}) if i <= 10 else ({"position": 0.04}, {"position": 0.08})

    runs = build(tmp_path, cb=cb, ca=ca_better)
    rerun(tmp_path, runs, "cb", "line_1_m", 30, {"position": None}, {"position": 0.04})
    r = J.judge(runs, repo)
    cb1 = r["cb"]["items"]["Cb1"]
    assert cb1["drop"]["pairs"] == 14 and cb1["fill"]["pairs"] == 15
    assert cb1["fill"]["gyro_larger"] == 5 and cb1["fill"]["gyro_smaller"] == 10


def test_cb3_fills_a_missing_steering_loss_as_an_infinite_difference(tmp_path, repo):
    # one pair: steering inserted without a clearance record, the gyro did not insert at all
    def cb(scene, seed):
        if seed == 30:
            return {"position": 0.08, "loss": None}, {"position": 0.04, "inserted": False, "reason": "dock_fail"}
        return {"position": 0.08, "loss": 20.0}, {"position": 0.04, "loss": 21.0}

    runs = build(tmp_path, cb=cb, ca=ca_better)
    rerun(tmp_path, runs, "cb", "line_1_m", 30, {"position": 0.08, "loss": None},
          {"position": 0.04, "inserted": False, "reason": "dock_fail"})
    r = J.judge(runs, repo)
    drop, fill = r["cb"]["items"]["Cb3"]["drop"], r["cb"]["items"]["Cb3"]["fill"]
    assert drop["pairs"] == 14 and fill["pairs"] == 15  # joint in (나) though the gyro did not insert
    assert float(fill["steer_max_mm"]) == pytest.approx(20.0)  # the missing steering value stays out of its max
    assert fill["not_inserted_gyro"] == 1 and fill["not_inserted_steer"] == 0 and fill["forbidden_gyro"] == 0


def test_cb3_fills_a_missing_gyro_loss_as_infinite_and_a_contact(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({"position": 0.08}, {"position": 0.04, "loss": None}) if n == 30
                 else better(s, n), ca=ca_better)
    rerun(tmp_path, runs, "cb", "line_1_m", 30, {"position": 0.08}, {"position": 0.04, "loss": None})
    r = J.judge(runs, repo)
    fill = r["cb"]["items"]["Cb3"]["fill"]
    assert fill["gyro_max_mm"] == J.INF and fill["forbidden_gyro"] == 1 and fill["pass"] is False
    assert r["cb"]["items"]["Cb3"]["drop"]["pass"] is True and r["items"]["Cb3"] is None


def test_a_missing_gyro_survey_is_worst_in_ca2_and_a_missing_steering_one_best(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"position": 0.04, "write": n != 20}))
    rerun(tmp_path, runs, "ca", "factory", 20, {"position": 0.08}, {"write": False})
    r = J.judge(runs, repo)
    ca2 = r["ca"]["items"]["Ca2"]
    assert float(ca2["fill"]["gyro_position_median_m"]) == pytest.approx(0.04) and ca2["drop"]["pass"] is True
    assert float(ca2["fill"]["gyro_yaw_median_rad"]) == pytest.approx(0.02)
    assert r["ca"]["items"]["Ca3"]["fill"]["comparable_gyro"] == 7
    assert r["ca"]["excluded"][0][0] == "factory_s20"


def test_a_missing_steering_survey_position_does_not_touch_ca2(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": None}, {"position": 0.04}) if n == 20
                 else ca_better(n))
    rerun(tmp_path, runs, "ca", "factory", 20, {"position": None}, {"position": 0.04})
    r = J.judge(runs, repo)
    ca = r["ca"]["items"]
    assert ca["Ca1"]["drop"]["pairs"] == 7 and ca["Ca1"]["fill"]["gyro_larger"] == 1
    assert ca["Ca2"]["pass"] is True and float(ca["Ca2"]["drop"]["gyro_position_median_m"]) == pytest.approx(0.04)
    assert ca["Ca3"]["pass"] is True


def test_a_survey_without_a_report_but_its_own_recorded_failure_is_that_arms_failure(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"write": False, "reason": "slam_gyro_fault"})
                 if n == 20 else ca_better(n))
    r = J.judge(runs, repo)
    assert r["ca"]["pending"] == [] and r["ca"]["excluded"] == []
    assert r["ca"]["items"]["Ca3"]["drop"]["comparable_gyro"] == 7


def test_a_bundle_infra_failure_with_a_result_is_external(tmp_path, repo):
    # the runner wrote CUDA out of memory as its failure; the bundle launcher re-ran it on its infra signs
    oom = {"reason": "RuntimeError: CUDA out of memory", "external": "bundle_infra"}
    runs = build(tmp_path, cb=lambda s, n: (oom, {"position": 0.04}) if n == 30
                 else ({"position": 0.08}, {"reason": "slam_gyro_fault"}) if n == 45 else better(s, n),
                 ca=ca_better, cb_spares=(45,))
    r = J.judge(runs, repo)
    assert any("line_1_m_s30: external ({'steer': 'bundle_infra'})" in n for n in r["cb"]["notes"])
    assert r["items"]["Cb4"] is False  # the spare's gyro fault counts
    # the flag does not turn a gyro failure or a completed run into an external one
    runs2 = build(tmp_path / "b", cb=lambda s, n: ({"position": 0.08}, {"reason": "slam_gyro_fault",
                                                                        "external": "bundle_infra"}) if n == 30
                  else better(s, n), ca=ca_better)
    r2 = J.judge(runs2, repo)
    assert r2["cb"]["pending"] == [] and r2["cb"]["items"]["Cb4"]["drop"]["slam_gyro"] == 1


def test_a_sacct_flag_does_not_override_a_survey_epochs_own_result(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"position": 0.08}, {"write": False, "reason": "transport_departure",
                                                                         "external": "CANCELLED"}) if n == 20
                 else ca_better(n))
    r = J.judge(runs, repo)
    assert r["ca"]["pending"] == [] and r["ca"]["items"]["Ca3"]["drop"]["comparable_gyro"] == 7
    runs2 = build(tmp_path / "b", cb=better, ca=lambda n: ({"position": 0.08}, {
        "write_result": False, "bundle_written": False, "external": "CANCELLED"}) if n == 20 else ca_better(n))
    r2 = J.judge(runs2, repo)  # cancelled before the survey's products were done: the flag counts
    assert r2["ca"]["pending"] == ["factory_s20: external -- run spare seed 28 for it"]
    runs3 = build(tmp_path / "c", cb=better, ca=lambda n: ({"position": 0.08}, {"write": False, "external": "CANCELLED"})
                  if n == 20 else ca_better(n))
    r3 = J.judge(runs3, repo)  # the epoch ended well, the job was cancelled before the report: external
    assert r3["ca"]["pending"] == ["factory_s20: external -- run spare seed 28 for it"]


def test_a_survey_epoch_that_ended_well_does_not_hide_an_infra_failure_after_it(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"bundle_written": False, "external": "bundle_infra"},
                                                    {"position": 0.04}) if n == 20 else ca_better(n))
    r = J.judge(runs, repo)
    assert r["ca"]["pending"] == ["factory_s20: external -- run spare seed 28 for it"]


def test_a_pair_the_cap_leaves_without_its_re_run_is_out_of_every_item(tmp_path, repo):
    def cb(scene, seed):
        if seed in (30, 31, 32):
            return {}, {"write_defaults": False}
        if seed == 36:  # steering ends on a SLAM failure, the gyro's position is missing: a re-run is owed
            return {"reason": "slam_link_failed"}, {"position": None}
        if seed == 37:
            return {"position": 0.08}, {"reason": "slam_gyro_fault"}
        return better(scene, seed)

    runs = build(tmp_path, cb=cb, ca=ca_better)
    for seed in (30, 31, 32):  # two re-runs each use up the six
        rerun(tmp_path, runs, "cb", "line_1_m", seed, {}, {"write_defaults": False})
        rerun(tmp_path, runs, "cb", "line_1_m", seed, *better(None))
    rerun(tmp_path, runs, "cb", "line_2_m", 36, *better(None))  # run, but past the cap
    r = J.judge(runs, repo)
    assert ["line_2_m_s36", "re-run owed past the cap (missing)"] in r["cb"]["excluded"]
    cb4 = r["cb"]["items"]["Cb4"]
    assert (cb4["drop"]["slam_steer"], cb4["drop"]["slam_gyro"]) == (0, 1) and r["items"]["Cb4"] is False


def test_one_spare_is_not_reserved_for_two_external_pairs(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({"reason": "plan_worker_dead"}, {}) if n in (30, 31) else better(s, n),
                 ca=lambda n: ({"reason": "plan_worker_dead", "write": False}, {}) if n in (20, 21) else ca_better(n))
    r = J.judge(runs, repo)
    assert r["cb"]["pending"] == ["line_1_m_s30: external -- run spare seed 45 for it"]
    assert r["cb"]["excluded"] == [["line_1_m_s31", "external, no spare left"]] and r["cb"]["reruns_left"] == 5
    assert r["ca"]["pending"] == ["factory_s20: external -- run spare seed 28 for it",
                                  "factory_s21: external -- run spare seed 29 for it"]


def test_ca2_keeps_an_observed_position_when_only_the_heading_is_missing(tmp_path, repo):
    # gyro positions 0.14 x 4 and 0.09 x 4; one 0.14 map without its heading: dropping its position would move the
    # median to 0.09 m (a pass), keeping it gives 0.115 m (a fail) both ways
    def ca(n):
        if n < 24:
            return {"position": 0.2}, {"position": 0.14, "yaw": None if n == 20 else 0.02}
        return {"position": 0.2}, {"position": 0.09}

    runs = build(tmp_path, cb=better, ca=ca)
    rerun(tmp_path, runs, "ca", "factory", 20, {"position": 0.2}, {"position": 0.14, "yaw": None})
    r = J.judge(runs, repo)
    ca2 = r["ca"]["items"]["Ca2"]
    assert ca2["drop"]["gyro_position_median_m"] == ca2["fill"]["gyro_position_median_m"] == Decimal("0.115")
    assert ca2["fill"]["gyro_yaw_median_rad"] == Decimal("0.02") and ca2["pass"] is False


def test_the_failure_ranking_counts_a_missing_run_at_infinity(tmp_path, repo):
    runs = build(tmp_path, cb=lambda s, n: ({}, {"write": False}) if n == 30 else better(s, n), ca=ca_better)
    rerun(tmp_path, runs, "cb", "line_1_m", 30, {}, {"write": False})
    r = J.judge(runs, repo)
    assert r["cb"]["items"]["Cb1_failures_inf"]["drop"]["pairs"] == 15
    assert r["cb"]["items"]["Cb1_failures_inf"]["drop"]["gyro_larger"] == 1


def test_a_run_without_its_seeds_recorded_is_refused(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=ca_better)
    path = Path(runs["cb"][0]["attempts"][0]["gyro"]) / "run" / "result.json"
    r = json.loads(path.read_text())
    del r["arguments"]["seed"]
    path.write_text(json.dumps(r))
    with pytest.raises(J.RunListError, match="ran seed None"):
        J.judge(runs, repo)


def test_arms_on_different_code_are_a_set_up_error(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=ca_better)
    path = Path(runs["cb"][0]["attempts"][0]["gyro"]) / "run" / "result.json"
    r = json.loads(path.read_text())
    r["script_sha256"] = "x" * 64
    path.write_text(json.dumps(r))
    res = J.judge(runs, repo)
    assert res["cb"]["pending"] == ["line_1_m_s30: re-run the pair with the same seed (setup_error)"]


@pytest.mark.parametrize("key,value", [("source_sha256", {"forklift_core/mission/core.py": "x" * 64}),
                                       ("scene_sha256", {"base.usda": "x" * 64})])
def test_arms_on_different_core_or_scene_files_are_a_set_up_error(tmp_path, repo, key, value):
    runs = build(tmp_path, cb=better, ca=ca_better)
    for arm, v in (("steer", {k: "a" * 64 for k in value}), ("gyro", value)):
        path = Path(runs["cb"][0]["attempts"][0][arm]) / "run" / "result.json"
        r = json.loads(path.read_text())
        r[key] = v
        path.write_text(json.dumps(r))
    res = J.judge(runs, repo)
    assert res["cb"]["pending"] == ["line_1_m_s30: re-run the pair with the same seed (setup_error)"]


def test_a_survey_with_its_bundle_but_no_comparable_map_keeps_its_infra_flag(tmp_path, repo):
    runs = build(tmp_path, cb=better, ca=lambda n: ({"paired": 9, "external": "bundle_infra"}, {"position": 0.04})
                 if n == 20 else ca_better(n))
    r = J.judge(runs, repo)
    assert r["ca"]["pending"] == ["factory_s20: external -- run spare seed 28 for it"]


# ---------------------------------------------------------------- one SLAM set-up across the judged C-b pairs
def test_cb_pairs_on_different_slam_windows_are_not_pooled(tmp_path, repo):
    # SLAM window plan PR-2 (Codex PR-2 implementation review 1 P2): each pair's arms agree, but pairs at 0.5 and 0.8
    # in one verdict would pool two set-ups -- undecidable; a record without SLAM_WINDOW ran 0.5
    def mixed(scene, seed):
        ks, kg = better(scene, seed)
        if scene == "aisle_rack":
            w = {"defaults": {"SLAM_WINDOW": "0.8", "SPARSE_MIN_RETURNS": "150"}}
            return {**ks, **w}, {**kg, **w}
        return ks, kg
    r = J.judge(build(tmp_path, cb=mixed, ca=ca_better), repo)
    assert r["cb"]["slam_setups"] and r["verdict"] == "판정 불가"
    assert all(r["items"][k] is None for k in ("Cb1", "Cb2", "Cb3", "Cb4"))


def test_cb_pairs_all_on_one_slam_window_still_judge(tmp_path, repo):
    def same(scene, seed):
        ks, kg = better(scene, seed)
        w = {"defaults": {"SLAM_WINDOW": "0.8", "SPARSE_MIN_RETURNS": "150"}}
        return {**ks, **w}, {**kg, **w}
    r = J.judge(build(tmp_path, cb=same, ca=ca_better), repo)
    assert r["verdict"] == "자이로가 낫다"


def test_one_scenes_pairs_on_different_sparse_gates_are_not_pooled(tmp_path, repo):
    def gates(scene, seed):
        ks, kg = better(scene, seed)
        if scene == "aisle_rack" and seed == min(n for s, ns, _ in CB_SCENES if s == scene for n in ns):
            g = {"defaults": {"SPARSE_MIN_RETURNS": "150"}}
            return {**ks, **g}, {**kg, **g}
        return ks, kg
    r = J.judge(build(tmp_path, cb=gates, ca=ca_better), repo)
    assert r["verdict"] == "판정 불가" and r["cb"]["slam_setups"]


def test_the_selection_itself_drops_mixed_slam_setups(tmp_path, repo):
    # the preliminary C-b entry (docs/validation/2026-12-03-gyro-c-prelim/cb_judge.py) calls select_pairs and cb_items
    # directly: the mix is refused there, not only in judge() (Codex PR-2 implementation review 2 P2)
    def mixed(scene, seed):
        ks, kg = better(scene, seed)
        w = {"defaults": {"SLAM_WINDOW": "0.8", "SPARSE_MIN_RETURNS": "150"}} if scene == "aisle_rack" else {}
        return {**ks, **w}, {**kg, **w}
    sel = J.select_pairs("cb", build(tmp_path, cb=mixed)["cb"], repo)
    assert sel["judged"] == [] and sel["slam_setups"] and len(sel["excluded"]) > J.EXCLUDED_CAP["cb"]
