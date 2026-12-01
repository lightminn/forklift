"""SLAM localization accuracy by condition (docs/plans/2026-11-30-slam-localization-accuracy.md 3-5): the unaligned
applied-pose error, the SE(2)-aligned ATE beside it, the distance-segment RPE, the motion classes by curvature, the
drift bins and slope, the loaded / empty split, the per-mission, prefix and docking-moment errors, the readings 4.1 and
4.2 (common leading missions, comparability, the N-spread threshold) and the change arm's exposure count."""

import json
import math

import numpy as np
import pytest

from tools import slam_live_compare as cmp
from tools import slam_loc_accuracy as acc


def _straight(n=201, dt=0.1, v=0.2, est_dx=0.0, est_dyaw=0.0):
    """Control rows [t, est x, y, yaw, truth x, y, yaw] driving straight along +x at v."""
    return [[k * dt, v * k * dt + est_dx, 0.0, est_dyaw, v * k * dt, 0.0, 0.0] for k in range(n)]


def _run(control, records=None, missions=None, failure=None):
    return cmp.RunData(records=records or [], control=control, missions=missions or [], failure=failure)


def test_unaligned_error_keeps_a_constant_offset_and_the_aligned_ate_removes_it():
    m = acc.session_metrics(_run(_straight(est_dx=0.05)))
    assert m["applied"]["position_mean_m"] == pytest.approx(0.05)
    assert m["applied"]["position_rmse_m"] == pytest.approx(0.05) == m["ate_rmse_m"]
    assert m["applied"]["position_p90_m"] == pytest.approx(0.05)
    assert m["ate_aligned_rmse_m"] == pytest.approx(0.0, abs=1e-9)
    assert m["tick_s"]["median"] == pytest.approx(0.1)


def test_aligned_ate_is_rotation_plus_translation_without_scale():
    t = np.linspace(0, 10, 101)
    truth = np.stack([t, np.sin(t)], axis=1)
    c, s = math.cos(0.1), math.sin(0.1)
    est = truth @ np.array([[c, -s], [s, c]]).T + [0.3, -0.2]
    assert acc.aligned_rmse(est, truth) == pytest.approx(0.0, abs=1e-9)
    assert acc.aligned_rmse(est * 1.1, truth) > 0.01  # a scale error is not aligned away


def test_rpe_on_distance_segments_sees_a_per_metre_drift_but_not_an_offset():
    rows = _straight(n=501, dt=0.1, v=0.2)  # 10 m
    offset = acc.rpe(np.asarray(rows, float), 1.0)
    assert offset["n"] == 10 and offset["position_max_m"] == pytest.approx(0.0, abs=1e-9)
    drift = [[r[0], r[4] * 1.02, 0.0, 0.0, r[4], 0.0, 0.0] for r in rows]  # 2 cm per metre too long
    d = acc.rpe(np.asarray(drift, float), 1.0)
    assert d["position_median_m"] == pytest.approx(0.02, rel=1e-3) and d["position_median_pct"] == pytest.approx(2.0, rel=1e-3)
    assert acc.rpe(np.asarray(drift, float), 5.0)["n"] == 2
    assert acc.rpe(np.asarray(rows[:20], float), 5.0)["n"] == 0  # the short last segment is dropped


def test_rpe_compares_motion_in_the_start_frame():
    rows = [[k * 0.1, 0.2 * k * 0.1 * math.cos(0.3), 0.2 * k * 0.1 * math.sin(0.3), 0.3, 0.2 * k * 0.1, 0.0, 0.0]
            for k in range(101)]
    r = acc.rpe(np.asarray(rows, float), 1.0)
    assert r["position_max_m"] == pytest.approx(0.0, abs=1e-9) and r["yaw_max_rad"] == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize("v,w,label", [(0.0, 0.0, "stationary"), (0.2, 0.0, "forward_straight"),
                                       (0.2, 0.3, "forward_curve"), (0.1, 0.029, "forward_straight"),
                                       (0.1, 0.035, "forward_curve"),  # a slow curve: by curvature, not turn rate
                                       (-0.15, 0.0, "reverse"), (-0.15, 0.4, "reverse"), (0.0, 0.3, "other")])
def test_motion_classes_from_the_truth(v, w, label):
    dt, x, y, yaw, truth = 0.05, 0.0, 0.0, 0.0, []
    for k in range(60):
        truth.append([k * dt, x, y, yaw])
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += w * dt
    labels = acc.motion_classes(np.asarray(truth, float))
    assert set(labels[10:-10]) == {label}


def test_motion_class_thresholds_are_the_plans():
    assert (acc.STATIONARY_V, acc.STATIONARY_W, acc.MOVING_V, acc.CURVE_K) == (0.02, 0.02, 0.02, 0.3)
    assert acc.MOTION_WINDOW_S == 0.5 and acc.RPE_SEGMENTS_M == (1.0, 5.0)


def test_drift_bins_and_slope():
    t = np.arange(0, 300, 1.0)
    err = 0.01 + 0.001 * t  # 0.06 m per minute
    bins = acc.time_bins(t, err, 60.0)
    assert [b["start_s"] for b in bins] == [0, 60, 120, 180, 240]
    assert bins[0]["median_m"] == pytest.approx(0.01 + 0.001 * 29.5)
    assert acc.slope_per_min(t, err) == pytest.approx(0.06)
    d = acc.distance_bins(np.arange(0, 12, 0.5), np.ones(24), 5.0)
    assert [b["start_m"] for b in d] == [0, 5, 10]


def test_loaded_split_takes_the_phase_of_the_last_keyframe_before_each_tick():
    rec = [{"stamp_s": 1.0, "phase": "approach"}, {"stamp_s": 5.0, "phase": "transport"},
           {"stamp_s": 10.0, "phase": "return_home"}]
    loaded = acc.loaded_mask(np.array([0.0, 4.9, 5.0, 9.9, 10.0, 12.0]), rec)
    assert loaded.tolist() == [False, False, True, True, False, False]  # before the first record: empty
    assert set(acc.LOADED_PHASES) == {"lift", "extract", "transport", "lower"}


def _two_missions():
    rows = _straight(n=401, dt=0.1)
    for r in rows:
        r[1] += 0.01 if r[0] <= 10.0 else 0.03
    rec = [{"stamp_s": 0.0, "phase": "approach", "status": "processed"},
           {"stamp_s": 4.0, "phase": "lift", "status": "processed"},
           {"stamp_s": 7.0, "phase": "lower", "status": "processed"},
           {"stamp_s": 12.0, "phase": "approach", "status": "processed"},
           {"stamp_s": 20.0, "phase": "lift", "status": "processed"},
           {"stamp_s": 25.0, "phase": "lower", "status": "processed"}]
    missions = [{"mission_id": "m1", "outcome": "done", "started_s": 0.0, "ended_s": 10.0, "delivery_error_m": 0.02},
                {"mission_id": "m2", "outcome": "done", "started_s": 11.0, "ended_s": 30.0, "delivery_error_m": 0.03},
                {"mission_id": "m3", "outcome": "failed", "started_s": 31.0, "ended_s": 40.0}]
    # the runner's transitions (result.json): the docking moments, whether or not a keyframe was processed there
    transitions = [{"from": "insert", "to": "lift", "time_s": 4.0}, {"from": "transport", "to": "lower", "time_s": 7.0},
                   {"from": "insert", "to": "lift", "time_s": 20.0}, {"from": "transport", "to": "lower", "time_s": 25.0}]
    return rows, rec, missions, transitions


def test_per_mission_prefix_and_docking_moments():
    rows, rec, missions, transitions = _two_missions()
    m = acc.session_metrics(_run(rows, [r for r in rec if r["phase"] == "approach"], missions), transitions)
    assert [x["position_p90_m"] for x in m["missions"]] == pytest.approx([0.01, 0.03, 0.03])
    assert m["missions"][1]["n"] == 190  # 11 s < t <= 30 s: its own started_s, not the previous end
    d = m["docking"]
    assert d[0]["insert_position_m"] == pytest.approx(0.01) and d[0]["unload_position_m"] == pytest.approx(0.01)
    assert d[1]["insert_position_m"] == pytest.approx(0.03) and d[1]["delivery_error_m"] == 0.03
    assert d[2]["insert_position_m"] is None
    assert [p["end_s"] for p in m["prefix"]] == [10.0, 30.0]  # the failed third is not a leading done mission
    assert m["prefix"][0]["position_p90_m"] == pytest.approx(0.01)


def test_a_prefix_whose_record_stops_short_of_the_mission_end_has_no_p90():
    rows = _straight(n=101, dt=0.1)  # ticks to 10 s
    missions = [{"mission_id": "m1", "outcome": "done", "started_s": 0.0, "ended_s": 12.0}]
    m = acc.session_metrics(_run(rows, [], missions))
    assert m["prefix"] == [{"end_s": 12.0, "position_p90_m": None}]
    assert not acc.pair_delta(m, m, 0.5)["comparable"] and acc.pair_delta(m, m, 0.5)["why"] == "span_not_recorded"


def test_the_observe_phase_is_also_judged_without_its_ticks():
    rows = _straight(n=101, dt=0.1, est_dx=0.01)
    for r in rows:
        if 2.0 <= r[0] < 3.0:
            r[1] += 0.2  # a capture-overwritten estimate inside observe
    transitions = [{"from": "approach", "to": "observe", "time_s": 2.0}, {"from": "observe", "to": "plan", "time_s": 3.0}]
    m = acc.session_metrics(_run(rows), transitions)
    assert m["observe_ticks"] == 10 and not m["within"] and m["within_no_observe"]
    assert m["applied_no_observe"]["position_max_m"] == pytest.approx(0.01)


def test_an_empty_control_record_is_missing_not_a_crash():
    m = acc.session_metrics(_run([], [], [{"mission_id": "m1", "outcome": "done", "ended_s": 1.0}]))
    assert m["empty_record"] and not m["within"] and m["prefix"] == []


def test_odometry_only_and_response_use_the_keyframes():
    rec = [{"stamp_s": float(k), "status": "processed", "phase": "approach", "map_from_odom": [0.02, 0.0, 0.0],
            "odom_base": [0.1 * k + 0.001 * k * k, 0.0, 0.0], "truth_base": [0.1 * k, 0.0, 0.0]} for k in range(11)]
    m = acc.session_metrics(_run(_straight(), rec))
    assert m["odometry"]["position_max_m"] == pytest.approx(0.1)
    assert m["response"]["position_max_m"] == pytest.approx(0.12)
    assert m["correction_jumps"]["n"] == 10


def test_reading_41_counts_a_slam_end_or_a_missing_record_as_outside():
    ok = acc.session_metrics(_run(_straight(est_dx=0.05)))
    assert acc.within_operating(ok)
    assert not acc.within_operating(acc.session_metrics(_run(_straight(est_dx=0.16))))
    assert not acc.within_operating(acc.session_metrics(_run(_straight(est_dx=0.01), failure="slam_not_localized: x")))
    assert not acc.within_operating(acc.session_metrics(_run(_straight(est_dyaw=0.051))))
    assert not acc.within_operating({"load_error": "x", "applied": {"n": 0}})


def test_a_session_without_an_end_record_is_missing_not_within(tmp_path):
    good = lambda run: cmp.RunData(records=[], control=_straight(est_dx=0.01), missions=[])  # noqa: E731
    assert acc.load_session(tmp_path, loader=good)["load_error"]  # no result.json
    (tmp_path / "result.json").write_text("[1, 2]")
    m = acc.load_session(tmp_path, loader=good)
    assert m["load_error"] and m["within"] is False
    (tmp_path / "result.json").write_text("{}")  # no success field: the end is unknown (Codex round 4)
    assert acc.load_session(tmp_path, loader=good)["load_error"]
    (tmp_path / "result.json").write_text('{"success": true}')
    assert acc.load_session(tmp_path, loader=good)["within"] is True


def test_a_session_that_does_not_load_is_missing_with_its_end(tmp_path):
    (tmp_path / "result.json").write_text('{"success": false, "failure_reason": "slam_map_mismatch: scene_file"}')

    def broken(_):
        raise FileNotFoundError("no spool")
    m = acc.load_session(tmp_path, loader=broken)
    assert m["within"] is False and m["failure"].startswith("slam_map_mismatch") and "no spool" in m["load_error"]


def _m(p90, prefix=(0.03, 0.03, 0.03), failure=None, within=True):
    return {"applied": {"n": 10, "position_p90_m": p90}, "failure": failure, "within": within,
            "prefix": [{"end_s": 10.0 * (i + 1), "position_p90_m": v} for i, v in enumerate(prefix)]}


def _pairs(o_prefixes, exposure=0.5, scene="line_m"):
    return [{"scene": scene, "seed": i, "n": _m(0.03), "o": _m(0.03, prefix=p), "exposure": exposure}
            for i, p in enumerate(o_prefixes)]


def test_reading_42_uses_the_common_leading_missions():
    n = _m(0.03, prefix=(0.02, 0.03, 0.04))
    o = _m(0.05, prefix=(0.06,))  # O finished one mission only: compared up to the first
    d = acc.pair_delta(n, o, 0.5)
    assert d["comparable"] and d["k"] == 1 and d["delta_m"] == pytest.approx(0.04)


@pytest.mark.parametrize("o,exposure,why", [(_m(0.03, prefix=()), 0.5, "no_common_mission"),
                                            (_m(0.03), 0.2, "o_exposure_low"),
                                            (_m(0.03), None, "o_exposure_unknown"),
                                            (_m(0.03), float("nan"), "o_exposure_unknown"),
                                            (_m(0.03, failure="slam_link_failed: x"), 0.5, "o_localization_ended")])
def test_reading_42_not_comparable_pairs(o, exposure, why):
    d = acc.pair_delta(_m(0.03), o, exposure)
    assert not d["comparable"] and d["why"] == why


def test_reading_42_boundaries_and_the_n_spread_threshold():
    n_scene = {"line_m": [_m(0.03), _m(0.03)]}
    seen = acc.change_reading(_pairs([(0.045,)] * 6 + [(0.03,)] * 2), n_scene)
    assert seen["reading"] == "seen" and seen["comparable"] == 8 and seen["over"] == 6
    exact = acc.change_reading(_pairs([(0.04,)] * 6 + [(0.03,)] * 2), n_scene)  # +0.01 exactly is not over
    assert exact["reading"] == "not_seen"
    split = acc.change_reading(_pairs([(0.045,)] * 4 + [(0.03,)] * 4), n_scene)
    assert split["reading"] == "split"
    few = acc.change_reading(_pairs([(0.045,)] * 5, exposure=0.5) + _pairs([(0.045,)] * 3, exposure=0.1), n_scene)
    assert few["comparable"] == 5 and few["reading"] == "undecidable"
    wide = {"line_m": [_m(0.02), _m(0.05)]}  # N's own spread 0.03 > the 0.01 floor
    assert acc.change_reading(_pairs([(0.045,)] * 8), wide)["reading"] == "not_seen"
    outside = _pairs([(0.03,)] * 8)
    outside[0]["o"]["within"] = False
    assert acc.change_reading(outside, n_scene)["reading"] == "split"
    # an O whose record did not load but whose end is a refused localization: outside, so never "not seen"
    refused = _pairs([(0.03,)] * 8)
    refused.append({"scene": "line_m", "seed": 9, "n": _m(0.03), "exposure": None,
                    "o": {"failure": "slam_not_localized: x", "load_error": "no spool", "within": False}})
    r = acc.change_reading(refused, n_scene)
    assert r["comparable"] == 8 and not r["o_all_within"] and r["reading"] == "split"
    # an invalid O (infrastructure, before localization) is out of the denominator
    invalid = _pairs([(0.03,)] * 8)
    invalid.append({"scene": "line_m", "seed": 9, "n": _m(0.03), "o": {"invalid": True, "within": False},
                    "o_invalid": True, "invalid_pair": True, "exposure": None})
    assert acc.change_reading(invalid, n_scene)["reading"] == "not_seen"
    # an O with no N pair still counts for 'all within' (Codex round 3)
    lone = {"failure": "slam_not_localized: x", "within": False, "applied": {"n": 5}}
    paired = _pairs([(0.03,)] * 8)
    r = acc.change_reading(paired, n_scene, o_sessions=[p["o"] for p in paired] + [lone])
    assert not r["o_all_within"] and r["reading"] == "split"
    assert acc.change_reading(paired, n_scene, pending=1)["reading"] == "pending_runs"
    assert set(acc.NOT_RUN) == {"not_started", "start_failed", "aborted", "time_left", "time_left_retry", "gpu_full",
                                "missing"}


def test_summary_classifies_by_the_sessions_own_record_then_the_bundle_status(tmp_path):
    def folder(name, result=False, spool=False, startup=False):
        d = tmp_path / name
        d.mkdir()
        if result:
            (d / "result.json").write_text('{"success": true}')
        if startup:
            (d / "result.json").write_text('{"success": false, "phase": "startup", "failure_reason": "SimulationApp"}')
        if spool:
            (d / "spool" / "slam.records").mkdir(parents=True)
            (d / "spool" / "slam.records" / "0.jsonl").write_text("{}\n")
        return str(d)
    sessions = [
        {"arm": "N", "scene": "line_m", "seed": 0, "run": folder("n0", result=True)},
        # aborted / infra_failed by the bundle, but it ran (its records are there): judged, never hidden (Codex round 6)
        {"arm": "O", "scene": "line_m", "seed": 0, "run": folder("o0", result=True), "status": "aborted"},
        {"arm": "O", "scene": "line_m", "seed": 2, "run": folder("o2", spool=True), "status": "infra_failed"},
        # a result still at phase startup: the runner's own environment-failure mark -> invalid
        {"arm": "O", "scene": "line_m", "seed": 3, "run": folder("o3", startup=True), "status": "infra_failed"},
        # nothing of its own and not a not-started status (a stalled run killed before any write): judged as missing
        {"arm": "O", "scene": "line_m", "seed": 4, "run": folder("o4"), "status": "stalled"},
        {"arm": "O", "scene": "line_m", "seed": 1, "run": folder("o1"), "status": "time_left"},
        {"arm": "N", "scene": "line_m", "seed": 1, "run": folder("n1"), "status": "missing"}]
    empty = lambda run: cmp.RunData(records=[], control=[], missions=[])  # noqa: E731
    out = acc.summary({"sessions": sessions}, loader=empty)
    by = {(x["arm"], x["seed"]): x["metrics"] for x in out["sessions"]}
    assert by[("O", 0)].get("empty_record") and by[("O", 2)].get("load_error")  # loaded (o2: no result.json -> missing)
    assert by[("O", 3)]["invalid"] and by[("O", 1)]["not_run"] and by[("N", 1)]["not_run"]
    assert by[("O", 4)]["load_error"] and by[("O", 4)]["within"] is False
    assert out["arms"]["O"] == {"planned": 5, "valid": 3, "within": 0, "missing": 3}
    assert out["arms"]["N"] == {"planned": 2, "valid": 1, "within": 0, "missing": 1}
    assert out["change"]["reading"] == "pending_runs" and out["change"]["pending"] == 2
    text = acc.markdown(out)
    assert "무효(infra_failed)" in text and "미실행(time_left)" in text and "빈 기록" in text
    slam_startup = tmp_path / "s"
    slam_startup.mkdir()
    (slam_startup / "result.json").write_text('{"success": false, "phase": "startup", '
                                              '"failure_reason": "slam_not_localized: x"}')
    assert acc.classify({"run": str(slam_startup)}) == "ran"  # a SLAM refusal stays a result
    # the live start recorded, nothing else: ran (an end record missing), whatever the bundle says (Codex round 8)
    # the launcher's layout: <out>/epoch_1/run, the port file at <out>/live_port.json for its session_epoch
    cases = (("logged", lambda out: (out / "epoch_1" / "run" / "live_log.jsonl").write_text('{"event": "start"}\n')),
             ("running", lambda out: (out / "live_port.json").write_text(
                 '{"state": "running", "session_epoch": 187441503299218}')),  # the console's random id
             ("ended", lambda out: (out / "live_port.json").write_text(
                 '{"state": "ended", "session_epoch": 52511, "started": 1.0}')))
    for name, write in cases:
        out = tmp_path / f"out_{name}"
        (out / "epoch_1" / "run").mkdir(parents=True)
        write(out)
        for status in ("aborted", "missing"):
            assert acc.classify({"run": str(out / "epoch_1" / "run"), "status": status}) == "ran", name
    other = tmp_path / "out_other"  # two epochs: the root port file cannot say whose start it is
    (other / "epoch_1" / "run").mkdir(parents=True)
    (other / "epoch_2" / "run").mkdir(parents=True)
    (other / "live_port.json").write_text('{"state": "running", "session_epoch": 9}')
    assert acc.classify({"run": str(other / "epoch_1" / "run"), "status": "aborted"}) == "not_run"
    standby = tmp_path / "out_standby"  # the supervisor's own standby port file: no start
    (standby / "epoch_1" / "run").mkdir(parents=True)
    (standby / "live_port.json").write_text('{"state": "standby"}')
    assert acc.classify({"run": str(standby / "epoch_1" / "run"), "status": "aborted"}) == "not_run"
    bare = tmp_path / "out_bare" / "epoch_1" / "run"
    bare.mkdir(parents=True)
    assert acc.classify({"run": str(bare), "status": "missing"}) == "not_run"


def test_summary_counts_exposure_over_the_common_span(tmp_path):
    boxes = tmp_path / "boxes.json"
    boxes.write_text('{"boxes": [{"x_m": 3.0, "y_m": 0.0, "length_m": 0.6, "width_m": 0.6}]}')
    for arm in ("n", "o"):
        (tmp_path / arm).mkdir()
        (tmp_path / arm / "result.json").write_text('{"success": true}')
    centre = int(round((0.0 - acc.ANG0) / acc.DANG))
    ranges, poses, stamps = [], [], []
    for k in range(40):  # 0.02 m per scan; the box is seen only after 2.0 s (scans 20..39)
        r = np.full(1600, np.inf)
        if k >= 20:
            r[centre - 20:centre + 20] = 3.0 - 0.02 * k
        ranges.append(r)
        poses.append([0.02 * k, 0.0, 0.0])
        stamps.append(0.1 * k)
    log = {"scan_ranges_m": ranges, "laser_pose_world": poses, "scan_stamps_s": stamps}
    early = {"m": [{"mission_id": "m1", "outcome": "done", "started_s": 0.0, "ended_s": 1.5}]}
    late = {"m": [{"mission_id": "m1", "outcome": "done", "started_s": 0.0, "ended_s": 4.0}]}

    def loader_for(missions):
        return lambda run: cmp.RunData(records=[], control=_straight(n=40, dt=0.1), missions=missions)

    def spec(arm, run):
        return {"arm": arm, "scene": "line_m", "seed": 0, "run": str(run), **({"boxes": str(boxes)} if arm == "O" else {})}
    for missions, frac in ((early["m"], 0.0), (late["m"], 20 / 33)):  # moving scans 7..39, box on 20..39
        out = acc.summary({"sessions": [spec("N", tmp_path / "n"), spec("O", tmp_path / "o")]},
                          loader=loader_for(missions), log_loader=lambda run: log)
        o = [x for x in out["sessions"] if x["arm"] == "O"][0]
        assert o["exposure_common"]["moving_fraction"] == pytest.approx(frac, abs=1e-9)
    assert out["arms"]["O"] == {"planned": 1, "valid": 1, "within": 1, "missing": 0}


def test_clopper_pearson_bounds():
    assert acc.cp_upper_one_sided(0, 12) == pytest.approx(1 - 0.05 ** (1 / 12), abs=1e-6)  # 22.1 %
    assert acc.cp_upper_one_sided(0, 6) == pytest.approx(0.393, abs=1e-3)
    lo, hi = acc.cp_interval(10, 12)
    assert lo == pytest.approx(0.5159, abs=1e-3) and hi == pytest.approx(0.9791, abs=1e-3)
    assert acc.cp_interval(12, 12)[1] == 1.0 and acc.cp_interval(0, 12)[0] == 0.0
    assert acc.cp_interval(0, 0) == (None, None)


def test_reloc_summary_counts_wrong_alone_and_the_docking_grade(tmp_path):
    def row(i, cls="valid", started=True, outcome="success", pose="success", m=0.02, r=0.01):
        return {"id": f"val0_{i:03d}", "class": cls, "started": started, "outcome": outcome, "pose_class": pose,
                "error_m": m, "error_rad": r, "matcher_stage_max_s": 3.0 + i}
    rows = [row(0), row(1, m=0.07), row(2, outcome="wrong", pose="wrong", m=0.5),
            row(3, outcome="imprecise", pose="imprecise", m=0.2), row(4, started=False, outcome="needs_operator", pose=None),
            row(5, cls="invalid", started=False, outcome="invalid", pose=None),
            row(6, cls="not_run", started=False, outcome="not_run", pose=None)]
    run = tmp_path / "val0_000" / "epoch_1" / "run"
    run.mkdir(parents=True)
    (run / "result.json").write_text(json.dumps({"success": True, "start_reloc": {
        "estimate": [1.0, 0.0, 0.0], "verdict": {"truth_base": [1.03, 0.04, 0.02]}}}))
    s = acc.reloc_summary({"rows": rows}, tmp_path)
    assert (s["planned"], s["valid"], s["invalid"], s["not_run"], s["started"]) == (7, 5, 1, 1, 4)
    assert s["success"] == 2 and s["wrong"] == 1 and s["imprecise"] == 1 and s["docking_grade"] == 1
    assert s["wrong_upper95_valid"] == pytest.approx(acc.cp_upper_one_sided(1, 5))
    assert s["success_error_m"]["max"] == pytest.approx(0.07)
    assert s["estimate_errors"]["val0_000"]["position_m"] == pytest.approx(0.05)
    assert s["estimate_errors"]["val0_001"] is None


def test_exposure_counts_box_beams_on_moving_scans():
    boxes = [{"x_m": 3.0, "y_m": 0.0, "length_m": 0.6, "width_m": 0.6}]
    n = 1600
    ranges, poses = [], []
    for k in range(20):
        r = np.full(n, np.inf)
        if k % 2 == 0:  # every other scan sees the box face 2.7 m ahead: beams around angle 0
            centre = int(round((0.0 - acc.ANG0) / acc.DANG))
            r[centre - 20:centre + 20] = 2.7 - 0.0
        ranges.append(r)
        poses.append([0.0 + 0.0 * k, 0.0, 0.0] if k < 7 else [0.02 * k, 0.0, 0.0])
    out = acc.exposure({"scan_ranges_m": ranges, "laser_pose_world": poses}, boxes)
    assert out["scans"] == 20 and out["moving_scans"] == 13  # scans 7..19 move 2 cm; the first 7 are bootstrap
    assert len(out["bootstrap_hits"]) == 7
    # moving scans 7..19 put their endpoints at x = 0.02 k + 2.7, inside the box (2.65-3.35 with the margin); the
    # even ones (8, 10, ..., 18) carry 40 beams, the odd ones none
    assert out["moving_fraction"] == pytest.approx(6 / 13) and out["passes"] is True
    assert out["bootstrap_hits"] == [40, 0, 40, 0, 40, 0, 40]
