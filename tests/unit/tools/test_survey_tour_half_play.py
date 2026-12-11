"""The tour planned for a truck with steering play (sim real defects plan 3.4): its curvature limit keeps its share of
what the wheels reach short of the half play, the replans inherit it, and a result already scaled is not scaled twice."""
import pytest

from tools import survey_tour as st

RESULT = {"travel_planner_config": {"curvature_limit_inv_m": 0.29, "clearance_m": 0.1},
          # the shape of a real run's result.json (scene_s98.json): the geometry sits in its arguments
          "arguments": {"drive_geometry": {"wheelbase_m": 0.66, "track_m": 0.53, "max_steering_rad": 0.2617993878}}}


def test_the_tour_limit_is_scaled_and_the_input_left_alone():
    scaled, record = st.with_half_play(RESULT, 0.0585)
    assert scaled["travel_planner_config"]["curvature_limit_inv_m"] == pytest.approx(0.29 * 0.7872, abs=5e-4)
    assert RESULT["travel_planner_config"]["curvature_limit_inv_m"] == 0.29  # a copy
    assert record == {"half_play_rad": 0.0585, "scale": pytest.approx(0.7872, abs=5e-4),
                      "planner_inv_m": scaled["travel_planner_config"]["curvature_limit_inv_m"]}


def test_no_half_play_changes_nothing_and_a_scaled_result_is_refused():
    same, record = st.with_half_play(RESULT, 0.0)
    assert same is RESULT and record is None
    with pytest.raises(ValueError, match="already"):
        st.with_half_play({**RESULT, "curvature_play": {"half_play_rad": 0.0585}}, 0.0585)


def test_a_result_scaled_by_its_run_arguments_is_refused():
    """Codex curvature review 1 P2: the runner records the half play in its arguments, not at the top level."""
    with pytest.raises(ValueError, match="already"):
        st.with_half_play({**RESULT, "arguments": {**RESULT["arguments"], "steer_half_play_rad": 0.0585}}, 0.0585)
    same, _ = st.with_half_play({**RESULT, "arguments": {**RESULT["arguments"], "steer_half_play_rad": 0.0}}, 0.0585)
    assert same["travel_planner_config"]["curvature_limit_inv_m"] < 0.29


def test_the_tour_and_the_run_must_agree_on_the_half_play():
    """Codex curvature review 1 P2: a tour planned with one half play and driven with another passed silently."""
    assert st.half_play_match(0.0585, {"steer_half_play_rad": 0.0585}) == {"ok": True, "tour_rad": 0.0585, "run_rad": 0.0585}
    assert st.half_play_match(0.0, {})["ok"] is True  # neither has one (older tours and runs)
    assert st.half_play_match(0.0585, {})["ok"] is False
    assert st.half_play_match(0.0, {"steer_half_play_rad": 0.0585})["ok"] is False


def test_the_survey_launcher_refuses_a_tour_driven_with_another_half_play(tmp_path):
    """Codex curvature review 1 P2: checked before Isaac starts, from the tour file and EXTRA_ARGS."""
    import subprocess
    import sys
    from pathlib import Path

    import numpy as np

    root = Path(__file__).resolve().parents[3]
    text = (root / "deploy/console/slam_survey.sbatch").read_text()
    start = text.index("if [ -n \"${TOUR:-}\" ]; then\n  # sim real defects 3.4")
    block = text[start:text.index("\nfi\n", start) + 4]
    played, plain = tmp_path / "played.npz", tmp_path / "plain.npz"
    np.savez(played, steer_half_play_rad=np.asarray(0.0585))
    np.savez(plain, poses=np.zeros(1))  # an older tour: no half play recorded

    def run(tour, extra):
        env = {"VENV_PY": sys.executable, "ROOT": str(root), "TOUR": str(tour), "EXTRA_ARGS": extra,
               "PATH": "/usr/bin:/bin", "PYTHONPATH": str(root / "src")}
        return subprocess.run(["bash", "-c", block], env=env, capture_output=True, text=True).returncode

    assert run(played, "--steer-play-learn on --steer-half-play-rad 0.0585") == 0
    assert run(plain, "--steer-play-learn on") == 0
    assert run(played, "--steer-play-learn on") == 2
    assert run(plain, "--steer-half-play-rad 0.0585") == 2


def test_the_survey_verdict_fails_a_tour_whose_half_play_is_not_the_runs():
    from pathlib import Path

    src = (Path(__file__).resolve().parents[3] / "tools/slam_survey_bundle.py").read_text()
    assert 'report["tour"]["half_play"] = survey_tour.half_play_match(tour_h_, arguments)' in src
    assert 'report["tour"]["ok"] = bool(report["tour"]["ok"] and report["tour"]["half_play"]["ok"])' in src


def test_a_tour_from_a_scaled_result_records_that_results_half_play():
    """Codex curvature review 2 P2: planned from a run made with h, without the option, the tour kept the scaled limit
    but recorded h 0."""
    scaled = {**RESULT, "arguments": {**RESULT["arguments"], "steer_half_play_rad": 0.0585, "curvature_play": {"scale": 0.7872}}}
    assert st.tour_half_play(scaled, 0.0) == (0.0585, 0.7872)
    assert st.tour_half_play(RESULT, 0.0585)[0] == 0.0585
    assert st.tour_half_play(RESULT, 0.0) == (0.0, 1.0)


def test_the_probe_drives_a_tour_only_on_a_session_with_its_curvature_cap():
    """Codex curvature review 2 P2: run directly, the probe drove an h tour on an h-0 session; the session's
    published teleop cap must be 0.36 times the tour's scale."""
    assert st.teleop_cap_matches(1.0, 0.36) and st.teleop_cap_matches(0.7872, 0.36 * 0.7872)
    assert not st.teleop_cap_matches(0.7872, 0.36) and not st.teleop_cap_matches(1.0, 0.36 * 0.7872)
    from pathlib import Path

    src = (Path(__file__).resolve().parents[3] / "tools/live_console_probe.py").read_text()
    assert "teleop_cap_matches(" in src and '"half_play_mismatch"' in src


def test_the_launcher_reads_the_half_play_as_the_runner_does(tmp_path):
    """Codex curvature review 2 P2: --steer-half-play-rad=0.0585 and repeated options (the last wins)."""
    import subprocess
    import sys
    from pathlib import Path

    import numpy as np

    root = Path(__file__).resolve().parents[3]
    text = (root / "deploy/console/slam_survey.sbatch").read_text()
    start = text.index("if [ -n \"${TOUR:-}\" ]; then\n  # sim real defects 3.4")
    block = text[start:text.index("\nfi\n", start) + 4]
    played = tmp_path / "played.npz"
    np.savez(played, steer_half_play_rad=np.asarray(0.0585))
    env = {"VENV_PY": sys.executable, "ROOT": str(root), "TOUR": str(played), "PATH": "/usr/bin:/bin",
           "PYTHONPATH": str(root / "src")}
    for extra, rc in (("--steer-half-play-rad=0.0585", 0), ("--steer-half-play-rad 0.0585 --steer-half-play-rad 0", 2),
                      ("--steer-half-play-rad 0 --steer-half-play-rad=0.0585", 0)):
        assert subprocess.run(["bash", "-c", block], env={**env, "EXTRA_ARGS": extra}, capture_output=True).returncode == rc, extra


def test_the_reach_ratio_scales_the_planner_limit_after_the_half_play_and_leaves_the_tour_scale():
    """26860 (lead 2026-12-11): at full command the truck realized 0.224-0.237 1/m against the rule's 0.283 (tyre slip
    about 0.87 of the kinematic curvature, the wheels a little short of limit - half play); the tour is planned with a
    margin under what is realized -- the planner's limit times the ratio, replans inheriting it through the plan input.
    The half-play scale (the session's teleop cap check) is unchanged."""
    scaled, record = st.with_half_play(RESULT, 0.0585)
    reached, rec = st.with_reach_ratio(scaled, 0.84)
    assert reached["travel_planner_config"]["curvature_limit_inv_m"] == pytest.approx(
        scaled["travel_planner_config"]["curvature_limit_inv_m"] * 0.84)
    assert scaled["travel_planner_config"]["curvature_limit_inv_m"] == pytest.approx(0.29 * 0.7872, abs=5e-4)  # a copy
    assert rec == {"reach_ratio": 0.84, "recorded_ratio": 1.0,
                   "planner_inv_m": reached["travel_planner_config"]["curvature_limit_inv_m"]}
    same, none = st.with_reach_ratio(scaled, 1.0)
    assert same is scaled and none is None
    for bad in (0.0, -0.1, 1.2, float("nan")):
        with pytest.raises(ValueError):
            st.with_reach_ratio(scaled, bad)


def _played_run(ratio=None):
    """A result whose run already scaled its planner for h 0.0585 (and, from 2026-12-11, the reach ratio)."""
    play = {"half_play_rad": 0.0585, "scale": 0.7872, **({"reach_ratio": ratio} if ratio is not None else {})}
    return {**RESULT, "travel_planner_config": {**RESULT["travel_planner_config"],
                                                "curvature_limit_inv_m": 0.29 * 0.7872 * (ratio or 1.0)},
            "arguments": {**RESULT["arguments"], "steer_half_play_rad": 0.0585, "curvature_play": play}}


def test_the_rule_default_reach_ratio_applies_only_with_a_play_and_an_explicit_ratio_replaces_it():
    """2026-12-11 (lead): 0.84 is the play rule's default for the planner -- with a play (the option's or the result's
    run's) and no --reach-ratio the tour plans at 0.84 of the play-scaled limit; at h 0 nothing changes; an explicit
    ratio replaces the one the result's run already applied (Codex plan review P2: limit x target / recorded, an older
    record without one reading as 1.0); the tour file records the ratio it planned at."""
    def limit(p):
        return p.result["travel_planner_config"]["curvature_limit_inv_m"]

    plain = st.tour_plan_input(RESULT, 0.0, None)
    assert limit(plain) == 0.29 and plain.reach_ratio == 1.0 and plain.reach is None
    played = st.tour_plan_input(RESULT, 0.0585, None)
    assert limit(played) == pytest.approx(0.29 * 0.7872 * 0.84, abs=5e-4) and played.reach_ratio == 0.84
    assert played.tour_h == 0.0585 and played.tour_scale == pytest.approx(0.7872, abs=5e-4)
    assert limit(st.tour_plan_input(RESULT, 0.0585, 1.0)) == pytest.approx(0.29 * 0.7872, abs=5e-4)
    assert limit(st.tour_plan_input(RESULT, 0.0, 0.9)) == pytest.approx(0.29 * 0.9)  # an explicit ratio at h 0
    new = st.tour_plan_input(_played_run(0.84), 0.0, None)  # the run applied 0.84 already: unchanged
    assert limit(new) == pytest.approx(0.29 * 0.7872 * 0.84) and new.reach_ratio == 0.84 and new.tour_h == 0.0585
    back = st.tour_plan_input(_played_run(0.84), 0.0, 1.0)  # replaced, not multiplied
    assert limit(back) == pytest.approx(0.29 * 0.7872) and back.reach_ratio == 1.0
    old = st.tour_plan_input(_played_run(), 0.0, None)  # an older played run without a ratio: 1.0 recorded
    assert limit(old) == pytest.approx(0.29 * 0.7872 * 0.84) and old.reach_ratio == 0.84
