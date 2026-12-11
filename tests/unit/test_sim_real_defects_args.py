"""The runner's real-truck defect options (docs/plans/2026-12-10-sim-real-defects.md): off by default, the counted
wheel defects only with a team-spec encoder model, values bounded."""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim/isaac"))


def _args(*extra):
    import run_transport

    argv = sys.argv
    sys.argv = ["run_transport.py", "--base-scene", "scene.usda", "--output", "out", "--seed", "0",
                "--forklift-urdf", str(ROOT / "sim/models/dls08_measured/forklift.urdf"),
                "--pallet-urdf", str(ROOT / "sim/models/epal6_pallet/pallet.urdf"),
                "--pallet-geometry", str(ROOT / "config/pallet_geometry_epal6.yaml"),
                "--settings", str(ROOT / "config/isaac_transport_measured.yaml"), "--record-slam", *extra]
    try:
        return run_transport.arguments()
    finally:
        sys.argv = argv


def test_every_defect_is_off_by_default():
    a = _args()
    assert a.steer_backlash_rad is None and a.wheel_slip_seed is None and a.wheel_radius_error is None
    assert a.wheel_spin_seed is None


def test_the_defects_parse_with_a_team_spec_encoder():
    a = _args("--encoder-model", "team_spec_quantized", "--steer-backlash-rad", "0.117", "--wheel-slip-seed", "98",
              "--wheel-radius-error", "0.01")
    assert (a.steer_backlash_rad, a.wheel_slip_seed, a.wheel_radius_error) == (0.117, 98, 0.01)
    assert _args("--steer-backlash-rad", "0.117").steer_backlash_rad == 0.117  # the play is the plant's: any encoder


@pytest.mark.parametrize("extra, message", [
    (("--wheel-slip-seed", "1"), "--wheel-slip-seed changes what the encoders count"),
    (("--wheel-radius-error", "0.01"), "--wheel-radius-error changes what the encoders count"),
    (("--wheel-spin-seed", "3"), "--wheel-spin-seed changes what the encoders count"),
    (("--encoder-model", "team_spec_quantized", "--wheel-radius-error", "0.2"), "within +-0.1"),
    (("--steer-backlash-rad", "-0.1"), "--steer-backlash-rad must be in [0, 0.5]"),
    (("--steer-backlash-rad", "nan"), "--steer-backlash-rad must be in [0, 0.5]"),
])
def test_out_of_range_or_unbound_defects_are_refused(extra, message, capsys):
    with pytest.raises(SystemExit):
        _args(*extra)
    assert message in capsys.readouterr().err


def test_the_play_inverse_is_off_by_default_and_needs_the_gyro_heading(capsys):
    assert _args().steer_play_learn == "off"
    with pytest.raises(SystemExit):
        _args("--steer-play-learn", "on")
    assert "--steer-play-learn on needs --odometry-heading gyro" in capsys.readouterr().err


def test_the_play_inverse_reaches_the_core_and_its_record():
    import run_transport

    source = Path(run_transport.__file__).read_text()
    assert 'steer_play_learn=getattr(args, "steer_play_learn", "off")' in source
    feed = source.index("core.steer_play_observe(")
    assert feed < source.index("command_ = core.assemble_command(")  # the step before the tick's command
    assert "core.steer_play_target(teleop_target_, actual_steering)" in source  # the TELEOP tick
    assert 'state["steer_play"] = core.steer_play_record()' in source


def test_the_play_inverse_is_refused_with_a_boundary_record(capsys):
    """Codex fix round 5 P2: the replay does not run the physics step the learner is fed in."""
    with pytest.raises(SystemExit):
        _args("--steer-play-learn", "on", "--record-boundary")
    assert "--steer-play-learn on is not replayable" in capsys.readouterr().err


def test_the_teleop_tick_leaves_a_straight_reverse_alone_and_creeps_on_the_corrected_target():
    import run_transport

    source = Path(run_transport.__file__).read_text()
    assert 'out_.policy.drive_mode != "reverse_straight"' in source  # Codex fix round 5 P1
    assert "core.steer_play_preview(" in source  # the creep's steering error (round 5 P2)


@pytest.mark.parametrize("extra", [("--steer-backlash-rad", "0.117"), ("--wheel-spin-seed", "3"),
                                   ("--wheel-slip-seed", "3"), ("--wheel-radius-error", "0.01")])
def test_the_plant_defects_are_refused_with_a_boundary_record(extra, capsys):
    """Codex fix round 6 P2: the defects' state moves in the physics step the replay does not run."""
    with pytest.raises(SystemExit):
        _args("--encoder-model", "team_spec_quantized", "--record-boundary", *extra)
    assert "not replayable with --record-boundary" in capsys.readouterr().err


def test_the_curvature_limits_leave_the_known_half_play_out_of_the_steering_reach():
    """Plan 3.4 (lead 2026-12-10): with the vehicle's known half play the planner and tracker keep their shares of the
    curvature the wheels reach at the steering limit minus it; the limit and the geometry come from the chassis model,
    and no half play leaves the settings exactly as they were."""
    import run_transport

    plain = run_transport.validate_before_isaac(_args())
    assert (plain["planner_curvature_inv_m"], plain["tracker_curvature_inv_m"]) == (0.29, 0.36)
    a = _args("--steer-half-play-rad", "0.0585")
    s = run_transport.validate_before_isaac(a)
    assert s["planner_curvature_inv_m"] == pytest.approx(0.29 * 0.7872, abs=5e-4)
    assert s["tracker_curvature_inv_m"] == pytest.approx(0.36 * 0.7872, abs=5e-4)
    assert a.curvature_play["half_play_rad"] == 0.0585 and a.curvature_play["scale"] == pytest.approx(0.7872, abs=5e-4)
    assert _args().steer_half_play_rad == 0.0


@pytest.mark.parametrize("value", ["-0.01", "nan", "0.3"])
def test_a_half_play_outside_the_steering_range_is_refused(value):
    import run_transport

    with pytest.raises(RuntimeError, match="--steer-half-play-rad"):
        run_transport.validate_before_isaac(_args("--steer-half-play-rad", value))


def test_the_half_play_is_recorded_and_its_absence_reads_as_zero_in_older_runs():
    import run_transport

    source = Path(run_transport.__file__).read_text()
    assert '**({"curvature_play": args.curvature_play} if getattr(args, "curvature_play", None) else {})' in source
    near = (ROOT / "sim/isaac/near_tracking.py").read_text()
    assert '"steer_half_play_rad": 0.0}' in near  # a measurement condition, compared, never run-specific


def test_the_tour_driver_and_teleop_steer_within_the_scaled_tracker_cap():
    """Codex curvature review 1 P2: the tour is driven through TELEOP, whose curvature cap (0.36) is what the probe's
    TourDriver scales its commands by -- with a half play it is the tracker's scaled cap too."""
    import types

    import run_transport
    from forklift_core.safety.teleop_drive import TeleopLimits

    base = dict(live_factor=0.4, live_lease_timeout_s=1.0, live_camera_latency_bound_s=None,
                live_camera_pixel_lag_s=0.0)
    plain = run_transport.live_arbiter_config(types.SimpleNamespace(**base), lift_limit_m=0.2, catchup_steps=0)
    assert plain.teleop_limits == TeleopLimits()
    a = _args("--steer-half-play-rad", "0.0585")
    run_transport.validate_before_isaac(a)
    played = run_transport.live_arbiter_config(types.SimpleNamespace(**base, curvature_play=a.curvature_play),
                                               lift_limit_m=0.2, catchup_steps=0)
    assert played.teleop_limits.curvature_inv_m == pytest.approx(TeleopLimits().curvature_inv_m * a.curvature_play["scale"])


def test_a_half_play_is_refused_with_the_loaded_curvature_rule():
    """Codex curvature review 1 P2: the loaded rule's curvature was measured without the play's loss."""
    import run_transport

    with pytest.raises(RuntimeError, match="--steer-half-play-rad"):
        run_transport.validate_before_isaac(_args("--steer-half-play-rad", "0.0585", "--loaded-curvature-rule",
                                                  str(ROOT / "config/loaded_curvature_rule.yaml")))


def test_a_known_half_play_turns_the_mission_ladder_margin_on_and_the_d7_reapproach_leaves_it_out():
    """docs/plans/2026-12-11-mission-curvature-ladder.md D1/D4 (Codex plan review 3 P2): the runner's own planner config
    line, run with the settings validate_before_isaac gives -- with h > 0 it carries PLAY_REACH_RATIO (and the factory
    travel config derived from it too), with h 0 the field stays unset (the config every earlier run made); the D7
    curved re-approach plans without it."""
    import ast
    import types
    from dataclasses import replace

    import run_transport
    from forklift_core.control.steering_play import PLAY_REACH_RATIO
    from forklift_core.mission.core import MissionCore
    from forklift_core.planning import pallet_mission

    source = Path(run_transport.__file__).read_text()
    main = next(n for n in ast.parse(source).body if isinstance(n, ast.FunctionDef) and n.name == "run")
    line = [n for n in main.body if isinstance(n, ast.Assign) and len(n.targets) == 1
            and isinstance(n.targets[0], ast.Name) and n.targets[0].id == "planner_config"]
    assert len(line) == 1

    def built(*argv):
        args = _args(*argv)
        namespace = {**vars(pallet_mission), "PLAY_REACH_RATIO": PLAY_REACH_RATIO,
                     "settings": run_transport.validate_before_isaac(args), "args": args}
        exec(compile(ast.Module(body=line, type_ignores=[]), "run_transport", "exec"), namespace)
        return namespace["planner_config"]

    plain, played = built(), built("--steer-half-play-rad", "0.0585")
    assert plain.margin_ratio is None and plain.curvature_limit_inv_m == 0.29
    assert played.margin_ratio == PLAY_REACH_RATIO == 0.84
    assert played.curvature_limit_inv_m == pytest.approx(0.29 * 0.7872, abs=5e-4)  # the limit the ladder falls back to
    assert "travel_config = replace(planner_config, obstacle_heuristic_resolution_m=0.25)" in source
    assert replace(played, obstacle_heuristic_resolution_m=0.25).margin_ratio == 0.84  # the factory travel config
    core = types.SimpleNamespace(options=types.SimpleNamespace(d7_reapproach_curvature_inv_m=None))
    assert MissionCore.reapproach_planner_config(core, played).margin_ratio is None
    assert MissionCore.reapproach_planner_config(core, plain) is plain  # unchanged without the field
