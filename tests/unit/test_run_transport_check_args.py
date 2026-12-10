"""The runner's preflight (docs/plans/2026-10-27-ws1-preflight.md): --check-args makes every check a run makes before
Isaac and ends there -- ARGS_OK and 0, or 2 and why -- without importing Isaac or writing its output."""
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sim/isaac"))

# isaacsim made unimportable: a check that reached for Isaac fails instead of starting it
RUN = ("import runpy, sys; sys.modules['isaacsim'] = None; sys.argv = sys.argv[1:]; "
       "runpy.run_path(sys.argv[0], run_name='__main__')")


def _base(out):
    return ["--base-scene", "scene.usda", "--output", str(out), "--seed", "0",
            "--forklift-urdf", str(ROOT / "sim/models/dls08_measured/forklift.urdf"),
            "--pallet-urdf", str(ROOT / "sim/models/epal6_pallet/pallet.urdf"),
            "--pallet-geometry", str(ROOT / "config/pallet_geometry_epal6.yaml"),
            "--settings", str(ROOT / "config/isaac_transport_measured.yaml"),
            "--use-perception", "--planning-target", "perception", "--record-slam",
            "--pallet-prior", str(ROOT / "config/pallet_prior_epal6.yaml"),
            "--obstacle-layer", str(ROOT / "config/obstacle_layer_single.yaml"), "--obstacle-act"]


def _check(*argv):
    env = {**os.environ, "PYTHONPATH": str(ROOT / "src")}
    return subprocess.run([sys.executable, "-c", RUN, str(ROOT / "sim/isaac/run_transport.py"), *argv, "--check-args"],
                          capture_output=True, text=True, timeout=120, env=env, cwd=ROOT)


def test_good_arguments_pass_without_isaac_or_an_output(tmp_path):
    out = tmp_path / "run"
    p = _check(*_base(out))
    assert p.returncode == 0, p.stderr
    assert p.stdout.strip().splitlines()[-1] == "ARGS_OK" and not out.exists()


def test_an_existing_output_and_a_misspelt_option_are_refused(tmp_path):
    out = tmp_path / "run"
    out.mkdir()
    p = _check(*_base(out))
    assert p.returncode == 2 and "exists" in p.stderr
    p = _check(*_base(tmp_path / "fresh"), "--recognition-threadz", "4")
    assert p.returncode == 2 and "--recognition-threadz" in p.stderr and "ARGS_OK" not in p.stdout


def test_a_session_scene_without_the_redraw_is_refused_as_the_run_would(tmp_path):
    # d7oor 11728 (2026-10-27): the runner refused this three epochs in a row, the job held its shard 15 min
    from tools import riibotics_isaac_scenes as tool

    scene = tmp_path / "line_session.json"
    scene.write_text(json.dumps(tool.session_record("line")))
    p = _check(*_base(tmp_path / "run"), "--layout", "scene", "--scene-file", str(scene), "--live")
    assert p.returncode == 2 and "needs --near-capture-redraw always" in p.stderr
    p = _check(*_base(tmp_path / "run"), "--layout", "scene", "--scene-file", str(scene), "--live",
               "--near-capture-redraw", "always")
    assert p.returncode == 0, p.stderr


def test_the_check_flag_is_never_recorded():
    # the near-field contract compares every recorded argument with the measurement runs' (Codex preflight review)
    import run_transport

    argv = sys.argv
    sys.argv = ["run_transport.py", *_base("out")]
    try:
        args = run_transport.arguments()
    finally:
        sys.argv = argv
    assert args.check_args is False and "check_args" not in run_transport.recorded_arguments(args)
    args.check_args = True
    assert "check_args" not in run_transport.recorded_arguments(args)


def test_a_settings_table_without_the_runs_pallet_shape_is_refused(tmp_path):
    # plan 2026-11-01-pallet-mass: the table is read by the geometry's version; a shape it lacks never reaches Isaac
    settings = tmp_path / "settings.yaml"
    text = (ROOT / "config/isaac_transport_measured.yaml").read_text()
    settings.write_text(text.replace("pallet_mass_kg: {epal6: 4.93, ", "pallet_mass_kg: {"))
    argv = [a if a != str(ROOT / "config/isaac_transport_measured.yaml") else str(settings)
            for a in _base(tmp_path / "run")]
    p = _check(*argv)
    assert p.returncode == 2 and "no entry for the pallet shape 'epal6'" in p.stderr


def test_the_line2_robustness_options_are_recorded_only_when_set():
    # docs/plans/2026-11-04-line2-delivery-robustness.md D6: off runs record what they always did
    import run_transport

    argv = sys.argv
    sys.argv = ["run_transport.py", *_base("out")]
    try:
        args = run_transport.arguments()
    finally:
        sys.argv = argv
    assert (args.docking_degenerate_continue, args.inject_round1_degenerate, args.destination_prior_error_along_m) == (
        "off", False, 0.0)
    recorded = run_transport.recorded_arguments(args)
    assert not {"docking_degenerate_continue", "inject_round1_degenerate",
                "destination_prior_error_along_m"} & set(recorded)
    args.docking_degenerate_continue, args.inject_round1_degenerate, args.destination_prior_error_along_m = (
        "on", True, 0.08)
    recorded = run_transport.recorded_arguments(args)
    assert (recorded["docking_degenerate_continue"], recorded["inject_round1_degenerate"],
            recorded["destination_prior_error_along_m"]) == ("on", True, 0.08)


def test_the_line2_stress_tools_are_batch_only(tmp_path):
    p = _check(*_base(tmp_path / "run"), "--inject-round1-degenerate", "--live")
    assert p.returncode == 2 and "batch-run tools" in p.stderr
    p = _check(*_base(tmp_path / "run"), "--destination-prior-error-along-m", "0.08")
    assert p.returncode == 0, p.stderr
    p = _check(*_base(tmp_path / "run"), "--docking-degenerate-continue", "on")
    assert p.returncode == 2 and "needs --d7-docking" in p.stderr


def test_the_g5_0_prep_arms_need_a_live_run_and_one_arm_at_a_time(tmp_path):
    # real-time plan 5.24: test-only arms; a batch run refuses them, and renders and a wait are separate arms
    p = _check(*_base(tmp_path / "a"), "--live-test-prep-renders", "1")
    assert p.returncode == 2 and "need --live" in p.stderr
    p = _check(*_base(tmp_path / "b"), "--live", "--live-test-prep-renders", "1", "--live-test-prep-wait-s", "3.5")
    assert p.returncode == 2 and "separate arms" in p.stderr
    p = _check(*_base(tmp_path / "c"), "--live-test-prep-renders", "4")
    assert p.returncode == 2


def test_the_async_capture_dump_needs_a_live_run(tmp_path):
    # real-time plan G2-1a: a batch run writes its capture files in place; async is refused, sync accepted
    p = _check(*_base(tmp_path / "a"), "--live-capture-dump", "async")
    assert p.returncode == 2 and "--live-capture-dump async needs --live" in p.stderr
    p = _check(*_base(tmp_path / "b"), "--live-capture-dump", "sync")
    assert p.returncode == 0, p.stderr


def test_the_latency_options_are_checked_before_isaac(tmp_path):
    """Latency test (docs/plans/2026-11-11-latency-tolerance.md): A batch only, B live only, bad specs refused."""
    slam = ["--slam-feedback", str(tmp_path / "s.sock")]
    ok = _check(*_base(tmp_path / "a"), *slam, "--latency-slam", "ticks:6", "--latency-layer", "undeclared:12",
                "--latency-seed", "3")
    assert ok.returncode == 0, ok.stderr
    for extra, why in (
        (["--latency-slam", "ticks:6"], "--latency-slam needs the SLAM feedback"),
        ([*slam, "--latency-slam", "late:3"], "--latency-slam"),
        (["--latency-layer", "undeclared:13"], "N out of range"),
        (["--latency-layer", "jitter:12", "--layer-worker", "delay"], "--layer-worker"),  # refused either way
        (["--latency-plan-ms", "50"], "live only"),
    ):
        p = _check(*_base(tmp_path / f"r{len(why)}"), *extra)
        assert p.returncode == 2 and why in p.stderr, (extra, p.stderr[-400:])


def test_the_latency_options_are_registered_in_the_near_contract():
    text = (ROOT / "sim/isaac/near_tracking.py").read_text()
    assert '"latency_slam": "off", "latency_layer": "off", "latency_seed": None,' in text
    assert '"latency_plan_ms": 0.0,' in text


def test_the_layer_latency_budget_file_is_checked_before_isaac(tmp_path):
    """The layer latency budget (docs/plans/2026-11-11-layer-latency-budget.md): its own file, read before Isaac."""
    ok = _check(*_base(tmp_path / "a"), "--layer-latency-budget", str(ROOT / "config/layer_latency_budget.yaml"))
    assert ok.returncode == 0, ok.stderr
    bad = tmp_path / "bad.yaml"
    for i, (text, why) in enumerate([("latency_budget_s: 0.1\n", "exactly"),
                                     ("latency_budget_s: -0.1\noverdue_end_s: 1.0\n", ">= 0"),
                                     ("latency_budget_s: 0.1\noverdue_end_s: 0\n", "> 0")]):
        bad.write_text(text)
        p = _check(*_base(tmp_path / f"b{i}"), "--layer-latency-budget", str(bad))
        assert p.returncode == 2 and why in p.stderr, (text, p.stderr)
    p = _check(*_base(tmp_path / "c"), "--layer-latency-budget", str(tmp_path / "none.yaml"))
    assert p.returncode == 2 and "no such file" in p.stderr
    p = _check(*_base(tmp_path / "d"), "--layer-latency-budget-s", "-1")
    assert p.returncode == 2 and "finite number >= 0" in p.stderr


def test_the_launchers_pass_the_layer_latency_budget_and_the_layer_files_stay_unbudgeted():
    import yaml

    doc = yaml.safe_load((ROOT / "config/layer_latency_budget.yaml").read_text())
    assert doc == {"latency_budget_s": 0.10, "overdue_end_s": 1.0}  # the lead's decision 2026-11-11
    for launcher in ("deploy/console/isaac_live.sbatch", "deploy/console/slam_survey.sbatch",
                     "deploy/riibotics/riib_scene.sbatch"):
        text = (ROOT / launcher).read_text()
        assert "LAYER_BUDGET=${LAYER_BUDGET:-config/layer_latency_budget.yaml}" in text, launcher
        assert '--obstacle-layer "$LAYER" ${BUDGET[@]+"${BUDGET[@]}"}' in text, launcher
    # survey map bundles hash the obstacle-layer file as a shared input: the budget is never written into one
    for layer in sorted((ROOT / "config").glob("obstacle_layer_single*.yaml")):
        assert "latency_budget_s" not in yaml.safe_load(layer.read_text()), layer


# ---- lift-height surfaces (docs/plans/2026-12-03-lift-height-surfaces.md 3.2, 7): a raised job's plan is frozen
# before Isaac, and stage 1's combinations are refused there ----

def _truth_base(out):
    argv, skip = [], 0
    for a in _base(out):
        if skip:
            skip -= 1
            continue
        if a in ("--planning-target", "--pallet-prior"):
            skip = 1
            continue
        if a != "--use-perception":
            argv.append(a)
    return argv


def _raised_base(out, tmp_path):
    """_truth_base on the URDF the calibrated base scene was built from (fork tips without an inertial): a raised
    job's sag calibration refuses the repository URDF's 0.1 g tips (raised_job.SAG_CALIBRATED_URDF_LIFT_BODIES_KG)."""
    import re

    urdf = tmp_path / "dls08_measured" / "forklift.urdf"  # the model's directory names it
    if not urdf.exists():
        urdf.parent.mkdir(parents=True)
        urdf.write_text(re.sub(r'<link name="(left|right)_fork_tip">.*?</link>', r'<link name="\1_fork_tip" />',
                               (ROOT / "sim/models/dls08_measured/forklift.urdf").read_text(), flags=re.S))
    argv = _truth_base(out)
    argv[argv.index("--forklift-urdf") + 1] = str(urdf)
    return argv


def _surface_scene(tmp_path, name, top_m=None):
    from tools import riibotics_isaac_scenes as tool

    record = tool.scene_record(name, tool.surface_scenes()[name])
    if top_m is not None:
        for s in record["supports"]:
            s["top_m"] = top_m
    path = tmp_path / f"{name}_{top_m}.json"
    path.write_text(json.dumps(record))
    return path


def test_a_raised_truth_job_passes_the_preflight(tmp_path):
    for name in ("conveyor_raised", "aisle_rack_level"):
        p = _check(*_raised_base(tmp_path / f"run_{name}", tmp_path), "--layout", "scene",
                   "--scene-file", str(_surface_scene(tmp_path, name)))
        assert p.returncode == 0, p.stderr


def test_a_raised_job_refuses_before_isaac(tmp_path):
    scene = str(_surface_scene(tmp_path, "conveyor_raised"))
    p = _check(*_base(tmp_path / "run"), "--layout", "scene", "--scene-file", scene)
    assert p.returncode == 2 and "surface_unsupported:no_far_recognition" in p.stderr, p.stderr
    p = _check(*_raised_base(tmp_path / "run", tmp_path), "--layout", "scene", "--scene-file",
               str(_surface_scene(tmp_path, "conveyor_raised", top_m=0.16)))
    assert p.returncode == 2 and "surface_too_high" in p.stderr, p.stderr


def test_the_frozen_plan_is_its_own_block_not_an_argument(tmp_path):
    import run_transport

    argv = sys.argv
    sys.argv = ["run_transport.py", *_raised_base(tmp_path / "run", tmp_path), "--layout", "scene",
                "--scene-file", str(_surface_scene(tmp_path, "conveyor_raised"))]
    try:
        args = run_transport.arguments()
    finally:
        sys.argv = argv
    run_transport.validate_before_isaac(args)
    assert args.lift_plan.carry_command_m == 0.27 and not args.lift_plan.floor
    assert args.lift_plan_record["pick_support"] == "conveyor_a"
    recorded = run_transport.recorded_arguments(args)
    assert "lift_plan" not in recorded and "lift_plan_record" not in recorded
    json.dumps(args.lift_plan_record)
    assert "raised_inject" not in recorded  # the test-only injection only when given (A2b-2)


# ---- A2b-2 the test-only raised-job injection (lead approval 2026-12-04) ----
RECORD2 = ("--record-boundary", "--record-boundary-format", "2")


def test_the_raised_injection_needs_a_format_2_record_a_raised_job_and_for_tilt_perception(tmp_path):
    scene = str(_surface_scene(tmp_path, "conveyor_raised"))
    raised = (*_raised_base(tmp_path / "run", tmp_path), "--layout", "scene", "--scene-file", scene)
    p = _check(*raised, "--raised-inject", "loaded_runner")
    assert p.returncode == 2 and "--raised-inject needs --record-boundary --record-boundary-format 2" in p.stderr, p.stderr
    p = _check(*raised, "--raised-inject", "loaded_runner", "--record-boundary")
    assert p.returncode == 2 and "format 2" in p.stderr, p.stderr
    p = _check(*_truth_base(tmp_path / "run"), *RECORD2, "--raised-inject", "pick_obstacle")
    assert p.returncode == 2 and "needs a raised job" in p.stderr, p.stderr
    p = _check(*raised, *RECORD2, "--raised-inject", "far_tilt")
    assert p.returncode == 2 and "needs --use-perception" in p.stderr, p.stderr
    p = _check(*raised, *RECORD2, "--raised-inject", "nope")
    assert p.returncode == 2 and "invalid choice" in p.stderr
    for kind in ("pick_obstacle", "drop_obstacle", "loaded_core", "loaded_runner", "contacts_unreadable"):
        p = _check(*raised, *RECORD2, "--raised-inject", kind)
        assert p.returncode == 0, (kind, p.stderr)


def test_the_raised_injection_is_recorded_when_given_and_run_specific_in_the_near_contract(tmp_path):
    import near_tracking
    import run_transport

    argv = sys.argv
    sys.argv = ["run_transport.py", *_raised_base(tmp_path / "run", tmp_path), "--layout", "scene",
                "--scene-file", str(_surface_scene(tmp_path, "conveyor_raised")), *RECORD2,
                "--raised-inject", "loaded_core"]
    try:
        args = run_transport.arguments()
    finally:
        sys.argv = argv
    run_transport.validate_before_isaac(args)
    assert run_transport.recorded_arguments(args)["raised_inject"] == "loaded_core"
    assert "raised_inject" in near_tracking.RUN_SPECIFIC_ARGUMENTS


def test_the_insert_depth_observe_needs_the_slam_feedback_and_a_batch_run(tmp_path):
    """Stage B2a (docs/plans/2026-12-10-insert-depth-lidar-check.md): the noisy scans the SLAM link is sent; the
    match runs at the arrival tick, so never in a live loop. Run-specific in the near contract (instrumentation)."""
    slam = ["--slam-feedback", str(tmp_path / "s.sock")]
    ok = _check(*_base(tmp_path / "a"), *slam, "--insert-depth-check", "observe")
    assert ok.returncode == 0, ok.stderr
    p = _check(*_base(tmp_path / "b"), "--insert-depth-check", "observe")
    assert p.returncode == 2 and "--insert-depth-check observe needs --slam-feedback" in p.stderr
    near = (ROOT / "sim/isaac/near_tracking.py").read_text()
    assert '    "insert_depth_check",\n' in near[near.index("RUN_SPECIFIC_ARGUMENTS = ("):]


def test_the_insert_depth_observe_does_not_go_with_the_boundary_record(tmp_path):
    """Codex B2a review P2: the replay does not restore the scan store the physics step fills, so a recorded P0 became
    no_p0 on replay and the branch record differed."""
    slam = ["--slam-feedback", str(tmp_path / "s.sock")]
    p = _check(*_base(tmp_path / "a"), *slam, "--insert-depth-check", "observe", "--record-boundary")
    assert p.returncode == 2 and "--insert-depth-check observe does not go with --record-boundary" in p.stderr


def test_the_insert_depth_redrive_refuses_near_tracking_and_the_pocket_check(tmp_path):
    """Stage B2b (Codex plan review 1 P2): near tracking's S4 verdict keys on each tick's path revision, D5's certified
    volume on the first goal; a re-drive fits neither."""
    slam = ["--slam-feedback", str(tmp_path / "s.sock")]
    ok = _check(*_base(tmp_path / "a"), *slam, "--insert-depth-check", "redrive")
    assert ok.returncode == 0, ok.stderr
    for extra in ("--near-tracking", "--pocket-check"):
        p = _check(*_base(tmp_path / extra[2:]), *slam, "--insert-depth-check", "redrive", extra)
        assert p.returncode == 2 and "redrive does not go with --near-tracking or --pocket-check" in p.stderr, (
            extra, p.stderr)


def test_the_insert_depth_redrive_refuses_a_raised_job(tmp_path, monkeypatch):
    """A raised job's 2 mm sweep is of the first insert path only. Today a raised job with perception is refused
    first (no far recognition) and --slam-feedback needs perception, so the freeze is stubbed to reach the guard."""
    import raised_job
    import run_transport

    monkeypatch.setattr(raised_job, "freeze", lambda *a, **k: (object(), {}))

    argv = sys.argv
    sys.argv = ["run_transport.py", *_raised_base(tmp_path / "run", tmp_path), "--layout", "scene",
                "--scene-file", str(_surface_scene(tmp_path, "conveyor_raised")),
                "--use-perception", "--planning-target", "perception",
                "--pallet-prior", str(ROOT / "config/pallet_prior_epal6.yaml"),
                "--slam-feedback", str(tmp_path / "s.sock"), "--insert-depth-check", "redrive"]
    try:
        args = run_transport.arguments()
    finally:
        sys.argv = argv
    try:
        run_transport.validate_before_isaac(args)
    except BaseException as exc:  # noqa: BLE001 -- require() ends the run however it is wired
        assert "redrive does not go with a raised job" in str(exc), exc
    else:
        raise AssertionError("a raised job with redrive was not refused")


def test_the_insert_depth_redrive_refuses_the_grid_new_obstacles_and_the_factory(tmp_path):
    """Codex B2b impl review 1 P2: the extract connection is checked as the planner checks the extract in a scene
    run on props; the grid's band-cleared occupancy, the factory's pickup bounds and runtime-added boxes are not."""
    slam = ["--slam-feedback", str(tmp_path / "s.sock")]
    for i, extra in enumerate((["--grid-planning"], ["--layout", "factory"],
                               ["--new-obstacles", str(tmp_path / "n.yaml")])):
        p = _check(*_base(tmp_path / f"r{i}"), *slam, "--insert-depth-check", "redrive", *extra)
        assert p.returncode == 2 and "redrive does not go with" in p.stderr, (extra, p.stderr)
