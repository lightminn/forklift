"""Gyro plan v5 A5: the survey launcher takes GYRO / GYRO_MODEL / GYRO_LAYER (deploy/console/slam_survey.sbatch) and its
runner -- the console's runner.sh, word for word -- runs the gyro heading on that layer; the console pins GYRO=off."""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
LIVE = ROOT / "deploy/console/isaac_live.sbatch"
SURVEY = ROOT / "deploy/console/slam_survey.sbatch"
GYRO_MODEL = "config/gyro_model_d435i_static_20261023.yaml"
GYRO_LAYER = "config/obstacle_layer_single_team_spec_gyro_d435i_static.yaml"


@pytest.fixture
def tmp_path():
    """A short root under /tmp (the launcher refuses an OUT whose SLAM socket path passes 107 bytes)."""
    root = Path(tempfile.mkdtemp(dir="/tmp", prefix="gs"))
    yield root
    shutil.rmtree(root, ignore_errors=True)


def _fake_python(tmp_path):
    bin_ = tmp_path / "bin"
    bin_.mkdir(exist_ok=True)
    docker = bin_ / "docker"
    docker.write_text(f"#!/bin/bash\necho \"$0 $*\" >> {tmp_path / 'started'}\n")
    docker.chmod(0o755)
    fake = tmp_path / "fakepy"
    fake.write_text(f"#!/bin/bash\nif [ \"$1\" = -c ]; then exec {sys.executable} \"$@\"; fi\n"
                    f"printf '%s\\n' \"$@\" > {tmp_path / 'runner_args'}\necho ARGS_OK\n")
    fake.chmod(0o755)
    return {"PATH": f"{bin_}:{os.environ['PATH']}", "BASE_SCENE": "scene.usda",
            "FORKLIFT_URDF": str(ROOT / "sim/models/dls08_measured/forklift.urdf"), "VENV_PY": str(fake),
            "PYTHONPATH": str(ROOT / "src")}


def _live_dry_run(tmp_path, **env):
    base = {**_fake_python(tmp_path), "MAP_BUNDLE": "none", "DRY_RUN": "1", **env}
    return subprocess.run(["bash", str(LIVE), str(tmp_path / "out")], cwd=ROOT, env=base, capture_output=True,
                          text=True, timeout=180)


def _args(tmp_path):
    return (tmp_path / "runner_args").read_text().splitlines()


def _value(args, flag):
    return [args[i + 1] for i, a in enumerate(args) if a == flag]


def test_the_console_pins_the_steering_heading_even_with_gyro_in_its_environment(tmp_path):
    out = _live_dry_run(tmp_path, GYRO="measured", GYRO_MODEL=GYRO_MODEL, GYRO_LAYER=GYRO_LAYER)
    assert out.returncode == 0, out.stdout + out.stderr
    env = (tmp_path / "out/env.sh").read_text()
    assert "GYRO=off\nGYRO_MODEL=\nGYRO_LAYER=\n" in env
    args = _args(tmp_path)
    assert "--odometry-heading" not in args and "--gyro-model" not in args
    assert _value(args, "--obstacle-layer") == ["config/obstacle_layer_single_team_spec.yaml"]


def test_the_shared_runner_runs_the_gyro_heading_on_the_named_layer(tmp_path):
    """The survey writes GYRO / GYRO_MODEL / GYRO_LAYER to env.sh; the runner.sh both launchers share reads them."""
    assert _live_dry_run(tmp_path).returncode == 0
    out = tmp_path / "out"
    with (out / "env.sh").open("a") as f:  # what the survey's env block writes for a gyro arm
        f.write(f"GYRO=measured\nGYRO_MODEL={GYRO_MODEL}\nGYRO_LAYER={GYRO_LAYER}\n")
    (out / "again").mkdir()
    run = subprocess.run(["bash", str(out / "runner.sh"), "0", str(out / "again"), str(out / "again/port.json"), "", ""],
                         cwd=ROOT, env={**_fake_python(tmp_path), "RUNNER_CHECK": "1"}, capture_output=True,
                         text=True, timeout=120)
    assert run.returncode == 0, run.stdout + run.stderr
    args = _args(tmp_path)
    assert _value(args, "--odometry-heading") == ["gyro"] and _value(args, "--gyro-model") == [GYRO_MODEL]
    assert _value(args, "--obstacle-layer") == [GYRO_LAYER]
    assert _value(args, "--encoder-model") == ["team_spec_quantized"]


def test_a_gyro_survey_records_its_model_layer_and_age_table_and_its_runner_runs_them(tmp_path):
    """The whole launcher with a stand-in docker and Python (the supervisor, probe and bundle tools only answer): the
    env file it writes names the gyro and its inputs by the runner's hash, and the runner.sh it writes runs them."""
    import hashlib

    from forklift_core.localization.gyro import GyroModel

    out = subprocess.run(["bash", str(SURVEY), str(tmp_path / "out")], cwd=ROOT,
                         env={**_fake_python(tmp_path), "GYRO": "measured"}, capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr
    env = dict(line.split("=", 1) for line in (tmp_path / "out/env.sh").read_text().splitlines()
               if line.startswith("GYRO"))
    age = "config/obstacle_odometry_age_team_spec_gyro_d435i_static.json"
    assert env == {"GYRO": "measured", "GYRO_MODEL": GYRO_MODEL, "GYRO_LAYER": GYRO_LAYER,
                   "GYRO_MODEL_SHA256": GyroModel.load(ROOT / GYRO_MODEL)[1],
                   "GYRO_LAYER_SHA256": hashlib.sha256((ROOT / GYRO_LAYER).read_bytes()).hexdigest(),
                   "GYRO_AGE": age, "GYRO_AGE_SHA256": hashlib.sha256((ROOT / age).read_bytes()).hexdigest()}
    (tmp_path / "out/again").mkdir()
    run = subprocess.run(["bash", str(tmp_path / "out/runner.sh"), "1", str(tmp_path / "out/again"),
                          str(tmp_path / "out/again/port.json"), "", ""], cwd=ROOT,
                         env={**_fake_python(tmp_path), "RUNNER_CHECK": "1"}, capture_output=True, text=True, timeout=60)
    assert run.returncode == 0, run.stdout + run.stderr
    args = _args(tmp_path)
    assert _value(args, "--odometry-heading") == ["gyro"] and _value(args, "--gyro-model") == [GYRO_MODEL]
    assert _value(args, "--obstacle-layer") == [GYRO_LAYER]


@pytest.mark.parametrize("env", [{"GYRO": "maybe"}, {"GYRO_MODEL": GYRO_MODEL}, {"GYRO_LAYER": GYRO_LAYER},
                                 {"GYRO": "measured", "ENCODER_MODEL": "reported"},
                                 {"GYRO": "measured", "GYRO_MODEL": "config/no_such_model.yaml"},
                                 {"GYRO": "measured", "GYRO_LAYER": str(ROOT / GYRO_LAYER)}])
def test_the_survey_refuses_a_gyro_it_cannot_run_before_anything_starts(tmp_path, env):
    base = {**_fake_python(tmp_path), **env}
    out = subprocess.run(["bash", str(SURVEY), str(tmp_path / "out")], cwd=ROOT, env=base, capture_output=True,
                         text=True, timeout=60)
    assert out.returncode == 2 and "GYRO" in out.stdout + out.stderr
    assert not (tmp_path / "out").exists() and not (tmp_path / "started").exists()


@pytest.mark.parametrize("extra", ["--odometry-heading gyro", "--odometry-h=gyro", "--gyro-mod " + GYRO_MODEL])
def test_the_console_refuses_a_gyro_in_extra_args(tmp_path, extra):
    out = _live_dry_run(tmp_path, EXTRA_ARGS=extra)
    assert out.returncode == 2 and "GYRO" in out.stdout + out.stderr


@pytest.mark.parametrize("env", [{"EXTRA_ARGS": "--odometry-heading gyro"},
                                 {"GYRO": "measured", "EXTRA_ARGS": "--obstacle-l config/obstacle_layer_single.yaml"}])
def test_the_survey_refuses_a_gyro_or_a_gyro_layer_in_extra_args(tmp_path, env):
    out = subprocess.run(["bash", str(SURVEY), str(tmp_path / "out")], cwd=ROOT, env={**_fake_python(tmp_path), **env},
                         capture_output=True, text=True, timeout=60)
    assert out.returncode == 2 and "GYRO" in out.stdout + out.stderr


def test_the_console_ignores_a_gyro_left_in_its_environment_when_it_checks_extra_args(tmp_path):
    """Codex A5 round 2: the console pins GYRO=off, so a steering run's own layer in EXTRA_ARGS still runs."""
    layer = "config/obstacle_layer_single_team_spec.yaml"
    out = _live_dry_run(tmp_path, GYRO="measured", EXTRA_ARGS=f"--obstacle-layer={layer}")
    assert out.returncode == 0, out.stdout + out.stderr
    assert "--odometry-heading" not in _args(tmp_path)


@pytest.mark.parametrize("word", ["--odom*", "--gyro-mo?el", "--od[o]metry-heading"])
def test_an_option_with_glob_characters_is_refused_by_both(tmp_path, word):
    """Codex A5 round 2 P3: the shared runner expands EXTRA_ARGS with globbing on; an option that could expand is
    refused rather than checked as written."""
    live = _live_dry_run(tmp_path, EXTRA_ARGS=f"{word} gyro")
    survey = subprocess.run(["bash", str(SURVEY), str(tmp_path / "s")], cwd=ROOT,
                            env={**_fake_python(tmp_path), "EXTRA_ARGS": f"{word} gyro"}, capture_output=True,
                            text=True, timeout=60)
    for out in (live, survey):
        assert out.returncode == 2 and "glob" in out.stdout + out.stderr
