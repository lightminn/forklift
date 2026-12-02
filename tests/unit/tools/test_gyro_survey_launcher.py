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


def test_the_survey_writes_the_gyro_and_its_hashes_to_its_env_file():
    text = SURVEY.read_text()
    assert """printf 'GYRO=%q\\nGYRO_MODEL=%q\\nGYRO_LAYER=%q\\n' "$GYRO" "$GYRO_MODEL" "$GYRO_LAYER\"""" in text
    for key in ("GYRO_MODEL_SHA256", "GYRO_LAYER_SHA256", "GYRO_AGE_SHA256"):
        assert key in text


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
