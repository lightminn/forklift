"""SLAM window plan (docs/plans/2026-12-10-slam-window-08.md, PR-1): the Isaac survey maps with a 0.8 m correlation
search window and the sparse-scan gate on -- the online (live, Riibotics) and real-truck params stay 0.5."""

import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
SURVEY = ROOT / "deploy/console/slam_survey.sbatch"
CONFIG = ROOT / "ros2/src/forklift_bringup/config"


def _window(name):
    return yaml.safe_load((CONFIG / name).read_text())["slam_toolbox"]["ros__parameters"][
        "correlation_search_space_dimension"]


def test_only_the_isaac_survey_and_mapping_params_widen_the_window():
    assert _window("slam_toolbox_isaac_survey.yaml") == 0.8
    assert _window("slam_toolbox_isaac_online_mapping.yaml") == 0.8
    for name in ("slam_toolbox_isaac_online.yaml", "slam_toolbox_real_survey.yaml",
                 "slam_toolbox_isaac_survey_mitigated.yaml", "slam_toolbox_isaac_replay.yaml"):
        assert _window(name) == 0.5, name


def test_the_isaac_mapping_params_are_the_online_ones_but_the_window():
    """SLAM window plan PR-2: the Riibotics launcher's mapping file differs from the online YAML (localization's base,
    left unchanged) in the window alone."""
    load = lambda name: yaml.safe_load((CONFIG / name).read_text())["slam_toolbox"]["ros__parameters"]
    online, mapping = load("slam_toolbox_isaac_online.yaml"), load("slam_toolbox_isaac_online_mapping.yaml")
    assert {k for k in online.keys() | mapping.keys() if online.get(k) != mapping.get(k)} == {
        "correlation_search_space_dimension"}


@pytest.fixture
def tmp_path():
    root = Path(tempfile.mkdtemp(dir="/tmp", prefix="sw"))
    yield root
    shutil.rmtree(root, ignore_errors=True)


def _env(tmp_path, **extra):
    bin_ = tmp_path / "bin"
    bin_.mkdir(exist_ok=True)
    docker = bin_ / "docker"
    docker.write_text(f"#!/bin/bash\necho \"$0 $*\" >> {tmp_path / 'started'}\n")
    docker.chmod(0o755)
    fake = tmp_path / "fakepy"
    fake.write_text(f"#!/bin/bash\nif [ \"$1\" = -c ]; then exec {sys.executable} \"$@\"; fi\necho ARGS_OK\n")
    fake.chmod(0o755)
    return {"PATH": f"{bin_}:{os.environ['PATH']}", "BASE_SCENE": "scene.usda",
            "FORKLIFT_URDF": str(ROOT / "sim/models/dls08_measured/forklift.urdf"), "VENV_PY": str(fake),
            "PYTHONPATH": str(ROOT / "src"), **extra}


def _survey(tmp_path, **extra):
    return subprocess.run(["bash", str(SURVEY), str(tmp_path / "out")], cwd=ROOT, env=_env(tmp_path, **extra),
                          capture_output=True, text=True, timeout=120)


def test_the_survey_passes_the_sparse_gate_150_by_default_and_records_it(tmp_path):
    out = _survey(tmp_path)
    assert out.returncode == 0, out.stdout + out.stderr
    assert "SPARSE_MIN_RETURNS=150\n" in (tmp_path / "out/env.sh").read_text()
    assert '-e SLAM_SPARSE_MIN_RETURNS="$SPARSE_MIN_RETURNS"' in (tmp_path / "out/bridge.sh").read_text()


def test_a_given_gate_is_kept_and_zero_is_refused_before_anything_starts(tmp_path):
    out = _survey(tmp_path, SPARSE_MIN_RETURNS="200")
    assert out.returncode == 0 and "SPARSE_MIN_RETURNS=200\n" in (tmp_path / "out/env.sh").read_text()
    shutil.rmtree(tmp_path / "out")
    for bad in ("0", "x"):
        out = _survey(tmp_path, SPARSE_MIN_RETURNS=bad)
        assert out.returncode == 2 and "SPARSE_MIN_RETURNS" in out.stdout + out.stderr, bad
        assert not (tmp_path / "out").exists()


def test_the_survey_refuses_a_gate_under_150(tmp_path):
    """Codex PR-1 review P2: a gate of 1 lets the conveyor's 8-29-return keyframes into the 0.8 m matcher."""
    out = _survey(tmp_path, SPARSE_MIN_RETURNS="149")
    assert out.returncode == 2 and "SPARSE_MIN_RETURNS" in out.stdout + out.stderr
    assert not (tmp_path / "out").exists()


REMAP = ROOT / "deploy/slurm/slam_remap.sbatch"


def _remap(tmp_path, sets, **env):
    """The remap with a docker that refuses (a check that let a run through must not start a container here)."""
    bin_ = tmp_path / "bin"
    bin_.mkdir(exist_ok=True)
    (bin_ / "docker").write_text("#!/bin/bash\nexit 1\n")
    (bin_ / "docker").chmod(0o755)
    return subprocess.run(["bash", str(REMAP), str(tmp_path / "remap"), str(tmp_path), sets], cwd=ROOT,
                          env={**os.environ, "PATH": f"{bin_}:{os.environ['PATH']}", "VENV_PY": sys.executable, **env},
                          capture_output=True, text=True, timeout=60)


@pytest.mark.parametrize("params, sets", [
    ("ros2/src/forklift_bringup/config/slam_toolbox_isaac_survey.yaml", ""),
    ("ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml", "correlation_search_space_dimension=0.8"),
])
def test_the_offline_remap_refuses_a_wide_window_without_the_gate(tmp_path, params, sets):
    """Codex PR-1 review P2: the survey params now read 0.8 in an offline remap too, whose gate defaults to 0 -- the
    combination that broke both conveyor maps. Refused before anything is made unless ALLOW_UNGATED_WIDE=1."""
    out = _remap(tmp_path, sets, BASE_PARAMS=params)
    assert out.returncode == 2 and "SPARSE_MIN_RETURNS" in out.stdout + out.stderr
    assert not (tmp_path / "remap").exists()


@pytest.mark.parametrize("gate", ["00", "-0", "x"])
def test_the_offline_remap_reads_the_gate_as_the_bridge_does(tmp_path, gate):
    """Codex PR-1 review round 2: "00" or "-0" passed a string compare but is 0 to ROS."""
    out = _remap(tmp_path, "", BASE_PARAMS="ros2/src/forklift_bringup/config/slam_toolbox_isaac_survey.yaml",
                 SPARSE_MIN_RETURNS=gate)
    assert out.returncode == 2 and "SPARSE_MIN_RETURNS" in out.stdout + out.stderr
    assert not (tmp_path / "remap").exists()


def test_the_offline_remap_reads_the_window_as_yaml_does(tmp_path):
    """Codex PR-1 review round 2: two spaces after the colon hid 0.8 from a grep."""
    params = tmp_path / "wide.yaml"
    params.write_text((CONFIG / "slam_toolbox_isaac_online.yaml").read_text().replace(
        "correlation_search_space_dimension: 0.5", "correlation_search_space_dimension:  0.8"))
    out = _remap(tmp_path, "", BASE_PARAMS=str(params))
    assert out.returncode == 2 and "SPARSE_MIN_RETURNS" in out.stdout + out.stderr
