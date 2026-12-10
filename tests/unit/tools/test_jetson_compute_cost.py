"""tools/hwday/jetson_compute_cost.sh (docs/plans/2026-12-11-jetson-compute-cost.md): refusals before any Jetson
contact, and the replay's 0.8 SETS line giving PR-2's mapping parameters."""

import shutil
import subprocess
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[3]
SCRIPT = ROOT / "tools/hwday/jetson_compute_cost.sh"


def tool(tmp_path, *args, env_extra=None):
    hw = tmp_path / "tools/hwday"
    shutil.copytree(ROOT / "tools/hwday", hw)  # the library sources its neighbours
    stub = tmp_path / "bin"
    stub.mkdir()
    (stub / "sshpass").write_text("#!/bin/sh\necho 'no Jetson in this test' >&2\nexit 255\n")
    (stub / "sshpass").chmod(0o755)
    # a placeholder for the library's required variable: nothing here reaches a Jetson
    env = {"PATH": f"{stub}:/usr/bin:/bin", "HOME": str(tmp_path), "HW_DAY": "2026-12-31",
           "JETSON_SSH_PASS": "unused-in-test", **(env_extra or {})}
    return subprocess.run(["bash", str(hw / "jetson_compute_cost.sh"), *args], env=env, capture_output=True,
                          text=True, timeout=60, stdin=subprocess.DEVNULL)


def test_syntax():
    assert subprocess.run(["bash", "-n", str(SCRIPT)]).returncode == 0


def test_usage_is_refused(tmp_path):
    p = tool(tmp_path)
    assert p.returncode == 2 and "usage" in p.stdout


def test_cpus_must_be_two_numbers(tmp_path):
    p = tool(tmp_path, "run", env_extra={"COST_CPUS": "4-5"})
    assert p.returncode == 2 and "COST_CPUS" in p.stdout


def test_run_without_prep_stops_before_the_jetson(tmp_path):
    p = tool(tmp_path, "run")
    assert p.returncode == 2 and "run prep first" in p.stdout


def test_the_08_sets_line_gives_the_mapping_params(tmp_path):
    # slam_cost_replay.sbatch's own sed on the online YAML equals PR-2's mapping YAML key by key
    y = tmp_path / "slam.yaml"
    shutil.copy(ROOT / "ros2/src/forklift_bringup/config/slam_toolbox_isaac_online.yaml", y)
    k, v = "correlation_search_space_dimension", "0.8"
    subprocess.run(["sed", "-i", f"s/^    {k}: .*/    {k}: {v}/", str(y)], check=True)
    mapping = ROOT / "ros2/src/forklift_bringup/config/slam_toolbox_isaac_online_mapping.yaml"
    assert yaml.safe_load(y.read_text()) == yaml.safe_load(mapping.read_text())


def test_the_sources_it_hashes_exist():
    text = SCRIPT.read_text()
    block = text[text.index("SOURCES=(") + len("SOURCES=("):text.index(")", text.index("SOURCES=("))]
    for f in block.split():
        assert (ROOT / f).is_file(), f
