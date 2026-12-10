"""The cost replay's sparse-scan gate (docs/plans/2026-12-11-jetson-compute-cost.md 2): ``SLAM_SPARSE_MIN_RETURNS``
reaches the bridge as ``sparse_min_returns``; unset, the bridge's argument line is as before."""

import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def bridge_args(tmp_path, env_extra):
    bin_ = tmp_path / "bin"
    bin_.mkdir()
    log = tmp_path / "calls.txt"
    for name in ("ros2", "python3"):
        (bin_ / name).write_text(f'#!/bin/bash\necho "{name} $*" >> {log}\n')
        (bin_ / name).chmod(0o755)
    out = tmp_path / "out"
    out.mkdir()
    env = {"PATH": f"{bin_}:/usr/bin:/bin", "HOME": str(tmp_path), **env_extra}
    subprocess.run(["bash", str(ROOT / "tools/slam_cost_container.sh"), str(tmp_path / "s.sock"), str(out),
                    str(tmp_path / "p.yaml")], env=env, capture_output=True, text=True, timeout=120)
    lines = [ln for ln in log.read_text().splitlines() if "forklift_ros.isaac_slam_bridge" in ln]
    assert len(lines) == 1
    return lines[0]


def test_the_gate_reaches_the_bridge(tmp_path):
    assert "sparse_min_returns:=150" in bridge_args(tmp_path, {"SLAM_SPARSE_MIN_RETURNS": "150"})


def test_unset_adds_nothing(tmp_path):
    assert "sparse_min_returns" not in bridge_args(tmp_path, {})


def test_the_job_passes_the_gate_to_the_container():
    job = (ROOT / "deploy/slurm/slam_cost_replay.sbatch").read_text()
    assert '-e SLAM_SPARSE_MIN_RETURNS="$SPARSE_MIN_RETURNS"' in job
