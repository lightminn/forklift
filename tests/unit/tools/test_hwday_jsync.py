"""jsync's guard (tools/hwday/jsync_lib.sh, lead 2026-12-08 after #831): a sync must not overwrite a config/real
measurement the Jetson has and the laptop checkout does not. The Jetson is a local folder (HOME of a stand-in jssh)."""

from __future__ import annotations

import shutil
import subprocess
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
LIB = REPO / "tools" / "hwday" / "jsync_lib.sh"

pytestmark = pytest.mark.skipif(shutil.which("bash") is None or shutil.which("git") is None,
                                reason="needs bash and git")


def _git(repo: Path, *args: str) -> None:
    subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@example.invalid", *args], cwd=repo, check=True,
                   capture_output=True)


@pytest.fixture
def sides(tmp_path):
    laptop, home = tmp_path / "laptop", tmp_path / "jetson_home"
    (laptop / "config" / "real").mkdir(parents=True)
    home.mkdir()
    (laptop / "config" / "real" / "depth.yaml").write_text("measured: false\n")
    (laptop / "config" / "real" / "lidar.yaml").write_text("mount: shipped\n")
    (laptop / "README.md").write_text("one\n")
    _git(laptop, "init", "-q")
    _git(laptop, "add", ".")
    _git(laptop, "commit", "-q", "-m", "c")
    return laptop, home


def jsync(sides, **env) -> subprocess.CompletedProcess:
    laptop, home = sides
    script = f'set -euo pipefail\nHW_REPO="{laptop}"\njssh() {{ HOME="{home}" bash -c "$1"; }}\nsource "{LIB}"\njsync'
    return subprocess.run(["bash", "-c", script], capture_output=True, text=True,
                          env={"PATH": "/usr/bin:/bin", **env})


def jetson(sides, rel: str) -> str:
    return (sides[1] / "forklift" / rel).read_text()


def test_the_first_sync_copies_and_leaves_the_list(sides):
    r = jsync(sides)
    assert r.returncode == 0, r.stderr
    assert jetson(sides, "config/real/depth.yaml") == "measured: false\n"
    listed = (sides[1] / "forklift" / ".jsync_config.sha256").read_text()
    assert "config/real/depth.yaml" in listed and "config/real/lidar.yaml" in listed and "README" not in listed


def test_a_measurement_on_the_jetson_refuses_the_sync_and_copies_nothing(sides):
    laptop, home = sides
    assert jsync(sides).returncode == 0
    (home / "forklift" / "config" / "real" / "depth.yaml").write_text("measured: true\n")  # 0-C on the Jetson
    (laptop / "README.md").write_text("two\n")
    r = jsync(sides)
    assert r.returncode == 3 and "config/real/depth.yaml" in r.stderr and "Nothing was copied" in r.stderr
    assert jetson(sides, "config/real/depth.yaml") == "measured: true\n" and jetson(sides, "README.md") == "one\n"


def test_once_the_measurement_is_in_the_checkout_the_sync_goes_on(sides):
    laptop, home = sides
    assert jsync(sides).returncode == 0
    (home / "forklift" / "config" / "real" / "depth.yaml").write_text("measured: true\n")
    (laptop / "config" / "real" / "depth.yaml").write_text("measured: true\n")  # brought back, committed, merged
    (laptop / "config" / "real" / "lidar.yaml").write_text("mount: measured\n")
    r = jsync(sides)
    assert r.returncode == 0, r.stderr
    assert jetson(sides, "config/real/lidar.yaml") == "mount: measured\n"
    assert jsync(sides).returncode == 0  # and the list now holds the merged values


def test_a_laptop_change_alone_overwrites_the_jetson(sides):
    laptop, _home = sides
    assert jsync(sides).returncode == 0
    (laptop / "config" / "real" / "lidar.yaml").write_text("mount: measured\n")
    assert jsync(sides).returncode == 0 and jetson(sides, "config/real/lidar.yaml") == "mount: measured\n"


def test_overwrite_on_request(sides):
    _laptop, home = sides
    assert jsync(sides).returncode == 0
    (home / "forklift" / "config" / "real" / "depth.yaml").write_text("measured: true\n")
    r = jsync(sides, JSYNC_OVERWRITE_CONFIG="1")
    assert r.returncode == 0, r.stderr
    assert jetson(sides, "config/real/depth.yaml") == "measured: false\n"


def test_a_config_file_removed_on_the_jetson_is_refused_too(sides):
    _laptop, home = sides
    assert jsync(sides).returncode == 0
    (home / "forklift" / "config" / "real" / "depth.yaml").unlink()
    r = jsync(sides)
    assert r.returncode == 3 and "config/real/depth.yaml" in r.stderr
