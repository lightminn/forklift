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


def test_a_hand_placed_file_merged_and_since_replaced_does_not_refuse_the_sync(sides):
    """2026-12-21: vehicle.yaml and lidar.yaml were put on the Jetson by hand, merged, then changed again on main. The
    Jetson's versions are in the history, so they are overwritten; an uncommitted one beside them still refuses."""
    laptop, home = sides
    real = home / "forklift" / "config" / "real"
    assert jsync(sides).returncode == 0
    (real / "lidar.yaml").write_text("mount: by hand\n")
    for text in ("mount: by hand\n", "mount: by hand, comment corrected\n"):
        (laptop / "config" / "real" / "lidar.yaml").write_text(text)
        _git(laptop, "commit", "-q", "-am", text.strip())
    (real / "depth.yaml").write_text("measured: true\n")
    r = jsync(sides)
    assert r.returncode == 3 and "depth.yaml" in r.stderr and "lidar.yaml" not in r.stderr
    assert jetson(sides, "config/real/lidar.yaml") == "mount: by hand\n"
    (real / "depth.yaml").write_text("measured: false\n")
    r = jsync(sides)
    assert r.returncode == 0, r.stderr
    assert jetson(sides, "config/real/lidar.yaml") == "mount: by hand, comment corrected\n"


def test_a_new_measurement_equal_to_an_older_version_still_refuses(sides):
    """Codex P2: measured again on the Jetson after a sync, a value may come out as an older commit's."""
    laptop, home = sides
    (laptop / "config" / "real" / "lidar.yaml").write_text("mount: second\n")
    _git(laptop, "commit", "-q", "-am", "second")
    assert jsync(sides).returncode == 0
    (home / "forklift" / "config" / "real" / "lidar.yaml").write_text("mount: shipped\n")
    (laptop / "config" / "real" / "lidar.yaml").write_text("mount: third\n")
    _git(laptop, "commit", "-q", "-am", "third")
    r = jsync(sides)
    assert r.returncode == 3 and "lidar.yaml" in r.stderr
    assert jetson(sides, "config/real/lidar.yaml") == "mount: shipped\n"


def test_an_older_version_refuses_after_a_sync_of_an_uncommitted_file(sides):
    """Codex P2: the last sync carried an edit never committed, so nothing says what came after it."""
    laptop, home = sides
    (laptop / "config" / "real" / "lidar.yaml").write_text("mount: never committed\n")
    assert jsync(sides).returncode == 0
    (home / "forklift" / "config" / "real" / "lidar.yaml").write_text("mount: shipped\n")
    r = jsync(sides)
    assert r.returncode == 3 and "lidar.yaml" in r.stderr
    assert jetson(sides, "config/real/lidar.yaml") == "mount: shipped\n"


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


# --- Codex round 1 P2-1 / P2-2 ------------------------------------------------------------------------------------
def test_an_install_without_a_list_and_a_different_config_is_refused(sides):
    """An existing ~/forklift from before the guard: a config/real file that differs from the checkout may be a
    measurement (0-C before the first guarded sync), so it is refused until it is merged or overwritten on request."""
    _laptop, home = sides
    (home / "forklift" / "config" / "real").mkdir(parents=True)
    (home / "forklift" / "config" / "real" / "depth.yaml").write_text("measured: true\n")
    r = jsync(sides)
    assert r.returncode == 3 and "no list of the last sync" in r.stderr
    assert jetson(sides, "config/real/depth.yaml") == "measured: true\n"
    assert jsync(sides, JSYNC_OVERWRITE_CONFIG="1").returncode == 0


def test_an_install_without_a_list_but_the_same_config_syncs(sides):
    _laptop, home = sides
    (home / "forklift" / "config" / "real").mkdir(parents=True)
    (home / "forklift" / "config" / "real" / "depth.yaml").write_text("measured: false\n")
    (home / "forklift" / "config" / "real" / "stray.yaml").write_text("not tracked\n")  # never overwritten: ignored
    assert jsync(sides).returncode == 0 and jetson(sides, "README.md") == "one\n"


def _jsync_with(sides, jssh_body: str, **env) -> subprocess.CompletedProcess:
    laptop, home = sides
    script = (f'set -euo pipefail\nHW_REPO="{laptop}"\nn=0\n{jssh_body}\nsource "{LIB}"\n'
              'if jsync; then echo OK; else echo "FAIL $?"; fi')
    return subprocess.run(["bash", "-c", script], capture_output=True, text=True, env={"PATH": "/usr/bin:/bin", **env})


def test_a_failed_check_is_exit_1_and_copies_nothing_even_where_errexit_is_off(sides):
    """jetson_prep calls ``run ... jsync`` inside ``if``, where errexit is off: the function itself must stop."""
    r = _jsync_with(sides, 'jssh() { cat > /dev/null; return 255; }')
    assert r.stdout.strip() == "FAIL 1" and "check failed" in r.stderr
    assert not (sides[1] / "forklift").exists()


def test_a_failed_copy_is_exit_1_not_synced(sides):
    _laptop, home = sides
    calls = home.parent / "calls"  # the check runs in $(...): a counter in a file, not a shell variable
    body = (f'jssh() {{ echo x >> "{calls}"; if [ "$(wc -l < "{calls}")" = 2 ]; then cat > /dev/null; return 1; fi; '
            f'HOME="{home}" bash -c "$1"; }}')
    r = _jsync_with(sides, body)
    assert r.stdout.strip() == "FAIL 1" and "the copy failed" in r.stderr
    assert not (home / "forklift" / ".jsync_config.sha256").exists()


# --- Codex round 2 P2s ---------------------------------------------------------------------------------------------
def test_an_unlisted_install_holding_an_older_committed_file_syncs(sides):
    """The first guarded sync on an existing Jetson after an S2 merge: its vehicle file is the previous commit's (a
    past sync, not a measurement), so the laptop's newer file goes over it."""
    laptop, home = sides
    (home / "forklift" / "config" / "real").mkdir(parents=True)
    (home / "forklift" / "config" / "real" / "lidar.yaml").write_text("mount: shipped\n")  # the first commit's
    (laptop / "config" / "real" / "lidar.yaml").write_text("mount: s2 merged\n")
    _git(laptop, "commit", "-q", "-am", "s2")
    r = jsync(sides)
    assert r.returncode == 0, r.stderr
    assert jetson(sides, "config/real/lidar.yaml") == "mount: s2 merged\n"


def test_an_empty_or_garbled_list_is_exit_1_and_copies_nothing(sides):
    laptop, home = sides
    assert jsync(sides).returncode == 0
    (laptop / "README.md").write_text("two\n")
    for text in ("", "not a hash line\n"):
        (home / "forklift" / ".jsync_config.sha256").write_text(text)
        r = jsync(sides)
        assert r.returncode == 1 and "check failed" in r.stderr
        assert jetson(sides, "README.md") == "one\n"


def test_an_unreadable_list_is_exit_1_and_copies_nothing(sides):
    """Codex round 3 P2: a list the check cannot read must not pass as 'nothing changed'."""
    import os
    laptop, home = sides
    assert jsync(sides).returncode == 0
    (laptop / "README.md").write_text("two\n")
    listed = home / "forklift" / ".jsync_config.sha256"
    listed.chmod(0)
    try:
        if os.access(listed, os.R_OK):
            pytest.skip("running as root: the file stays readable")
        r = jsync(sides)
        assert r.returncode == 1 and "check failed" in r.stderr and jetson(sides, "README.md") == "one\n"
    finally:
        listed.chmod(0o644)
