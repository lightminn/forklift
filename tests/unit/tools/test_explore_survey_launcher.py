"""Plan 2026-10-27 A-v6 PR-2a: the survey launcher's EXPLORE=on runs the console probe's explore scenario with the zone
and budgets it records in env.sh; EXPLORE with a TOUR, or a value other than off / on, is refused before anything runs.
Also the explore scenes (tools/explore_scenes.py): sessions the runner loads, the room in the south hall, the zone
0.5 m inside its walls, no pallet in the room."""

import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
SURVEY = ROOT / "deploy/console/slam_survey.sbatch"
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "sim/isaac"))

import explore_scenes  # noqa: E402


@pytest.fixture
def short_tmp():
    """A short root under /tmp (the launcher refuses an OUT whose SLAM socket path passes 107 bytes)."""
    root = Path(tempfile.mkdtemp(dir="/tmp", prefix="ex"))
    yield root
    shutil.rmtree(root, ignore_errors=True)


def _env(tmp, report=None):
    """``report``: what the stand-in bundle tool writes as survey_report.json (none: it writes nothing)."""
    bin_ = tmp / "bin"
    bin_.mkdir(exist_ok=True)
    docker = bin_ / "docker"
    docker.write_text("#!/bin/bash\nexit 0\n")
    docker.chmod(0o755)
    fake = tmp / "fakepy"
    # every call's arguments, one call per block (the supervisor, probe and bundle tools only answer)
    write = ""
    if report is not None:
        (tmp / "report.json").write_text(json.dumps(report))
        write = (f"case \"$1\" in *slam_survey_bundle.py) for a in \"$@\"; do [ \"$prev\" = --report ] && "
                 f"cp {tmp / 'report.json'} \"$a\"; prev=$a; done;; esac\n")
    fake.write_text(f"#!/bin/bash\nif [ \"$1\" = -c ]; then exec {sys.executable} \"$@\"; fi\n"
                    f"{{ printf '%s\\n' \"$@\"; echo ---; }} >> {tmp / 'calls'}\n" + write)
    fake.chmod(0o755)
    return {"PATH": f"{bin_}:{os.environ['PATH']}", "BASE_SCENE": "scene.usda",
            "FORKLIFT_URDF": str(ROOT / "sim/models/dls08_measured/forklift.urdf"), "VENV_PY": str(fake),
            "PYTHONPATH": str(ROOT / "src")}


def _calls(tmp):
    return [block.strip().splitlines() for block in (tmp / "calls").read_text().split("---\n") if block.strip()]


def _scene(tmp):
    explore_scenes.main(["--output", str(tmp / "scenes")])
    return str(tmp / "scenes/explore_wall.json")


PASS = {"bundle_written": True, "ok": False, "explore_check": {"ok": True}}


def test_explore_on_runs_the_explore_scenario_with_its_zone_and_budgets(short_tmp):
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT,
                         env={**_env(short_tmp, PASS), "EXPLORE": "on", "EXPLORE_ZONE": "-1.0 6.0 -2.0 2.0",
                              "EXPLORE_PATH_M": "80", "SCENE_FILE": _scene(short_tmp)},
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr
    probe = next(c for c in _calls(short_tmp) if any(a.endswith("live_console_probe.py") for a in c))
    i = probe.index("--scenario")
    assert probe[i:i + 11] == ["--scenario", "explore", "--explore-zone", "-1.0", "6.0", "-2.0", "2.0",
                               "--explore-time-s", "2400", "--explore-path-m", "80"]
    assert "--end-session" in probe and "--explore-pose" not in probe  # unset: the probe's own (the map pose)
    env = (short_tmp / "out/env.sh").read_text().splitlines()
    assert "EXPLORE=on" in env and "EXPLORE_PATH_M=80" in env and "EXPLORE_POSE=''" in env
    bundle = next(c for c in _calls(short_tmp) if any(a.endswith("slam_survey_bundle.py") for a in c))
    i = bundle.index("--explore-probe")
    assert bundle[i:i + 9] == ["--explore-probe", str(short_tmp / "out/probe.json"), "--scene-file", _scene(short_tmp),
                               "--explore-zone", "-1.0", "6.0", "-2.0", "2.0"]
    assert "explore check pass" in out.stdout


@pytest.mark.parametrize("report", [None, {"bundle_written": True, "ok": False, "explore_check": {"ok": False}},
                                    {"bundle_written": False, "ok": False, "explore_check": {"ok": True}},
                                    {"bundle_written": True, "ok": True}])
def test_an_explore_survey_exits_on_its_own_verdict_not_report_ok(short_tmp, report):
    # plan 6.6: written bundle + explore_check pass -> 0; anything else -> 1, whatever report.ok says
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT,
                         env={**_env(short_tmp, report), "EXPLORE": "on", "SCENE_FILE": _scene(short_tmp)},
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 1 and "explore check fail" in out.stdout, out.stdout[-600:]


def test_explore_on_without_a_scene_file_is_refused(short_tmp):
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT,
                         env={**_env(short_tmp), "EXPLORE": "on"}, capture_output=True, text=True, timeout=120)
    assert out.returncode == 2 and "SCENE_FILE" in out.stdout + out.stderr


def test_without_explore_the_survey_probe_is_unchanged(short_tmp):
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT, env=_env(short_tmp),
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr
    probe = next(c for c in _calls(short_tmp) if any(a.endswith("live_console_probe.py") for a in c))
    assert probe[probe.index("--scenario") + 1] == "cycle"


@pytest.mark.parametrize("env", [{"EXPLORE": "on", "TOUR": "tour.npz"}, {"EXPLORE": "yes"}])
def test_explore_with_a_tour_or_an_unknown_value_is_refused(short_tmp, env):
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT, env={**_env(short_tmp), **env},
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 2 and "EXPLORE" in out.stdout + out.stderr
    assert not (short_tmp / "calls").exists() or not any(
        any(a.endswith("live_console_probe.py") for a in c) for c in _calls(short_tmp))


@pytest.mark.parametrize("name", sorted(explore_scenes.BLOCKS_SITE))
def test_explore_scenes_load_and_keep_the_room_clear(tmp_path, name):
    from scene_file import load_session, session_as_scene

    explore_scenes.main(["--output", str(tmp_path)])
    session = load_session(tmp_path / f"{name}.json")
    scene = session_as_scene(session)
    b = session.bounds
    assert -25.6 <= b.x_min_m and b.x_max_m <= 4.7 and -22.9 <= b.y_min_m and b.y_max_m <= 8.3  # the south hall
    assert session.static_props == ()  # no prior map: the explorer maps from its scans
    sx, sy = session.start_rear.x_m, session.start_rear.y_m
    rx0, rx1, ry0, ry1 = explore_scenes.ROOM_SITE
    zx0, zx1, zy0, zy1 = explore_scenes.ZONE_SITE
    assert (zx0 - rx0, rx1 - zx1, zy0 - ry0, ry1 - zy1) == pytest.approx((0.5, 0.5, 0.5, 0.5))
    for v in scene.visuals:  # every wall and block stands within the hall box and above the LiDAR plane
        r = v.rectangle
        assert v.kind == "wall" and v.height_m > 1.05
        assert b.x_min_m <= r.x_m - r.length_m / 2 and r.x_m + r.length_m / 2 <= b.x_max_m
    for p in session.pallets:  # the session's pallet stands outside the room (behind a wall)
        x, y = p.truth.x_m - sx, p.truth.y_m - sy
        assert not (rx0 <= x <= rx1 and ry0 <= y <= ry1)


def test_explore_on_a_session_room_passes_the_runners_own_checks(short_tmp):
    """Isaac smoke 26729: the explore rooms are sessions and the runner refused them without --near-capture-redraw
    always. The launcher adds it for a session SCENE_FILE; its runner.sh then passes the runner's --check-args (the
    real runner, Isaac made unimportable)."""
    explore_scenes.main(["--output", str(short_tmp / "scenes")])
    scene = short_tmp / "scenes/explore_wall.json"
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT,
                         env={**_env(short_tmp, PASS), "EXPLORE": "on", "SCENE_FILE": str(scene)},
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr
    assert "EXTRA_ARGS=--near-capture-redraw\\ always" in (short_tmp / "out/env.sh").read_text()
    real = short_tmp / "realpy"
    real.write_text(f"#!/bin/bash\nif [ \"$1\" = -c ]; then exec {sys.executable} \"$@\"; fi\n"
                    f"exec {sys.executable} -c \"import runpy, sys; sys.modules['isaacsim'] = None; "
                    f"sys.argv = sys.argv[1:]; runpy.run_path(sys.argv[0], run_name='__main__')\" \"$@\"\n")
    real.chmod(0o755)
    env_sh = short_tmp / "out/env.sh"
    env_sh.write_text(env_sh.read_text().replace(f"VENV_PY={short_tmp / 'fakepy'}", f"VENV_PY={real}"))
    (short_tmp / "again").mkdir()
    run = subprocess.run(["bash", str(short_tmp / "out/runner.sh"), "1", str(short_tmp / "again/run"),
                          str(short_tmp / "again/port.json"), "", ""], cwd=ROOT,
                         env={**_env(short_tmp), "RUNNER_CHECK": "1"}, capture_output=True, text=True, timeout=120)
    assert run.returncode == 0 and run.stdout.strip().splitlines()[-1] == "ARGS_OK", run.stdout[-800:] + run.stderr[-1500:]


@pytest.mark.parametrize("pose", ["odom", "match"])
def test_explore_pose_reaches_the_probe_and_env(short_tmp, pose):
    # PR-4c: the comparison against the truth runs the explorer on the odometry or on it corrected by the matches
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT,
                         env={**_env(short_tmp, PASS), "EXPLORE": "on", "EXPLORE_POSE": pose,
                              "SCENE_FILE": _scene(short_tmp)}, capture_output=True, text=True, timeout=120)
    assert out.returncode == 0, out.stdout + out.stderr
    probe = next(c for c in _calls(short_tmp) if any(a.endswith("live_console_probe.py") for a in c))
    i = probe.index("--explore-pose")
    assert probe[i + 1] == pose
    assert f"EXPLORE_POSE={pose}" in (short_tmp / "out/env.sh").read_text().splitlines()


def test_an_unknown_explore_pose_is_refused(short_tmp):
    out = subprocess.run(["bash", str(SURVEY), str(short_tmp / "out")], cwd=ROOT,
                         env={**_env(short_tmp), "EXPLORE": "on", "EXPLORE_POSE": "slam", "SCENE_FILE": _scene(short_tmp)},
                         capture_output=True, text=True, timeout=120)
    assert out.returncode == 2 and "EXPLORE_POSE" in out.stdout + out.stderr
