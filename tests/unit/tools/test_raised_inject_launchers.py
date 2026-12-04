"""The test-only raised-job injection at the launchers (A2b-2, lead approval 2026-12-04): the operating launchers
(riib_scene.sbatch, isaac_live.sbatch, slam_survey.sbatch) refuse --raised-inject in EXTRA_ARGS, a unique prefix
too; deploy/riibotics/raised_inject.sbatch alone passes it in, with the format-2 boundary record and video off, and
riib_defaults.txt names it."""

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parent))

from test_riib_scene_launcher import args_of, contains, dry_run  # noqa: E402

WRAPPER = ROOT / "deploy/riibotics/raised_inject.sbatch"
REFUSED_WORDS = ("--raised-inject pick_obstacle", "--raised-inject=far_tilt", "--seed 1 --raised-i loaded_core",
                 "--raised near_tilt")


@pytest.mark.parametrize("words", REFUSED_WORDS)
def test_the_riib_launcher_refuses_the_injection_in_extra_args(tmp_path, words):
    out = dry_run(tmp_path, scene="aisle_rack", EXTRA_ARGS=words)
    assert out.returncode == 2 and "test only" in out.stdout, (out.stdout, out.stderr)


def test_the_riib_launcher_takes_the_variable_only_from_the_wrapper(tmp_path):
    out = dry_run(tmp_path, scene="aisle_rack", RIIB_RAISED_INJECT="pick_obstacle")
    assert out.returncode == 2 and "counts only under deploy/riibotics/raised_inject.sbatch" in out.stdout
    plain = dry_run(tmp_path, scene="aisle_rack", out=tmp_path / "plain")
    assert plain.returncode == 0, plain.stderr
    assert not any(a.startswith("--raised") for a in args_of(plain))
    assert "RAISED_INJECT" not in (tmp_path / "plain/riib_defaults.txt").read_text()


def _wrapper(tmp_path, out, **env):
    """The wrapper with riib_scene.sbatch's dry-run environment (as test_riib_scene_launcher.dry_run builds it)."""
    scenes = tmp_path / "scenes"
    scenes.mkdir(exist_ok=True)
    (scenes / "aisle_rack.json").write_text(json.dumps({"views": {"quarter_eye": [1, 2, 3],
                                                                   "quarter_target": [4, 5, 6]}}))
    (tmp_path / "weights.onnx").write_bytes(b"")
    base = {"SNAP": str(ROOT), "SCENE_DIR": str(scenes), "SCENE": "aisle_rack", "BASE_SCENE": "scene.usda",
            "FORKLIFT_URDF": str(ROOT / "sim/models/dls08_measured/forklift.urdf"), "VENV_PY": sys.executable,
            "ONNX": str(tmp_path / "weights.onnx"), "LEARNED_PY": sys.executable, "DRY_RUN": "1", "DRY_RUN_CHECK": "0",
            "PATH": os.environ["PATH"]}
    script = env.pop("_SCRIPT", str(WRAPPER))
    base.update(env)
    return subprocess.run(["bash", script, str(out)], env=base, capture_output=True, text=True)


@pytest.mark.parametrize("kind", ["pick_obstacle", "loaded_runner", "contacts_unreadable"])
def test_the_wrapper_passes_one_injection_with_the_format_2_record_and_names_it(tmp_path, kind):
    out = _wrapper(tmp_path, tmp_path / "w", RAISED_INJECT=kind, EXTRA_ARGS="--seed 3")
    assert out.returncode == 0, (out.stdout, out.stderr)
    args = args_of(out)
    assert contains(args, ["--raised-inject", kind]) and args.count("--raised-inject") == 1
    assert contains(args, ["--record-boundary", "--record-boundary-format", "2"])
    assert contains(args, ["--seed", "3"])
    defaults = (tmp_path / "w/riib_defaults.txt").read_text()
    assert f"RAISED_INJECT={kind} RAISED_INJECT_FROM=raised_inject.sbatch" in defaults
    assert "VIDEO=off" in defaults


def test_the_variable_counts_only_when_the_snapshot_wrapper_itself_sources_the_launcher(tmp_path):
    """Codex A2b-2 r3 P2-1: a caller's variable, or another file sourcing the launcher (an edited copy of the wrapper
    included), is refused; only the snapshot's wrapper, byte for byte."""
    copy = tmp_path / "raised_inject.sbatch"
    copy.write_text(WRAPPER.read_text().replace("set -u\n", "set -u\n# edited\n", 1))
    out = _wrapper(tmp_path, tmp_path / "w", RAISED_INJECT="pick_obstacle", _SCRIPT=str(copy))
    assert out.returncode == 2 and "counts only under" in out.stdout, (out.stdout, out.stderr)
    other = tmp_path / "other.sh"
    other.write_text('export RIIB_RAISED_INJECT=pick_obstacle\nsource "$SNAP/deploy/riibotics/riib_scene.sbatch" "$@"\n')
    out = _wrapper(tmp_path, tmp_path / "w2", _SCRIPT=str(other))
    assert out.returncode == 2 and "counts only under" in out.stdout, (out.stdout, out.stderr)


@pytest.mark.parametrize("env, why", [({}, "RAISED_INJECT="), ({"RAISED_INJECT": "tilt"}, "RAISED_INJECT="),
                                      ({"RAISED_INJECT": "far_tilt", "VIDEO": "on"}, "VIDEO=off")])
def test_the_wrapper_refuses_an_unknown_kind_and_video(tmp_path, env, why):
    out = _wrapper(tmp_path, tmp_path / "w", **env)
    assert out.returncode == 2 and why in out.stdout


def _refusal(launcher):
    text = (ROOT / launcher).read_text()
    start = text.index("for ri_w in")
    return text[start:text.index("done\n", start) + 5]


@pytest.mark.parametrize("launcher", ["deploy/console/isaac_live.sbatch", "deploy/console/slam_survey.sbatch"])
def test_the_console_launchers_refuse_the_injection(launcher):
    guard = _refusal(launcher) + "echo PASSED\n"
    for words in REFUSED_WORDS:
        p = subprocess.run(["bash", "-c", guard], env={"EXTRA_ARGS": words, "PATH": os.environ["PATH"]},
                           capture_output=True, text=True)
        assert p.returncode == 2 and "test only" in p.stdout, words
    for words in ("", "--seed 1", "--reloc-inject x", "--raised-x", "--r"):
        p = subprocess.run(["bash", "-c", guard], env={"EXTRA_ARGS": words, "PATH": os.environ["PATH"]},
                           capture_output=True, text=True)
        assert p.returncode == 0 and "PASSED" in p.stdout, words
