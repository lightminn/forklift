"""The Jetson GPU smoke and setup steps (plan docs/plans/2026-12-07-read-frame-speed.md 12): memory and library
parsing, an import failure reported as exit 2 with one JSON line, and the shell steps' usage and syntax."""

import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
_spec = importlib.util.spec_from_file_location("gpu_smoke", REPO / "tools" / "hwday" / "gpu_smoke.py")
gs = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(gs)
_spec2 = importlib.util.spec_from_file_location("gpu_wheels_check", REPO / "tools" / "hwday" / "gpu_wheels_check.py")
gw = importlib.util.module_from_spec(_spec2)
_spec2.loader.exec_module(gw)

MEMINFO = "MemTotal:        7999999 kB\nMemFree:          100000 kB\nMemAvailable:    2097152 kB\n"
MAPS = """\
ffff8000-ffff9000 r-xp 00000000 103:02 1 /usr/lib/aarch64-linux-gnu/nvidia/libcuda.so.1.1
ffff9000-ffffa000 r-xp 00000000 103:02 2 /home/z/forklift/.venv/lib/python3.12/site-packages/nvidia/cu13/lib/libnvrtc.so.13
ffffa000-ffffb000 r-xp 00000000 103:02 2 /home/z/forklift/.venv/lib/python3.12/site-packages/nvidia/cu13/lib/libnvrtc.so.13
ffffb000-ffffc000 r-xp 00000000 103:02 3 /usr/lib/aarch64-linux-gnu/libm.so.6
ffffc000-ffffd000 rw-p 00000000 00:00 0 [heap]
"""


def test_mem_available_reads_the_meminfo_line_in_mib():
    assert gs.mem_available_mib(MEMINFO) == 2048.0
    with pytest.raises(ValueError):
        gs.mem_available_mib("MemTotal: 1 kB\n")


def test_loaded_libs_lists_each_cuda_library_once():
    assert gs.loaded_libs(MAPS) == ["/home/z/forklift/.venv/lib/python3.12/site-packages/nvidia/cu13/lib/libnvrtc.so.13",
                                    "/usr/lib/aarch64-linux-gnu/nvidia/libcuda.so.1.1"]


def test_an_import_failure_is_exit_2_with_one_json_line():
    # as a script: the spawned children re-import it as __main__, as on the Jetson
    r = subprocess.run([sys.executable, str(REPO / "tools" / "hwday" / "gpu_smoke.py"), "--procs", "1", "--module",
                        "no_such_module_fk_smoke", "--timeout-s", "60"], capture_output=True, text=True, timeout=90)
    lines = r.stdout.strip().splitlines()
    assert r.returncode == 2 and len(lines) == 1, r.stderr
    out = json.loads(lines[0])
    assert out["exit"] == 2 and out["procs"] == 1
    assert out["children"][0]["stage"] == "import" and "ModuleNotFoundError" in out["children"][0]["error"]


def _smoke(*args, env_path=None, timeout=90):
    import os

    env = dict(os.environ)
    if env_path is not None:
        env["PYTHONPATH"] = str(env_path)
    r = subprocess.run([sys.executable, str(REPO / "tools" / "hwday" / "gpu_smoke.py"), *args], capture_output=True,
                       text=True, timeout=timeout, env=env)
    lines = r.stdout.strip().splitlines()
    assert len(lines) == 1, r.stderr
    return r.returncode, json.loads(lines[0])


def test_a_failure_after_import_is_exit_1_and_every_child_was_sampled_alive():
    code, out = _smoke("--procs", "2", "--module", "json", "--timeout-s", "60")  # json has no .cuda
    assert code == 1 and out["reports"] == 2 and out["alive_at_sample"] == 2
    assert {c["stage"] for c in out["children"]} == {"cuda"}


def test_a_child_that_never_reports_is_exit_3_with_the_reports_that_came(tmp_path):
    (tmp_path / "slow_fk_smoke.py").write_text("import time\ntime.sleep(30)\n")
    code, out = _smoke("--procs", "1", "--module", "slow_fk_smoke", "--timeout-s", "2", env_path=tmp_path)
    assert code == 3 and out["timed_out"] and out["reports"] == 0 and out["per_process_mib"] is None


def test_procs_below_one_is_refused():
    with pytest.raises(SystemExit):
        gs.main(["--procs", "0"])


@pytest.mark.parametrize("script", ["gpu_setup.sh", "jetson_gpu.sh"])
def test_the_shell_steps_parse_and_refuse_an_unknown_step(script):
    path = REPO / "tools" / "hwday" / script
    assert subprocess.run(["bash", "-n", str(path)], capture_output=True).returncode == 0
    if script == "gpu_setup.sh":  # the launcher sources jetson_lib.sh, which needs the Jetson password first
        r = subprocess.run(["bash", str(path), "nope"], capture_output=True, text=True, cwd=REPO,
                           env={"PATH": "/usr/bin:/bin", "HOME": "/nonexistent", "FORKLIFT_DIR": str(REPO)})
        assert r.returncode == 2 and "usage" in r.stderr


PINNED = dict(gw.PINS)


def test_the_wheels_check_passes_on_the_pins_and_a_clean_pip_check():
    assert gw.problems("No broken requirements found.\n", PINNED) == []


def test_other_packages_lines_are_shown_but_do_not_fail():
    text = ("torch 2.9.0 requires nvidia-cuda-cupti, which is not installed.\n"
            "jetson-stats 4.3.2 is not supported on this platform\n")
    assert gw.problems(text, PINNED) == []


def test_a_line_naming_a_gpu_wheel_fails_on_stdout_or_stderr():
    assert gw.problems("cupy-cuda13x 14.2.0 has requirement numpy<2.6,>=2.0, but you have numpy 2.7.0.\n", PINNED)
    assert gw.problems("somepkg 1.0 requires cuda_pathfinder, which is not installed.\n", PINNED)
    # pip writes an unreadable package's metadata error to stderr (Codex GPU r3 P2)
    assert gw.problems("torch 2.9.0 requires nvidia-cuda-cupti, which is not installed.\n\n"
                       "Error parsing dependencies of cupy-cuda13x: Invalid version\n", PINNED)


def test_a_missing_or_other_version_wheel_fails():
    assert gw.problems("", {**PINNED, "nvidia-cuda-nvrtc": None}) == ["nvidia-cuda-nvrtc not installed"]
    assert gw.problems("", {**PINNED, "cupy-cuda13x": "14.1.0"}) == ["cupy-cuda13x 14.1.0, pinned 14.2.0"]
