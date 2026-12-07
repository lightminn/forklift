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
