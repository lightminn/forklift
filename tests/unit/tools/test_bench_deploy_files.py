"""deploy/bench: the bench console's systemd --user unit and its start script (the Jetson's boot start, 2026-12-01)."""

import configparser
import os
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
BENCH = REPO / "deploy" / "bench"


def test_the_start_script_parses_and_runs_the_console_on_the_board():
    script = BENCH / "bench_console_run.sh"
    assert os.access(script, os.X_OK)
    subprocess.run(["bash", "-n", str(script)], check=True)
    text = script.read_text()
    assert "tools/bench_console.py --device" in text and "--runs-root" in text and "exec " in text
    assert 'while [ ! -e "$BENCH_DEVICE" ]' in text  # waits for the board instead of failing at boot


def test_the_start_script_says_why_without_a_tools_folder(tmp_path):
    env = {"PATH": os.environ["PATH"], "HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path / "cfg")}
    r = subprocess.run(["bash", str(BENCH / "bench_console_run.sh")], env=env, capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 2 and "no tools folder" in r.stdout


def test_the_unit_restarts_the_script_and_starts_at_boot():
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    cp.optionxform = str
    cp.read(BENCH / "forklift-bench-console.service")
    assert cp["Service"]["ExecStart"] == "%h/.config/forklift-bench/bench_console_run.sh"
    assert cp["Service"]["Restart"] == "always" and cp["Install"]["WantedBy"] == "default.target"
    assert "KillSignal" not in cp["Service"]  # SIGTERM: the console's own stop and cleanup
