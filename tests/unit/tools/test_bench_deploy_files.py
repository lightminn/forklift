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


def test_the_tunnel_loop_reopens_ssh_runs_once_and_stops(tmp_path):
    """deploy/bench/bench_tunnel.sh with a fake ssh that drops at once: the loop opens it again, a second loop is
    refused by the lock, --stop ends it; a password comes from SSHPASS through sshpass -e, never argv."""
    import time
    fake = tmp_path / "bin"
    fake.mkdir()
    calls = tmp_path / "calls"
    for name in ("ssh", "sshpass"):
        p = fake / name
        p.write_text(f"#!/usr/bin/env bash\necho {name} \"$@\" >> {calls}\nsleep 0.2\nexit 255\n")
        p.chmod(0o755)
    env = {"PATH": f"{fake}:{os.environ['PATH']}", "HOME": str(tmp_path), "XDG_CACHE_HOME": str(tmp_path / "cache"),
           "BENCH_HOST": "bench-host", "BENCH_RETRY_S": "0.3", "SSHPASS": "x"}
    script = str(BENCH / "bench_tunnel.sh")
    loop = subprocess.Popen(["bash", script], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(1.6)
        second = subprocess.run(["bash", script], env=env, capture_output=True, text=True, timeout=5)
        assert second.returncode == 1 and "already runs" in second.stderr
    finally:
        stop = subprocess.run(["bash", script, "--stop"], env=env, capture_output=True, text=True, timeout=5)
        loop.wait(timeout=5)
    assert "stopped the tunnel loop" in stop.stdout
    lines = calls.read_text().splitlines()
    assert len(lines) >= 2 and all(line.startswith("sshpass -e ssh -N") for line in lines)
    assert all("x" not in line.split() for line in lines)  # the password never on a command line
    assert "-L 127.0.0.1:8765:127.0.0.1:8765 bench-host" in lines[0]
    log = (tmp_path / "cache" / "forklift-bench" / "tunnel.log").read_text()
    assert log.count("ssh ended") >= 2 and "stopping" in log
