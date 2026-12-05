"""deploy/jetson: the scan service's systemd --user unit and its start script (④a Task 3)."""

import configparser
import os
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
JETSON = REPO / "deploy" / "jetson"


def _unit():
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    cp.optionxform = str
    cp.read(JETSON / "forklift-scan.service")
    return cp


def test_the_unit_never_gives_up_and_starts_at_boot():
    cp = _unit()
    s = cp["Service"]
    assert s["ExecStart"] == "%h/.config/forklift-station/scan_service_run.sh"
    assert s["Restart"] == "always" and s["RestartSec"] == "3" and s["TimeoutStopSec"] == "15"
    assert cp["Unit"]["StartLimitIntervalSec"] == "0"  # the reason is in service_status.json, not a dead unit
    assert cp["Install"]["WantedBy"] == "default.target"
    assert "KillSignal" not in s  # SIGTERM: the wrapper ends the launcher and removes the container


def test_the_start_script_parses_and_runs_the_wrapper(tmp_path):
    script = JETSON / "scan_service_run.sh"
    assert os.access(script, os.X_OK)
    subprocess.run(["bash", "-n", str(script)], check=True)
    assert "tools/scan_service.py" in script.read_text() and "exec " in script.read_text()


def test_the_start_script_says_why_without_a_repository(tmp_path):
    env = {"PATH": os.environ["PATH"], "HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path / "cfg")}
    r = subprocess.run(["bash", str(JETSON / "scan_service_run.sh")], env=env, capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 2 and "tools/scan_service.py" in r.stdout


def test_the_start_script_reads_its_settings_file(tmp_path):
    cfg = tmp_path / "cfg" / "forklift-station"
    cfg.mkdir(parents=True)
    fake_repo = tmp_path / "repo"
    (fake_repo / "tools").mkdir(parents=True)
    (fake_repo / "tools" / "scan_service.py").write_text("import sys; print('ran', sys.argv[1:]); sys.exit(7)\n")
    (cfg / "env").write_text(f"SCAN_REPO={fake_repo}\nSCAN_PY={os.sys.executable}\n")
    env = {"PATH": os.environ["PATH"], "HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path / "cfg")}
    r = subprocess.run(["bash", str(JETSON / "scan_service_run.sh")], env=env, capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 7 and "ran []" in r.stdout
