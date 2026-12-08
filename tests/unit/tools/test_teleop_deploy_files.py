"""deploy/jetson: the teleop console's systemd --user unit, its start script and the one-line switch between it and the
bench console (lead assignment 2026-12-07: start the teleop console at boot the way forklift-bench-console.service
starts the bench console)."""

import configparser
import os
import subprocess
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
JETSON = REPO / "deploy" / "jetson"


def _env(tmp_path, **more):
    return {"PATH": os.environ["PATH"], "HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path / "cfg"),
            "XDG_RUNTIME_DIR": str(tmp_path / "run"), **more}


def test_the_unit_restarts_the_script_and_starts_at_boot():
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    cp.optionxform = str
    cp.read(JETSON / "forklift-teleop-console.service")
    assert cp["Service"]["ExecStart"] == "%h/.config/forklift-teleop/teleop_console_run.sh"
    assert cp["Service"]["Restart"] == "always" and cp["Install"]["WantedBy"] == "default.target"
    assert "KillSignal" not in cp["Service"]  # SIGTERM: the bridge's own DISARM and record footer
    # teleop console f-2: SIGTERM to the console alone, which disarms first and then closes its SLAM bridge child
    # (its container removed, up to 45 s) -- the script execs the console, so the unit's main process is it
    assert cp["Service"]["KillMode"] == "mixed" and int(cp["Service"]["TimeoutStopSec"]) >= 60
    assert 'exec "$TELEOP_PY"' in (JETSON / "teleop_console_run.sh").read_text()


def test_the_start_script_says_why_without_a_checkout(tmp_path):
    script = JETSON / "teleop_console_run.sh"
    assert os.access(script, os.X_OK)
    subprocess.run(["bash", "-n", str(script)], check=True)
    r = subprocess.run(["bash", str(script)], env=_env(tmp_path), capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "no tools/teleop_bridge.py" in r.stdout


def _fake_repo(tmp_path):
    repo = tmp_path / "repo"
    (repo / "tools").mkdir(parents=True)
    (repo / "tools" / "teleop_bridge.py").write_text("")
    py = tmp_path / "py"
    out = tmp_path / "args"
    py.write_text(f"#!/usr/bin/env bash\necho \"$PWD|$PYTHONPATH|$*\" > {out}\n")
    py.chmod(0o755)
    dev = tmp_path / "dev"
    dev.write_text("")
    return repo, py, out, dev


def test_the_start_script_runs_the_bridge_with_no_statement_flags_a_record_and_the_scan_socket(tmp_path):
    repo, py, out, dev = _fake_repo(tmp_path)
    cfg = tmp_path / "cfg" / "forklift-teleop"
    cfg.mkdir(parents=True)
    runs = tmp_path / "runs"
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS={runs}\n"
                             "TELEOP_PORT=8799\nTELEOP_MIN_FREE_GB=0\n")
    script = str(JETSON / "teleop_console_run.sh")
    r = subprocess.run(["bash", script], env=_env(tmp_path), capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    cwd, pypath, args = out.read_text().strip().split("|")
    made = list(runs.iterdir())
    assert cwd == str(repo) and pypath == str(repo / "src") and len(made) == 1
    sock = tmp_path / "run" / "forklift" / "scan.sock"
    assert args == (f"tools/teleop_bridge.py --device {dev} --port 8799 --record {made[0]}/teleop.jsonl "
                    f"--rotate-s 28800 --record-min-free-gb 0 --scan-socket {sock}")
    for flag in ("--empty-forks", "--forks-clear", "--lift-low", "--no-open-recovery"):
        assert flag not in args
    # no lidar asked for, extra arguments passed on
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS={runs}\n"
                             "TELEOP_SCAN_SOCKET=none\nTELEOP_EXTRA='--no-degrade --duty-cap 0.2'\n"
                             "TELEOP_MIN_FREE_GB=0\nTELEOP_ROTATE_S=600\n")
    r = subprocess.run(["bash", script], env=_env(tmp_path), capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    args = out.read_text().strip().split("|")[2]
    second = [p for p in runs.iterdir() if p != made[0]]
    assert len(second) == 1  # every start its own folder (a record path is never reused)
    assert args == (f"tools/teleop_bridge.py --device {dev} --port 8765 --record {second[0]}/teleop.jsonl "
                    "--rotate-s 600 --record-min-free-gb 0 --no-degrade --duty-cap 0.2")
    # Codex teleop r1 P2-3: below the free-space floor the session runs without a record (nothing deleted)
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS={runs}\n"
                             "TELEOP_SCAN_SOCKET=none\nTELEOP_MIN_FREE_GB=999999999\n")
    r = subprocess.run(["bash", script], env=_env(tmp_path), capture_output=True, text=True, timeout=10)
    assert r.returncode == 0 and "runs without a record" in r.stdout
    assert out.read_text().strip().split("|")[2] == f"tools/teleop_bridge.py --device {dev} --port 8765"
    assert len(list(runs.iterdir())) == 2
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS={runs}\n"
                             "TELEOP_ROTATE_S=8h\n")
    r = subprocess.run(["bash", script], env=_env(tmp_path), capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "whole numbers" in r.stdout
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS={runs}\n"
                             "TELEOP_ROTATE_S=0\n")  # Codex r2 P3: a zero rotation would restart in a loop
    r = subprocess.run(["bash", script], env=_env(tmp_path), capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "above 0" in r.stdout
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS=rel/runs\n")
    r = subprocess.run(["bash", script], env=_env(tmp_path), capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "absolute" in r.stdout


def _fake_systemctl(tmp_path):
    fake = tmp_path / "bin"
    fake.mkdir()
    calls = tmp_path / "calls"
    (fake / "systemctl").write_text(f"#!/usr/bin/env bash\necho \"$*\" >> {calls}\n"
                                    "case \"$*\" in *is-active*) echo active ;; *is-enabled*) echo enabled ;; esac\n")
    (fake / "systemctl").chmod(0o755)
    return fake, calls


def test_the_switch_installs_and_starts_the_teleop_console_and_stops_the_bench_one(tmp_path):
    fake, calls = _fake_systemctl(tmp_path)
    env = _env(tmp_path, PATH=f"{fake}:{os.environ['PATH']}")
    script = JETSON / "console_mode.sh"
    assert os.access(script, os.X_OK)
    r = subprocess.run(["bash", str(script), "teleop"], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    # the start script where the unit's %h/.config names it, the unit where systemd --user reads units (Codex r1 P3)
    run_sh = tmp_path / ".config" / "forklift-teleop" / "teleop_console_run.sh"
    unit = tmp_path / "cfg" / "systemd" / "user" / "forklift-teleop-console.service"
    assert run_sh.read_bytes() == (JETSON / "teleop_console_run.sh").read_bytes() and os.access(run_sh, os.X_OK)
    assert unit.read_bytes() == (JETSON / "forklift-teleop-console.service").read_bytes()
    lines = calls.read_text().splitlines()
    stop = lines.index("--user disable --now forklift-bench-console")
    start = lines.index("--user enable --now forklift-teleop-console")
    assert lines.index("--user daemon-reload") < stop < start  # the board is let go before the teleop console opens it


def test_the_switch_starts_nothing_when_the_other_console_cannot_be_stopped(tmp_path):
    """Codex teleop r1 P2-2: a known unit that does not stop keeps the board; the switch fails instead of starting a
    second console into a start-limit loop. A unit systemd does not know is nothing to stop."""
    fake, calls = _fake_systemctl(tmp_path)
    (fake / "systemctl").write_text(f"#!/usr/bin/env bash\necho \"$*\" >> {calls}\n"
                                    "case \"$*\" in *disable*) exit 1 ;; esac\n")
    env = _env(tmp_path, PATH=f"{fake}:{os.environ['PATH']}")
    r = subprocess.run(["bash", str(JETSON / "console_mode.sh"), "teleop"], env=env, capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 1 and "could not be stopped" in r.stderr
    assert not any("enable" in x and "disable" not in x for x in calls.read_text().splitlines())
    calls.unlink()
    (fake / "systemctl").write_text(f"#!/usr/bin/env bash\necho \"$*\" >> {calls}\n"
                                    "case \"$*\" in *\" cat \"*) exit 1 ;; esac\n")
    r = subprocess.run(["bash", str(JETSON / "console_mode.sh"), "teleop"], env=env, capture_output=True, text=True,
                       timeout=10)
    lines = calls.read_text().splitlines()
    assert r.returncode == 0 and "--user enable --now forklift-teleop-console" in lines
    assert not any(x.startswith("--user disable") for x in lines)


def test_the_switch_back_to_the_bench_console_and_its_refusals(tmp_path):
    fake, calls = _fake_systemctl(tmp_path)
    env = _env(tmp_path, PATH=f"{fake}:{os.environ['PATH']}")
    script = str(JETSON / "console_mode.sh")
    r = subprocess.run(["bash", script, "bench"], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    lines = calls.read_text().splitlines()
    assert lines.index("--user disable --now forklift-teleop-console") < lines.index(
        "--user enable --now forklift-bench-console")
    bench_unit = tmp_path / "cfg" / "systemd" / "user" / "forklift-bench-console.service"
    assert bench_unit.read_bytes() == (REPO / "deploy" / "bench" / "forklift-bench-console.service").read_bytes()
    assert (tmp_path / ".config" / "forklift-bench" / "bench_console_run.sh").is_file()
    r = subprocess.run(["bash", script, "status"], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0 and "forklift-teleop-console" in r.stdout and "forklift-bench-console" in r.stdout
    r = subprocess.run(["bash", script], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "usage" in r.stderr
