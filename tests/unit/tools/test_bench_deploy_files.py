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
    refused by the lock, --stop ends it; the password comes from SSHPASS through sshpass -e, never argv or the log."""
    import time
    fake = tmp_path / "bin"
    fake.mkdir()
    calls = tmp_path / "calls"
    (fake / "ssh").write_text(f"#!/usr/bin/env bash\necho ssh \"$@\" >> {calls}\nsleep 0.2\nexit 255\n")
    (fake / "sshpass").write_text(f"#!/usr/bin/env bash\necho sshpass \"$1\" >> {calls}\nshift\nexec \"$@\"\n")
    for name in ("ssh", "sshpass"):
        (fake / name).chmod(0o755)
    secret = "pw-SECRET-123"
    env = {"PATH": f"{fake}:{os.environ['PATH']}", "HOME": str(tmp_path), "XDG_CACHE_HOME": str(tmp_path / "cache"),
           "BENCH_HOST": "bench-host", "BENCH_RETRY_S": "0.3", "SSHPASS": secret}
    script = str(BENCH / "bench_tunnel.sh")
    loop = subprocess.Popen(["bash", script], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        time.sleep(1.6)
        second = subprocess.run(["bash", script], env=env, capture_output=True, text=True, timeout=5)
        assert second.returncode == 1 and "already runs" in second.stderr
    finally:
        stop = subprocess.run(["bash", script, "--stop"], env=env, capture_output=True, text=True, timeout=5)
        loop.wait(timeout=5)
    assert "stopped the tunnel loop" in stop.stdout and loop.returncode == 0
    lines = calls.read_text().splitlines()
    assert lines[0] == "sshpass -e" and any(line.startswith("ssh -N") for line in lines)
    ssh_line = next(line for line in lines if line.startswith("ssh -N"))
    assert "-L 127.0.0.1:8765:127.0.0.1:8765" in ssh_line and ssh_line.endswith("bench-host")
    assert "ControlPath=none" in ssh_line and "ForkAfterAuthentication=no" in ssh_line
    log = (tmp_path / "cache" / "forklift-bench" / "tunnel.log").read_text()
    assert log.count("ssh start") >= 2 and log.count("ssh ended") >= 2 and "stopping" in log
    assert secret not in calls.read_text() and secret not in log


def test_stop_never_signals_a_process_that_is_not_the_loop(tmp_path):
    """Codex tunnel r1 P1: a pid file left by a crash may name another process now."""
    other = subprocess.Popen(["sleep", "30"])
    try:
        state = tmp_path / "cache" / "forklift-bench"
        state.mkdir(parents=True)
        (state / "tunnel.pid").write_text(f"{other.pid}\n")
        env = {"PATH": os.environ["PATH"], "HOME": str(tmp_path), "XDG_CACHE_HOME": str(tmp_path / "cache")}
        r = subprocess.run(["bash", str(BENCH / "bench_tunnel.sh"), "--stop"], env=env, capture_output=True,
                           text=True, timeout=5)
        assert "no tunnel loop running" in r.stdout and other.poll() is None
        (state / "tunnel.pid").write_text("not-a-pid\n")
        r = subprocess.run(["bash", str(BENCH / "bench_tunnel.sh"), "--stop"], env=env, capture_output=True,
                           text=True, timeout=5)
        assert "no tunnel loop running" in r.stdout
    finally:
        other.kill()
        other.wait()

def test_the_start_script_waits_for_the_port_then_runs_the_console_with_the_settings(tmp_path):
    """The success path with a fake Python: the env file's settings reach the console's arguments, the runs folder is
    made, and a relative runs path or a broken env file is refused."""
    tools = tmp_path / "tools_folder"
    (tools / "tools").mkdir(parents=True)
    (tools / "tools" / "bench_console.py").write_text("")
    (tools / "SYNCED_FROM").write_text("abc12345\n")
    py = tmp_path / "py"
    out = tmp_path / "args"
    py.write_text(f"#!/usr/bin/env bash\necho \"$PWD|$PYTHONPATH|$*\" > {out}\n")
    py.chmod(0o755)
    dev = tmp_path / "dev"
    dev.write_text("")
    cfg = tmp_path / "cfg" / "forklift-bench"
    cfg.mkdir(parents=True)
    runs = tmp_path / "runs"
    (cfg / "env").write_text(f"BENCH_TOOLS={tools}\nBENCH_PY={py}\nBENCH_DEVICE={dev}\nBENCH_RUNS={runs}\n"
                             "BENCH_PORT=8799\n")
    env = {"PATH": os.environ["PATH"], "HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path / "cfg")}
    script = str(BENCH / "bench_console_run.sh")
    r = subprocess.run(["bash", script], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    cwd, pypath, args = out.read_text().strip().split("|")
    made = list(runs.iterdir())
    assert cwd == str(tools) and pypath == str(tools / "src") and len(made) == 1
    assert args == f"tools/bench_console.py --device {dev} --runs-root {made[0]} --port 8799"
    assert "tools abc12345" in r.stdout
    (cfg / "env").write_text(f"BENCH_TOOLS={tools}\nBENCH_PY={py}\nBENCH_DEVICE={dev}\nBENCH_RUNS=relative/runs\n")
    r = subprocess.run(["bash", script], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "absolute" in r.stdout
    (cfg / "env").write_text("return 1\n")
    r = subprocess.run(["bash", script], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "did not load" in r.stdout


def test_the_unit_gives_up_on_a_start_that_keeps_failing():
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    cp.optionxform = str
    cp.read(BENCH / "forklift-bench-console.service")
    assert (cp["Unit"]["StartLimitIntervalSec"], cp["Unit"]["StartLimitBurst"]) == ("120", "10")


def test_a_console_left_running_keeps_only_the_newest_messages():
    """Codex autostart r1 P2: a service console must not grow while idle."""
    import sys
    from types import SimpleNamespace
    sys.path.insert(0, str(REPO / "tools"))
    import bench_console as bc
    holder = SimpleNamespace(messages=[], channels=SimpleNamespace(put=lambda _to, _msg: None))
    for i in range(bc.MESSAGES_KEEP * 2 + 5):
        bc.BenchConsole._put(holder, {"i": i})
    assert len(holder.messages) <= bc.MESSAGES_KEEP * 2 and holder.messages[-1] == {"i": bc.MESSAGES_KEEP * 2 + 4}
    src = (REPO / "tools" / "bench_console.py").read_text()
    assert "if self.run is None:\n            # the engine reads new STATEs only while a run is on" in src
