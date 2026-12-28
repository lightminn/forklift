"""deploy/jetson: the teleop console's start script, the console hub's systemd --user unit and the one line that sets the
hub's start mode (lead assignment 2026-12-07; console hub plan 2026-12-10 PR-1b replaced the per-console units)."""

import configparser
import os
import json
import subprocess
import sys
from pathlib import Path

import pytest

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
    assert cp["Service"]["KillMode"] == "mixed" and int(cp["Service"]["TimeoutStopSec"]) >= 90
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


def test_the_hub_unit_stops_its_child_the_way_a_switch_does():
    cp = configparser.ConfigParser(strict=False, interpolation=None)
    cp.optionxform = str
    cp.read(JETSON / "forklift-console.service")
    assert cp["Service"]["ExecStart"] == "%h/.config/forklift-console/console_run.sh"
    assert cp["Service"]["Restart"] == "always" and cp["Install"]["WantedBy"] == "default.target"
    # SIGTERM to the hub alone; it stops the teleop child within that child's 90 s, then the unit's margin
    assert cp["Service"]["KillMode"] == "mixed" and int(cp["Service"]["TimeoutStopSec"]) > 90
    run = (JETSON / "console_run.sh").read_text()
    assert 'exec "$CONSOLE_PY"' in run and "tools/console_hub.py" in run
    assert os.access(JETSON / "console_run.sh", os.X_OK)


def test_the_backends_take_the_hubs_port_and_arguments(tmp_path):
    """plan 2026-12-10-console-hub PR-1b: the start scripts serve the hub's loopback port and pass its gate and fd."""
    for script, port_var in ((JETSON / "teleop_console_run.sh", "TELEOP_PORT"),
                             (REPO / "deploy" / "bench" / "bench_console_run.sh", "BENCH_PORT")):
        text = script.read_text()
        assert f'{port_var}="${{CONSOLE_HUB_PORT:-${{{port_var}:-8765}}}}"' in text
        assert 'read -r -a hub_args <<< "${CONSOLE_HUB_ARGS:-}"' in text and '"${hub_args[@]}"' in text
        # the hub's page, absolute and one argument (console hub PR-2, Codex r2 P2-3)
        assert '--web-root "$CONSOLE_HUB_WEB_ROOT"' in text


def test_the_switch_installs_the_hub_sets_its_start_mode_and_stops_the_old_units(tmp_path):
    fake, calls = _fake_systemctl(tmp_path)
    env = _env(tmp_path, PATH=f"{fake}:{os.environ['PATH']}")
    script = JETSON / "console_mode.sh"
    assert os.access(script, os.X_OK)
    env_file = tmp_path / "cfg" / "forklift-console" / "env"
    env_file.parent.mkdir(parents=True)
    env_file.write_text("CONSOLE_PORT=8765\nCONSOLE_MODE=bench\n")
    r = subprocess.run(["bash", str(script), "teleop"], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    cfg = tmp_path / ".config"
    for rel, src in (("forklift-console/console_run.sh", JETSON / "console_run.sh"),
                     ("forklift-teleop/teleop_console_run.sh", JETSON / "teleop_console_run.sh"),
                     ("forklift-bench/bench_console_run.sh", REPO / "deploy" / "bench" / "bench_console_run.sh"),
                     ("forklift-operating/operating_console_run.sh", JETSON / "operating_console_run.sh")):
        assert (cfg / rel).read_bytes() == src.read_bytes() and os.access(cfg / rel, os.X_OK)
    unit = tmp_path / "cfg" / "systemd" / "user" / "forklift-console.service"
    assert unit.read_bytes() == (JETSON / "forklift-console.service").read_bytes()
    assert env_file.read_text() == "CONSOLE_PORT=8765\nCONSOLE_MODE=teleop\n"  # the other lines kept
    lines = calls.read_text().splitlines()
    stops = [lines.index(f"--user disable --now {u}") for u in ("forklift-teleop-console", "forklift-bench-console")]
    restart = lines.index("--user restart forklift-console")
    assert lines.index("--user daemon-reload") < min(stops) and max(stops) < restart  # the board let go first
    assert "--user enable forklift-console" in lines


def test_install_puts_the_start_scripts_there_and_stops_or_starts_nothing(tmp_path):
    """jetson_sync.sh's step: on 2026-12-28 the truck had the new code and still ran 12-22's operating_console_run.sh."""
    fake, calls = _fake_systemctl(tmp_path)
    env = _env(tmp_path, PATH=f"{fake}:{os.environ['PATH']}")
    old = tmp_path / ".config" / "forklift-operating" / "operating_console_run.sh"
    old.parent.mkdir(parents=True)
    old.write_text("#!/usr/bin/env bash\necho old\n")
    env_file = tmp_path / "cfg" / "forklift-console" / "env"
    env_file.parent.mkdir(parents=True)
    env_file.write_text("CONSOLE_MODE=bench\n")
    r = subprocess.run(["bash", str(JETSON / "console_mode.sh"), "install"], env=env, capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    assert old.read_bytes() == (JETSON / "operating_console_run.sh").read_bytes() and os.access(old, os.X_OK)
    said = next(line for line in r.stdout.splitlines() if line.startswith("changed: "))
    assert "operating_console_run.sh" in said.split()
    assert env_file.read_text() == "CONSOLE_MODE=bench\n"
    assert calls.read_text().splitlines() == ["--user daemon-reload"]
    again = subprocess.run(["bash", str(JETSON / "console_mode.sh"), "install"], env=env, capture_output=True, text=True,
                           timeout=10)
    assert again.returncode == 0 and "changed:" not in again.stdout


@pytest.mark.parametrize("hub,rc,said", [(True, 0, "installed"), (True, 1, "FAIL"), (False, 0, "")])
def test_the_sync_installs_the_start_scripts_where_the_hub_is(tmp_path, hub, rc, said):
    """Its own lines, run on this machine in place of the truck."""
    text = (REPO / "tools" / "hwday" / "jetson_sync.sh").read_text()
    step = text[text.index("# the start scripts the hub runs"):text.index("dumps=")]
    home = tmp_path / "home"
    (home / "forklift" / "deploy" / "jetson").mkdir(parents=True)
    (home / "forklift" / "deploy" / "jetson" / "console_mode.sh").write_text(f"echo installed $1; exit {rc}\n")
    if hub:
        (home / ".config" / "forklift-console").mkdir(parents=True)
        (home / ".config" / "forklift-console" / "console_run.sh").write_text("")
    r = subprocess.run(["bash", "-c", "set -euo pipefail\nfails=()\njssh() { bash -c \"$1\"; }\n" + step
                        + "\necho n=${#fails[@]}"], env={**os.environ, "HOME": str(home)}, capture_output=True,
                       text=True, timeout=10)
    assert r.returncode == 0, r.stderr
    assert said in r.stdout + r.stderr and f"n={rc}" in r.stdout
    assert ("installed install" in r.stdout) == hub


def test_the_switch_starts_nothing_when_an_old_unit_cannot_be_stopped(tmp_path):
    """Codex teleop r1 P2-2: a known unit that does not stop keeps the board; the switch fails instead of starting the
    hub into a start-limit loop. A unit systemd does not know is nothing to stop."""
    fake, calls = _fake_systemctl(tmp_path)
    (fake / "systemctl").write_text(f"#!/usr/bin/env bash\necho \"$*\" >> {calls}\n"
                                    "case \"$*\" in *disable*) exit 1 ;; esac\n")
    env = _env(tmp_path, PATH=f"{fake}:{os.environ['PATH']}")
    r = subprocess.run(["bash", str(JETSON / "console_mode.sh"), "bench"], env=env, capture_output=True, text=True,
                       timeout=10)
    assert r.returncode == 1 and "could not be stopped" in r.stderr
    assert not any(("enable" in x and "disable" not in x) or "restart" in x for x in calls.read_text().splitlines())
    calls.unlink()
    (fake / "systemctl").write_text(f"#!/usr/bin/env bash\necho \"$*\" >> {calls}\n"
                                    "case \"$*\" in *\" cat \"*) exit 1 ;; esac\n")
    r = subprocess.run(["bash", str(JETSON / "console_mode.sh"), "bench"], env=env, capture_output=True, text=True,
                       timeout=10)
    lines = calls.read_text().splitlines()
    assert r.returncode == 0 and "--user restart forklift-console" in lines
    assert not any(x.startswith("--user disable") for x in lines)


def test_the_switch_status_and_its_refusals(tmp_path):
    fake, calls = _fake_systemctl(tmp_path)
    env = _env(tmp_path, PATH=f"{fake}:{os.environ['PATH']}")
    script = str(JETSON / "console_mode.sh")
    r = subprocess.run(["bash", script, "off"], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    r = subprocess.run(["bash", script, "status"], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0 and "forklift-console" in r.stdout and "start mode: off" in r.stdout
    r = subprocess.run(["bash", script, "operating"], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "usage" in r.stderr


# --- console hub PR-3: the operating run's start script ---------------------------------------------------------------
def _operating_rig(tmp_path, pointer=True):
    """A checkout with real_autonomy.py in place and the real package under src (the pointer is read with it); the
    Python stand-in runs ``-c`` with this interpreter, answers the scan folder and records the run's arguments."""
    import json
    import sys

    repo = tmp_path / "repo"
    (repo / "tools").mkdir(parents=True)
    (repo / "tools" / "real_autonomy.py").write_text("")
    (repo / "src").symlink_to(REPO / "src")
    out = tmp_path / "args"
    py = tmp_path / "py"
    py.write_text("#!/usr/bin/env bash\n"
                  f"if [ \"$1\" = -c ]; then exec {sys.executable} \"$@\"; fi\n"
                  "if [ \"$1\" = tools/scan_service.py ]; then echo /scan/dir; exit 0; fi\n"
                  f"printf '%s\\n' \"$PWD\" \"$PYTHONPATH\" \"$OPENBLAS_NUM_THREADS\" \"$@\" > {out}\n")
    py.chmod(0o755)
    bundles = tmp_path / "bundles"
    bundles.mkdir()
    if pointer:
        site = {k: str(tmp_path / "survey" / f"{k}.yaml") for k in ("s10a", "site_record")}
        (bundles / "current_site.json").write_text(json.dumps({
            "kind": "current_site/1", **site, "registry": str(bundles / "site_registry.yaml"),
            "bundle_root": str(bundles), "journal": "j", "map_id": "m", "registration_id": "r",
            "s10a_sha256": "0" * 64, "site_record_sha256": "1" * 64}))
    cfg = tmp_path / "cfg" / "forklift-operating"
    cfg.mkdir(parents=True)
    runs = tmp_path / "runs"
    (cfg / "env").write_text(f"OPERATING_REPO={repo}\nOPERATING_PY={py}\nOPERATING_DEVICE=/dev/forklift-mcu\n"
                             f"OPERATING_RUNS={runs}\nSLAM_BUNDLE_ROOT={bundles}\nOPERATING_RECORD_RECOGNITION=on\n")
    return repo, out, runs, bundles, cfg / "env"


def _run_operating(tmp_path, **env):
    r_fd, w_fd = os.pipe()
    script = str(JETSON / "operating_console_run.sh")
    try:
        r = subprocess.run(["bash", script], env=_env(tmp_path, CONSOLE_HUB_PORT="8770",
                                                      CONSOLE_HUB_ARGS=f"--handover-gate --hub-fd {w_fd}", **env),
                           capture_output=True, text=True, timeout=20, pass_fds=(w_fd,))
    finally:
        os.close(w_fd)
    with os.fdopen(r_fd) as f:
        return r, f.read()


def test_the_operating_script_runs_the_registered_site_into_a_new_run_folder_with_the_hubs_arguments(tmp_path):
    assert os.access(JETSON / "operating_console_run.sh", os.X_OK)
    repo, out, runs, bundles, _ = _operating_rig(tmp_path)
    r, hub = _run_operating(tmp_path, CONSOLE_HUB_WEB_ROOT="/srv/web root")
    assert r.returncode == 0, r.stdout + r.stderr
    cwd, pypath, blas, *args = out.read_text().splitlines()
    made = [Path(args[args.index("--out-dir") + 1])]
    # the folder is named, not made: the run refuses an --out-dir that exists (a new one per run)
    assert cwd == str(repo) and pypath == str(repo / "src") and blas == "1" and runs.is_dir()
    assert made[0].parent == runs and made[0].name.startswith("run_") and not made[0].exists() and hub == ""
    w_fd = args[args.index("--hub-fd") + 1]
    assert args == ["tools/real_autonomy.py", "--c-relook", "on",  # one start covers the camera's look and the insert
                    "--run", "--client", "real", "--full-transport", "--device", "/dev/forklift-mcu",
                    "--scan-socket", "/scan/dir/scan_sdk.sock", "--s10a", str(tmp_path / "survey" / "s10a.yaml"),
                    "--site-record", str(tmp_path / "survey" / "site_record.yaml"),
                    "--registry", str(bundles / "site_registry.yaml"), "--bundle-root", str(bundles),
                    "--imu-device", "d435i", "--out-dir", str(made[0]), "--port", "8770", "--record-recognition",
                    "--handover-gate", "--hub-fd", w_fd, "--web-root", "/srv/web root"]
    assert "--slam-bridge" not in args  # the run starts its own bridge


def test_the_operating_script_says_a_missing_site_on_the_hubs_fd(tmp_path):
    from forklift_core.live.handover_gate import read_end_reason

    _operating_rig(tmp_path, pointer=False)
    r, hub = _run_operating(tmp_path)
    why = read_end_reason(hub)
    assert r.returncode == 2 and why and why[0].startswith("no_current_site: no readable pointer"), (r.stdout, hub)
    _, _, _, _, env_file = _operating_rig(tmp_path / "b")
    env_file.write_text(env_file.read_text().replace("SLAM_BUNDLE_ROOT=", "#"))
    r, hub = _run_operating(tmp_path / "b")
    assert r.returncode == 2 and read_end_reason(hub)[0].startswith("SLAM_BUNDLE_ROOT unset"), r.stdout
    # the teleop console's value is the one site for both
    teleop_env = tmp_path / "b" / "cfg" / "forklift-teleop" / "env"
    teleop_env.parent.mkdir(parents=True)
    teleop_env.write_text(f"TELEOP_PORT=1\nSLAM_BUNDLE_ROOT={tmp_path / 'b' / 'bundles'}\n")
    r, hub = _run_operating(tmp_path / "b")
    assert r.returncode == 0 and hub == "", r.stdout + hub


def test_the_operating_run_is_a_hub_child_and_never_a_start_mode():
    run = (JETSON / "console_run.sh").read_text()
    assert '--child "operating=$scripts/forklift-operating/operating_console_run.sh"' in run
    assert "teleop|bench|off) ;;" in run  # CONSOLE_MODE=operating is refused at the hub's start


def test_the_operating_script_opens_the_hubs_board_and_refuses_a_pointer_from_another_root(tmp_path):
    """Codex PR-3 r1 P2-1/P2-2: the board the hub waited on, and a pointer naming this root and its registry only."""
    import json

    from forklift_core.live.handover_gate import read_end_reason

    _, out, _, bundles, _ = _operating_rig(tmp_path)
    env_file = tmp_path / "cfg" / "forklift-operating" / "env"
    env_file.write_text(env_file.read_text() + "OPERATING_EXTRA='--device /dev/other --bundle-root /x --registry /y'\n")
    r, _ = _run_operating(tmp_path, CONSOLE_HUB_DEVICE="/dev/hub-board")
    assert r.returncode == 0, r.stdout
    args = out.read_text().splitlines()[3:]
    last = {k: args[len(args) - 1 - args[::-1].index(k) + 1] for k in ("--device", "--bundle-root", "--registry")}
    # the extra arguments come first: argparse keeps the last, the hub's board and the pointer's paths
    assert last == {"--device": "/dev/hub-board", "--bundle-root": str(bundles),
                    "--registry": str(bundles / "site_registry.yaml")}, args
    ptr = json.loads((bundles / "current_site.json").read_text())
    other = tmp_path / "other"
    other.mkdir()
    (bundles / "current_site.json").write_text(json.dumps({**ptr, "bundle_root": str(other),
                                                           "registry": str(other / "site_registry.yaml")}))
    r, hub = _run_operating(tmp_path)
    assert r.returncode == 2 and read_end_reason(hub)[0].startswith("pointer_paths"), (r.stdout, hub)


def test_the_operating_script_refuses_extra_arguments_that_serve_the_page_itself(tmp_path):
    """Codex PR-3 r3 P2-1: the hub serves the page and judges the lease; the run never opens its own LAN console."""
    from forklift_core.live.handover_gate import read_end_reason

    _, _, _, _, env_file = _operating_rig(tmp_path)
    env_file.write_text(env_file.read_text() + "OPERATING_EXTRA='--console-lan --console-origin-host 10.0.0.2'\n")
    r, hub = _run_operating(tmp_path)
    assert r.returncode == 2 and read_end_reason(hub)[0].startswith("OPERATING_EXTRA may not set --console-lan"), r.stdout


def test_the_operating_script_runs_s10_when_asked_and_refuses_another_mode(tmp_path):
    _, out, _, _, env_file = _operating_rig(tmp_path)
    env_file.write_text(env_file.read_text() + "OPERATING_MODE=s10\n")
    r, _ = _run_operating(tmp_path)
    args = out.read_text().splitlines()[3:]
    assert r.returncode == 0 and "--stop-at-lift" in args and "--full-transport" not in args, r.stdout
    env_file.write_text(env_file.read_text() + "OPERATING_MODE=fast\n")
    r, _ = _run_operating(tmp_path)
    assert r.returncode == 2 and "OPERATING_MODE must be full or s10" in r.stdout


def _run_console(tmp_path, **env_over):
    """console_run.sh with a fake Python that prints its arguments, one per line."""
    repo = tmp_path / "repo"
    (repo / "tools").mkdir(parents=True, exist_ok=True)
    (repo / "tools" / "console_hub.py").write_text("")
    py = tmp_path / "py"
    py.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n')
    py.chmod(0o755)
    env = _env(tmp_path, CONSOLE_REPO=str(repo), CONSOLE_PY=str(py), **env_over)
    r = subprocess.run(["bash", str(JETSON / "console_run.sh")], env=env, capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    return r.stdout.splitlines()


def test_the_hub_runs_with_flashing_on_unless_the_state_dir_is_emptied(tmp_path):
    """plan 2026-12-10-console-hub 7 (③a-2): the hub keeps its flash job under ~/.local/state/forklift-hub."""
    args = _run_console(tmp_path)
    home = _env(tmp_path)["HOME"]
    i = args.index("--state-dir")
    assert args[i + 1] == f"{home}/.local/state/forklift-hub"
    assert args[args.index("--firmware-root") + 1] == f"{home}/hwday/firmware"
    off = _run_console(tmp_path, CONSOLE_STATE_DIR="")
    assert "--state-dir" not in off and "--firmware-root" not in off


def test_the_start_script_appends_the_hubs_teleop_variant_as_one_argument_each(tmp_path):
    """Drive to a spot PR-E: the survey / drive variant comes as one JSON list (a path with a space stays one
    argument; Codex E r1 P2-8), after every other argument; a list that does not read starts nothing."""
    repo, _py, _out, dev = _fake_repo(tmp_path)
    out = tmp_path / "argv"
    py = tmp_path / "py2"  # the real Python for the script's own -c, the argument printer for the bridge
    py.write_text(f"#!/usr/bin/env bash\nif [ \"$1\" = -c ]; then exec {sys.executable} \"$@\"; fi\n"
                  f"printf '%s\\0' \"$@\" > {out}\n")
    py.chmod(0o755)
    cfg = tmp_path / "cfg" / "forklift-teleop"
    cfg.mkdir(parents=True)
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS={tmp_path}/runs\n"
                             "TELEOP_SCAN_SOCKET=none\nTELEOP_MIN_FREE_GB=999999999\n")
    variant = ["--drive-map", "/b r/drive_map.json", "--bundle-root", "/b r"]
    script = str(JETSON / "teleop_console_run.sh")
    r = subprocess.run(["bash", script], env=_env(tmp_path, CONSOLE_HUB_TELEOP_ARGS=json.dumps(variant),
                                                  CONSOLE_HUB_ARGS="--handover-gate --hub-fd 9"),
                       capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    argv = out.read_bytes().decode().split("\0")[:-1]
    assert argv[-7:] == ["--handover-gate", "--hub-fd", "9", *variant]
    r = subprocess.run(["bash", script], env=_env(tmp_path, CONSOLE_HUB_TELEOP_ARGS="[not json"),
                       capture_output=True, text=True, timeout=10)
    assert r.returncode == 2 and "did not read" in r.stdout


def test_the_hub_gets_the_survey_settings_only_with_a_bundle_root(tmp_path):
    off = _run_console(tmp_path)
    assert "--bundle-root" not in off and "--survey-socket" not in off
    on = _run_console(tmp_path, CONSOLE_BUNDLE_ROOT="/bundles", CONSOLE_SURVEY_SITE_RECORD="/r.yaml",
                      CONSOLE_SURVEY_SOCKET="/s2.sock", CONSOLE_SITE_LAYOUT="/l.yaml")
    for flag, value in (("--bundle-root", "/bundles"), ("--survey-site-record", "/r.yaml"),
                        ("--survey-socket", "/s2.sock"), ("--site-layout", "/l.yaml")):
        assert on[on.index(flag) + 1] == value
    via = _run_console(tmp_path, SLAM_BUNDLE_ROOT="/slam")
    assert via[via.index("--bundle-root") + 1] == "/slam"
