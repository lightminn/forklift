"""Every way the truck's teleop console starts runs its 50 Hz loop with the start-up frozen out of the garbage collector
and what the session keeps frozen every 5 s (``freeze_startup`` then ``run(..., keep_frozen=True)``, the CLI's main).
Without them a whole collection walks everything kept since the start and lands inside a cycle: on 2026-12-22 the
drive-to-spot HIL, whose harness ran the loop bare, had generation-2 collections of 49, 68 and 89 ms on the loop thread
and the board's 100 ms DRIVE life ran out (COMMAND_TIMEOUT); the Jetson had one of 208 ms on 2026-12-07.

The launches are the ones the truck uses: the boot unit (``forklift-teleop-console.service`` runs
``teleop_console_run.sh``), the console hub's teleop child (the same script with ``CONSOLE_HUB_ARGS``) and the hub's
survey and drive-to-spot variants (``CONSOLE_HUB_TELEOP_ARGS``, from ``hub_survey.variant_args``). Each one's argument
list is the one the script really builds (an argument-printing Python in its place); the bridge's own ``main`` then
runs on it to the loop. The operating autonomy console (``real_autonomy.py``) freezes on its own path
(``freeze_gc``, tests/unit/tools/test_real_autonomy_tool.py)."""

from __future__ import annotations

import configparser
import gc
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
JETSON = REPO / "deploy" / "jetson"
sys.path[:0] = [str(REPO / "tools"), str(REPO / "tests" / "integration"), str(REPO / "tests" / "unit" / "survey")]

import teleop_bridge as tb  # noqa: E402
import hub_survey  # noqa: E402
import drive_map_fixture as fx  # noqa: E402
from test_goto_drive_hil import ZONE, write_bundle  # noqa: E402


def _survey_config(tmp_path) -> hub_survey.SurveyConfig:
    root = tmp_path / "bundles"
    root.mkdir()
    site = tmp_path / "site_record.yaml"
    site.write_bytes((REPO / "config" / "real" / "site" / "example_site_record.yaml").read_bytes())
    layout = tmp_path / "site_layout.yaml"
    layout.write_text("pallets: []\n")
    map_id = write_bundle(root / "bundle")
    cfg = hub_survey.SurveyConfig(root, site_record=site, survey_socket=str(tmp_path / "s2.sock"), site_layout=layout)
    cfg.drive_map.write_text(json.dumps(fx.bind({"format": "drive_map/1", "bundle": "bundle", "map_id": map_id,
                                                 "zone": ZONE, "start_pose": [0.34, 0.0, 0.0]}, root)))
    return cfg


def _script_argv(tmp_path, env: dict) -> list[str]:
    """The argument list ``teleop_console_run.sh`` execs, read through an argument-printing Python in its place."""
    repo = tmp_path / "repo"
    (repo / "tools").mkdir(parents=True)
    (repo / "tools" / "teleop_bridge.py").write_text("")
    out = tmp_path / "argv"
    py = tmp_path / "py"  # the real Python for the script's own -c, the printer for the bridge
    py.write_text(f"#!/usr/bin/env bash\nif [ \"$1\" = -c ]; then exec {sys.executable} \"$@\"; fi\n"
                  f"printf '%s\\0' \"$@\" > {out}\n")
    py.chmod(0o755)
    dev = tmp_path / "dev"
    dev.touch()  # an empty file of the test's own: the bridge's executor lock is per inode
    cfg = tmp_path / "cfg" / "forklift-teleop"
    cfg.mkdir(parents=True)
    (cfg / "env").write_text(f"TELEOP_REPO={repo}\nTELEOP_PY={py}\nTELEOP_DEVICE={dev}\nTELEOP_RUNS={tmp_path}/runs\n"
                             f"TELEOP_SCAN_SOCKET={tmp_path}/s.sock\n")
    r = subprocess.run(["bash", str(JETSON / "teleop_console_run.sh")],
                       env={"PATH": os.environ["PATH"], "HOME": str(tmp_path), "XDG_CONFIG_HOME": str(tmp_path / "cfg"),
                            "XDG_RUNTIME_DIR": str(tmp_path / "run"), **env},
                       capture_output=True, text=True, timeout=10)
    assert r.returncode == 0, r.stdout + r.stderr
    return out.read_bytes().decode().split("\0")[:-1]


def test_the_boot_unit_and_the_hub_both_start_the_bridge_through_the_one_script():
    unit = configparser.ConfigParser(strict=False, interpolation=None)
    unit.optionxform = str
    unit.read(JETSON / "forklift-teleop-console.service")
    assert unit["Service"]["ExecStart"] == "%h/.config/forklift-teleop/teleop_console_run.sh"
    hub = (JETSON / "console_run.sh").read_text()
    assert '--child "teleop=$scripts/forklift-teleop/teleop_console_run.sh"' in hub


@pytest.mark.parametrize("launch", ["boot", "hub", "hub_survey", "hub_explore", "hub_drive"])
def test_every_console_launch_runs_the_bridge_loop_frozen(tmp_path, monkeypatch, launch):
    hub_r, hub_w = os.pipe()
    try:
        env = {} if launch == "boot" else {"CONSOLE_HUB_ARGS": f"--handover-gate --hub-fd {hub_w}"}
        if launch in ("hub_survey", "hub_explore", "hub_drive"):
            cfg = _survey_config(tmp_path)
            variant = {"hub_survey": {"kind": "survey", "name": "room"}, "hub_drive": {"kind": "drive"},
                       "hub_explore": {"kind": "survey", "name": "room", "explore": True}}[launch]
            extra, why = hub_survey.variant_args(cfg, variant)
            assert why is None, why
            env["CONSOLE_HUB_TELEOP_ARGS"] = json.dumps(extra)
        argv = _script_argv(tmp_path, env)
        assert argv[0] == "tools/teleop_bridge.py"  # the CLI as a script: its main, nothing else
        if launch == "hub_drive":
            assert "--drive-map" in argv
        if launch in ("hub_survey", "hub_explore"):
            assert "--survey" in argv
        if launch == "hub_explore":  # the bridge starts the explorer beside itself and ends it with the session
            assert argv[argv.index("--survey-explore") + 1] == "--start-explorer"
        args = argv[1:]
        args[args.index("--port") + 1] = "0"
        seen, explorers, ports = [], [], []
        import explorer_child

        def argv_of(port, report):  # a stand-in that waits: the real one is test_explorer_child.py's
            ports.append(port)
            return [sys.executable, "-c", "import time; time.sleep(60)"]

        monkeypatch.setattr(explorer_child, "explorer_argv", argv_of)
        real_freeze, real_run = tb.freeze_startup, tb.run
        monkeypatch.setattr(tb, "freeze_startup", lambda: (seen.append("freeze"), real_freeze())[1])

        def probe(bridge, **kw):
            seen.append(("run", kw.get("keep_frozen"), gc.get_freeze_count() > 0))
            explorers.append((bridge.explorer, None if bridge.explorer is None else bridge.explorer.proc.poll()))
            return real_run(bridge, **kw)

        monkeypatch.setattr(tb, "run", probe)
        try:
            code = tb.main([*args, "--duration-s", "0.2"])
        finally:
            gc.unfreeze()  # the tests after this one in the process collect as usual
        assert code == 0
        assert seen == ["freeze", ("run", True, True)]
        ((explorer, code_then),) = explorers
        if launch == "hub_explore":  # started before the loop on the console's own port, ended with the session
            assert explorer is not None and code_then is None and ports and ports[0] > 0
            assert explorer.proc.returncode is not None and explorer.end == "console_closed"
        else:
            assert explorer is None and not ports
    finally:
        os.close(hub_r)
        os.close(hub_w)


def test_the_wall_clock_harnesses_loop_as_the_cli_does(monkeypatch):
    """The HIL harnesses (test_goto_drive_hil, test_teleop_explore_handoff) run the loop through ``cli_loop``: the
    same two steps as main, so a harness cannot again run the loop bare and see stops the truck does not have."""
    from test_teleop_bridge import cli_loop

    seen = []
    real_freeze = tb.freeze_startup
    monkeypatch.setattr(tb, "freeze_startup", lambda: (seen.append("freeze"), real_freeze())[1])
    monkeypatch.setattr(tb, "run", lambda bridge, **kw: seen.append(("run", kw.get("keep_frozen"),
                                                                     gc.get_freeze_count() > 0)) or [])
    cli_loop(object(), lambda: True)
    assert seen == ["freeze", ("run", True, True)] and gc.get_freeze_count() == 0
    for name in ("test_goto_drive_hil.py", "test_teleop_explore_handoff.py"):
        text = (REPO / "tests" / "integration" / name).read_text()
        assert "cli_loop(r.b, stop.is_set)" in text and "tb.run(" not in text, name
