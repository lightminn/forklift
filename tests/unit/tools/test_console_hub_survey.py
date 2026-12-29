"""The console hub's survey -> map -> drive flow (drive-to-spot plan D7, PR-E; tools/hub_survey.py) with fake backends
(fake_hub_child.py) and a fake build (fake_survey_build.py): the teleop variants and their arguments, the build only
on a survey closed cleanly, judged by its report, the drive map written under the switch lock, and what a running
build refuses."""

from __future__ import annotations

import asyncio
import json
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from websockets.asyncio.client import connect

sys.path.insert(0, str(Path(__file__).parent))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "survey"))
import drive_map_fixture as fx  # noqa: E402
from test_console_hub import Rig, ch, run  # noqa: E402

import hub_maps  # noqa: E402
import hub_survey  # noqa: E402
import teleop_site_map  # noqa: E402

FAKE_BUILD = [sys.executable, str(Path(__file__).with_name("fake_survey_build.py"))]


def config(tmp_path, **kw) -> hub_survey.SurveyConfig:
    root = tmp_path / "bundles"
    root.mkdir(exist_ok=True)
    site = tmp_path / "site_record.yaml"
    site.write_text("kind: site_record/1\n")
    layout = tmp_path / "site_layout.yaml"
    layout.write_text("pallets: []\n")
    return hub_survey.SurveyConfig(root, **dict({"site_record": site, "survey_socket": str(tmp_path / "s2.sock"),
                                                 "site_layout": layout, "build_cmd": FAKE_BUILD, "build_stop_s": 3.0},
                                                **kw))


def bound(hub) -> dict:
    """The build the page shows ([이 지도로 이동 모드] names it)."""
    res = hub.builder.result
    return {"folder": res["folder"], "build": res["build"], "report_sha256": res["report_sha256"]}


def survey_folder(cfg, name="room_s1", ended=True) -> str:
    folder = Path(cfg.bundle_root) / name
    folder.mkdir()
    (folder / "survey.jsonl").write_text("{}\n")
    if ended:
        (folder / "ENDED").write_text("")
    return name


@pytest.fixture(autouse=True)
def ended_marker(monkeypatch):
    """The survey's clean end (the record's .ok and footer, survey_record.survey_complete) stood in by a file."""
    monkeypatch.setattr(hub_survey, "survey_complete", lambda p: {} if (Path(p).parent / "ENDED").exists() else None)


def teleop_args(hub) -> list | None:
    line = next((t for t in hub.child.tail if t.startswith("teleop args ")), None)
    raw = None if line is None else line[len("teleop args "):]
    return None if raw in (None, "None") else json.loads(raw)


async def until(cond, timeout=20.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, "timed out"
        await asyncio.sleep(0.05)


async def wait_args(hub):
    await until(lambda: hub.child is not None and any(t.startswith("teleop args ") for t in hub.child.tail))
    return teleop_args(hub)


def test_the_survey_variant_starts_the_teleop_console_with_the_hubs_site_and_one_json_list(tmp_path):
    cfg = config(tmp_path)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            ok, why = await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room"})
            assert ok, (why, r.hub.failed)
            args = await wait_args(r.hub)
            root = str(cfg.bundle_root.resolve())
            assert args == ["--survey", "room", "--site-record", str(cfg.site_record.resolve()), "--survey-socket",
                            cfg.survey_socket, "--bundle-root", root]
            st = r.hub.status()
            assert st["teleop_variant"] == {"kind": "survey", "name": "room"}
            assert st["survey"]["drive_map"] == {"ready": False, "problem": "no_drive_map"}
            ok, _ = await r.hub.switch("teleop")  # a plain request: no variant, no arguments
            assert ok and await wait_args(r.hub) is None and r.hub.status()["teleop_variant"] is None
            assert r.hub.status()["previous_variant"] == {"kind": "survey", "name": "room"}
            ok, _ = await r.hub.revert()  # the previous (mode, variant), not the plain mode
            assert ok and (await wait_args(r.hub))[:2] == ["--survey", "room"]

    run(go())


def test_the_exploring_survey_has_the_bridge_start_the_explorer_and_a_return_keeps_it(tmp_path):
    cfg = config(tmp_path)
    plain, _ = hub_survey.variant_args(cfg, {"kind": "survey", "name": "room"})
    exploring = {"kind": "survey", "name": "room", "explore": True}

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            ok, why = await r.hub.switch("teleop", teleop=dict(exploring, other=1))
            assert ok, (why, r.hub.failed)
            assert await wait_args(r.hub) == [*plain, "--survey-explore", "--start-explorer"]
            assert r.hub.status()["teleop_variant"] == exploring
            ok, _ = await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room", "explore": "no"})
            assert ok and await wait_args(r.hub) == plain  # only true asks for it
            assert r.hub.status()["previous_variant"] == exploring
            ok, _ = await r.hub.revert()
            assert ok and (await wait_args(r.hub))[-1] == "--start-explorer"

    run(go())


@pytest.mark.parametrize("to, variant, cfg_kw, why", [
    ("teleop", {"kind": "survey", "name": "_room"}, {}, "bad_survey_name"),  # the recorder's own name rule
    ("teleop", {"kind": "survey", "name": "room"}, {"site_layout": None}, "survey_not_configured"),
    ("teleop", {"kind": "drive"}, {}, "no_drive_map"),
    ("bench", {"kind": "drive"}, {}, "variant_not_teleop"),
    ("teleop", {"kind": "fly"}, {}, "unknown_variant"),
])
def test_a_variant_that_cannot_start_is_refused_and_changes_nothing(tmp_path, to, variant, cfg_kw, why):
    cfg = config(tmp_path, **cfg_kw)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            epoch = r.hub.epoch
            ok, got = await r.hub.switch(to, teleop=variant)
            assert (ok, got) == (False, why)
            assert r.hub.epoch == epoch and r.hub.mode == "off" and r.hub.variant is None

    run(go())


def test_a_survey_not_ended_is_not_built_and_its_console_keeps_running(tmp_path):
    """Codex E r1 P1-1: the console's close (SIGTERM) leaves a survey unfinished -- the folder is checked first."""
    cfg = config(tmp_path)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle,
                       env={"FAKE_SURVEY_RECORD": str(cfg.bundle_root / "room_s1" / "survey.jsonl")}) as r:
            assert (await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room"}))[0]
            folder = survey_folder(cfg, ended=False)
            await until(lambda: r.hub.child.survey_folder == folder)
            pid = r.hub.child.pid
            assert await r.hub.survey_build(folder) == (False, "survey_not_ended")
            assert r.hub.child is not None and r.hub.child.pid == pid and r.hub.mode == "teleop"
            assert await r.hub.survey_build("../etc") == (False, "bad_survey_folder")
            assert await r.hub.survey_build("other_s1") == (False, "no_survey_folder")

    run(go())


def test_a_record_closed_but_not_clean_is_built(tmp_path, monkeypatch):
    """A dropped row or a failed sync leaves the closed record without its .ok: the page said 'wait for it' for good."""
    cfg = config(tmp_path)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle,
                       env={"FAKE_SURVEY_RECORD": str(cfg.bundle_root / "room_s1" / "survey.jsonl")}) as r:
            assert (await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room"}))[0]
            folder = survey_folder(cfg, ended=False)
            await until(lambda: r.hub.child.survey_folder == folder)
            (cfg.bundle_root / folder / "survey.jsonl").write_text('{}\n{"t": "footer", "dropped": 2}\n')
            started = []
            monkeypatch.setattr(r.hub.builder, "start", started.append)
            assert await r.hub.survey_build(folder) == (True, None) and started == [folder]

    run(go())


def test_a_build_runs_after_the_console_stops_and_is_judged_by_its_report_not_its_exit_code(tmp_path, monkeypatch):
    cfg = config(tmp_path)
    log = tmp_path / "build.json"
    monkeypatch.setenv("FAKE_BUILD", "ok")
    monkeypatch.setenv("FAKE_BUILD_LOG", str(log))

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle,
                       env={"FAKE_SURVEY_RECORD": str(cfg.bundle_root / "room_s1" / "survey.jsonl")}) as r:
            assert (await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room"}))[0]
            folder = survey_folder(cfg)
            await until(lambda: r.hub.child.survey_folder == folder)
            assert await r.hub.survey_build(folder) == (True, None)
            assert r.hub.mode == "off" and r.hub.child is None
            await until(lambda: (r.hub.status()["survey"]["build"] or {}).get("state") == "done")
            b = r.hub.status()["survey"]["build"]
            assert b["exit"] == 5 and b["result"]["drivable"] and b["result"]["map_id"] == fx.MAP
            assert b["tail"] == ["first mapping", "final mapping"]
            assert (b["stage"], b["step"], b["steps"]) == ("first", 1, 4) and b["stage_started"] >= b["started"]
            seen = json.loads(log.read_text())
            assert seen["argv"] == ["all", str(cfg.bundle_root / folder), "--site-layout", str(cfg.site_layout)]
            assert seen["venv_py"] == cfg.build_python
            assert r.hub.status()["previous_variant"] == {"kind": "survey", "name": "room"}

    run(go())


@pytest.mark.parametrize("mode, refusal", [("no_map", "mapping_failed"), ("refused", "input_changed")])
def test_a_build_without_a_drivable_map_shows_its_refusal_and_writes_no_drive_map(tmp_path, monkeypatch, mode,
                                                                                    refusal):
    cfg = config(tmp_path)
    monkeypatch.setenv("FAKE_BUILD", mode)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            folder = survey_folder(cfg)
            assert await r.hub.survey_build(folder) == (True, None)
            await until(lambda: (r.hub.status()["survey"]["build"] or {}).get("state") == "done")
            res = r.hub.status()["survey"]["build"]["result"]
            assert not res["drivable"] and refusal in [x["what"] for x in res["refusals"]]
            assert (await r.hub.drive_mode(folder="room_s1", build=1, report_sha256=None))[1] == "no_drivable_build"
            assert not cfg.drive_map.exists() and r.hub.mode == "off"

    run(go())


@pytest.mark.parametrize("mode, drivable", [("env_once", True), ("env", False)])
def test_a_build_the_environment_stopped_is_run_once_more_by_itself(tmp_path, monkeypatch, mode, drivable):
    """Keep-going audit B2, B7: a container slow to start left the survey without a map until somebody pressed."""
    cfg = config(tmp_path)
    monkeypatch.setenv("FAKE_BUILD", mode)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            folder = survey_folder(cfg)
            assert await r.hub.survey_build(folder) == (True, None)
            await until(lambda: (r.hub.status()["survey"]["build"] or {}).get("state") == "done")
            b = r.hub.status()["survey"]["build"]
            assert b["result"]["drivable"] is drivable and b["tries"] == 2, b
            assert b["first_reason"] == "l4_bridge_not_started"
            assert len((cfg.bundle_root / folder / "env_seen").read_text()) == (1 if drivable else 2)  # not for good

    run(go())


def test_a_failed_build_is_made_again_from_the_same_folder(tmp_path, monkeypatch):
    """The page's [다시 만들기]: the hub takes the folder of a failed build again, however often it failed."""
    cfg = config(tmp_path)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            folder = survey_folder(cfg)
            build = lambda: r.hub.status()["survey"]["build"] or {}  # noqa: E731
            for mode, drivable in (("refused", False), ("refused", False), ("ok", True)):
                monkeypatch.setenv("FAKE_BUILD", mode)
                assert await r.hub.survey_build(folder) == (True, None)
                await until(lambda: build().get("state") == "done")
                assert build()["folder"] == folder and build()["result"]["drivable"] is drivable, build()

    run(go())


def test_the_drive_mode_writes_the_bound_drive_map_under_the_switch_and_starts_on_it(tmp_path, monkeypatch):
    cfg = config(tmp_path)
    monkeypatch.setenv("FAKE_BUILD", "ok")

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            folder = survey_folder(cfg)
            assert await r.hub.survey_build(folder) == (True, None)
            await until(lambda: (r.hub.status()["survey"]["build"] or {}).get("state") == "done")
            stale = r.hub.epoch - 1
            assert await r.hub.drive_mode(**bound(r.hub), epoch=stale) == (False, "stale_epoch")
            assert not cfg.drive_map.exists()  # a refused switch writes nothing (Codex E r1 P2-5)
            other = dict(bound(r.hub), report_sha256="0" * 64)  # not the build the page showed (Codex E r2 P2-8)
            assert await r.hub.drive_mode(**other, epoch=r.hub.epoch) == (False, "build_changed")
            ok, why = await r.hub.drive_mode(**bound(r.hub), epoch=r.hub.epoch)
            assert ok, (why, r.hub.failed)
            assert await wait_args(r.hub) == ["--drive-map", str(cfg.drive_map.resolve()), "--bundle-root",
                                              str(cfg.bundle_root.resolve())]
            st = r.hub.status()
            assert st["teleop_variant"] == {"kind": "drive"} and st["survey"]["drive_map"]["ready"]
            meta = json.loads(cfg.drive_map.read_text())
            assert meta["bundle"] == "room_s1b1" and meta["report"] == "room_s1/site_survey_b1.json"
            ok, _ = await r.hub.switch("off")
            assert ok
            ok, _ = await r.hub.switch("teleop", teleop={"kind": "drive"})  # [이동 모드] on the map already there
            assert ok and (await wait_args(r.hub))[0] == "--drive-map"

    run(go())


def test_a_running_build_refuses_switches_and_flashing_and_the_hubs_stop_ends_its_group(tmp_path, monkeypatch):
    cfg = config(tmp_path)
    monkeypatch.setenv("FAKE_BUILD", "sleep")

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            folder = survey_folder(cfg)
            assert await r.hub.survey_build(folder) == (True, None)
            await until(lambda: r.hub.builder.proc is not None)
            pid = r.hub.builder.proc.pid
            assert await r.hub.switch("teleop") == (False, "building")
            assert await r.hub.drive_mode(folder="room_s1", build=1, report_sha256="x") == (False, "building")
            assert await r.hub.survey_build(folder) == (False, "building")
            r.hub.store = object()  # flashing configured: the build refuses it before anything else is read
            assert await r.hub.flash_start("x", "0" * 64) == (False, "building")
            r.hub.store = None
            await r.hub.builder.stop()
            await until(lambda: not r.hub.builder.busy)
            assert ch.group_alive(pid) is False

    run(go())


def test_the_default_build_command_is_the_python_tool_not_the_runner_script(tmp_path):
    """Codex E r1 P1-2: real_survey_build.sh is the tool's inner runner; `all` is the Python tool's."""
    cfg = hub_survey.SurveyConfig(tmp_path, site_record=tmp_path / "r", survey_socket="s", site_layout=tmp_path / "l")
    b = hub_survey.Builder(cfg, lambda: None, read_bundle=fx.read_bundle)
    assert b.argv("room_s1") == [sys.executable, str(ch.REPO / "tools" / "real_survey_build.py"), "all",
                                 str(tmp_path / "room_s1"), "--site-layout", str(tmp_path / "l")]
    assert cfg.build_python == sys.executable


def test_the_hub_cli_turns_the_flow_on_with_a_bundle_root():
    a = ch.build_parser().parse_args(["--bundle-root", "/b", "--survey-site-record", "/r.yaml", "--survey-socket",
                                      "/s.sock", "--site-layout", "/l.yaml"])
    assert (a.bundle_root, a.survey_site_record, a.survey_socket, a.site_layout) == ("/b", "/r.yaml", "/s.sock",
                                                                                      "/l.yaml")


def test_only_the_folder_the_running_survey_records_into_is_built(tmp_path):
    """Codex E r2 P1-2, r3 P1-3: building another complete folder would close the survey under way unfinished; the
    running one is the child's own start line (the recorder takes the first free number, not the largest)."""
    cfg = config(tmp_path)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            survey_folder(cfg, "room_s1")
            survey_folder(cfg, "room_s3")
            assert (await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room"}))[0]
            await until(lambda: any(t.startswith("teleop args ") for t in r.hub.child.tail))
            assert await r.hub.survey_build("room_s3") == (False, "not_current_survey")  # no start line yet
            r.hub.env["FAKE_SURVEY_RECORD"] = str(cfg.bundle_root / "room_s2" / "survey.jsonl")
            await r.hub.switch("off")
            assert (await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room"}))[0]
            await until(lambda: r.hub.child.survey_folder == "room_s2")
            survey_folder(cfg, "room_s2", ended=False)  # the gap the recorder filled
            for other in ("room_s1", "room_s3"):
                assert await r.hub.survey_build(other) == (False, "not_current_survey")
            assert await r.hub.survey_build("room_s2") == (False, "survey_not_ended")
            assert await r.hub.survey_build("hall_s1") == (False, "no_survey_folder")
            assert r.hub.mode == "teleop" and r.hub.child is not None

    run(go())


def test_reading_the_record_does_not_hold_the_hubs_relays(tmp_path, monkeypatch):
    """Codex E r2 P1-1: the record is hashed whole (~150 MB) -- off the event loop, after the cheap checks."""
    cfg = config(tmp_path)
    folder = survey_folder(cfg)
    reads = []

    def slow(path):
        reads.append(path)
        time.sleep(1.0)
        return None  # not ended

    monkeypatch.setattr(hub_survey, "survey_complete", slow)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle) as r:
            ticks = 0

            async def ticker():
                nonlocal ticks
                for _ in range(15):
                    await asyncio.sleep(0.05)
                    ticks += 1
            t = asyncio.get_running_loop().create_task(ticker())
            await asyncio.sleep(0)  # the ticker runs first
            monkeypatch.setattr(r.hub.builder, "start", lambda f: None)
            assert await r.hub.survey_build(folder) == (True, None)  # nobody records it any more: the build ends it
            assert ticks == 15 and len(reads) == 1  # counted while the record was read (Codex E r3 P2-9)
            await t
            assert await r.hub.survey_build(folder, epoch=r.hub.epoch + 5) == (False, "stale_epoch")
            assert len(reads) == 1  # a request the cheap checks refuse reads nothing

    run(go())


def test_a_stop_before_the_build_process_exists_still_ends_it(tmp_path, monkeypatch):
    """Codex E r2 P2-6."""
    cfg = config(tmp_path)
    monkeypatch.setenv("FAKE_BUILD", "sleep")

    async def go():
        b = hub_survey.Builder(cfg, lambda: None, read_bundle=fx.read_bundle)
        b.start(survey_folder(cfg))
        await b.stop()  # before _run made the process
        assert not b.busy and b.proc is None
        assert b.result["refusals"][0]["what"] == "build_stopped"

    run(go())


def test_a_long_output_line_and_an_unreadable_report_end_as_a_failed_build_not_a_stuck_one(tmp_path):
    """Codex E r2 P2-7: a 70 000-byte stderr line and a report that is a JSON list."""
    cfg = config(tmp_path, build_cmd=[sys.executable, "-c",
                                      "import sys, json, pathlib; f = pathlib.Path(sys.argv[2]);"
                                      "sys.stderr.write('x' * 70000 + '\\n'); sys.stderr.flush();"
                                      "(f / 'b1').mkdir(); (f / 'site_survey_b1.json').write_text('[1, 2]');"
                                      "print(json.dumps({'ok': False, 'reason': None, 'report': str(f / 'site_survey_b1.json'),"
                                      " 'build': str(f / 'b1')}))"])

    async def go():
        b = hub_survey.Builder(cfg, lambda: None, read_bundle=fx.read_bundle)
        b.start(survey_folder(cfg))
        await until(lambda: not b.busy)
        assert b.state["state"] == "done" and len(b.state["tail"][-1]) == hub_survey.LINE_MAX
        assert not b.result["drivable"] and b.result["refusals"][0]["what"] == "report_unreadable"

    run(go())


def test_a_long_result_line_is_read_whole_and_a_group_left_by_its_parent_is_ended(tmp_path):
    """Codex E r3 P2-4: the result line (a 48-character name, warnings) is not cut like a shown line. P2-7: a build
    whose parent ends first, leaving a child holding the pipes, has its group ended."""
    name = "r" * 46 + "_s1"
    script = ("import sys, json, subprocess, pathlib; sys.path.insert(0, sys.argv[-1]);"
              "import drive_map_fixture as fx; f = pathlib.Path(sys.argv[2]);"
              "fx.make_build(f.parent, f.name);"
              "subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(120)']);"
              "print(json.dumps({'ok': True, 'reason': None, 'report': str(f / 'site_survey_b1.json'),"
              " 'build': str(f / 'b1'), 'warnings': [{'what': 'w' * 200}] * 4}))")
    cfg = config(tmp_path, build_cmd=[sys.executable, "-c", script])

    async def go():
        b = hub_survey.Builder(cfg, lambda: None, read_bundle=fx.read_bundle)
        b.argv = lambda folder, _a=b.argv: [*_a(folder), str(Path(__file__).resolve().parents[1] / "survey")]
        monkey = hub_survey.PIPE_GRACE_S
        hub_survey.PIPE_GRACE_S = 1.0
        try:
            b.start(survey_folder(cfg, name))
            await until(lambda: b._task is not None and b._task.done(), timeout=30)
        finally:
            hub_survey.PIPE_GRACE_S = monkey
        assert b.result["drivable"], b.result
        assert b.state["state"] == "done"

    run(go())


def test_a_report_with_an_infinite_zone_is_refused_and_published_without_it(tmp_path):
    """Codex E r3 P2-8: the hub's status stays JSON."""
    rep = fx.report(zone=[-1.0, float("inf"), -1.0, 1.0])
    folder = fx.make_build(tmp_path, rep=rep)
    from forklift_core.survey import drive_map_file as dmf

    r = dmf.judge_build(folder, 1, fx.read_bundle)
    assert not r["drivable"] and "zone_unreadable" in [x["what"] for x in r["refusals"]] and r["zone"] is None
    json.dumps(r, allow_nan=False)


def test_a_survey_console_that_stuck_says_its_record_is_cut_and_its_map_can_be_made(tmp_path, monkeypatch):
    for name, v in (("STUCK_AGE_S", 0.3), ("STUCK_KILL_S", 0.1), ("STUCK_STOP_S", 0.5)):
        monkeypatch.setattr(ch, name, v)
    cfg = config(tmp_path)

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=fx.read_bundle, stuck_poll_s=0.1,
                       env={"FAKE_SURVEY_RECORD": str(cfg.bundle_root / "room_s1" / "survey.jsonl"),
                            "FAKE_CHILD": "loop=1.0"}) as r:
            survey_folder(cfg, ended=False)
            assert (await r.hub.switch("teleop", teleop={"kind": "survey", "name": "room"}))[0]
            await until(lambda: r.hub.child.survey_folder == "room_s1")
            r.set_child("loop")
            await until(lambda: r.hub.stuck_restart is not None)
            assert r.hub.stuck_restart["survey_lost"] is True and r.hub.stuck_restart["folder"] == "room_s1"
            await until(lambda: r.hub.child is not None and r.hub.child.listening)
            assert (await wait_args(r.hub))[:2] == ["--survey", "room"]  # the same mode again
            r.hub.child.survey_folder = "room_s2"  # where the new one records
            started = []
            monkeypatch.setattr(r.hub.builder, "start", started.append)
            assert await r.hub.survey_build("room_s1") == (True, None) and started == ["room_s1"]

    run(go())


def test_the_builds_stage_follows_the_runners_own_lines():
    """The words are deploy/survey/real_survey_build.sh's: each one looked for there too."""
    said = ["job=1 survey=s", "laser_xyz_yaw=0,0,0", "first drive exit 0 t", "first BUILD 0 t", "mask exit 0 t", "main BUILD 0 t",
            "control BUILD 0 t", "final drive exit 0 t", "final BUILD 0 t", "BUILD_EXIT 0 l4 0 t"]
    at, seen = "first", []
    for line in said:
        at = hub_survey.stage_after(at, line)
        seen.append(at)
    assert seen == ["first"] * 3 + ["mask"] + ["final"] * 4 + ["check"] * 2
    assert hub_survey.stage_after("final", "first BUILD 0 t") == "final"
    runner = (hub_survey.REPO / "deploy" / "survey" / "real_survey_build.sh").read_text()
    assert all(f'echo "{words}' in runner for words, _ in hub_survey.STAGE_ENDS) and set(hub_survey.SAID) == set(hub_survey.STAGES)


# --- the maps to choose from, their names and pictures, and a survey finished without a page (hub_maps.py) ------------------
def drawn(folder):
    """The stand-in reader with a grid: 3 x 2 cells of 5 cm."""
    return (*fx.read_bundle(folder), np.array([[0, 0, 100], [-1, 0, 100]], np.int8), (-1.0, -2.0, 0.0), 0.05)


def made(cfg, name, *, k=1, map_id=fx.MAP, at=1000, **kw):
    folder = fx.make_build(cfg.bundle_root, name, k, rep=fx.report(map_id=map_id, **kw))
    os.utime(folder / f"site_survey_b{k}.json", (at, at))


def test_every_drivable_map_is_listed_with_its_name_and_picture_and_any_can_be_driven_on(tmp_path):
    cfg = config(tmp_path)
    made(cfg, "hall_s1", map_id="1" * 64, at=1000)
    made(cfg, "lab_s1", map_id="2" * 64, at=3000)
    made(cfg, "lab_s1", k=2, map_id="3" * 64, at=4000, ok=False, reasons=["input_changed"])  # the later try is no map
    made(cfg, "shed_s1", at=5000, ok=False, reasons=["input_changed"])
    (cfg.bundle_root / "drafts").mkdir()

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=drawn) as r:
            async with connect(f"ws://127.0.0.1:{r.port}/hub/api", origin=r.origin) as ws:
                await until(lambda: r.hub.maps.entries)
                maps = r.hub.status()["survey"]["maps"]
                assert [(m["folder"], m["build"], m["map_id"], m["title"]) for m in maps] == [
                    ("lab_s1", 1, "2" * 64, None), ("hall_s1", 1, "1" * 64, None)]
                assert maps[1]["made_at"] == 1000 and maps[1]["picture"] == {
                    "url": f"/hub/map/{'1' * 64}.png", "origin_m": [-1.0, -2.0], "resolution_m": 0.05, "width": 3, "height": 2}
                got = await r.hub._http_get(r.port, maps[1]["picture"]["url"])  # noqa: SLF001 -- a plain GET
                assert got.status_code == 200 and teleop_site_map.decode_png(got.body).shape == (2, 3, 2)
                assert (await r.hub._http_get(r.port, "/hub/map/none.png")).status_code == 404  # noqa: SLF001

                async def ask(**msg):
                    await ws.send(json.dumps({"request_id": "q", **msg}))
                    while (m := json.loads(await ws.recv())).get("t") != "hub_reply":
                        pass
                    return m["ok"], m["why"]

                assert await ask(t="map_title", folder="hall_s1", title=" 12월 24일\n오후 ") == (True, None)
                assert r.hub.status()["survey"]["maps"][1]["title"] == "12월 24일 오후"
                assert await ask(t="map_title", folder="../x", title="a") == (False, "no_survey_folder")
                assert await ask(t="map_title", folder="hall_s1", title=3) == (False, "bad_title")
                hall, one = maps[1]["map_id"], {"id": "p1", "pose": [1.0, 2.0, 0.5], "surface_m": 0.12, "depth_m": 1.8, "width_m": 0.6}
                assert r.hub.status()["survey"]["platforms"] == {"2" * 64: [], hall: []}
                assert r.hub.status()["survey"]["lift_max_m"] == pytest.approx(0.199, abs=0.002)
                assert r.hub.status()["survey"]["put_max_m"] == pytest.approx(0.222, abs=0.001)
                assert await ask(t="platform_put", map_id=hall, platform=one) == (True, None)
                assert await ask(t="platform_put", map_id=hall, platform={**one, "id": "p2"}) == (True, None)
                assert await ask(t="platform_put", map_id=hall, platform={**one, "surface_m": 0.3}) == (True, None)  # high: kept too
                kept = r.hub.status()["survey"]["platforms"]
                assert kept["2" * 64] == [] and kept[hall] == [{**one, "surface_m": 0.3}, {**one, "id": "p2"}]
                assert await ask(t="platform_del", map_id=hall, id="p1") == (True, None)
                assert [p["id"] for p in r.hub.status()["survey"]["platforms"][hall]] == ["p2"]
                assert (await ask(t="platform_put", map_id=hall, platform={**one, "width_m": 0}))[1].startswith("bad_platform:")
                assert await ask(t="platform_put", map_id="../x", platform=one) == (False, "no_map")
                pick = {k: maps[1][k] for k in ("folder", "build", "report_sha256")}
                assert await ask(t="drive_map", **{**pick, "report_sha256": "0" * 64}) == (False, "no_drivable_build")
                assert await ask(t="drive_map", **pick) == (True, None)
                assert r.hub.variant == {"kind": "drive"}
                dm = r.hub.status()["survey"]["drive_map"]
                assert (dm["folder"], dm["build"]) == ("hall_s1", 1)
        assert hub_maps.Maps(cfg.bundle_root, hub_survey.FOLDER, drawn, None).title("hall_s1") == "12월 24일 오후"  # kept

    run(go())


def test_what_a_drive_round_a_platform_sees_stands_on_the_map_and_what_was_there_when_it_saw_nothing(tmp_path):
    cfg, hall = config(tmp_path), "1" * 64
    drawn = {"id": "p1", "pose": [1.0, 2.0, 0.5], "surface_m": 0.12, "depth_m": 1.8, "width_m": 0.6}
    off = {"off": [[1.0, 2.0, 0.0, 1.2, 1.2]], "surface_m": 0.03, "seen": []}
    seen = {**off, "seen": [[1.1, 2.0, 0.2, 0.9, 0.8, ["back"]], [1.6, 2.2, 0.2, 0.4, 0.3, []]]}

    async def go():
        async with Rig(tmp_path, surveys=cfg) as r:
            hub, given, lines, by_itself = r.hub, [], [], [True]

            async def scan_start(at, keep):
                given.append(at)
                for said in lines:
                    await keep(said, False)
                    given.append({p["id"]: p for p in hub.platforms_of(hall)})
                given.append(await keep(lines[-1] if lines else None, True, by_itself[0]))
                return True, None

            hub._map_ids = lambda: {hall}
            assert await hub.platform_change(hall, put=drawn) == (True, None)
            assert await hub.platform_change(hall, put={**drawn, "id": "p9"}) == (True, None)
            async def close():
                pass

            hub.round = SimpleNamespace(running=False, map_now=lambda: hall, scan_start=scan_start, status=dict, close=close)
            hub.mode, hub.variant = "teleop", {"kind": "drive"}
            ask = {"map_id": hall, "id": "p1", "at": [1.0, 2.0]}
            assert await hub.platform_scan({**ask, "map_id": "2" * 64}) == (False, "round_other_map")
            assert await hub.platform_scan({**ask, "id": ""}) == (False, "bad_platform:id") and not given
            for lines[:], left in (([off], ["p1", "p9"]), ([], ["p1", "p9"]), ([off, seen], ["p1", "p1-2", "p9"])):
                assert await hub.platform_scan(ask) == (True, None)
                if lines:  # kept off while it goes: none of its sides seen
                    kept = given[-len(lines) - 1]["p1"]
                    assert kept["width_m"] == 1.2 and set(kept["unseen"]) == {"front", "back", "left", "right"}
                assert sorted(p["id"] for p in hub.platforms_of(hall)) == left
                one = next(p for p in hub.platforms_of(hall) if p["id"] == "p1")
                assert one == drawn if len(left) == 2 else (one["unseen"], one["width_m"]) == (["back"], 0.8)
                assert given[-1] is (len(left) == 3)
            whole = {**seen, "seen": [[*q[:5], []] for q in seen["seen"]]}
            by_itself[0], was = False, hub.platforms_of(hall)  # measured once more and broken off
            for lines[:], drawn_now in (([off, seen], False), ([off, whole], True)):  # with a side not seen: as it was; all seen: that
                assert await hub.platform_scan(ask) == (True, None) and given[-1] is drawn_now
                assert (hub.platforms_of(hall) == was) is not drawn_now

    run(go())


def test_a_survey_begun_with_finish_is_built_with_no_page_open_once_nobody_holds_the_truck(tmp_path, monkeypatch):
    cfg = config(tmp_path)
    monkeypatch.setenv("FAKE_BUILD", "ok")
    record = cfg.bundle_root / "map-1224_s1" / "survey.jsonl"
    variant = {"kind": "survey", "name": "map-1224", "explore": True, "finish": True, "title": "오후 지도"}

    async def go():
        async with Rig(tmp_path, surveys=cfg, read_bundle=drawn, env={"FAKE_SURVEY_RECORD": str(record)}) as r:
            r.hub.finish_poll_s = 0.05
            survey_folder(cfg, "map-1224_s1")
            assert (await r.hub.switch("teleop", teleop=variant))[0]
            assert (await wait_args(r.hub))[-1] == "--survey-finish" and r.hub.status()["teleop_variant"] == variant
            await until(lambda: r.hub.child.survey_folder is not None)
            await asyncio.sleep(0.3)
            assert r.hub.builder.state is None  # under way: its last row is not written
            r.hub.lease_holder = "page"
            record.write_text('{}\n{"t": "footer"}\n')
            (record.parent / "survey.jsonl.ok").write_text("x")
            await asyncio.sleep(0.3)
            assert r.hub.builder.state is None and r.hub.mode == "teleop"  # somebody drives it
            r.hub.lease_holder = None
            await until(lambda: r.hub.maps.entries)
            st = r.hub.status()["survey"]
            assert r.hub.mode == "off" and (st["build"]["state"], st["build"]["title"]) == ("done", "오후 지도")
            assert [(m["folder"], m["title"]) for m in st["maps"]] == [("map-1224_s1", "오후 지도")]

    run(go())


def test_finish_goes_to_the_bridge_only_with_the_explorer(tmp_path):
    cfg = config(tmp_path)
    by_hand = {"kind": "survey", "name": "room", "finish": True}
    assert "--survey-finish" not in hub_survey.variant_args(cfg, by_hand)[0]
    assert hub_survey.clean_variant({**by_hand, "title": "  "}) == by_hand


def test_the_status_names_the_map_of_the_registered_site(tmp_path):
    from forklift_core.live import site_pointer

    cfg = config(tmp_path)
    root = Path(cfg.bundle_root)
    assert hub_survey.registered(cfg) is None
    (root / site_pointer.PENDING).write_text("")
    assert hub_survey.registered(cfg) == {"map_id": None, "pending": True}  # the first one, under way
    (root / site_pointer.PENDING).unlink()
    (root / site_pointer.POINTER).write_bytes(site_pointer.pointer_bytes(**{**dict.fromkeys(site_pointer.POINTER_FIELDS, "x"), "map_id": "ab" * 32}))
    assert hub_survey.registered(cfg) == {"map_id": "ab" * 32, "pending": False}
    (root / site_pointer.POINTER).write_text("{")
    assert hub_survey.registered(cfg) is None
