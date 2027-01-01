"""The explorer the teleop bridge starts for the hub's automatic survey (tools/explorer_child.py, ``--start-explorer``):
what it says over the pipe, [조사 시작] held until it is attached (a minute at most), its end and why on the survey
card, and its end with the bridge. Fake children stand in for the explorer; the last test runs the real one against a
real console server."""

from __future__ import annotations

import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(Path(__file__).parent))
import explorer_child as xc  # noqa: E402
import teleop_bridge as tb  # noqa: E402
from test_teleop_bridge_survey import Console, NoDevice  # noqa: E402

from forklift_core.live import survey_record as sv  # noqa: E402

SAY = ("import json, os, signal, sys, time\nfd = int(sys.argv[sys.argv.index('--status-fd') + 1])\n"
       "def say(**m): os.write(fd, (json.dumps(m) + '\\n').encode())\n")


class Rows:
    def __init__(self):
        self.rows = []

    def put_row(self, row):
        self.rows.append(row)


def child(code: str, **kw) -> xc.ExplorerChild:
    c = xc.ExplorerChild([sys.executable, "-c", SAY + code], **kw)
    c.start()
    return c


def poll_until(c, cond, timeout=20.0):
    end = time.monotonic() + timeout
    while not cond():
        assert time.monotonic() < end, c.view()
        c.poll(time.monotonic_ns())
        time.sleep(0.01)


def test_the_places_left_out_are_told_and_kept_beside_the_survey_for_the_map_made_of_it(tmp_path):
    import hub_maps

    folder = tmp_path / "map_1224_s1"
    folder.mkdir()
    n, path = 40, xc.unseen_path(folder)
    c = child(f"say(explorer='ended', end='partial', left=[dict(at=[2.0 + k, -1.0], size_m=0.6, why='no_way') for k in range({n})])",
              unseen=path, ahead_m=0.5)
    poll_until(c, lambda: c._fd < 0)  # noqa: SLF001
    assert len(c.view()["left"]) == n and c.view()["left"][0] == {"at": [2.0, -1.0], "size_m": 0.6, "why": "no_way"}
    assert not list(folder.iterdir())  # the build compares what lies in the folder
    # the start stands in the map's frame at (10, 3) facing +y: 2.0 m ahead of the rear axle is 1.5 m ahead of its base_link
    got = hub_maps.unseen_of(folder, [10.0, 3.0, math.pi / 2])
    assert got[0] == {"at": [11.0, 4.5], "size_m": 0.6, "why": "no_way"} and len(got) == n
    assert hub_maps.unseen_of(tmp_path / "by_hand_s1", [0.0, 0.0, 0.0]) is None
    path.write_text('{"unseen": 3}')
    assert hub_maps.unseen_of(folder, [0.0, 0.0, 0.0]) is None and hub_maps.unseen_of(folder, None) is None


@pytest.mark.parametrize("end", ["return_failed", "drive:match_lost", "complete", "partial"])
def test_where_a_truck_that_did_not_come_home_stands_is_kept_for_the_map(tmp_path, end):
    import hub_maps

    folder = tmp_path / "2026-12-25_hub_s1"
    folder.mkdir()
    c = child(f"say(explorer='ended', end={end!r}, left=[], at=[2.0, -1.0])", unseen=xc.unseen_path(folder), ahead_m=0.5)
    poll_until(c, lambda: c._fd < 0)  # noqa: SLF001
    away = {} if end in ("complete", "partial") else {"at": [11.0, 4.5]}
    assert hub_maps.explored_of(folder, [10.0, 3.0, math.pi / 2]) == {"end": end, **away}
    assert hub_maps.unseen_of(folder, [10.0, 3.0, math.pi / 2]) == []
    assert hub_maps.explored_of(tmp_path / "by_hand_s1", [0.0, 0.0, 0.0]) is None


def test_what_ended_the_look_round_is_in_the_record_and_goes_with_the_map(tmp_path):
    import hub_maps

    folder, rec = tmp_path / "2027-01-02_hub_s1", Rows()
    folder.mkdir()
    left = [{"at": [2.5, -1.0], "size_m": 0.6, "why": "slow"}]
    c = child(f"say(explorer='ended', end='partial', ended_by='budget', left={left!r})", unseen=xc.unseen_path(folder),
              ahead_m=0.5, record=rec)
    poll_until(c, lambda: c._fd < 0)  # noqa: SLF001
    assert c.view()["ended_by"] == "budget"
    row = [r for r in rec.rows if r.get("end") == "partial"][-1]
    assert row["ended_by"] == "budget" and row["left"] == left
    assert hub_maps.explored_of(folder, [0.0, 0.0, 0.0]) == {"end": "partial", "ended_by": "budget"}


def test_what_was_left_out_is_not_told_of_a_survey_a_person_drove_on(tmp_path):
    import hub_maps

    folder = tmp_path / "2026-12-25_hub_s1"
    folder.mkdir()
    rec = Rows()
    c = child("say(explorer='ended', end='return_failed', left=[dict(at=[2.0, -1.0], size_m=0.6, why='far')], at=[2.0, -1.0])",
              unseen=xc.unseen_path(folder), record=rec)
    poll_until(c, lambda: c._fd < 0)  # noqa: SLF001
    assert hub_maps.explored_of(folder, [0.0, 0.0, 0.0])["end"] == "return_failed"
    for _ in range(3):  # every cycle of the drive
        c.driven_on()
    assert hub_maps.explored_of(folder, [0.0, 0.0, 0.0]) is None and hub_maps.unseen_of(folder, [0.0, 0.0, 0.0]) is None
    assert len(c.view()["left"]) == 1  # the card still shows where to look
    assert sum(bool(r.get("driven_on")) for r in rec.rows) == 1
    c = child("pass")
    c.driven_on()  # nothing kept: nothing done
    c.stop()


def test_all_seen_is_an_empty_list_and_an_end_without_a_word_is_none(tmp_path):
    for code, want in (("say(explorer='ended', end='complete', left=[])", []), ("say(explorer='ended', end='closed')", None)):
        c = child(code, unseen=tmp_path / "a_unseen.json")
        poll_until(c, lambda c=c: c._fd < 0)  # noqa: SLF001
        assert c.view()["left"] == want


def test_the_steps_come_over_the_pipe_and_go_to_the_record():
    rec = Rows()
    c = child("say(explorer='attached'); sys.stdin.read()\n"
              "for s in ('waiting', 'driving'): say(explorer=s)\n"
              "say(explorer='ended', end='complete', handed_back=True)", record=rec, report=Path("/r/explore.json"))
    assert c.holds_start
    poll_until(c, lambda: c._fd < 0)  # noqa: SLF001 -- the process gone, its last lines read
    assert c.view() == {"state": "ended", "end": "complete", "code": 0, "handed_back": True, "holds_start": False,
                        "late": False, "waits": None, "left": None, "ended_by": None}
    assert [r["state"] for r in rec.rows] == ["starting", "attached", "waiting", "driving", "ended"]
    assert rec.rows[0]["pid"] == c.proc.pid and rec.rows[0]["report"] == "/r/explore.json"
    assert rec.rows[-1]["end"] == "complete"


def test_what_a_driving_explorer_waits_for_is_on_the_card_and_in_the_record():
    rec = Rows()
    c = child("say(explorer='driving')\nfor w in ('lease', 'lease', None): say(explorer='driving', waits=w)\nsys.stdin.read()\n"
              "say(explorer='driving', waits='scans')\nimport time; time.sleep(60)", record=rec)
    poll_until(c, lambda: c.waits == "scans")
    assert c.view()["state"] == "driving" and c.view()["waits"] == "scans"
    assert [r["waits"] for r in rec.rows if r["state"] == "driving"] == [None, "lease", None, "scans"]
    c.stop()
    assert c.view()["waits"] is None


def test_a_child_that_dies_says_its_exit_and_a_broken_line_is_skipped():
    c = child("os.write(fd, b'{\\n[1]\\n'); say(explorer='attached'); say(explorer='flying'); sys.exit(7)")
    poll_until(c, lambda: c.state == "ended")
    assert (c.end, c.code, c.holds_start) == ("exited", 7, False)


def test_a_child_that_cannot_start_is_an_ended_one(capsys):
    c = xc.ExplorerChild(["/nonexistent/python"])
    c.start()
    c.poll(time.monotonic_ns())
    assert (c.state, c.end, c.holds_start) == ("ended", "not_started", False)
    c.stop()
    assert "did not start" in capsys.readouterr().err


def test_a_child_that_never_attaches_holds_the_start_for_its_limit_only():
    now = [0]
    c = child("time.sleep(60)", clock=lambda: now[0], attach_limit_s=60.0)
    try:
        c.poll(59_000_000_000)
        assert c.holds_start
        c.poll(61_000_000_000)
        assert not c.holds_start and c.view()["late"] and c.state == "starting"
    finally:
        c.stop()


@pytest.mark.parametrize("ignore", [False, True])
def test_the_child_ends_with_the_bridge(ignore):
    c = child(("signal.signal(signal.SIGTERM, signal.SIG_IGN)\n" if ignore else "")
              + "say(explorer='attached')\ntime.sleep(60)")
    poll_until(c, lambda: c.state == "attached")
    assert os.getpgid(c.proc.pid) == os.getpgid(0)  # the hub's stop of the console's group reaches it too
    c.stop(wait_s=0.5)
    assert c.proc.returncode == (-signal.SIGKILL if ignore else -signal.SIGTERM)
    assert (c.state, c.end) == ("ended", "console_closed")
    c.stop()  # again: nothing


def test_the_report_goes_beside_the_record_and_never_into_the_survey_folder(tmp_path):
    assert xc.report_path(str(tmp_path / "run" / "teleop.jsonl"), tmp_path / "room_s1") == (
        tmp_path / "run" / "teleop_explore.json")
    # neither the record nor another run's report is written over
    assert xc.report_path(str(tmp_path / "explore.json"), tmp_path) != tmp_path / "explore.json"
    (tmp_path / "a_explore.json").write_text("{}")
    assert xc.report_path(str(tmp_path / "a.jsonl"), tmp_path) == tmp_path / "a_explore_2.json"
    assert xc.report_path(None, tmp_path / "room_s1") == tmp_path / "room_s1_explore.json"


def test_the_command_is_the_field_sheets(tmp_path):
    argv = xc.explorer_argv(8770, tmp_path / "e.json")
    sheet = (REPO / "docs" / "plans" / "2026-12-03-real-survey-field-sheet.md").read_text(encoding="utf-8")
    line = next(x for x in sheet.splitlines() if "live_console_probe.py --port 8765 --scenario explore" in x)
    words = line.split("tools/live_console_probe.py ")[1].split()
    ours = argv[2:]
    for flag, value in (("--port", "8770"), ("--report", str(tmp_path / "e.json"))):
        assert ours[ours.index(flag) + 1] == value
    skip = {"--port", "--report", "--explore-handoff-wait-s"}

    def flags(words_):
        out, k = {}, 0
        while k < len(words_):
            has = k + 1 < len(words_) and not words_[k + 1].startswith("--")
            out[words_[k]] = words_[k + 1] if has else None
            k += 2 if has else 1
        return {a: b for a, b in out.items() if a not in skip}

    assert flags(ours) == flags(words)


# --- the bridge ------------------------------------------------------------------------------------------------------

@pytest.fixture
def rig(tmp_path):
    site = tmp_path / "site_record.yaml"
    site.write_bytes((REPO / "config" / "real" / "site" / "line_site_record_explore.template.yaml").read_bytes()
                     .replace(b"site: FILL", b"site: hall").replace(b'date: "FILL"', b'date: "2026-12-22"'))
    rec = sv.SurveyRecorder.open(tmp_path, "hall", site_record=site, header={"tool": "teleop_bridge.py"},
                                 state_row=tb.state_row)
    b = tb.Bridge(NoDevice(), survey=rec, safety_watch=False, survey_advisory=True)
    b.survey_explore, b.survey_zone = True, [-1.0, 7.0, -2.5, 2.5]
    c = Console(b)
    now = [time.monotonic_ns()]

    def cycles(n):
        for _ in range(n):
            c.pump()
            b.cycle(now[0])
            now[0] += 20_000_000
        c.pump()

    yield b, c, rec, cycles
    if b.explorer is not None:
        b.explorer.stop()
    rec.close(now[0])


def test_the_start_waits_for_the_explorer_and_the_card_reads_its_steps(rig):
    b, c, rec, cycles = rig
    cycles(6)
    assert "explorer" not in c.states[-1]["survey"]  # one run from a terminal: not known here
    b.explorer = child("time.sleep(1.0); say(explorer='attached'); time.sleep(60)")
    c.request("lease_request")
    cycles(2)
    c.request("survey_start")
    cycles(6)
    assert (c.replies[-1]["t"], c.replies[-1]["reason"]) == ("reject", "explorer_attaching")
    assert rec.state == "ready" and c.states[-1]["survey"]["explorer"]["holds_start"] is True
    poll_until(b.explorer, lambda: b.explorer.state == "attached")
    c.request("survey_start")
    cycles(6)
    assert c.replies[-1]["t"] == "ack" and rec.state == "started"
    assert c.states[-1]["survey"]["explorer"]["state"] == "attached"
    b.explorer.proc.kill()
    b.explorer.proc.wait()
    cycles(6)  # the bridge's own cycle hears of the end
    assert c.states[-1]["survey"]["explorer"] == {"state": "ended", "end": "exited", "code": -signal.SIGKILL,
                                                  "handed_back": None, "holds_start": False, "late": False, "waits": None, "left": None,
                                                  "ended_by": None}


def test_an_explorer_that_died_does_not_hold_the_start(rig):
    b, c, rec, cycles = rig
    b.explorer = child("sys.exit(1)")
    poll_until(b.explorer, lambda: b.explorer.state == "ended")
    c.request("lease_request")
    cycles(2)
    c.request("survey_start")
    cycles(2)
    assert c.replies[-1]["t"] == "ack" and rec.state == "started"


def explored(rig, end="complete", handed_back=True, finish=True):
    """A survey under way whose explorer has ended so."""
    b, c, rec, cycles = rig
    b.survey_finish = finish
    c.request("lease_request")
    cycles(2)
    c.request("survey_start")
    cycles(2)
    assert rec.state == "started"
    c.request("lease_release")
    cycles(2)
    b.explorer = child(f"say(explorer='ended', end={end!r}, handed_back={handed_back})")
    poll_until(b.explorer, lambda: b.explorer.state == "ended")
    return b, c, rec, cycles


def test_the_survey_ends_by_itself_once_the_explorer_is_back_and_nobody_took_the_truck(rig):
    b, c, rec, cycles = explored(rig)
    cycles(50)  # 1 s of the 2
    assert rec.state == "started"
    c.request("lease_request")  # somebody takes the truck: it is theirs to end
    cycles(150)
    assert rec.state == "started"
    c.request("lease_release")
    cycles(110)
    assert rec.state in ("ending", "ended") and rec.wait_closed(20.0)["record"]["complete"] is True


@pytest.mark.parametrize("end", ["return_failed", "aborted", "drive:match_lost"])
def test_a_survey_whose_truck_did_not_come_home_is_a_map_all_the_same(rig, end):
    _b, _c, rec, cycles = explored(rig, end=end)
    cycles(160)
    assert rec.state in ("ending", "ended") and rec.wait_closed(20.0)["record"]["complete"] is True


@pytest.mark.parametrize("kw", [{"end": "left_teleop"}, {"end": "drive:left_teleop"}, {"handed_back": False}, {"finish": False}])
def test_a_survey_that_was_stopped_or_not_asked_to_finish_waits_for_a_person(rig, kw):
    _b, _c, rec, cycles = explored(rig, **kw)
    cycles(200)
    assert rec.state == "started"


def test_start_explorer_needs_the_exploring_survey(capsys):
    assert tb.main(["--device", "/dev/null", "--start-explorer"]) == 2
    assert "--start-explorer needs --survey-explore" in capsys.readouterr().err


def test_the_real_explorer_attaches_and_gives_its_reason(rig, monkeypatch):
    """The real client as the bridge starts it, on a real console server over a bridge with no board: it attaches, sees
    [조사 시작] and, with no odometry to stand on, says it waits for it; the survey ended, that is its reason -- on the
    card's state."""
    from console.live.server import LiveServer, MediaStore

    b, c, rec, cycles = rig
    monkeypatch.setenv("PYTHONPATH", str(REPO / "src"))  # the child takes this process's environment
    server = LiveServer(b.channels, MediaStore(), tb.welcome(b.epoch, scan=True))
    port = server.start()
    try:
        args = tb.argparse.Namespace(record=None)
        b.explorer = tb.start_explorer(args, port, rec.folder, None)

        def drive(cond, timeout):
            end = time.monotonic() + timeout
            while not cond():
                assert time.monotonic() < end, b.explorer.view()
                b.cycle(time.monotonic_ns())
                time.sleep(0.02)

        drive(lambda: b.explorer.state == "attached", 60.0)
        assert rec.request("survey_start", time.monotonic_ns())[0] is None
        drive(lambda: b.explorer.waits == "pose", 30.0)
        assert b.explorer.state == "attached"
        assert rec.request("survey_end", time.monotonic_ns())[0] is None
        drive(lambda: b.explorer._fd < 0, 30.0)  # noqa: SLF001 -- ended and gone
        assert (b.explorer.state, b.explorer.end, b.explorer.code) == ("ended", "no_start_pose", 0)
        assert b.explorer.report == rec.folder.parent / "hall_s1_explore.json" and b.explorer.report.is_file()
    finally:
        server.stop()


@pytest.mark.parametrize("how", ["sigterm", "stop"])
def test_a_stopped_explorer_leaves_no_planner_behind(tmp_path, how):
    """SIGTERM while it plans: the client's loop ends only when the waiting thread does, and that one only with the
    planning process (survey/decide_apart.py). The truck's STOP while it plans: the plan is given up, not waited for."""
    code = tmp_path / "planning.py"
    code.write_text(f"""
import asyncio, contextlib, os, signal, sys, time
sys.path[:0] = [{str(REPO / 'tools')!r}, {str(REPO / 'src')!r}]
import ast, inspect
import live_console_probe as lcp
from forklift_core.survey.decide_apart import DecideApart

class Slow:  # an Explorer whose decision takes a minute
    events = []
    def decide(self, *a):
        time.sleep(60)

class Steer:  # the steering's play, told of the motor while it plans too
    seen = 0
    def observe(self, state):
        self.seen += 1

class P:
    closed_code = state = None
    async def teleop(self, *a):
        pass

# the scenario's own held_at_zero, cut out of explore_scenario
tree = ast.parse(open(lcp.__file__).read())
fn = next(n for n in ast.walk(tree) if isinstance(n, ast.AsyncFunctionDef) and n.name == "held_at_zero")

if __name__ == "__main__":
    since = time.monotonic()
    ns = {{"asyncio": asyncio, "contextlib": contextlib, "p": P(), "steer": Steer(), "apart": DecideApart(),
          "apart_ended": [False], "left_over": [None],
          "taken_back": lambda: {how!r} == "stop" and time.monotonic() - since > 2.0}}
    exec(compile(ast.Module([fn], []), "probe", "exec"), ns)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(124))
    print(ns["apart"].process.pid, flush=True)
    answer = asyncio.run(ns["held_at_zero"](lambda: ns["apart"].decide(Slow())))
    sys.exit(3 if answer is None and ns["steer"].seen > 1 else 4)
""")
    proc = subprocess.Popen([sys.executable, str(code)], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    try:
        planner = int(proc.stdout.readline())
        if how == "sigterm":
            time.sleep(1.0)
            proc.terminate()
        assert proc.wait(8.0) == (124 if how == "sigterm" else 3)
        with pytest.raises(ProcessLookupError):
            os.kill(planner, 0)
    finally:
        if proc.poll() is None:
            proc.kill()
        proc.stdout.close()
