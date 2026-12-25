"""The teleop bridge with a survey (docs/plans/2026-12-03-real-survey-map.md 2.1, PR-B): the console's three survey
requests go through the arbiter (leased, ledger) to the bridge's recorder; every STATE the host took goes to the survey
record with its connection number and delay bound; the console's state message shows the survey; the bridge's close
ends an unfinished survey without an end. A real ``Bridge`` on a device stand-in that never connects -- the STATEs are
handed to the bridge's own ``_on_state`` as the host would."""

from __future__ import annotations

import itertools
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from forklift_core.live import survey_record as sv
from forklift_core.mcu_link.messages import (
    FaultFlag,
    McuState,
    Mode,
    RejectReason,
    StateFlag,
)

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import teleop_bridge as tb  # noqa: E402


class NoDevice:
    ever_connected = False
    link = None
    last_read_ns = None
    openings = 0

    def receive(self, host, now_ns):
        return []

    def transmit(self, host, now_ns):
        return []


def _state(t_us, seq=0):
    return McuState(t_us, 7, 1, seq, Mode.DISARMED, RejectReason.NONE, FaultFlag(0), 0, 0, 0.0, 0.0, 0.0, 0.0,
                    (0, 0, 0, 0), (0, 0, 0, 0), (0xC0,) * 4, 0, 0, StateFlag.DRIVERS_READY)


class Console:
    def __init__(self, b):
        self.b, self.ch = b, b.channels
        self.token = self.ch.issue_token()
        self.ch.connect("c1", "op", control=True, token=self.token)
        self.seq = itertools.count(1)
        self.lease, self.replies, self.states = None, [], []

    def pump(self):
        for _conn, msg in self.ch.take_out():
            if msg.get("t") == "state":
                self.states.append(msg)
            elif "request_id" in msg:
                self.replies.append(msg)
                self.lease = msg.get("lease_id") or self.lease

    def request(self, kind, **extra):
        n = next(self.seq)
        msg = {"t": kind, "request_id": f"r{n}", "session_epoch": self.b.epoch, "request_token": self.token,
               "request_seq": n, "control_gen": self.b.arbiter.control_gen, **extra}
        if self.lease is not None:
            msg["lease_id"] = self.lease
        self.ch.message("c1", "op", msg)


@pytest.fixture
def rig(tmp_path):
    site = tmp_path / "site_record.yaml"
    site.write_bytes((REPO / "config" / "real" / "site" / "example_site_record.yaml").read_bytes())
    rec = sv.SurveyRecorder.open(tmp_path, "hall-a", site_record=site, header={"tool": "teleop_bridge.py"},
                                 state_row=tb.state_row)
    b = tb.Bridge(NoDevice(), survey=rec, safety_watch=False)
    c = Console(b)
    now = [1_000_000_000]

    def cycles(n):
        for _ in range(n):
            c.pump()
            b.cycle(now[0])
            now[0] += 20_000_000
        c.pump()

    yield b, c, rec, cycles, now
    rec.close(now[0])


def test_the_survey_requests_reach_the_recorder_only_with_the_lease(rig):
    b, c, rec, cycles, _now = rig
    cycles(2)
    c.request("survey_start")  # no lease yet
    cycles(2)
    assert c.replies[-1]["t"] == "reject" and rec.state == "ready"
    c.request("lease_request")
    cycles(2)
    assert c.lease
    c.request("survey_start")
    cycles(2)
    assert c.replies[-1]["t"] == "ack" and c.replies[-1]["survey"]["state"] == "started"
    c.request("survey_mark")  # no mark named (Codex C2c review 1 P2)
    cycles(1)
    assert c.replies[-1]["reason"] == "survey_mark_unknown"
    for mark in ("M3", "M1", "M2"):
        c.request("survey_mark", mark=mark)
        cycles(1)
    assert c.replies[-1]["t"] == "ack" and c.replies[-1]["survey"]["marked"] == ["M3", "M1", "M2"]
    c.request("survey_mark", mark="M1")
    cycles(1)
    assert c.replies[-1]["reason"] == "survey_marks_full"
    c.request("survey_end")
    cycles(1)
    assert c.replies[-1]["t"] == "ack"
    assert rec.wait_closed(5.0)["state"] == "ended"
    rows = [json.loads(x) for x in rec.path.read_text().splitlines()]
    assert [r["t"] for r in rows if r["t"].startswith("survey_")] == [
        "survey_start", "survey_mark", "survey_mark", "survey_mark", "survey_end"]


def test_a_person_driving_on_after_the_explorers_end_is_told_to_it(rig, monkeypatch):
    """콘솔-화면개편 2026-12-25: what the explorer left out stayed on the map a person had finished by hand."""
    b, c, rec, cycles, _now = rig
    told, speed, cycle = [], [0.0], b.core.cycle
    b.explorer = SimpleNamespace(state="driving", holds_start=False, view=dict, driven_on=lambda: told.append(1))
    monkeypatch.setattr(b.core, "cycle", lambda now_ns: {**cycle(now_ns), "applied_mps": speed[0]})
    c.request("lease_request")
    cycles(2)
    c.request("survey_start")
    cycles(2)
    assert rec.state == "started"
    speed[0] = 0.1
    cycles(2)
    assert not told  # it still drives, or stands and waits
    b.explorer.state, speed[0] = "ended", 0.0
    cycles(2)
    assert not told  # the truck stands where it ended
    speed[0] = -0.1
    cycles(1)
    assert told
    told.clear()
    c.request("survey_end")
    cycles(1)
    told.clear()
    cycles(3)
    assert not told  # the survey is over: where the truck goes now says nothing of its map


def test_states_go_to_the_survey_record_with_conn_and_delay_bound(rig):
    b, _c, rec, cycles, now = rig
    b.dev.openings = 2
    for i in range(5):
        b._on_state(_state(1_000_000 + 20_000 * i, seq=i), now[0] + i * 20_000_000)  # noqa: SLF001
    rec.request("survey_start", now[0])
    rec.close(now[0])
    states = [json.loads(x) for x in rec.path.read_text().splitlines() if '"t": "state"' in x]
    assert len(states) == 5
    assert all(s["conn"] == 2 and "delay_bound_s" in s for s in states)
    assert states[0]["mcu_time_us"] == 1_000_000


def test_the_console_state_shows_the_survey(rig):
    _b, c, _rec, cycles, _now = rig
    cycles(10)
    assert c.states and c.states[-1]["survey"]["state"] == "ready" and c.states[-1]["survey"]["folder"] == "hall-a_s1"


def test_without_a_survey_the_requests_are_not_answered(tmp_path):
    b = tb.Bridge(NoDevice(), safety_watch=False)
    c = Console(b)
    c.request("lease_request")
    for _ in range(3):
        c.pump()
        b.cycle(1_000_000_000)
    c.request("survey_start")
    for _ in range(3):
        c.pump()
        b.cycle(1_100_000_000)
    assert not any(r.get("of") == "survey_start" for r in c.replies)


@pytest.mark.parametrize("extra", [
    ["--survey", "hall-a"],  # no site record, no socket
    ["--survey", "hall-a", "--site-record", "x.yaml"],  # no socket
    ["--site-record", "x.yaml"],  # a survey's part without the survey
    ["--survey", "a", "--survey-supplement", "b", "--site-record", "x.yaml", "--survey-socket", "s"],  # both kinds
    ["--survey-supplement", "b", "--site-record", "x.yaml"],  # a supplement without its socket
])
def test_the_cli_refuses_half_a_survey_setup(tmp_path, capsys, extra):
    code = tb.main(["--device", "/dev/null", "--bundle-root", str(tmp_path), *extra])
    assert code == 2 and "survey" in capsys.readouterr().err
    assert list(tmp_path.iterdir()) == []


def test_the_cli_refuses_a_malformed_site_record_before_making_anything(tmp_path, capsys):
    site = tmp_path / "site.yaml"
    site.write_text("kind: site_record/1\nsite: hall-a\n")
    root = tmp_path / "root"
    root.mkdir()
    code = tb.main(["--device", "/dev/null", "--bundle-root", str(root), "--survey", "hall-a",
                    "--site-record", str(site), "--survey-socket", str(tmp_path / "s.sock")])
    assert code == 2 and "missing_key" in capsys.readouterr().err
    assert list(root.iterdir()) == []


def test_a_failure_right_after_the_survey_opened_still_closes_it(tmp_path, monkeypatch):
    """Codex ④a impl round 1 P2: the survey's start line (stdout gone: BrokenPipeError) is inside the cleanup, so the
    survey socket's receiver -- name and lock -- is given back."""
    from forklift_core.sensors import scan_receiver as sr

    site = tmp_path / "site_record.yaml"
    site.write_bytes((REPO / "config" / "real" / "site" / "example_site_record.yaml").read_bytes())
    root = tmp_path / "root"
    root.mkdir()
    sock = tmp_path / "s.sock"
    tried = []

    def broken(*a, **kw):
        if a and isinstance(a[0], str) and a[0].startswith('{"survey"'):
            tried.append(a[0])
            raise BrokenPipeError(32, "Broken pipe")

    monkeypatch.setattr(tb, "print", broken, raising=False)
    try:
        tb.main(["--device", "/dev/null", "--bundle-root", str(root), "--survey", "hall-a",
                 "--site-record", str(site), "--survey-socket", str(sock), "--duration-s", "0"])
    except BrokenPipeError:
        pass
    assert tried  # the survey had opened: its start line was being written
    assert not sock.exists() and sr.holder(sock) is None
