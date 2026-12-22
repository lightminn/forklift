"""tools/hwday/pallet_go.py go: from across the room to the forks in the pallet and up, on test_goto_drive_hil.py's bridge, map, goto
client and true pose. The pallet is where the LiDAR does not see it; the camera is a stand-in on the true pose. And ended
(Ctrl+C) on the way: the truck stops there, and nothing arms it again."""

from __future__ import annotations

import asyncio
import json
import math
import signal
import subprocess
import sys
import threading
import time

import pytest
from goto_page import Probe, nudge
from test_goto_drive_hil import (  # noqa: F401
    REPO,
    STIFF,
    _attempt,
    _touched,
    mcu_model,
    run,
    tb,
)
from test_pallet_go_hil import Camera, lifted_6cm

FACE = (5.4, 0.3, 0.0)  # the pallet's: the goal about 3 m ahead of the start, 0.3 m aside


class MapCamera(Camera):
    """The camera on the model's true pose."""

    def __init__(self, looks, truth):
        super().__init__(looks, None, None)
        self.truth, self.ends = truth, threading.Event()

    def follow(self):
        x, y, w = self.truth.now()
        cw, sw = math.cos(FACE[2]), math.sin(FACE[2])
        dx, dy = x - FACE[0], y - FACE[1]
        self.pose = (dx * cw + dy * sw, dy * cw - dx * sw, math.remainder(w - FACE[2], 2 * math.pi))
        room = self.shape.room(self.pose)
        if room is not None:
            self.worst = room if self.worst is None else min(self.worst, room)

    def loop(self):
        while not self.ends.wait(0.02):
            self.follow()
            (self.looks / "live.jpg").write_text("x")
            if (self.looks / "ask.json").exists():
                self.answer()


async def rolled_a_little(port):
    """The person's part before it: forward and back on the console page, so that the wheels are seen turning."""
    p = Probe(port, {})
    p.client_id, p.relock = "page", False
    await p.open()
    p.lease_id = (await p.request("lease_request"))["lease_id"]
    await nudge(p)
    await p.request("lease_release")
    await p.ws.close()


def go(run, base, *, until, stop_at=None, friction=None):  # noqa: F811
    looks, cams = base / "looks", []
    looks.mkdir(parents=True)

    def drive(port, truth):
        cam = MapCamera(looks, truth)
        cams.append(cam)
        threading.Thread(target=cam.loop, daemon=True).start()
        end = time.monotonic() + 5.0
        while not (looks / "live.jpg").exists() and time.monotonic() < end:
            time.sleep(0.02)
        asyncio.run(rolled_a_little(port))
        p = subprocess.Popen([sys.executable, str(REPO / "tools/hwday/pallet_go.py"), "go", "--pallet", *map(str, FACE), "--until", until,
                              "--port", str(port), "--repo", str(REPO), "--looks", str(looks), "--runs-dir", str(base / "a" / "runs"),
                              "--log-dir", str(base / "logs")], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        if stop_at is not None:
            def watch():
                while p.poll() is None and truth.now()[0] < stop_at:
                    time.sleep(0.05)
                p.send_signal(signal.SIGINT)
            threading.Thread(target=watch, daemon=True).start()
        return p

    try:
        a = _attempt(run, base / "a", drive=drive, friction=friction)
    finally:
        for cam in cams:
            cam.ends.set()
    print(a["page"]["out"], cams[0].asked, cams[0].pose, cams[0].worst, a["truth"], json.dumps(a["timing"]))
    return a, cams[0]


@pytest.mark.parametrize("friction", [None, STIFF], ids=["free", "stiff"])  # stiff: the motor stands short, as the truck's
def test_from_across_the_room_to_the_forks_in_the_pallet_and_up(run, tmp_path, monkeypatch, friction):  # noqa: F811
    monkeypatch.setattr(tb, "open_press_board", lambda product: True)
    a, cam = go(run, tmp_path, until="lift", friction=friction)
    assert a["page"]["code"] == 0, a["page"]["out"]
    assert -cam.shape.tip(cam.pose) == pytest.approx(cam.shape.insert, abs=0.02) and cam.worst > 0.0
    assert _touched(a["truth_path"]) is None
    lifted_6cm(tmp_path / "a" / "runs" / "one" / "teleop.jsonl")
    goal = [e for e in a["goto_events"] if e["event"] == "goal"][0]
    assert goal["avoid"][0][:2] == pytest.approx([FACE[0] + cam.shape.depth / 2, FACE[1]])
    assert a["strict"][:3] == [(False, True), (True, False), (False, True)]  # the strict permit for the drive over the map only
    assert a["r"].b.arbiter.lease is None and not a["r"].b.arbiter.armed


def test_ended_on_the_way_the_truck_stops_there(run, tmp_path):  # noqa: F811
    a, cam = go(run, tmp_path, until="in", stop_at=1.0)
    assert a["page"]["code"] == 130 and not cam.asked, a["page"]["out"]
    ended = [e for e in a["goto_events"] if e["event"] == "goal_end"]
    assert ended and ended[0]["end"] == "stopped" and a["r"].b.arbiter.mode == "STOPPED" and not a["r"].b.arbiter.armed
    assert a["truth"][0] < 1.5
