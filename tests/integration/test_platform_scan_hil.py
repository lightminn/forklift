"""tools/hwday/platform_scan.py: a platform touched on the map, gone round and measured, on test_goto_drive_hil.py's bridge, map and goto
client. The camera is a stand-in that sees the boards from where the truck truly stands (platform_looks.py); the LiDAR sees nothing
of them, so whether the truck keeps off them is judged on its true path."""
from __future__ import annotations

import asyncio
import contextlib
import json
import math
import socket
import subprocess
import sys
import threading
import time

import numpy as np
import pytest
import rt_evidence
import test_goto_drive_hil as hil
from platform_looks import look
from test_goto_drive_hil import REPO, STIFF, _attempt, _touched, mcu_model, run  # noqa: F401
from test_pallet_go_map_hil import on, rolled_a_little

sys.path.insert(0, str(REPO / "tools" / "hwday"))
from forklift_core.live import site_platforms as sp  # noqa: E402
from forklift_core.perception.platform_outline import cells  # noqa: E402
from forklift_core.survey.platform_scan import apart  # noqa: E402

BODY = (1.29, 0.17, 0.36)
LENS, HIGH = 0.959, 0.33
OFF_M = 0.05  # an edge drawn off by at most
TWO = [(0.0, 0.0, 0.9, 0.81), (0.655, 0.2, 0.41, 0.41)]  # the board of 2026-12-29
CASES = {  # the boards in the platform's frame, where that stands on the map, the point touched from its middle, what else stands in the room
    "two_widths": (TWO, (3.4, 0.3, math.radians(11.0)), (0.1, -0.1), ()),
    "long_and_shut_in": ([(0.0, 0.0, 1.7, 0.8)], (4.6, 0.2, 0.0), (-0.5, 0.0), [(2.9, 5.9, 1.2, 1.5), (2.9, 5.9, -1.1, -0.8)]),
    "behind_the_truck": ([(0.0, 0.0, 0.8, 1.2)], (-2.4, -0.6, math.radians(-30.0)), (0.0, 0.1), ()),
}
# the hub's part: what the tool prints is kept on the map
HUB = """
import json, subprocess, sys
from forklift_core.live import site_platforms as sp
root, map_id, *cmd = sys.argv[1:]
p, said, ids = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True), None, sp.scan_ids("s1")
for line in p.stdout:
    print(line, end="", flush=True)
    if line.startswith("PLATFORM "):
        said = json.loads(line[9:])
        sp.swap(root, map_id, ids, sp.scanned("s1", said, False))
code = p.wait()
sp.swap(root, map_id, ids, sp.scanned("s1", said, True) if said else [])
sys.exit(code)
"""


class Seer(threading.Thread):
    """pallet_cam.py's place: the cells of what the truck has before it, asked for in ask.json."""

    def __init__(self, looks, truth, boards, at):
        super().__init__(daemon=True)
        self.looks, self.truth, self.boards, self.at_, self.ends, self.asked = looks, truth, boards, at, threading.Event(), []

    def run(self):
        while not self.ends.wait(0.02):
            (self.looks / "live.jpg").write_text("x")
            if (self.looks / "ask.json").exists():
                me = json.loads((self.looks / "ask.json").read_text())
                (self.looks / "ask.json").unlink()
                x, y, w = self.truth.now()
                got, lens = None, (LENS, 0.0, HIGH)
                p = look((x, y, w), self.boards, self.at_, lens=HIGH, seed=len(self.asked), lens_x=LENS)
                surface = me["platform"] or None
                c, top, high = cells(p, lens, surface_m=surface, near=None if surface else me["near"])
                if surface or top:
                    got = {"cells": np.rint(c * (1000, 1000, 10)).astype(int).tolist(), "surface_m": top, "lens": [LENS, 0.0], "lens_m": high}
                self.asked.append(((round(x, 2), round(y, 2), round(math.degrees(w))), got is not None))
                (self.looks / "answer.tmp").write_text(json.dumps({"id": me["id"], "platform": got}))
                (self.looks / "answer.tmp").replace(self.looks / "answer.json")


class Wire(threading.Thread):
    """Between the tool and the console: nothing goes through for ``CUT_S`` once ``when()``, and again at the next look -- the console started
    again under the tool."""

    CUT_S = 4.0

    def __init__(self, port, when):
        super().__init__(daemon=True)
        self.to, self.when, self.cuts, self.ends, self.pairs = port, list(when), [], threading.Event(), []
        self.s = socket.create_server(("127.0.0.1", 0))
        self.port = self.s.getsockname()[1]
        self.s.settimeout(0.05)

    def carry(self, a, b, first=False):
        with contextlib.suppress(OSError):
            while data := a.recv(65536):
                if first:  # the console asks for its own address
                    data, first = data.replace(f"127.0.0.1:{self.port}".encode(), f"127.0.0.1:{self.to}".encode()), False
                b.sendall(data)
        self.cut((a, b))

    @staticmethod
    def cut(pair):
        for q in pair:
            with contextlib.suppress(OSError):
                q.shutdown(socket.SHUT_RDWR)

    def both(self, a, b):
        with a, b:
            back = threading.Thread(target=self.carry, args=(b, a), daemon=True)
            back.start()
            self.carry(a, b, True)
            back.join()

    def run(self):
        until = 0.0
        while not self.ends.is_set():
            if self.when and self.when[0]():
                self.when.pop(0)
                until = time.monotonic() + self.CUT_S
                self.cuts.append(time.monotonic())
                for pair, _ in self.pairs:
                    self.cut(pair)
            try:
                a, _ = self.s.accept()
            except TimeoutError:
                continue
            a.settimeout(None)
            if time.monotonic() < until:
                a.close()
                continue
            b = socket.create_connection(("127.0.0.1", self.to))
            self.pairs.append(((a, b), threading.Thread(target=self.both, args=(a, b), daemon=True)))
            self.pairs[-1][1].start()
        for pair, thread in self.pairs:
            self.cut(pair)
            thread.join()
        self.s.close()


def covered(boxes, x, y, more=0.0):
    ok = np.zeros(x.shape, bool)
    for bx, by, w, depth, width in boxes:
        u, v = (x - bx) * math.cos(w) + (y - by) * math.sin(w), (y - by) * math.cos(w) - (x - bx) * math.sin(w)
        ok |= (np.abs(u) < depth / 2 + more) & (np.abs(v) < width / 2 + more)
    return ok


@pytest.mark.slow
@pytest.mark.parametrize("name, cut", [*((k, False) for k in CASES), ("two_widths", True)], ids=[*CASES, "two_widths_cut_twice"])
def test_a_platform_touched_on_the_map_is_gone_round_and_measured(run, tmp_path, monkeypatch, name, cut):  # noqa: F811
    boards, at, touched, blocks = CASES[name]
    x, y, _ = on(at, (*touched, 0.0))
    looks, kept = tmp_path / "looks", {}
    looks.mkdir()

    def drive(port, truth):
        kept["cam"] = Seer(looks, truth, boards, at)
        kept["cam"].start()
        asyncio.run(rolled_a_little(port))
        root, t0 = tmp_path / "a", time.monotonic()
        if cut:
            def driving():  # under way to its next stand
                x0, y0, _ = kept.setdefault("from", truth.now()) if kept["cam"].asked else (math.nan, math.nan, 0.0)
                return math.dist(truth.now()[:2], (x0, y0)) > 0.4

            asked = kept["cam"].asked
            kept["wire"] = Wire(port, [driving, lambda: len(asked) > 1 and (looks / "ask.json").exists() or len(asked) > 2])
            kept["wire"].start()
            port = kept["wire"].port
        kept["t0"], kept["root"], kept["map"] = t0, root, json.loads((root / "drive_map.json").read_text())["map_id"]
        return subprocess.Popen([sys.executable, "-u", "-c", HUB, str(root), kept["map"], sys.executable, "-u", str(REPO / "tools/hwday/platform_scan.py"),
                                 "--at", f"{x:.3f}", f"{y:.3f}", "--port", str(port), "--repo", str(REPO), "--looks", str(looks), "--runs-dir", str(root / "runs"),
                                 "--log-dir", str(tmp_path / "logs")], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    monkeypatch.setattr(hil, "BLOCKS", list(blocks))
    try:
        a = _attempt(run, tmp_path / "a", drive=drive, friction=STIFF, view="measured", real=True, load=None, time_s=900.0)
    finally:
        for k in ("cam", "wire"):
            if k in kept:
                kept[k].ends.set()
        if "wire" in kept:
            kept["wire"].join(5.0)
    got, warning = sp.read_platforms(kept["root"], kept["map"])
    real = [(*on(at, (bx, by, 0.0)), depth, width) for bx, by, depth, width in boards]
    gap = min(apart(b, q, BODY) for _, q in a["truth_path"] for b in real)
    gx, gy = np.meshgrid(np.arange(at[0] - 2, at[0] + 2, 0.01), np.arange(at[1] - 2, at[1] + 2, 0.01))
    mine, true = covered([(*p["pose"], p["depth_m"], p["width_m"]) for p in got], gx, gy), covered(real, gx, gy)
    drawn = [(*p["pose"], p["depth_m"], p["width_m"]) for p in got]
    short, over = (int((q & ~covered(b, gx, gy, OFF_M)).sum()) for q, b in ((true, drawn), (mine, real)))  # cm2 farther out than that
    same = float((mine & true).sum() / max(1, (mine | true).sum()))
    unseen = sorted({k for p in got for k in p.get("unseen", ())})
    rows = [json.loads(q) for f in (tmp_path / "logs").glob("*_platform_scan_*.jsonl") for q in f.read_text().splitlines()]
    moves = [m["mono_ns"] / 1e9 for m in rows if m["e"] in ("scan_look", "result")]
    evidence = {"same": round(same, 3), "short_cm2": short, "over_cm2": over, "gap_m": round(gap, 3), "unseen": unseen, "looks": kept["cam"].asked, "took_s": round(moves[-1] - moves[0], 1) if moves else None,
                "no_way": [m["key"] for m in rows if m["e"] in ("scan_no_way", "scan_not_there")], "room": _touched(a["truth_path"]),
                "why": [q for q in a["page"]["out"].splitlines() if "중단" in q], "parts": [[round(v, 3) for v in (*p["pose"], p["depth_m"], p["width_m"])] for p in got]}
    if cut:
        evidence["cuts"] = len(kept["wire"].cuts)
    rt_evidence._line({"platform_scan": name}, evidence)
    print(a["page"]["out"])
    print("SCAN", name, json.dumps(evidence, ensure_ascii=False), flush=True)
    assert a["page"]["code"] == 0 and warning is None and evidence["room"] is None, evidence
    assert gap > 0.03, evidence  # nothing but this tells the truck of a platform
    if cut:
        assert evidence["cuts"] == 2 and a["page"]["out"].count("--- 이어서 잽니다") >= 2, evidence
    assert not a["r"].b.arbiter.armed and a["r"].b.arbiter.lease is None
    if name == "long_and_shut_in":  # its back is seen from nowhere the truck can go: said, and guessed no farther than was seen
        assert same > 0.6 and over == 0 and (unseen in (["back"], ["front"]) or unseen == [] and short == 0), evidence  # by which way its yaw is
    else:
        assert same > 0.88 and short == over == 0 and unseen == [], evidence
