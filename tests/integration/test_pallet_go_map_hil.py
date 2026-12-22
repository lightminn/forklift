"""tools/hwday/pallet_go.py go: from across the room to the forks in the pallet, on test_goto_drive_hil.py's bridge, map, goto
client and true pose (the model's steering is the loose link's measured table; STIFF: its motor stands short, as the
truck's). The pallet is where the LiDAR does not see it; the camera is a stand-in on the true pose.

One test, one whole run (3-6 minutes). What must be true at the end is ``judge``'s: ``in``, the forks as deep as they are
to go; or stopped, with the reason told; and in both nothing touched -- the room, and the pallet where it then stood
(``struck``: the body against the deck, the blades against what is beside the openings). The runs marked ``slow`` are left
out of a run of all tests (tests/conftest.py): name this file, with -k and a test's name, for each part.

The model knows no contact: a pallet struck is found in the true path afterwards, it does not stop the truck here."""

from __future__ import annotations

import asyncio
import json
import math
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np
import pytest
import test_goto_drive_hil as hil
from goto_page import Probe, nudge
from test_goto_drive_hil import (  # noqa: F401
    REPO,
    STIFF,
    STIFFEST,
    STIFFEST_ROLLING,
    _attempt,
    _moved_from,
    _touched,
    mcu_model,
    run,
)
from test_pallet_go_hil import Camera

FACE = (5.4, 0.3, 0.0)  # the pallet's: the goal about 3 m ahead of the start, 0.3 m aside
BACK_M = 1.5 + 0.959  # the rear axle before the marked face where the drive over the map ends
FLOOR = (-4.2, 0.8, -1.5, 1.5)  # what pallet_go.py asks to be cleared, in the pallet's frame
BLADE_FROM_M, BLADE_HALF_M = 1.29 - 0.346, 0.0275  # the blades' root from the rear axle; half a blade's width
STOPPED = "멈춤 또는 모드 바뀜"
GIVEN_UP = "끝: no_path|정한 횟수 안에 못 맞춤|사람이 봅니다|팔레트를 읽지 못함"  # its own ways of not going in


# --------------------------------------------------------------------------------------------- the pallet and the mark
def on(frame, at):
    """``at`` (m, m, rad), given in ``frame``, as the map has it."""
    (x, y, w), (a, b, v) = frame, at
    return x + a * math.cos(w) - b * math.sin(w), y + a * math.sin(w) + b * math.cos(w), math.remainder(w + v, 2 * math.pi)


def seen_from(frame, p):
    """``on``'s way back: the map's ``p`` in ``frame``."""
    dx, dy, c, s = p[0] - frame[0], p[1] - frame[1], math.cos(frame[2]), math.sin(frame[2])
    return dx * c + dy * s, dy * c - dx * s, math.remainder(p[2] - frame[2], 2 * math.pi)


def before(goal):
    """The face of a pallet the drive over the map ends before with the rear axle at ``goal`` (m, m, deg)."""
    return on((goal[0], goal[1], math.radians(goal[2])), (BACK_M, 0.0, 0.0))


def off(face, ahead, aside, deg):
    return on(face, (ahead, aside, math.radians(deg)))


def cleared(*faces):
    """The room's blocks less those on the floor before one of ``faces``: the person cleared it, as the script asks. The
    align itself knows nothing of the map."""
    out = []
    for block in hil.BLOCKS:
        grid = np.stack(np.meshgrid(np.linspace(*block[:2], 9), np.linspace(*block[2:], 9)), -1).reshape(-1, 2)
        own = [seen_from(f, (*q, 0.0)) for f in faces for q in grid]
        if not any(FLOOR[0] <= x <= FLOOR[1] and FLOOR[2] <= y <= FLOOR[3] for x, y, _ in own):
            out.append(block)
    return out


def struck(path, faces, shape):
    """The first (s, pose in the pallet's frame, what) where the truck meets the pallet over the true ``path``; ``faces``:
    (from when, the pallet's face or None: taken away). The blades may be behind the face in the openings only."""
    blade = [(a, e) for a in np.linspace(BLADE_FROM_M, shape.axle_tip, 36) for e in np.linspace(-BLADE_HALF_M, BLADE_HALF_M, 5)]
    blades = [(a, at + e) for at in shape.blades_at for a, e in blade]
    body = [(a, b) for a in np.linspace(hil.BODY[0], BLADE_FROM_M, 40) for b in (hil.BODY[2], hil.BODY[3])]
    body += [(a, b) for b in np.linspace(hil.BODY[2], hil.BODY[3], 30) for a in (hil.BODY[0], BLADE_FROM_M)]
    half, open_half = shape.width / 2.0, shape.side_room + BLADE_HALF_M
    deck = [(a, b) for a in np.linspace(0.0, shape.depth, 10) for b in np.linspace(-half, half, 14)]
    path = [*path[::10], path[-1]]  # every 10 ms
    for (t0, face), (t1, _) in zip(faces, [*faces[1:], (math.inf, None)], strict=True):
        part = [(t, q) for t, q in path if t0 <= t < t1]
        if face is None or not part:
            continue
        t, p = np.array([q[0] for q in part]), np.array([q[1] for q in part])
        dx, dy, w = p[:, 0] - face[0], p[:, 1] - face[1], p[:, 2] - face[2]
        x, y = dx * math.cos(face[2]) + dy * math.sin(face[2]), dy * math.cos(face[2]) - dx * math.sin(face[2])
        c, s = np.cos(w), np.sin(w)

        def there(points, x=x, y=y, c=c, s=s):
            a, b = np.array(points).T
            return x[:, None] + np.outer(c, a) - np.outer(s, b), y[:, None] + np.outer(s, a) + np.outer(c, b)

        def inside(px, py):
            return (px >= 0.0) & (px <= shape.depth) & (np.abs(py) <= half)

        px, py = there(blades)
        beside = inside(px, py) & (np.min([np.abs(py - at) for at in shape.blades_at], axis=0) > open_half)
        dax, day = np.array(deck).T[0] - x[:, None], np.array(deck).T[1] - y[:, None]
        ax, ay = dax * c[:, None] + day * s[:, None], day * c[:, None] - dax * s[:, None]
        under = (ax >= hil.BODY[0]) & (ax <= BLADE_FROM_M) & (ay >= hil.BODY[2]) & (ay <= hil.BODY[3])
        hits = [(beside.any(axis=1), "blade"), (inside(*there(body)).any(axis=1) | under.any(axis=1), "body")]
        first = [(int(np.argmax(h)), what) for h, what in hits if h.any()]
        if first:
            k, what = min(first)
            return float(t[k]), (float(x[k]), float(y[k]), float(w[k])), what
    return None


# ----------------------------------------------------------------------------------------------------------- the camera
class Eye(Camera):
    """The camera on the model's true pose, reading where pallet_look.py does: surely with the lens within 0.70 m, roughly
    to 1.8 m. Its errors are pallet_align_sim.py's: (m along, m aside, deg about the face). ``refuse`` / ``fail``: the looks
    (0 the first) that do not read the pallet / give no answer of their own; ``near_refused``: the first near ones."""

    def __init__(self, looks, truth, face, *, near=(0.0, 0.0, 0.0), far=(-0.04, 0.03, 3.0), noise=None, seed=0, refuse=(),
                 fail=(), near_refused=0):
        super().__init__(looks, None, None)
        self.truth, self.ends = truth, threading.Event()
        self.faces = [(0.0, face)]  # (since when, where): a pallet moved, or None: taken away
        self.near, self.far, self.refuse, self.fail, self.near_refused = near, far, refuse, fail, near_refused
        self.noise, self.rng = noise, np.random.default_rng(seed)
        self.at = []  # when each look was asked (monotonic s)

    def place(self, face):
        self.faces.append((time.monotonic(), face))

    def follow(self):
        face = self.faces[-1][1]
        if face is None:
            return
        self.pose = seen_from(face, self.truth.now())
        room = self.shape.room(self.pose)
        if room is not None and abs(self.pose[1]) < 0.3:
            self.worst = room if self.worst is None else min(self.worst, room)

    def range(self, p):
        """near, far or None: what the reader makes of the pallet from ``p``."""
        lens, side, deg = self.shape.lens(p), p[0] * math.sin(p[2]) - p[1] * math.cos(p[2]), abs(math.degrees(p[2]))
        if deg >= 30.0 or not 0.0 < lens < 1.8 or abs(side) > math.tan(math.radians(25.0)) * lens:
            return None
        return "near" if lens <= 0.70 and abs(side) < 0.30 else "far" if abs(side) < 0.60 else None

    def reads(self, p, how):
        """The face in base_link as a look from ``p`` gives it, its errors in."""
        (ex, ey, ew), (m, deg) = (self.near, (0.003, 0.3)) if how == "near" else (self.far, (0.04, 4.0))
        if self.noise is not None:
            dx, dy, dw = self.rng.normal(0.0, 1.0, 3) * self.noise
            ex, ey, ew = ex + m * dx, ey + m * dy, ew + deg * dw
        w = math.radians(ew)
        c, s = math.cos(w), math.sin(w)
        x, y, w = p[0] * c - p[1] * s + ex, p[0] * s + p[1] * c + ey, p[2] + w
        c, s = math.cos(w), math.sin(w)
        return [-x * c - y * s + self.rear_x, x * s - y * c, -w]

    def answer(self):
        me = json.loads((self.looks / "ask.json").read_text())
        (self.looks / "ask.json").unlink()
        k, how = len(self.asked), None if self.faces[-1][1] is None else self.range(self.pose)
        if how == "near" and self.near_refused > 0:
            self.near_refused, how = self.near_refused - 1, None
        how = None if k in self.refuse else how
        lens = round(self.shape.lens(self.pose), 2)
        self.asked.append((lens, me["far"]))
        self.at.append(time.monotonic())
        if k not in self.fail:
            g = {"id": me["id"], "ok": how == "near", "live": True, "from": time.time(), "at": time.time(), "lines": ["x"],
                 "say": ["x"], "stops": [] if how == "near" else ["not_read"]}
            if how is not None:
                face = self.reads(self.pose, how)
                g.update({"face": face} if how == "near" else {"rough": {"face": face}})
            (self.looks / "latest.json").write_text(json.dumps(g))
        (self.looks / "answer.json").write_text(json.dumps({"id": me["id"], "ok": how == "near", "lines": ["보기 시험"]}))

    def loop(self):
        while not self.ends.wait(0.02):
            self.follow()
            (self.looks / "live.jpg").write_text("x")
            if (self.looks / "ask.json").exists():
                self.answer()


# -------------------------------------------------------------------------------------------- what happens on the way
class Job:
    """The run under way, for a test's ``then(job)``: its own thread, waiting for a moment of the run and doing one thing."""

    def __init__(self, port, truth, cam, feed, proc, logs):
        self.port, self.truth, self.cam, self.feed, self.proc, self.logs = port, truth, cam, feed, proc, logs
        self.at = self.got = self.failed = None  # when the thing was done, what came of it, what went wrong here
        self._off, self._rest, self._rows = 0, b"", []

    def rows(self):
        """The script's own log so far, less its ticks and states."""
        for path in self.logs.glob("*_pallet_go_*.jsonl"):
            with open(path, "rb") as f:
                f.seek(self._off)
                new = f.read()
            self._off += len(new)
            *whole, self._rest = (self._rest + new).split(b"\n")
            self._rows += [m for m in map(json.loads, whole) if m["e"] not in ("tick", "state")]
        return self._rows

    def doing(self, what):
        do = [m["what"] for m in self.rows() if m["e"] == "do"]
        return bool(do) and do[-1][0] == what

    def until(self, ok, wait_s=560.0):
        end = time.monotonic() + wait_s
        while not ok():
            if self.proc.poll() is not None or time.monotonic() > end:
                raise AssertionError("the run was over before the moment waited for")
            time.sleep(0.02)

    def run(self, then):
        try:
            then(self)
        except BaseException as exc:  # noqa: BLE001 -- told by the test, in the run's own thread
            self.failed = exc


async def page(port, name):
    p = Probe(port, {})
    p.client_id, p.relock = name, False
    await p.open()
    return p


async def rolled_a_little(port):
    """The person's part before it: forward and back on the console page, so that the wheels are seen turning."""
    p = await page(port, "page")
    p.lease_id = (await p.request("lease_request"))["lease_id"]
    await nudge(p)
    await p.request("lease_release")
    await p.ws.close()


def press_stop(job, when):
    """STOP on another page, open all along, which holds no lease: at ``when()``."""
    async def go():
        p = await page(job.port, "person")
        await asyncio.to_thread(job.until, when)
        job.got = await p.request("stop", source="key")
        job.at = time.monotonic()
        await p.ws.close()
    asyncio.run(go())


def take_the_lease(job, keep):
    """Another page asks for the lease from the moment the drive has arrived, and has it before the script asks again;
    ``keep``: until the script is over, or given back at once."""
    async def go():
        p = await page(job.port, "other")
        while (((p.state or {}).get("goto") or {}).get("status") or {}).get("phase") != "arrived":
            if job.proc.poll() is not None:
                raise AssertionError("the drive never arrived")
            await asyncio.sleep(0.005)
        r = await p.request("lease_request")
        while r is None or r["t"] != "ack":
            if job.proc.poll() is not None:
                raise AssertionError("the script had the lease first")
            r = await p.request("lease_request")
        p.lease_id, job.at = r["lease_id"], time.monotonic()
        if not keep:
            await p.request("lease_release")
        while job.proc.poll() is None:
            await asyncio.sleep(0.05)
        await asyncio.sleep(0.3)
        job.got = ((p.state or {}).get("lease") or {}).get("holder")
        if keep:
            await p.request("lease_release")
        await p.ws.close()
    asyncio.run(go())


# ------------------------------------------------------------------------------------------------------------- the run
def go(run, base, *, until, face=FACE, mark=None, friction=None, view="round", real=False, stop_at=None, then=None, lift=False,  # noqa: F811
       **eye):
    """One run of ``pallet_go.py go`` to the pallet at ``face``, marked at ``mark`` (None: right). ``then(job)``: what else
    happens. ``lift``: the board of the truck, its lift without a sensor. Returns (_attempt's, the camera, the job)."""
    looks, jobs = base / "looks", []
    looks.mkdir(parents=True)
    mark, feeds = face if mark is None else mark, []

    class Feed(hil.TruthFeed):
        cut = False

        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            feeds.append(self)

        def poll(self):
            return [] if self.cut else super().poll()

    def lifting(*extra, **kw):
        r = run(*extra, "--kth-invalid-at-ms", "H:500", "--lift-open", "0.02:0.02", **kw)
        r.b.core.lift_open_board = True
        return r

    def drive(port, truth):
        cam = Eye(looks, truth, face, **eye)
        job = Job(port, truth, cam, feeds[0], None, base / "logs")
        jobs.append(job)
        threading.Thread(target=cam.loop, daemon=True).start()
        end = time.monotonic() + 5.0
        while not (looks / "live.jpg").exists() and time.monotonic() < end:
            time.sleep(0.02)
        asyncio.run(rolled_a_little(port))
        p = subprocess.Popen([sys.executable, str(REPO / "tools/hwday/pallet_go.py"), "go", "--pallet", str(mark[0]), str(mark[1]),
                              str(math.degrees(mark[2])), "--until", until,
                              "--port", str(port), "--repo", str(REPO), "--looks", str(looks), "--runs-dir", str(base / "a" / "runs"),
                              "--log-dir", str(base / "logs")], stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        job.proc = p
        if stop_at is not None:
            def watch():
                while p.poll() is None and truth.now()[0] < stop_at:
                    time.sleep(0.05)
                p.send_signal(signal.SIGINT)
            threading.Thread(target=watch, daemon=True).start()
        if then is not None:
            job.thread = threading.Thread(target=job.run, args=(then,), daemon=True)
            job.thread.start()
        return p

    with pytest.MonkeyPatch.context() as mp:
        mp.setattr(hil, "BLOCKS", cleared(face, mark))
        mp.setattr(hil, "TruthFeed", Feed)
        if lift:
            mp.setattr(hil.tb, "open_press_board", lambda product: True)
        try:
            a = _attempt(lifting if lift else run, base / "a", drive=drive, friction=friction, view=view, real=real)
        finally:
            for job in jobs:
                job.cam.ends.set()
        a["room"] = _touched(a["truth_path"])
    job = jobs[0]
    if then is not None:
        job.thread.join(timeout=10.0)
    cam = job.cam
    a["struck"] = struck(a["truth_path"], cam.faces, cam.shape)
    print(a["page"]["out"], cam.asked, cam.pose, cam.worst, a["truth"], a["struck"], job.got, job.failed, json.dumps(a["timing"]))
    return a, cam, job


def judge(a, cam, job, end, *, why=GIVEN_UP):
    """``end``: in; out (stopped by one of its reasons ``why``, a pattern); either. Nothing touched in any; the truck
    disarmed, the lease given back. Returns how it ended."""
    out, ends = a["page"]["out"], {0: "in", 1: "out"}.get(a["page"]["code"])
    assert job.failed is None, (job.failed, out)
    assert a["room"] is None and a["struck"] is None, (a["room"], a["struck"], out)
    assert ends == end or end == "either" and ends is not None, out
    assert not a["r"].b.arbiter.armed and a["r"].b.arbiter.lease is None
    if ends == "in":
        assert -cam.shape.tip(cam.pose) == pytest.approx(cam.shape.insert, abs=0.025), cam.pose  # truly, behind the face
        assert cam.shape.room(cam.pose) > 0.0 and not a["mcu_stops"], (cam.pose, a["mcu_stops"])
    else:
        assert re.search(rf"중단: .*(?:{why})", out), out
    return ends


@pytest.mark.parametrize("friction", [None, STIFF], ids=["free", "stiff"])  # stiff: the motor stands short, as the truck's
def test_from_across_the_room_to_the_forks_in_the_pallet(run, tmp_path, friction):  # noqa: F811
    a, cam, job = go(run, tmp_path, until="in", friction=friction)
    judge(a, cam, job, "in")
    assert cam.worst > 0.0
    goal = [e for e in a["goto_events"] if e["event"] == "goal"][0]
    assert goal["avoid"][0][:2] == pytest.approx([FACE[0] + cam.shape.depth / 2, FACE[1]])
    assert a["strict"][:3] == [(False, True), (True, False), (False, True)]  # the strict permit for the drive over the map only


def test_ended_on_the_way_the_truck_stops_there(run, tmp_path):  # noqa: F811
    a, cam, _ = go(run, tmp_path, until="in", stop_at=1.0)
    assert a["page"]["code"] == 130 and not cam.asked, a["page"]["out"]
    ended = [e for e in a["goto_events"] if e["event"] == "goal_end"]
    assert ended and ended[0]["end"] == "stopped" and a["r"].b.arbiter.mode == "STOPPED" and not a["r"].b.arbiter.armed
    assert a["truth"][0] < 1.5


# ------------------------------------------------------------------------------- where the pallet stands, how it is turned
# the goal the drive over the map ends at (rear axle: m, m, deg): the pallet 2.459 m on from it, turned as it is
PLACES = {"0-right": (2.9, -0.5, 0.0), "10-left": (2.9, 0.6, 10.0), "10-right": (2.9, -0.6, -10.0), "20-left": (2.9, 0.9, 20.0),
          "20-right": (2.9, -0.9, -20.0), "30-left": (2.9, 0.0, 30.0),  # with a turn back on the way
          "30-right": (2.9, -1.1, -30.0)}


@pytest.mark.slow
@pytest.mark.parametrize("goal", PLACES.values(), ids=PLACES)
def test_places(run, tmp_path, goal):  # noqa: F811
    """In, wherever it stands: with the measured steering, its motor standing short, and the scans with the truck's own
    blind parts."""
    a, cam, job = go(run, tmp_path, until="in", face=before(goal), friction=STIFF, view="measured", real=True)
    judge(a, cam, job, "in")


@pytest.mark.slow
@pytest.mark.parametrize("goal", [PLACES["10-left"], PLACES["20-right"]], ids=["10-left", "20-right"])
def test_lift(run, tmp_path, goal):  # noqa: F811
    """The whole of it, the forks up by drive time. How high they went is not to be read here: the measured lift runs the
    other way round (lift_timed.yaml reverse), which the model's does not. The time its motor was on is."""
    a, cam, job = go(run, tmp_path, until="lift", face=before(goal), friction=STIFF, lift=True)
    judge(a, cam, job, "in")
    asked = [m for m in job.rows() if m["e"] == "lift"][0]["press_s"]
    rows = map(json.loads, (tmp_path / "a" / "runs" / "one" / "teleop.jsonl").read_text().splitlines())
    ns = [(m["host_ns"], m["duty_e4"][3] != 0) for m in rows if m.get("t") == "state"]
    on_s = sum(b[0] - a_[0] for a_, b in zip(ns[:-1], ns[1:], strict=True) if a_[1]) / 1e9
    assert on_s == pytest.approx(asked, abs=0.25) and "놓음: " in a["page"]["out"], (on_s, asked)


# ----------------------------------------------------------------------------------------------- the mark is not the pallet
# (m beyond, m to the left, deg) of the mark from the pallet's face as it stands
MARKS = {"beyond": (0.3, 0.0, 0.0), "short": (-0.3, 0.0, 0.0), "left": (0.0, 0.3, 0.0), "right": (0.0, -0.3, 0.0),
         "15-left": (0.0, 0.0, 15.0), "15-right": (0.0, 0.0, -15.0), "right-15-right": (0.0, -0.3, -15.0)}
# both to the same side: the truck then stands 0.94 m aside, its outline within 10 cm of the floor's edge (1.5 m)
MARKS_FAR = {"right-15-left": (0.0, -0.3, 15.0), "left-15-right": (0.0, 0.3, -15.0)}


@pytest.mark.slow
@pytest.mark.parametrize("err", MARKS.values(), ids=MARKS)
def test_marks(run, tmp_path, err):  # noqa: F811
    """In all the same: the first look finds the pallet, the plan brings the truck before it."""
    a, cam, job = go(run, tmp_path, until="in", mark=off(FACE, *err), friction=STIFF)
    judge(a, cam, job, "in")


@pytest.mark.slow
@pytest.mark.parametrize("err", MARKS_FAR.values(), ids=MARKS_FAR)
def test_marks_at_the_floors_edge(run, tmp_path, err):  # noqa: F811
    """In, or left with ``no_path``: a first look or an arrival a little farther aside puts the start off the floor the
    plan keeps to, and one plan refused ends the run (pallet_align.Loop.drove)."""
    a, cam, job = go(run, tmp_path, until="in", mark=off(FACE, *err), friction=STIFF)
    judge(a, cam, job, "either", why="끝: no_path")


# ------------------------------------------------------------------------------------------ the camera and the steering
# the sideways error of every near look and its turn: once and twice what one hardware day left (plan 2026-12-22, 1.4)
CAMERAS = {"left": dict(near=(0.0, 0.005, 0.3), noise=1.0, seed=1), "right": dict(near=(0.0, -0.005, -0.3), noise=1.0, seed=2)}
CAMERAS_BAD = {"twice-left": dict(near=(0.0, 0.010, 0.6), noise=1.0, seed=3), "twice-right": dict(near=(0.0, -0.010, -0.6), noise=1.0, seed=4),
               "far-poor": dict(far=(0.06, -0.08, -8.0), noise=1.0, seed=5)}


@pytest.mark.slow
@pytest.mark.parametrize("eye", CAMERAS.values(), ids=CAMERAS)
def test_cameras(run, tmp_path, eye):  # noqa: F811
    judge(*go(run, tmp_path, until="in", friction=STIFF, **eye), "in")


@pytest.mark.slow
@pytest.mark.parametrize("eye", CAMERAS_BAD.values(), ids=CAMERAS_BAD)
def test_cameras_twice_as_far_off(run, tmp_path, eye):  # noqa: F811
    """In, or given up; the forks touch nothing either way."""
    judge(*go(run, tmp_path, until="in", friction=STIFF, **eye), "either")


@pytest.mark.slow
@pytest.mark.parametrize("friction", [STIFFEST, STIFFEST_ROLLING], ids=["stiffest", "stiffest-rolling"])
def test_steering_that_stands_farther_short(run, tmp_path, friction):  # noqa: F811
    """In, or given up where the play is not pushed out: never in with a bend that touches."""
    judge(*go(run, tmp_path, until="in", friction=friction), "either")


# ---------------------------------------------------------------------------------------------------------- STOP, the lease
def on_the_map(job):
    return job.truth.now()[0] > 1.0


def at_the_look(job):
    return bool(job.cam.asked)


def to_the_stand(job):
    """0.15 m from where the first look was taken."""
    return job.doing("drive") and job.truth.at(job.cam.at[0]) and math.dist(job.truth.now()[:2], job.truth.at(job.cam.at[0])[:2]) > 0.15


def forks_in(job):
    return job.doing("in") and job.cam.shape.tip(job.cam.pose) < -0.05


STOPS = {"on-the-map": (on_the_map, "이동이 도착으로 끝나지 않음"), "at-the-look": (at_the_look, STOPPED),
         "to-the-stand": (to_the_stand, STOPPED), "forks-in": (forks_in, STOPPED)}


@pytest.mark.slow
@pytest.mark.parametrize("when, why", STOPS.values(), ids=STOPS)
def test_stop(run, tmp_path, when, why):  # noqa: F811
    """Stopped where it was, by the person's STOP; nothing arms it or clears the STOP after."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=lambda job: press_stop(job, lambda: when(job)))
    judge(a, cam, job, "out", why=why)
    assert job.got["t"] == "ack" and a["r"].b.arbiter.mode == "STOPPED"
    moved, still = _moved_from(a["truth_path"], job.at)[0], _moved_from(a["truth_path"], job.at + 0.8)[0]
    assert moved < 0.15 and still < 0.01, (moved, still)  # the stop's own way: 3.7 cm from 0.10 m/s on the truck
    assert cam.shape.tip(cam.pose) > (-cam.shape.insert + 0.05 if when is forks_in else 0.0)


LEASE = "쥐고 있음|lease_request 거부|조종권을 받는 사이 STOP 이나 모드 변경"


@pytest.mark.slow
def test_lease_taken_right_after_the_arrival(run, tmp_path):  # noqa: F811
    """Not aligned: another page has the truck, and keeps it."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=lambda job: take_the_lease(job, True))
    assert job.failed is None, (job.failed, a["page"]["out"])
    assert job.got == "other", (job.got, a["page"]["out"])
    judge(a, cam, job, "out", why=LEASE)
    assert not cam.asked and _moved_from(a["truth_path"], job.at)[0] < 0.01


@pytest.mark.slow
def test_lease_taken_and_given_back_right_after_the_arrival(run, tmp_path):  # noqa: F811
    """Refused by the control generation, or in: the script goes on by the generation of the first state that shows the
    arrival, and a lease given back before that state is not seen by it. No STOP is lost by that (the mode says it)."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=lambda job: take_the_lease(job, False))
    if judge(a, cam, job, "either", why=LEASE) == "out":
        assert not cam.asked and _moved_from(a["truth_path"], job.at)[0] < 0.01


# -------------------------------------------------------------------------------- the pallet not read, or not where it was
@pytest.mark.slow
@pytest.mark.parametrize("eye", [dict(refuse=(0, 1)), dict(near_refused=2)], ids=["far-twice", "near-twice"])
def test_looks_refused(run, tmp_path, eye):  # noqa: F811
    """Twice not read: 0.2 m nearer from afar, 0.3 m back from near, looked again, and in."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, **eye)
    judge(a, cam, job, "in")
    shifts = [m["what"][1] for m in job.rows() if m["e"] == "do" and m["what"][0] == "shift"]
    assert shifts[:1] == [0.2 if "refuse" in eye else -0.3], shifts


def gone(job):
    job.until(lambda: job.truth.now()[0] > 1.0)
    job.cam.place(None)


@pytest.mark.slow
@pytest.mark.parametrize("eye, then", [(dict(refuse=range(99)), None), ({}, gone)], ids=["never-read", "taken-away"])
def test_looks_never_read(run, tmp_path, eye, then):  # noqa: F811
    """Given up after four looks and one step of 0.2 m on: it does not go on by the mark."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=then, **eye)
    judge(a, cam, job, "out", why="팔레트를 읽지 못함")
    assert len(cam.asked) == 4 and _moved_from(a["truth_path"], cam.at[0])[0] < 0.30


@pytest.mark.slow
def test_looks_that_fail(run, tmp_path):  # noqa: F811
    """A look with no result of its own ends it there, nothing rolled for it."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, fail=(0,))
    judge(a, cam, job, "out", why="보기가 실패함")
    assert len(cam.asked) == 1 and _moved_from(a["truth_path"], cam.at[0])[0] < 0.01


def pushed_on_the_way(job):
    job.until(lambda: job.truth.now()[0] > 1.0)
    job.cam.place(off(FACE, 0.10, 0.20, 8.0))


def pushed_after_the_first_look(job):
    job.until(lambda: job.doing("drive"))
    job.cam.place(off(FACE, 0.05, -0.10, -5.0))


@pytest.mark.slow
@pytest.mark.parametrize("then", [pushed_on_the_way, pushed_after_the_first_look], ids=["on-the-way", "after-the-first-look"])
def test_pallet_moved(run, tmp_path, then):  # noqa: F811
    """In where it stands now: every look goes by what it sees. (Moved after the last look, 13 cm before the face, nothing
    here sees it: only the wheels' current stops the truck, and the model has no contact to show that.)"""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=then)
    judge(a, cam, job, "in")
    assert len(cam.faces) == 2


# --------------------------------------------------------------------------------------------------------------- the scans
def cut_a_while(job):
    job.until(lambda: job.truth.now()[0] > 0.8)
    job.feed.cut, job.at = True, time.monotonic()
    time.sleep(3.0)
    job.feed.cut = False


def cut_for_good(job):
    job.until(lambda: job.truth.now()[0] > 0.8)
    job.feed.cut, job.at = True, time.monotonic()


def cut_at_the_align(job):
    job.until(lambda: job.doing("drive"))
    job.feed.cut, job.at = True, time.monotonic()


@pytest.mark.slow
@pytest.mark.parametrize("then", [cut_a_while, cut_at_the_align], ids=["3-s-on-the-map", "all-through-the-align"])
def test_scans_gone(run, tmp_path, then):  # noqa: F811
    """In: over the map the truck stands until they are back; the align does not go by them."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=then)
    judge(a, cam, job, "in")
    if then is cut_a_while:
        stood = a["truth_at"](job.at + 1.0), a["truth_at"](job.at + 3.0)
        assert math.dist(stood[0][:2], stood[1][:2]) < 0.02, stood


@pytest.mark.slow
def test_scans_gone_for_good(run, tmp_path):  # noqa: F811
    """The drive over the map ends without an arrival, and nothing is aligned from there."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=cut_for_good)
    judge(a, cam, job, "out", why="이동이 도착으로 끝나지 않음")
    assert not cam.asked and _moved_from(a["truth_path"], job.at + 1.0)[0] < 0.05


# ------------------------------------------------------------------------------- the cases themselves, without the model
ALL = {**{f"place-{k}": (before(g), before(g)) for k, g in PLACES.items()},
       **{f"mark-{k}": (FACE, off(FACE, *e)) for k, e in {"right": (0.0, 0.0, 0.0), **MARKS, **MARKS_FAR}.items()}}


@pytest.mark.parametrize("face, mark", ALL.values(), ids=ALL)
def test_every_case_has_its_way_and_its_floor(tmp_path, monkeypatch, face, mark):
    """The goal before the mark is reached as marked, the pallet where it truly stands neither in that way nor out of the
    first look, and the floor before it inside the room: a case that ends otherwise ends by the run."""
    import teleop_site_map

    from forklift_core.plant import steer_link as sl
    from forklift_core.planning.geometry import Footprint
    from forklift_core.survey import goto as gt

    monkeypatch.setattr(hil, "BLOCKS", cleared(face, mark))
    map_id = hil.write_bundle(tmp_path / "bundle")
    _, data, origin, res = teleop_site_map.read_bundle(str(tmp_path / "bundle"), map_id)
    room = gt.DriveMap(data, tuple(origin), float(res), tuple(map(float, hil.ZONE)), map_id)
    cfg, _ = gt.goto_planner(sl.load(use="loose"), math.radians(30.0), wheelbase_m=0.66, clearance_m=0.10)
    eye = Eye(tmp_path, None, face)
    goal, middle = on(mark, (-BACK_M, 0.0, 0.0)), on(mark, (eye.shape.depth / 2.0, 0.0, 0.0))
    snap = gt.snap_goal(room.avoiding([[*middle, eye.shape.depth, eye.shape.width]], gt.AVOID_PAD_M), Footprint(1.29, 0.17, 0.36),
                        cfg, (0.0, 0.0, 0.0), goal[:2], goal[2], clearance_m=cfg.clearance_m)
    assert snap.pose is not None and math.dist(snap.pose[:2], goal[:2]) < 0.05, snap.reason
    path = [(float(k), tuple(p)) for k, p in enumerate(np.asarray(snap.plan.poses, float)) for _ in range(10)]
    assert struck(path, [(0.0, face)], eye.shape) is None
    start = seen_from(face, goal)
    # marked 0.3 m short, the lens stands at the reader's far end (1.8 m): looked at again 0.2 m on
    nearer = start if mark != off(FACE, *MARKS["short"]) else (start[0] + 0.2, *start[1:])
    assert eye.range(nearer) == "far"
    for x in FLOOR[:2]:
        for y in FLOOR[2:]:
            q = on(face, (x, y, 0.0))
            assert -6.0 < q[0] < 6.6 and -5.0 < q[1] < 5.0, q


def test_the_mark_turned_15_deg_puts_the_truck_0_64_m_aside():
    p = seen_from(FACE, on(off(FACE, 0.0, 0.0, 15.0), (-BACK_M, 0.0, 0.0)))
    assert p == pytest.approx((-2.375, -0.636, math.radians(15.0)), abs=1e-3)
    p = seen_from(FACE, on(off(FACE, 0.0, -0.3, 15.0), (-BACK_M, 0.0, 0.0)))
    assert p[1] == pytest.approx(-0.936, abs=1e-3)


def test_struck_tells_the_openings_from_the_pallet(tmp_path):
    shape = Eye(tmp_path, None, FACE).shape
    faces = [(0.0, FACE)]

    def way(y, deg, to, w=FACE[2]):
        """In along the pallet's own x at ``y`` aside, turned ``deg``, until the rear axle is ``to`` past the start."""
        return [(k / 100.0, on(FACE, (-2.4 + k * 1e-3, y, math.radians(deg)))) for k in range(int(to * 1000))]

    deep = 2.4 - shape.axle_tip + shape.insert
    assert struck(way(0.0, 0.0, deep), faces, shape) is None
    assert struck(way(shape.side_room - 0.002, 0.0, deep), faces, shape) is None
    assert struck(way(shape.side_room + 0.004, 0.0, deep), faces, shape)[2] == "blade"
    assert struck(way(-shape.side_room - 0.004, 0.0, deep), faces, shape)[2] == "blade"
    assert struck(way(0.0, 4.0, deep), faces, shape)[2] == "blade"
    assert struck(way(0.0, 0.0, deep + 0.10), faces, shape)[2] == "body"  # the carriage against the face
    assert struck(way(0.45, 0.0, 3.0), faces, shape)[2] == "body"  # past it, too near
    assert struck(way(0.75, 0.0, 3.0), faces, shape) is None
    # a pallet moved into the way after the truck was in, and one taken away
    path = way(0.0, 0.0, deep)
    end = path[-1][0] + 0.01
    assert struck([*path, (end + 1.0, path[-1][1])], [*faces, (end, off(FACE, 0.0, 0.06, 0.0))], shape)[2] == "blade"
    assert struck(way(0.2, 0.0, deep), [(0.0, None)], shape) is None


def test_the_eye_reads_what_stands_there(tmp_path):
    eye = Eye(tmp_path, None, FACE, far=(0.0, 0.0, 0.0))
    for p in ((-2.459, 0.0, 0.0), (-2.375, -0.636, math.radians(15.0)), (-1.55, 0.04, math.radians(-3.0))):
        assert eye.pa.from_face(eye.reads(p, "far"), eye.rear_x) == pytest.approx(p, abs=1e-9)
    assert eye.range((-1.57, 0.0, 0.0)) == "near" and eye.range((-2.459, 0.0, 0.0)) == "far"
    assert eye.range((-2.80, 0.0, 0.0)) is None  # farther than anything was read from
    assert eye.range((-2.459, 0.65, 0.0)) is None and eye.range((-2.459, 0.0, math.radians(31.0))) is None
    assert eye.range((-1.42, 0.25, 0.0)) is None  # out of the picture's side
    # a turn of the reading is one about the face: 3 deg are 13 cm at the rear axle, none at the face
    off_by = Eye(tmp_path, None, FACE, far=(0.0, 0.0, 3.0))
    x, y, w = off_by.pa.from_face(off_by.reads((-2.459, 0.0, 0.0), "far"), eye.rear_x)
    assert (math.degrees(w), y) == pytest.approx((3.0, -0.129), abs=1e-3)
    # its scatter is the seed's
    a, b = (Eye(tmp_path, None, FACE, noise=1.0, seed=7).reads((-1.5, 0.0, 0.0), "near") for _ in range(2))
    assert a == b


def test_only_what_stands_on_the_floor_before_the_pallet_is_cleared():
    assert cleared(FACE) == hil.BLOCKS[1:]
    assert cleared((30.0, 30.0, 0.0)) == hil.BLOCKS
