"""tools/hwday/pallet_go.py go: from across the room to the forks in the pallet and up, on test_goto_drive_hil.py's bridge, map,
goto client and true pose (the model's steering is the loose link's measured table; STIFF: its motor stands short, as the
truck's). The pallet is where the LiDAR does not see it; the camera is a stand-in on the true pose.

One test, one whole run (3-6 minutes). What must be true at the end is ``judge``'s: ``in``, the forks as deep as they are
to go; or stopped, with the reason told; and in both nothing touched -- the room, and the pallet where it then stood
(``struck``: the body against the deck, the blades against what is beside the openings). How each run ended is a line of
the summary (LOOP_EVIDENCE, ``pallet_go``), a passed one's too: an ``either`` that always ends ``out`` is to be seen there.

The runs marked ``slow`` are left out of a run of all tests (tests/conftest.py). For them name this file alone, a part a
job, each well under an hour: pytest tests/integration/test_pallet_go_map_hil.py -k PART, PART one of
  test_places | 'test_marks and not edge' | 'edge or test_wheel or test_backs' | 'test_cameras or test_lift'
  'test_stop or test_lease' | 'test_looks or test_pallet_moved' | 'test_scans or test_steering or test_from_across or test_ended'
After a change of pallet_go.py, pallet_align.py, pallet_look.py, drive_run.py or the goto client: all of them.

The model knows no contact: a pallet struck is found in the true path afterwards, it does not stop the truck here."""

from __future__ import annotations

import asyncio
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest
import rt_evidence
import test_goto_drive_hil as hil
from goto_link_sim import perturbed
from goto_page import Probe, nudge
from test_goto_drive_hil import (  # noqa: F401
    REPO,
    STIFF,
    STIFFEST,
    STIFFEST_ROLLING,
    _attempt,
    _moved_from,
    _touched,
    bscan_t,
    mcu_model,
    run,
)
from test_pallet_go_hil import Camera, lifted_10cm

FACE = (5.4, 0.3, 0.0)  # the pallet's: the goal about 3 m ahead of the start, 0.3 m aside
BACK_M = 1.5 + 0.959  # how far back from the marked face the tests give the rear axle's place (the drive over the map ends 0.5 m nearer since 2026-12-23)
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


# goto's room and three blocks by its walls: with those before the pallet cleared it was the same turned round, and the look at
# the whole map asked a person which of the two places it was (tests/integration/test_pallet_round_hil.py has that one too)
ROOM = [*hil.BLOCKS, *hil.FAR_BLOCKS[2:], (-6.0, -5.2, 0.8, 2.8)]


def cleared(*faces, room=ROOM):
    """The room's blocks less those on the floor before one of ``faces``: the person cleared it, as the script asks. The
    align itself knows nothing of the map."""
    out = []
    for block in room:
        grid = np.stack(np.meshgrid(np.linspace(*block[:2], 9), np.linspace(*block[2:], 9)), -1).reshape(-1, 2)
        own = [seen_from(f, (*q, 0.0)) for f in faces for q in grid]
        if not any(FLOOR[0] <= x <= FLOOR[1] and FLOOR[2] <= y <= FLOOR[3] for x, y, _ in own):
            out.append(block)
    return out


def _met(p, mine, theirs):
    """Per pose of ``p`` (n x 3): whether the truck's rectangle ``mine`` (x0, x1, y0, y1 from the rear axle) meets
    ``theirs`` of the pallet's frame, by separating axes: exact, an edge met is a touch."""
    c, s = np.cos(p[:, 2])[:, None], np.sin(p[:, 2])[:, None]
    (ax, ay), (bx, by) = ((np.array([x0, x1, x1, x0]), np.array([y0, y0, y1, y1])) for x0, x1, y0, y1 in (mine, theirs))
    px, py = p[:, :1] + c * ax - s * ay, p[:, 1:2] + s * ax + c * ay
    dx, dy = bx - p[:, :1], by - p[:, 1:2]
    hit = np.ones(len(p), dtype=bool)
    for q, lo, hi in ((px, *theirs[:2]), (py, *theirs[2:]), (dx * c + dy * s, *mine[:2]), (dy * c - dx * s, *mine[2:])):
        hit &= (q.max(axis=1) >= lo) & (q.min(axis=1) <= hi)
    return hit


def struck(path, faces, shape, closed=False):
    """The first (s, pose in the pallet's frame, what) where the truck meets the pallet over the true ``path``, every tick
    of it; ``faces``: (from when, the pallet's face or None: taken away). The blades may be behind the face in the openings
    only: what is beside each is solid, as deep as the pallet. ``closed``: a box, all of it."""
    half, open_half = shape.width / 2.0, shape.side_room + BLADE_HALF_M
    edges = [-half, *(e for at in sorted(shape.blades_at) for e in (at - open_half, at + open_half)), half]
    solid = [(0.0, shape.depth, y0, y1) for y0, y1 in zip(edges[::2], edges[1::2], strict=True)]
    solid = [(0.0, shape.depth, -half, half)] if closed else solid
    blades = [(BLADE_FROM_M, shape.axle_tip, at - BLADE_HALF_M, at + BLADE_HALF_M) for at in shape.blades_at]
    body, deck = (hil.BODY[0], BLADE_FROM_M, *hil.BODY[2:]), (0.0, shape.depth, -half, half)
    for (t0, face), (t1, _) in zip(faces, [*faces[1:], (math.inf, None)], strict=True):
        part = [(t, q) for t, q in path if t0 <= t < t1]
        if face is None or not part:
            continue
        p = np.array([q for _, q in part], float)
        dx, dy, c, s = p[:, 0] - face[0], p[:, 1] - face[1], math.cos(face[2]), math.sin(face[2])
        own = np.column_stack((dx * c + dy * s, dy * c - dx * s, p[:, 2] - face[2]))
        hits = [(np.any([_met(own, b, w) for b in blades for w in solid], axis=0), "blade"), (_met(own, body, deck), "body")]
        first = [(int(np.argmax(h)), what) for h, what in hits if h.any()]
        if first:
            k, what = min(first)
            return float(part[k][0]), tuple(map(float, own[k])), what
    return None


# ----------------------------------------------------------------------------------------------------------- the camera
class Eye(Camera):
    """The camera on the model's true pose, reading where pallet_look.py does: surely with the lens within 0.80 m (all 11 looks
    from 0.51 to 0.80 m on 2026-12-23, once the reader took C's place for it), roughly
    to 1.8 m. Its errors are pallet_align_sim.py's: (m along, m aside, deg about the face). ``refuse`` / ``fail``: the looks
    (0 the first) that do not read the pallet / give no answer of their own; ``near_refused``: the first near ones. ``drawn``
    (unless FK_LOOKS=old): those refusals and none of the errors: the camera's picture is drawn with the truck's own (made_camera.py), and pallet_cam.py's
    answer to it told."""

    def __init__(self, looks, truth, face, *, near=(0.0, 0.0, 0.0), far=(-0.04, 0.03, 3.0), noise=None, seed=0, refuse=(),
                 fail=(), near_refused=0, askew=30.0, closed=False, drawn=True):
        super().__init__(looks, None, None)
        self.askew = askew  # deg about the face, read up to
        self.closed = closed  # what stands there is a box as large as the pallet, closed all round (the drawn picture and ``struck``)
        self.truth, self.ends, self.late = truth, threading.Event(), None
        self.faces = [(0.0, face)]  # (since when, where): a pallet moved, or None: taken away
        self.near, self.far, self.refuse, self.fail, self.near_refused = near, far, refuse, fail, near_refused
        self.noise, self.rng = noise, np.random.default_rng(seed)
        self.at = []  # when each look was asked (monotonic s)
        self.platform = None  # [x, y, rad, depth, width, surface] as it really stands, gone in over the side before its own x
        self.boards = []  # the platforms on the map, each as ``platform``: what is drawn where that is not said
        self.drawn, self.seed, self.busy = drawn and os.environ.get("FK_LOOKS") != "old", seed, None
        if self.drawn:
            import made_camera as mc

            self.seed += 1000 * int(os.environ.get("FK_LOOKS_SEED") or 0)
            threading.Thread(target=mc.apart, args=(mc.begun, REPO), daemon=True).start()
        self.forks = None  # ``() -> m`` the forks' height: how high over the platform asked for they are is told then
        self.lifted = None  # ``() -> m`` the same for the picture drawn alone: nothing is told of it
        self.others = []  # the faces of the pallets that stand on the floor beside the one gone to: drawn, and never answered for

    def place(self, face):
        self.faces.append((time.monotonic(), face))

    def follow(self):
        face = self.faces[-1][1]
        if face is None:
            return
        self.pose = seen_from(face, self.truth.now())
        if abs(self.pose[1] + self.shape.axle_tip * math.sin(self.pose[2])) < 0.3:  # before the pallet, not past its side
            self.deepest = max(self.deepest, -self.shape.tip(self.pose))
        room = self.shape.room(self.pose)
        if room is not None and abs(self.pose[1]) < 0.3:
            self.worst = room if self.worst is None else min(self.worst, room)

    def range(self, p):
        """near, far or None: what the reader makes of the pallet from ``p``."""
        lens, side, deg = self.shape.lens(p), p[0] * math.sin(p[2]) - p[1] * math.cos(p[2]), abs(math.degrees(p[2]))
        if deg >= self.askew or not 0.0 < lens < 1.8 or abs(side) > math.tan(math.radians(25.0)) * lens:
            return None
        return "near" if lens <= 0.80 and abs(side) < 0.30 else "far" if abs(side) < 0.60 else None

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
        if me.get("platform") is not None:
            return self.board(me["id"])
        k, how = len(self.asked), None if self.faces[-1][1] is None else self.range(self.pose)
        if self.drawn and k not in self.refuse and k not in self.fail and not (how == "near" and self.near_refused > 0):
            self.asked.append((round(self.shape.lens(self.pose), 2), me["far"]))
            self.at.append(time.monotonic())
            self.busy = threading.Thread(target=self.drawn_look, args=(me, k, self.busy), daemon=True)
            return self.busy.start()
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
            if self.forks is not None:
                high, on_m = self.forks(), me.get("on_m") or 0.0
                real = getattr(self.forks, "platform_m", None)  # its top seen with the floor beside it once the forks are near over it
                if on_m and real is not None and abs(high - real) < 0.012 + 0.15 * on_m:
                    on_m = real
                    g["step_m"] = real
                g.update({"on_m": on_m, "over_m": high - on_m if abs(high - on_m) < 0.012 + 0.15 * on_m else None} if on_m else {"lens_m": sys.modules["pallet_look"].LENS_DOWN_M + high if high < 0.30 else None})
            self.tell("latest.json", g)
        self.tell("answer.json", {"id": me["id"], "ok": how == "near", "lines": ["보기 시험"]})

    def drawn_look(self, me, k, last):
        if last is not None:
            last.join()  # one look after the other, as the camera's own
        try:
            self.told = self.drawn_answer(me, k)
        except Exception as e:  # noqa: BLE001 - told as a look that gave nothing: the next one is asked
            self.told = [("answer.json", json.dumps({"id": me["id"], "ok": False, "lines": [f"보기 시험이 잘못됨: {e!r}"]}))]

    def drawn_answer(self, me, k):
        """What pallet_cam.py's own code answers to 8 drawn frames of what stands there now."""
        import made_camera as mc

        out, truth, began = self.looks / "drawn", self.truth.now(), time.time()
        out.mkdir(exist_ok=True)
        moved = mc.taped()  # the lens stands there, and the truck's reads are set back by it
        (out / "teach.json").write_text(json.dumps({"move": [*moved, 0.0], "taped": "2026-12-21", "at": time.time()}))
        a = SimpleNamespace(setup=mc.setup(REPO))
        base = on(truth, (a.setup["rear_x"], 0.0, 0.0))
        things = []
        for x0, x1, y0, y1 in hil.boxes():
            things.append(mc.block(*seen_from(base, ((x0 + x1) / 2, (y0 + y1) / 2, 0.0))[:2], (x1 - x0) / 2, (y1 - y0) / 2, -base[2]))
        face, on_m = self.faces[-1][1], 0.0
        here = None if face is None else on(face, (a.setup["spec"].deck_depth_m / 2, 0.0, 0.0))
        for x, y, w, depth, width, high in self.boards if self.platform is None else [self.platform]:
            things.append(mc.block(*seen_from(base, (x, y, w))[:2], depth / 2, width / 2, w - base[2], 0.0, high))
            if here is not None and all(abs(v) < h / 2 for v, h in zip(seen_from((x, y, w), here), (depth, width), strict=False)):
                on_m = high
        if here is not None:
            box, at = a.setup["spec"], seen_from(base, here)
            things.append(mc.block(*at[:2], box.deck_depth_m / 2, box.deck_width_m / 2, at[2], on_m, on_m + 0.14) if self.closed else mc.standing(box, at, on_m))
        for q in self.others:
            things.append(mc.standing(a.setup["spec"], seen_from(base, on(q, (a.setup["spec"].deck_depth_m / 2, 0.0, 0.0)))))
        told = None if self.forks is None else self.forks()
        blind = told is None or told >= 1.0  # their height not said, or a metre too high by a test for that: drawn where they are, and not told
        lift_m = told if not blind else told - 1.0 if told is not None else 0.0 if self.lifted is None else self.lifted()
        for name in ("latest.json", "answer.json"):
            (out / name).unlink(missing_ok=True)
        mc.apart(mc.asked, REPO, out, me, mc.camera(a.setup["mount"][:2, 3] + moved, lift_m), things, began,
                 stand=(self.seed, *(int(round(100 * v)) + 100000 for v in truth)), seed=(self.seed, 1, k))
        if blind and (out / "latest.json").exists():
            g = json.loads((out / "latest.json").read_text())
            (out / "latest.json").write_text(json.dumps({**g, **{x: None for x in ("lens_m", "forks_up", "over_m", "step_m") if x in g}}))
        return [(name, (out / name).read_text()) for name in ("latest.json", "answer.json") if (out / name).exists()]

    def board(self, name, seen=None):
        """Its front's middle from the rear axle, 3 mm and 0.3 deg off as the truck's own six stands of 2026-12-29 read it again."""
        if self.platform is not None:
            x, y, w, depth, width, high = self.platform
            fx, fy, turn = seen_from(self.truth.now(), (x - depth / 2 * math.cos(w), y - depth / 2 * math.sin(w), w))
            dx, dy, dw = self.rng.normal(0.0, 1.0, 3)
            seen = {"front": [fx + 0.003 * dx, fy + 0.003 * dy, turn + math.radians(0.3) * dw], "width_m": width, "surface_m": high,
                    "edges": ["front", "left", "right"], "misfit": 0.05}
        super().board(name, seen)

    def loop(self):
        while not self.ends.wait(0.02):
            self.follow()
            if self.late is not None:
                self.late(self)
            (self.looks / "live.jpg").write_text("x")
            self.looking()


# -------------------------------------------------------------------------------------------- what happens on the way
class Job:
    """The run under way, for a test's ``then(job)``: its own thread, waiting for a moment of the run and doing one thing."""

    def __init__(self, port, truth, cam, feed, proc, logs):
        self.port, self.truth, self.cam, self.feed, self.proc, self.logs = port, truth, cam, feed, proc, logs
        self.asked = self.at = self.got = self.failed = None  # when it was asked, when the thing was done, what came of it, what went wrong here
        self.least = math.inf  # the tips before the face, at the deepest, while ``backing_out`` looked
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

    def did(self):
        """Each step's kind so far, the one under way the last."""
        return [m["what"][0] for m in self.rows() if m["e"] == "do"]

    def doing(self, what):
        return self.did()[-1:] == [what]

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
        job.asked = time.monotonic()
        job.got = await p.request("stop", source="key")
        job.at = time.monotonic()
        await p.ws.close()
    asyncio.run(go())


def take_the_lease(job, keep):
    """Another page asks for the lease from the moment the drive has arrived, and has it before the script asks again;
    ``keep``: until the script is over; else given back at once, the script held (SIGSTOP) until its state shows nobody:
    it then asks as if nobody had come between, and only the control generation tells it."""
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
            job.proc.send_signal(signal.SIGSTOP)
            try:
                back = await p.request("lease_release")
                assert (back or {}).get("t") == "ack", back
                end = time.monotonic() + 1.0
                while ((p.state or {}).get("lease") or {}).get("holder") is not None and time.monotonic() < end:
                    await asyncio.sleep(0.005)
                await asyncio.sleep(0.2)  # some states more, for the script to find
            finally:
                job.proc.send_signal(signal.SIGCONT)
        while job.proc.poll() is None:
            await asyncio.sleep(0.05)
        await asyncio.sleep(0.3)
        job.got = ((p.state or {}).get("lease") or {}).get("holder")
        if keep:
            await p.request("lease_release")
        await p.ws.close()
    asyncio.run(go())


# ------------------------------------------------------------------------------------------------------------- the run
def go(run, base, *, until, face=FACE, mark=None, friction=None, wheel_deg=0.0, view="round", real=False, stop_at=None, then=None,  # noqa: F811
       late=None, files=(), **eye):
    """One run of ``pallet_go.py go`` to the pallet at ``face``, marked at ``mark`` (None: right). ``wheel_deg``: the
    model's front wheel stands this far left of the table every client steers by. ``then(job)``: what else happens;
    ``late(camera)``: called as the camera follows the truck. ``files``: the switches in LOOKS. Returns (_attempt's, the camera, the job)."""
    def off_the_table(*args, **kw):
        from forklift_core.plant import steer_link as sl

        k = args.index("--steer-link") + 1
        return run(*args[:k], perturbed(sl.load(use="loose"), 0.0, wheel_deg).model_arg(), *args[k + 1:], **kw)

    looks, jobs = base / "looks", []
    looks.mkdir(parents=True)
    for name in files:
        (looks / name).write_text("")
    mark, feeds = face if mark is None else mark, []

    class Feed(hil.TruthFeed):
        cut = False

        def __init__(self, *a, **k):
            super().__init__(*a, **k)
            feeds.append(self)

        def poll(self):
            return [] if self.cut else super().poll()

    def drive(port, truth):
        cam = Eye(looks, truth, face, **eye)
        cam.late = late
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
        mp.setattr(hil.tb, "open_press_board", lambda product: True)
        try:
            a = _attempt(off_the_table if wheel_deg else run, base / "a", drive=drive, friction=friction, view=view, real=real)
        finally:
            for job in jobs:
                job.cam.ends.set()
        a["room"] = _touched(a["truth_path"])
    job = jobs[0]
    if then is not None:
        job.thread.join(timeout=10.0)
    cam = job.cam
    a["struck"] = struck(a["truth_path"], cam.faces, cam.shape, cam.closed)
    print(a["page"]["out"], cam.asked, cam.pose, cam.worst, a["truth"], a["struck"], job.got, job.failed, json.dumps(a["timing"]))
    return a, cam, job


def judge(a, cam, job, end, *, why=GIVEN_UP):
    """``end``: in; out (stopped by one of its reasons ``why``, a pattern); either. Nothing touched in any; the truck
    disarmed, the lease given back. Returns how it ended."""
    out, ends = a["page"]["out"], {0: "in", 1: "out", 3: "out", 4: "out", 5: "out"}.get(a["page"]["code"])  # 3 to 5: out too, what pallet_round.py begins again by itself
    rt_evidence._line({"pallet_go": ends}, {"asked": end, "why": re.findall(r"중단: (.*)", out)[-1:], "steps": " ".join(job.did()),
                                            "truth": a["truth"], "touched": a["room"] or a["struck"]})
    assert job.failed is None, (job.failed, out)
    assert a["room"] is None and a["struck"] is None, (a["room"], a["struck"], out)
    assert ends == end or end == "either" and ends is not None, out
    assert not a["r"].b.arbiter.armed and a["r"].b.arbiter.lease is None
    if ends == "in":
        # truly, behind the face; short of it by SHORT_M where the room beside the blades had gone: that is in, and not begun again (2026-12-29)
        assert cam.shape.insert - 0.055 - 0.005 < -cam.shape.tip(cam.pose) < cam.shape.insert + 0.025, cam.pose
        assert cam.deepest <= 0.30, cam.deepest
        assert cam.shape.room(cam.pose) > 0.0 and not a["mcu_stops"], (cam.pose, a["mcu_stops"])
    else:
        assert re.search(rf"중단: .*(?:{why})", out), out
    return ends


class LateClock:
    """The bridge's delay bound over its budget for half a second, as it came by itself in runs of 2026-12-22: the permit
    closes and the odometry stands. Once on the way to the pallet and once with the tips 10 cm in its pockets."""

    def __init__(self, monkeypatch):
        self.until, self.at = 0.0, []
        budget = property(lambda p: 0.0 if time.monotonic() < self.until else p.__dict__["_budget"],
                          lambda p, v: p.__dict__.__setitem__("_budget", v))
        monkeypatch.setattr(bscan_t.bs.ScanPermit, "state_delay_s", budget, raising=False)

    def __call__(self, cam):
        tip = cam.shape.tip(cam.pose)
        if len(self.at) < 2 and tip < (0.60, -0.10)[len(self.at)]:
            self.until = time.monotonic() + 0.5
            self.at.append((tip, time.monotonic_ns()))


@pytest.mark.parametrize(("friction", "late"), [(None, False), (STIFF, False), (STIFF, True)],
                         ids=["free", "stiff", "stiff-late"])  # stiff: the motor stands short, as the truck's
def test_from_across_the_room_to_the_forks_in_the_pallet_and_up(run, tmp_path, monkeypatch, friction, late):  # noqa: F811
    clock = LateClock(monkeypatch) if late else None
    a, cam, job = go(run, tmp_path, until="lift", friction=friction, late=clock)
    judge(a, cam, job, "in")
    if late:
        kept = [e["mono_ns"] for e in job.rows() if e["e"] == "kept"]
        assert len(clock.at) == 2 and clock.at[1][0] > -0.15, clock.at
        for _, at in clock.at:  # each of the two was met by the run's own stop
            assert any(0 < k - at < 0.7e9 for k in kept), (clock.at, kept)
    assert cam.worst > 0.0
    lifted_10cm(tmp_path / "a" / "runs" / "one" / "teleop.jsonl")
    goal = [e for e in a["goto_events"] if e["event"] == "goal"][0]
    assert goal["avoid"][0][:2] == pytest.approx([FACE[0] + cam.shape.depth / 2, FACE[1]])
    assert a["strict"][:3] == [(False, True), (True, False), (False, True)]  # the strict permit for the drive over the map only


class InTheWay:
    """Something right across the way, from the truck's first 0.15 m on: the whole width of the room. Gone 5 s after the run (its
    record in ``logs``) first waited to try again; ``for_s`` at most."""

    def __init__(self, logs, for_s=300.0):
        self.logs, self.for_s, self.came, self.gone, self.box = logs, for_s, None, None, (2.6, 2.8, -4.0, 4.0)
        self.looked = 0.0

    def waited(self):
        if time.monotonic() - self.looked < 1.0:
            return
        self.looked = time.monotonic()
        if any('"goto_again"' in p.read_text() for p in self.logs.glob("*_pallet_go_*.jsonl")):
            self.for_s = min(self.for_s, time.monotonic() - self.came + 5.0)

    def __call__(self, cam):
        if self.came is None and cam.truth.now()[0] > 0.15:
            hil.BLOCKS.append(self.box)
            self.came = time.monotonic()
        elif self.came is not None and self.gone is None:
            self.waited()
            if time.monotonic() - self.came > self.for_s:
                hil.BLOCKS.remove(self.box)
                self.gone = time.monotonic()


@pytest.mark.slow
def test_a_way_shut_for_a_while_is_waited_for(run, tmp_path):  # noqa: F811
    """No way on until the drive over the map gave up once: it is asked again by itself, touches nothing and ends in the pallet."""
    shut = InTheWay(tmp_path / "logs")
    a, cam, job = go(run, tmp_path, until="in", late=shut)
    again = [e for e in job.rows() if e["e"] == "goto_again"]
    front = max(p[0] + 1.29 * math.cos(p[2]) for t, p in a["truth_path"] if shut.came < t < shut.gone)
    print("SHUT", json.dumps({"again": [(e["why"], e["after_s"]) for e in again], "front_m": round(front, 3), "shut_s": round(shut.gone - shut.came, 1)}), flush=True)
    judge(a, cam, job, "in")
    assert again and front < shut.box[0], (again, front)  # goto_drive.py looks for other ways before it gives up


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
    """The whole of it at an angle, the forks up by drive time. How high they went is not to be read here: the measured
    lift runs the other way round (lift_timed.yaml reverse), the model's does not. How long the board drove it is."""
    a, cam, job = go(run, tmp_path, until="lift", face=before(goal), friction=STIFF)
    judge(a, cam, job, "in")
    lifted_10cm(tmp_path / "a" / "runs" / "one" / "teleop.jsonl")


# ----------------------------------------------------------------------------------------------- the mark is not the pallet
# (m beyond, m to the left, deg) of the mark from the pallet's face as it stands
MARKS = {"beyond": (0.3, 0.0, 0.0), "short": (-0.3, 0.0, 0.0), "left": (0.0, 0.3, 0.0), "right": (0.0, -0.3, 0.0),
         "15-left": (0.0, 0.0, 15.0), "15-right": (0.0, 0.0, -15.0), "right-15-right": (0.0, -0.3, -15.0),
         "left-15-right-edge": (0.0, 0.3, -15.0)}
# both to the same side: the truck then stands 0.94 m aside, its outline within 10 cm of the floor's edge (1.5 m). To the
# left the first look here errs back onto the floor, to the right (EDGE) off it
EDGE = (0.0, -0.3, 15.0)


@pytest.mark.slow
@pytest.mark.parametrize("err", MARKS.values(), ids=MARKS)
def test_marks(run, tmp_path, err):  # noqa: F811
    """In all the same: the first look finds the pallet, the plan brings the truck before it."""
    a, cam, job = go(run, tmp_path, until="in", mark=off(FACE, *err), friction=STIFF)
    judge(a, cam, job, "in")


@pytest.mark.slow
@pytest.mark.parametrize("give", ["0.1", "1.0"], ids=["truck", "apart"])
def test_on_the_mock_days_wheels(run, tmp_path, give):  # noqa: F811
    """The mock day's model (truck_model_args.py) with the mark as far off as the lead's round of 2026-12-24. With its
    wheels standing apart that round lined up eight times over and never went in; the truck lined up twice at most.

    ``truck``: the counts turn about as little as the truck's: on its six ways in (2026-12-28/29) it was asked for +0.045 to +0.049 /m with the
    motor at the table's straight angle, and its counts turned -0.019 to +0.006 /m. 0.1 is not measured: the records say well under
    1.0, no more; to be fitted again on the bend of the next truck records. ``apart``: the
    counts follow the duties, +0.054 /m every time -- worse than the truck, kept as a scene of its own: it goes in, however often
    it lines up."""
    words = subprocess.run([sys.executable, str(REPO / "tests/integration/mock_day/truck_model_args.py")], capture_output=True, text=True,
                           check=True).stdout.split()
    wheels = [w.removeprefix("--model-arg=") for w in words]
    wheels = [*wheels[wheels.index("--wheel-friction"):wheels.index("--wheel-give") + 1], give]  # the board and the battery are this file's own
    a, cam, job = go(lambda *args, **kw: run(*args, *wheels, **kw), tmp_path, until="in", mark=off(FACE, 0.036, -0.057, -0.4), friction=STIFF)
    drives = job.did().count("drive")
    print("LINED UP", drives, wheels, [(e["how"], e["pose"]) for e in job.rows() if e["e"] == "followed"])
    judge(a, cam, job, "in")
    assert drives <= 3 or give == "1.0", job.did()


@pytest.mark.slow
def test_mark_at_the_floors_edge(run, tmp_path):  # noqa: F811
    """It should go in, and does not yet: the truck stands on the floor, but the first look's 4 cm and 3 deg put the plan's
    start off it, and the third plan refused ends the run, 0.3 m back after each before (``no_path:invalid_start``,
    pallet_align.Loop.drove). An open shortfall: xfailed on that end alone; a touch or any other end fails, and it passes once
    it goes in."""
    a, cam, job = go(run, tmp_path, until="in", mark=off(FACE, *EDGE), friction=STIFF)
    if judge(a, cam, job, "either", why="끝: no_path:(?:invalid_start|no_path) ") == "out":
        assert job.did().count("drive") == 3 and "in" not in job.did(), a["page"]["out"]
        pytest.xfail("marked 0.3 m aside and 15 deg to the same side: ended with no_path after three plans")


# ------------------------------------------------------------------------------------------ the camera and the steering
# the sideways error of every near look and its turn: once and twice what one hardware day left (plan 2026-12-22, 1.4)
CAMERAS = {"left": dict(near=(0.0, 0.005, 0.3), noise=1.0, seed=1), "right": dict(near=(0.0, -0.005, -0.3), noise=1.0, seed=2)}
CAMERAS_BAD = {"twice-left": dict(near=(0.0, 0.010, 0.6), noise=1.0, seed=3), "twice-right": dict(near=(0.0, -0.010, -0.6), noise=1.0, seed=4),
               "far-poor": dict(far=(0.06, -0.08, -8.0), noise=1.0, seed=5)}


@pytest.mark.slow
@pytest.mark.parametrize("eye", CAMERAS.values(), ids=CAMERAS)
def test_cameras(run, tmp_path, eye):  # noqa: F811
    judge(*go(run, tmp_path, until="in", friction=STIFF, drawn=False, **eye), "in")


@pytest.mark.slow
@pytest.mark.parametrize("eye", CAMERAS_BAD.values(), ids=CAMERAS_BAD)
def test_cameras_twice_as_far_off(run, tmp_path, eye):  # noqa: F811
    """In, or given up; the forks touch nothing either way."""
    judge(*go(run, tmp_path, until="in", friction=STIFF, drawn=False, **eye), "either")


@pytest.mark.slow
@pytest.mark.parametrize("friction", [STIFFEST, STIFFEST_ROLLING], ids=["stiffest", "stiffest-rolling"])
def test_steering_that_stands_farther_short(run, tmp_path, friction):  # noqa: F811
    """In, or given up where the play is not pushed out: never in with a bend that touches."""
    judge(*go(run, tmp_path, until="in", friction=friction), "either")


# the front wheel off the table, deg to the left (pallet_align_sim.py's kinematics with this camera, 6 seeds each: -1 in
# all; +1 in 5 with up to 3 ways in left, 1 out of rounds; -1.5 and +1.5 every way in left)
WHEELS = {"1-right": (-1.0, "in"), "1-left": (1.0, "either")}
BENT = {"1.9-left": 1.9, "1.7-right": -1.7}  # backed out of; with 1.6 left and 1.5 right it goes straight in (2026-12-24)


@pytest.mark.slow
@pytest.mark.parametrize("deg, end", WHEELS.values(), ids=WHEELS)
def test_wheel_off_the_table(run, tmp_path, deg, end):  # noqa: F811
    """Nothing touched, whether it goes in or gives up: the plan (2026-12-22, 1.4) has the first touches at 1 deg."""
    judge(*go(run, tmp_path, until="in", friction=STIFF, wheel_deg=deg), end, why="정한 횟수 안에 못 맞춤|사람이 봅니다")


def again_after_the_way_out(job):
    did = job.did()
    return "back" in did and "look" in did[did.index("back"):] and did[-1] in ("in", "drive")


@pytest.mark.slow
@pytest.mark.parametrize("deg", BENT.values(), ids=BENT)
def test_backs_out_before_it_touches_and_tries_again(run, tmp_path, deg):  # noqa: F811
    """The way in left on the watch, backed out of to the stand, looked at anew and tried again. A STOP ends it then: all its
    rounds would take 10 minutes. Little room beside the blades does not stand it on the way out (it did in 3 of 8 runs of
    2026-12-24). Lined up as before 2026-12-30: aimed instead it goes in on such wheels at once, and there is nothing to back out of; ``drawn``: by what is read it may be the same."""
    a, cam, job = go(run, tmp_path, until="in", wheel_deg=deg, files=("always_line_up",), drawn=False, then=lambda job: press_stop(job, lambda: again_after_the_way_out(job)))
    judge(a, cam, job, "out", why=STOPPED)
    rolled = [m for m in job.rows() if m["e"] == "rolled"]
    k = [m["name"] for m in rolled].index("물러나기")
    inside, back = rolled[k - 1], rolled[k]
    assert inside["how"] == "closing" and cam.shape.tip(inside["pose"]) < 0.0, inside
    assert back["how"] == "arrived" and cam.shape.tip(back["pose"]) == pytest.approx(0.28, abs=0.03), back
    did = job.did()
    assert did[did.index("back") + 1] == "look" and cam.worst > 0.0, did


# ---------------------------------------------------------------------------------------------------------- STOP, the lease
def on_the_map(job):
    return job.truth.now()[0] > 1.0


def at_the_look(job):
    return bool(job.cam.asked)


def to_the_stand(job):
    """On the way to line up or aimed, 5 cm from where the last look was taken."""
    at = job.truth.at(job.cam.at[-1]) if job.did()[-1:] in (["drive"], ["aim"]) else None
    return at is not None and math.dist(job.truth.now()[:2], at[:2]) > 0.05


def forks_in(job):
    return job.doing("in") and job.cam.shape.tip(job.cam.pose) < -0.05


def backing_out(job):
    """3 cm back from the deepest, the blades still in the pallet or at it."""
    tip = job.cam.shape.tip(job.cam.pose)
    job.least = min(job.least, tip)
    return job.doing("back") and job.least < 0.0 and tip > job.least + 0.03


def forks_going_up(job):
    began = [m["mono_ns"] / 1e9 for m in job.rows() if m["e"] == "press_begin"]
    return bool(began) and time.monotonic() > began[0] + 0.4  # of 1.3 s


STOPS = {"on-the-map": (on_the_map, "사람이 할 일: 앞뒤를 보고, 화면에서 정지를 풀고"), "at-the-look": (at_the_look, STOPPED),
         "to-the-stand": (to_the_stand, STOPPED), "forks-in": (forks_in, STOPPED)}


@pytest.mark.slow
@pytest.mark.parametrize("when, why", STOPS.values(), ids=STOPS)
def test_stop(run, tmp_path, when, why):  # noqa: F811
    """Stopped where it was, by the person's STOP; nothing arms it or clears the STOP after. On the map it waits 3 min for the
    person to clear it, and stands all the while."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=lambda job: press_stop(job, lambda: when(job)))
    judge(a, cam, job, "out", why=why)
    assert job.got["t"] == "ack" and a["r"].b.arbiter.mode == "STOPPED"
    moved, still = _moved_from(a["truth_path"], job.at)[0], _moved_from(a["truth_path"], job.at + 0.8)[0]
    assert moved < 0.15 and still < 0.01, (moved, still)  # the stop's own way: 3.7 cm from 0.10 m/s on the truck
    assert cam.shape.tip(cam.pose) > (-cam.shape.insert + 0.05 if when is forks_in else 0.0)


@pytest.mark.slow
def test_stop_while_it_backs_out(run, tmp_path):  # noqa: F811
    """Stopped there; it neither goes on out nor in again."""
    a, cam, job = go(run, tmp_path, until="in", wheel_deg=-1.7, files=("always_line_up",), drawn=False, then=lambda job: press_stop(job, lambda: backing_out(job)))
    judge(a, cam, job, "out", why=STOPPED)
    assert job.got["t"] == "ack" and a["r"].b.arbiter.mode == "STOPPED" and job.doing("back")
    assert _moved_from(a["truth_path"], job.at)[0] < 0.15 and _moved_from(a["truth_path"], job.at + 0.8)[0] < 0.01
    assert cam.shape.tip(cam.pose) > job.least + 0.02


@pytest.mark.slow
def test_stop_while_the_forks_go_up(run, tmp_path):  # noqa: F811
    """The lift's drive is off with the STOP and stays off, short of the time 6 cm take; the truck stands where it was."""
    a, cam, job = go(run, tmp_path, until="lift", friction=STIFF, then=lambda job: press_stop(job, lambda: forks_going_up(job)))
    judge(a, cam, job, "out", why=f"{STOPPED}|승강이 먼저 끊김")
    out = a["page"]["out"]
    assert job.got["t"] == "ack" and a["r"].b.arbiter.mode == "STOPPED"
    rows = [json.loads(x) for x in (tmp_path / "a" / "runs" / "one" / "teleop.jsonl").read_text().splitlines() if '"t": "state"' in x]
    lift = [(m["host_ns"] / 1e9, m["duty_e4"][3]) for m in rows]
    on = [t for t, duty in lift if duty]
    assert on and on[0] < job.asked - 0.2 and on[-1] < job.at + 0.3 and on[-1] - on[0] < 1.0, (on[:1], on[-1:], job.asked, job.at)
    off = [round(t - on[0], 3) for t, duty in lift if on[0] < t <= job.asked and not duty]  # two STATEs read at once bear one time
    assert not off, (off, round(job.asked - on[0], 3), out)  # it was going up until the STOP was asked for
    assert lift[-1][0] > on[-1] + 0.5  # and watched for that long after
    assert _moved_from(a["truth_path"], job.at)[0] < 0.01


HELD, CAME_BETWEEN = "쥐고 있음|lease_request 거부", "조종권을 받는 사이 STOP 이나 모드 변경"


@pytest.mark.slow
def test_lease_taken_right_after_the_arrival(run, tmp_path):  # noqa: F811
    """Not aligned: another page has the truck, and keeps it."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=lambda job: take_the_lease(job, True))
    assert job.failed is None, (job.failed, a["page"]["out"])
    assert job.got == "other", (job.got, a["page"]["out"])
    judge(a, cam, job, "out", why=HELD)
    assert not cam.asked and _moved_from(a["truth_path"], job.at)[0] < 0.01


@pytest.mark.slow
def test_lease_taken_and_given_back_right_after_the_arrival(run, tmp_path):  # noqa: F811
    """Not aligned either: refused while the other still has it, or on a control generation that is not the one the bridge
    ended the drive with -- which of the two is a matter of milliseconds here (the second alone: test_hwday_pallet_go.py)."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=lambda job: take_the_lease(job, False))
    judge(a, cam, job, "out", why=f"{HELD}|{CAME_BETWEEN}")
    assert [m["ended"]["end"] for m in job.rows() if m["e"] == "goto_ended"] == ["arrived"]
    assert not cam.asked and _moved_from(a["truth_path"], job.at)[0] < 0.01


# -------------------------------------------------------------------------------- the pallet not read, or not where it was
@pytest.mark.slow
@pytest.mark.parametrize("eye", [dict(refuse=(0, 1)), dict(near_refused=2)], ids=["far-twice", "near-twice"])
def test_looks_refused(run, tmp_path, eye):  # noqa: F811
    """Twice not read: 0.3 m back when it was never read (from 1.0 m a pallet aside is out of the picture, nearer still more); from near, read before and the way in clear, a little nearer to the stand (10 cm at
    most). Looked again, and in."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, **eye)
    judge(a, cam, job, "in")
    shifts = [m["what"][1] for m in job.rows() if m["e"] == "do" and m["what"][0] == "shift"]
    if "near_refused" in eye:  # first straight on from the rough look, to where the near ones are then refused
        assert 0.05 < shifts.pop(0) <= 0.45
    assert shifts and (shifts[0] == -0.3 if "refuse" in eye else 0.0 < shifts[0] <= 0.10), shifts


@pytest.mark.slow
@pytest.mark.parametrize("err", [(0.0, 0.0, 0.0), (0.0, 0.3, -15.0)], ids=["as-marked", "mark-off"])
def test_a_closed_box_is_never_gone_in_on(run, tmp_path, err):  # noqa: F811
    """Looked for about its mark a box is taken for a pallet from afar (pallet_cam.py ``about``): lined up before, not read there, and
    looked at as any pallet not read until that is given up. The forks never go in."""
    a, cam, job = go(run, tmp_path, until="in", mark=off(FACE, *err), friction=STIFF, closed=True)
    judge(a, cam, job, "out", why="팔레트를 읽지 못함|정한 횟수 안에 못 맞춤|no_path")
    assert "in" not in job.did(), job.did()


def gone(job):
    job.until(lambda: job.truth.now()[0] > 1.0)
    job.cam.place(None)


@pytest.mark.slow
@pytest.mark.parametrize("eye, then", [(dict(refuse=range(99)), None), ({}, gone)], ids=["never-read", "taken-away"])
def test_looks_never_read(run, tmp_path, eye, then):  # noqa: F811
    """Given up after five looks and two steps of 0.3 m on, the lens 1 m off still: it does not go on by the mark."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=then, **eye)
    judge(a, cam, job, "out", why="팔레트를 읽지 못함")
    assert len(cam.asked) == 5 and _moved_from(a["truth_path"], cam.at[0])[0] < 0.70


@pytest.mark.slow
@pytest.mark.parametrize("fail, end", [((0,), "in"), (range(10_000), "out")], ids=["once", "always"])
def test_looks_that_fail(run, tmp_path, fail, end):  # noqa: F811
    """A look with no result of its own is taken again where the truck stands, and it goes in; one that never has any ends it after
    a minute, nothing rolled for it."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, fail=fail)
    judge(a, cam, job, end, why=None if end == "in" else "보기가 실패함")
    if end == "in":
        assert a["page"]["out"].count("보기가 실패함") == 1 and len(cam.at) >= 2
    else:
        assert len(cam.asked) > 5 and _moved_from(a["truth_path"], cam.at[0])[0] < 0.01


def pushed_on_the_way(job):
    job.until(lambda: job.truth.now()[0] > 1.0)
    job.cam.place(off(FACE, 0.10, 0.20, 8.0))


def pushed_after_the_first_look(job):
    job.until(lambda: job.doing("drive") or job.doing("aim"))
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


GONE_S = 150.0


def cut_for_minutes(job):
    job.until(lambda: job.truth.now()[0] > 0.8)
    job.feed.cut, job.at = True, time.monotonic()
    time.sleep(GONE_S)
    job.feed.cut = False


def cut_at_the_align(job):
    job.until(lambda: job.doing("drive") or job.doing("aim"))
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
def test_scans_gone_for_minutes(run, tmp_path):  # noqa: F811
    """Longer than the two minutes a person was waited for before it ended (until 2026-12-25): it stands and says what it waits
    for all the while, and goes on by itself into the pallet once they are back."""
    a, cam, job = go(run, tmp_path, until="in", friction=STIFF, then=cut_for_minutes)
    judge(a, cam, job, "in")
    stood = a["truth_at"](job.at + 1.5), a["truth_at"](job.at + GONE_S)
    assert math.dist(stood[0][:2], stood[1][:2]) < 0.02, stood
    assert "라이다 값이 들어오지 않아 서서 기다립니다" in a["page"]["out"]


# ------------------------------------------------------------------------------- the cases themselves, without the model
ALL = {**{f"place-{k}": (before(g), before(g)) for k, g in PLACES.items()},
       **{f"mark-{k}": (FACE, off(FACE, *e)) for k, e in {"right-there": (0.0, 0.0, 0.0), **MARKS, "edge": EDGE}.items()}}


@pytest.mark.parametrize("face, mark", ALL.values(), ids=ALL)
def test_every_case_has_its_way_and_its_floor(tmp_path, monkeypatch, face, mark):
    """The goal before the mark is reached as marked, the pallet where it truly stands neither in that way nor out of the
    first look, and the floor before it inside the room: a case that ends otherwise ends by the run."""
    import teleop_site_map

    from forklift_core.planning.geometry import Footprint
    from forklift_core.plant import steer_link as sl
    from forklift_core.survey import goto as gt

    monkeypatch.setattr(hil, "BLOCKS", cleared(face, mark))
    map_id = hil.write_bundle(tmp_path / "bundle")
    _, data, origin, res = teleop_site_map.read_bundle(str(tmp_path / "bundle"), map_id)
    room = gt.DriveMap(data, tuple(origin), float(res), tuple(map(float, hil.ZONE)), map_id)
    cfg, _ = gt.goto_planner(sl.load(use="loose"), math.radians(30.0), wheelbase_m=0.66, clearance_m=0.10)
    eye = Eye(tmp_path, None, face, drawn=False)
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
    shape = Eye(tmp_path, None, FACE, drawn=False).shape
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
    # a turned blade 0.05 mm over an opening's edge at the face: the room by its centre line is still 0.1 mm (Codex)
    turned = (-1.0253701, -0.152146, math.radians(6.0))
    assert shape.room(turned) > 0.0 and struck([(0.0, on(FACE, turned))], faces, shape)[2] == "blade"
    assert struck([(0.0, on(FACE, (turned[0], turned[1] + 2e-4, turned[2])))], faces, shape) is None
    # a pallet moved into the way after the truck was in, and one taken away
    path = way(0.0, 0.0, deep)
    end = path[-1][0] + 0.01
    assert struck([*path, (end + 1.0, path[-1][1])], [*faces, (end, off(FACE, 0.0, 0.06, 0.0))], shape)[2] == "blade"
    assert struck(way(0.2, 0.0, deep), [(0.0, None)], shape) is None


def test_the_eye_reads_what_stands_there(tmp_path):
    eye = Eye(tmp_path, None, FACE, far=(0.0, 0.0, 0.0), drawn=False)
    for p in ((-2.459, 0.0, 0.0), (-2.375, -0.636, math.radians(15.0)), (-1.55, 0.04, math.radians(-3.0))):
        assert eye.pa.from_face(eye.reads(p, "far"), eye.rear_x) == pytest.approx(p, abs=1e-9)
    assert eye.range((-1.57, 0.0, 0.0)) == "near" and eye.range((-2.459, 0.0, 0.0)) == "far"
    assert eye.range((-2.80, 0.0, 0.0)) is None  # farther than anything was read from
    assert eye.range((-2.459, 0.65, 0.0)) is None and eye.range((-2.459, 0.0, math.radians(31.0))) is None
    assert eye.range((-1.42, 0.25, 0.0)) is None  # out of the picture's side
    # a turn of the reading is one about the face: 3 deg are 13 cm at the rear axle, none at the face
    off_by = Eye(tmp_path, None, FACE, far=(0.0, 0.0, 3.0), drawn=False)
    x, y, w = off_by.pa.from_face(off_by.reads((-2.459, 0.0, 0.0), "far"), eye.rear_x)
    assert (math.degrees(w), y) == pytest.approx((3.0, -0.129), abs=1e-3)
    # its scatter is the seed's
    a, b = (Eye(tmp_path, None, FACE, noise=1.0, seed=7, drawn=False).reads((-1.5, 0.0, 0.0), "near") for _ in range(2))
    assert a == b


def test_only_what_stands_on_the_floor_before_the_pallet_is_cleared():
    assert cleared(FACE) == ROOM[1:]
    assert cleared((30.0, 30.0, 0.0)) == ROOM
