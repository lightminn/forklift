"""tools/hwday/pallet_go.py on the real console bridge and the model MCU with the measured loose steering link: from 1.5 m
before the pallet, off to the side and turned, to the forks in it and up. The camera is a stand-in that answers each look with where
the truck truly is (its wheels' counts carried from the start), roughly from afar, as pallet_look.py does."""

import asyncio
import json
import math
import os
import sys
import time

import pytest
from test_console_hub_hil import (  # noqa: F401
    REPO,
    Page,
    ch,
    connect,
    free_port,
    mcu_model,
    serve,
    until,
)

CHILD = [sys.executable, str(REPO / "tests" / "integration" / "hub_teleop_lift_child.py")]
sys.path.insert(0, str(REPO / "tools" / "hwday"))


class Camera:
    """pallet_cam.py's side of a look: LOOKS/ask.json in, latest.json and answer.json out, the picture's beat."""

    def __init__(self, looks, page, start, far=(0.04, 0.03, 3.0)):
        """``far``: a look from afar, so much too near, to the left (m) and turned (deg)."""
        import pallet_look as pl

        from forklift_core.plant.real_vehicle import load_real_vehicle
        from forklift_core.survey import pallet_align as pa

        car = load_real_vehicle(REPO / "config/real/vehicle.yaml")
        self.pa, self.shape, self.looks, self.page = pa, pa.Shape(), looks, page
        from forklift_core.perception import deck_tracking as dt

        self.dt, self.decked, self.off = dt, 0.0, []
        self.far, self.pose, self.last, self.track = far, start, None, float(car.track_m)
        self.k = [2 * math.pi * r / n for r, n in zip(car.wheel_radius_m, car.counts_per_wheel_rev, strict=True)]
        self.rear_x, self.asked, self.worst, self.deepest = -pl.setup(REPO)["rear_x"], [], None, 0.0
        self.told, self.since, self.due = [], None, 0.0
        self.thing, self.gone_at = (looks / THING).exists(), None  # in the forks' way for THING_S from the first sure look on

    def follow(self):
        now = [w["count"] for w in self.page.state["parts"]["mt"]["wheels"]]
        if self.last is not None and now != self.last:
            self.pose = self.pa.carried(self.pose, *((n - o) * k for n, o, k in zip(now, self.last, self.k, strict=True)), self.track)
            self.deepest = max(self.deepest, -self.shape.tip(self.pose))
            room = self.shape.room(self.pose)
            if room is not None and abs(self.pose[1]) < 0.3:
                self.worst = room if self.worst is None else min(self.worst, room)
        self.last = now

    def answer(self):
        me = json.loads((self.looks / "ask.json").read_text())
        (self.looks / "ask.json").unlink()
        if me.get("platform") is not None:
            return self.board(me["id"])
        far = self.shape.lens(self.pose) > 0.70
        x, y, w = self.pose
        if far and len(self.far) == 3:
            x, y, w = x - self.far[0], y + self.far[1], w + math.radians(self.far[2])
        elif far:  # the face read turned, about its middle
            a = math.radians(self.far[1])
            x, y, w = x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a) + self.far[0], w + a
        c, s = math.cos(w), math.sin(w)
        face = [-x * c - y * s + self.rear_x, x * s - y * c, -w]
        g = {"id": me["id"], "ok": not far, "live": True, "from": time.time(), "at": time.time(), "lines": ["x"], "say": ["x"],
             "stops": ["not_read"] if far else [], **({"rough": {"face": face}} if far else {"face": face})}
        if self.thing and not far:
            self.gone_at = self.gone_at or time.monotonic() + THING_S
            if time.monotonic() < self.gone_at:
                g.update(ok=False, stops=["blade_way"])
        self.asked.append((round(self.shape.lens(self.pose), 2), me["far"]))
        self.tell("latest.json", g)
        self.tell("answer.json", {"id": me["id"], "ok": g["ok"], "lines": g["lines"]})

    def tell(self, name, what):
        self.told.append((name, json.dumps(what)))

    def looking(self):
        """A look in the truck's own time (2026-12-29: 2.1 to 2.7 s one of 8 frames): so many frames at 15 a second, said to be taken,
        and then reckoned three at a time (a platform 0.33 s); the answer is of where it stood at the frames."""
        now = time.monotonic()
        if self.told:
            if now >= self.due:
                for name, text in self.told:
                    (self.looks / "told.tmp").write_text(text)
                    os.replace(self.looks / "told.tmp", self.looks / name)
                self.told = []
        elif (self.looks / "ask.json").exists():
            me = json.loads((self.looks / "ask.json").read_text())
            n, board = me.get("n") or 8, me.get("platform") is not None
            self.since = self.since or now
            if now - self.since >= n / 15.0:
                self.since, self.due = None, now + (0.33 if board else math.ceil(n / 3) * 0.6)
                self.answer()
                (self.looks / "taken.json").write_text(json.dumps({"id": me["id"]}))

    def board(self, name, seen=None):
        """The question before a platform; None here: it is not seen."""
        self.tell("answer.json", {"id": name, "ok": seen is not None, "platform": seen, "lines": ["x"]})

    def deck(self):
        """``Track``'s side: the deck read while the way in asks for it."""
        path = self.looks / "track.json"
        if not path.exists() or time.time() - self.decked < 0.2:
            return
        if not 0.16 <= self.shape.lens(self.pose) <= 0.61:
            return  # nothing to read there
        self.decked, x, y, w = time.time(), *self.pose
        c, s = math.cos(w), math.sin(w)
        read = self.dt.DeckRead((-x * c - y * s + self.rear_x, x * s - y * c, -w), "", ("left", "right"), 4000, 0.001, 0.455)
        want = json.loads(path.read_text())
        self.off.append(math.hypot(want["face"][0] - read.face[0], want["face"][1] - read.face[1]))
        tmp = self.looks / "tracked.tmp"
        tmp.write_text(json.dumps({"id": want["id"], **self.dt.DeckFollow(0.95).took(time.time(), read), "wall": time.time()}))
        os.replace(tmp, self.looks / "tracked.json")

    async def run(self):
        while True:
            self.follow()
            self.deck()
            (self.looks / "live.jpg").write_text("x")
            self.looking()
            await asyncio.sleep(0.01)


def lifted_10cm(record):
    """What the board itself drove the lift with: one way, up by the file's sign, for the default 10 cm's time in all, and then off."""
    from forklift_core.plant.lift_timed import load_lift_timed

    rows = [json.loads(x) for x in record.read_text().splitlines() if '"t": "state"' in x]
    lift = [(r["host_ns"] / 1e9, r["duty_e4"][3]) for r in rows]
    t = load_lift_timed(REPO / "config/real/lift_timed.yaml")
    assert all((duty < 0) is t.reverse for _, duty in lift if duty) and rows[-1]["duty_e4"][3] == 0
    # in pieces where the bridge's late state cut the press: what it drove in all
    on = sum(b - a for (a, x), (b, y) in zip(lift[:-1], lift[1:], strict=True) if x and y)
    assert on == pytest.approx(t.floor_delay_s + 0.10 / t.up_mps, abs=0.15)


# m beside the pallet's line and deg, as the truck's drives over the map to its two rounds of 2026-12-29 ended by the sure look after
ARRIVED = ((0.075, -1.0), (0.061, -4.2))


THING, THING_S = "thing_in_the_way", 30.0  # files: somebody stands before the pallet so long, and goes


# late: when in a press of the raise the bridge itself ends it for a late state, for how long, and in how many presses
# files: the switches in LOOKS, the way in steered by the camera and a stand before the face to look once more
@pytest.mark.parametrize("start, late, files", [((1.50, 0.12, 6.0), None, ()), ((0.60, 0.012, 0.8), None, ("insert_steer", "near_stand")),
                                         ((0.60, 0.010, 0.0), None, ("insert_steer",)), ((0.60, 0.005, 0.0), None, ()), ((0.50, 0.0, 0.0), "up,0.4,0.06,1", ()), ((0.50, 0.0, 0.0), "up,0.02,0.06,6", ()),
                                         ((0.60, 0.005, 0.0), None, (THING,)), ((0.50, 0.0, 0.0), "up,0.3,2.0,2", ()), ((0.50, 0.0, 0.0), "up,0.4,999,1", ()),
                                         *(((1.0, *at), None, f) for at in ARRIVED for f in ((), ("always_line_up",)))],
                         ids=["left", "steered", "no-near-stand", "no-near-stand-held", "raise-cut-once", "raise-cut-six-times", "stood-in-the-way-30s", "raise-cut-for-2s", "raise-cut-for-good",
                              "aimed-left", "lined-up-left", "aimed-right", "lined-up-right"])
def test_from_before_the_pallet_to_the_forks_in_it(mcu_model, tmp_path, start, late, files):  # noqa: F811
    from forklift_core.plant import steer_link as sl

    lens, y, deg = start
    runs, looks = tmp_path / "runs" / "one", tmp_path / "looks"
    runs.mkdir(parents=True)
    looks.mkdir()
    for f in files:
        (looks / f).write_text("")
    (tmp_path / "state").mkdir()
    (tmp_path / "mcu").write_text("")
    env = dict(os.environ, HUB_MCU_MODEL=str(mcu_model), HUB_RECORD=str(runs / "teleop.jsonl"),
               FORKLIFT_STATE_DIR=str(tmp_path / "state"), HUB_MODEL_ARGS=f"--steer-link {sl.load(use='loose').model_arg()}")
    if late is not None:
        env["HUB_LATE"] = late

    async def go():
        hub = ch.Hub({"teleop": CHILD}, device=str(tmp_path / "mcu"), child_port=free_port(), web_root=None,
                     origins=frozenset(), env=env)
        server = await serve(hub.handler, "127.0.0.1", 0, process_request=hub.process_request, compression=None)
        port = server.sockets[0].getsockname()[1]
        origin = f"http://127.0.0.1:{port}"
        hub.origins = frozenset({origin})
        tasks = []
        try:
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            async with connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None) as ws:
                page = Page(ws, "person")
                tasks.append(asyncio.create_task(page.read()))
                await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "person"}))
                await until(lambda: page.state is not None and (page.state.get("parts") or {}).get("mt"), 30, "no state")
                cam = Camera(looks, page, (-(lens + 0.959), y, math.radians(deg)), *([(0.015, 1.5)] if start[1:] in ARRIVED else []))
                tasks.append(asyncio.create_task(cam.run()))
                p = await asyncio.create_subprocess_exec(
                    sys.executable, str(REPO / "tools/hwday/pallet_go.py"), "align", "--until", "lift", "--port", str(port), "--repo", str(REPO),
                    "--looks", str(looks), "--runs-dir", str(tmp_path / "runs"), "--log-dir", str(tmp_path / "logs"),
                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
                text = (await p.communicate())[0].decode()
                await asyncio.sleep(1.0)
                assert not page.state["armed"] and page.state["lease"]["holder"] is None
                return p.returncode, text, cam
        finally:
            for t in tasks:
                t.cancel()
            await hub.shutdown()
            server.close()
            await server.wait_closed()

    code, text, cam = asyncio.run(asyncio.wait_for(go(), 280))
    print(text, cam.asked, cam.pose, cam.worst)
    if late is not None and late.split(",")[2] == "999":
        assert code == 4 and "승강 올림 을 누를 수 없음" in text, text  # waited for, and then the round's to begin again (#1364)
        return
    assert code == 0, text
    assert -cam.shape.tip(cam.pose) == pytest.approx(cam.shape.insert, abs=0.02)  # the forks' tips behind the face
    assert cam.deepest <= 0.30
    lifted_10cm(runs / "teleop.jsonl")
    assert cam.worst > 0.0 and cam.asked[0][0] > lens - 0.1
    if lens == 0.60 or "near_stand" in files:
        assert (cam.asked[-1][0] < 0.52) is ("near_stand" in files), cam.asked
    log = [json.loads(x) for f in (tmp_path / "logs").rglob("*.jsonl") for x in f.read_text().splitlines()]
    seen = [r for r in log if r.get("e") == "tracked"]
    assert len(seen) >= 5 and min(r["tip_m"] for r in seen) < -0.14 and max(cam.off) < 0.08, (len(seen), cam.off)
    assert "카메라: 포크 끝이 앞면" in text and "넣는 동안 카메라로 본 마지막" in text and not (looks / "track.json").exists()
    assert ("카메라를 보고 조향을 고칩니다" in text) is ("insert_steer" in files), text
    if start[1:] in ARRIVED:
        rows = [r for r in log if r.get("e") in ("do", "followed")]
        aims = [r for r in rows if r["e"] == "do" and (r["what"][0] == "aim" or r["what"][0] == "shift" and len(r["what"]) == 3)]
        drives, t = sum(r["e"] == "followed" for r in rows), (next(r for r in log if r.get("e") == "result")["wall_ms"] - rows[0]["wall_ms"]) / 1e3
        print("LOOP_EVIDENCE", json.dumps({"start": start, "files": files, "from_the_first_look_s": round(t, 1), "drives": drives, "aims": len(aims), "looks": len(cam.asked),
                                           "least_mm": round(cam.worst * 1e3, 1), "in": [round(v, 4) for v in cam.pose]}))
        assert (drives == 0 and aims) if not files else (drives and not aims), rows
        return
    if THING in files:
        did = [r["what"] for r in log if r.get("e") == "do"]
        waited = [r["s"] for r in log if r.get("e") == "in_way"]
        print("LOOP_EVIDENCE", json.dumps({"did": did, "waited": [round(s, 1) for s in waited]}))
        assert sum(w[0] == "shift" and w[1] == -0.3 for w in did) == 1 and max(waited) > 20.0, did
        assert sum(w[0] == "in" for w in did) == 1 and "치우거나 비키면 스스로 이어 갑니다" in text, text  # not once while it stood there
        return
    if files:  # nearer the middle than it began
        assert abs(cam.pose[1] + cam.shape.axle_tip * math.sin(cam.pose[2])) < 0.008, cam.pose
    assert late is None or text.count("남은 만큼 이어 누릅니다") >= int(late.split(",")[3]), text
