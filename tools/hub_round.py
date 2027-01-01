"""The pallet round as the console hub runs it: tools/hwday/pallet_round.py as a child of the hub (not of the bridge, so that a
bridge started again leaves the round alive), and pallet_cam.py when no camera process runs. The hub drives nothing itself:
the round's own scripts take the lease, count down and stop as they do from a terminal, and the operator's STOP reaches them
through the bridge. What the page shows -- the stage, what is waited for, why it ended -- is read from their output."""

from __future__ import annotations

import asyncio
import collections
import contextlib
import json
import math
import os
import re
import signal
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass, field
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
FRESH_S = 5.0  # pallet_go.camera_on's: the camera's live picture this new says that it runs
CAM_AGAIN_S = 5.0
PICTURE = "/hub/round.jpg"  # what the round's camera sees, for the page
PICTURE_S = 1.5  # one that has not changed for so long is not shown: four are drawn a second
CAM_KEPT_S = 600.0  # our camera runs on so long for a round that stands unfinished (about 2.5 MB/s at 2 frames a second)
MEASURE_S, MEASURE_KEPT_S, MEASURE_N = 25.0, 60.0, 8  # a platform's answer, a camera opened for it included; it stays for a second press; frames
STOP_S = 20.0  # the script's own way out (disarm, the lease back) before it is killed
OLD_S = 7200.0  # a round left unfinished is offered so long after the hub was started again

STAGES = ("ready", "goto", "raise", "in", "lift", "clear", "carry", "down", "home")  # the page's steps; pallet_round.py's ``wheels`` is the next one's

STAMPED = re.compile(r"^\s*\[\d\d:\d\d:\d\d\.\d{3}\] (.*)$")
STAGE = re.compile(r"^=== (\w+): .* ===$")
WAITS = re.compile(r"^\s*(.*?)\s*\(\d+ s 까지(?: 기다립니다)?\)$")
WAITED = re.compile(r"^\s*(.*?)\s*\((\d+) s 째 기다립니다\)$")  # with no end of its own: s so far
FROM = re.compile(r"pallet_round\.py next --from (\w+)")
# what it is at right now, for the page's words: the last line said that fits; the first that does names it
DOING = (("line_up", re.compile(r"맞추러 갑니다 \((?P<n>\d+)/(?P<of>\d+)\)")), ("go_in", re.compile(r"→ in ")), ("step_back", re.compile(r"→ (?:shift -|back)|한 번 물러나")),
         ("step_nearer", re.compile(r"→ shift ")), ("look", re.compile(r"(?:서서|다시|먼저) 봅니다")), ("find_place", re.compile(r"이동: looking")),
         ("drive", re.compile(r"이동: driving|앞서 가던 이동을")), ("plan", re.compile(r"길을 찾습니다|이동: planning|다시 찾습니다")),
         ("raise", re.compile(r"승강 올림")), ("lower", re.compile(r"승강 내림")), ("pull_out", re.compile(r"포크를 곧게 뺍니다")),
         ("roll", re.compile(r"굴립니다|굴려 봅니다")), ("arm", re.compile(r"조종권 받음\. 무장합니다")))
COUNT = re.compile(r"^(\d) \.\.\.$")
FOUND = re.compile(r"^찍은 자리와 찾은 자리: (.+)$")  # tools/hwday/pallet_go.py told_off(): the pallet's first read before the way in
TOLD = ("콘솔에 연결이 안 됨", "출발 자리 기록이 없음")  # pallet_round.py's own ends, without a clock
# the scripts speak to somebody at a terminal; on the page the same thing is a button
WORDS = ((re.compile(r"다른 자리로: pallet_round\.py next --drop X Y YAW"), "내릴 자리를 다시 찍고 [이어 가기]"),
         (re.compile(r"포크와 팔레트를 보고, 다 내려와 있으면 .*"), "포크와 팔레트를 보고 [이어 가기]"),
         (re.compile(r"(돌아갈 자리를 주고 )?이어 가기: pallet_round\.py next( --home X Y YAW| --from \w+)?"), "[이어 가기]"),
         (re.compile(r"빼고 다시 넣기: pallet_round\.py next --from \w+"), "[이어 가기]를 누르면 다시 넣습니다"),
         (re.compile(r"pallet_round\.py next( --from \w+)?"), "[이어 가기]"),
         (re.compile(r"콘솔에서 정지를 풀(고 다시 실행|거나 --rearm 을 붙여 다시 실행)"), "화면에서 정지를 풀고 [이어 가기]"),
         (re.compile(r"다시 확인하고 실행|반납한 뒤 다시 실행"), "[이어 가기]"))


# why it ended, for the page to choose its words and its button by; the first that fits. ``why`` is the sentence in any case
CODES = (("platform_unsure", r"그린 자리에 내리면"), ("stop", r"STOP|정지"), ("way_blocked", r"지나갈 자리에 물건이|구멍이 막혀|앞이 가려"), ("carrying", r"팔레트가 실려 있는 것으로"), ("forks_not_down", r"포크가 바닥까지 안 내려감|포크를 내리지 못함"),
         ("drop_unreachable", r"놓을 자리에"), ("front_taken", r"설 자리가 없"), ("platform", r"그린 플랫폼"), ("no_path", r"갈 길이 없음|도착하지 못함|도착으로 끝나지 않음"),
         ("place_unknown", r"차 위치를 모름|자리가 여럿|구역 밖|이동 준비가 안 됨"), ("lease", r"조종권"),
         ("pallet_unread", r"팔레트를 읽지 못함|보기가 실패|보기의 답이|다시 봐도"), ("no_room", r"틈이|물러날 자리가"),
         ("camera", r"카메라"), ("wheels_stand", r"바퀴가 섬|바퀴 전류"), ("wheel_encoder", r"엔코더|카운트"), ("fault", r"결함"),
         ("steering", r"조향"), ("put_outside", r"플랫폼 밖으로 .*나갑니다"), ("too_high", r"너무 가까워 못 (집|놓)음"), ("by_hand", r"얼마나 (움직였|올라갔|내려왔|들어갔)는지"), ("lift", r"승강|포크|내리"), ("console", r"콘솔|상태가"), ("ended_by_person", r"그만두었|Ctrl"))


def code_of(why: str) -> str:
    return next((c for c, p in CODES if re.search(p, why)), "other")


def plain(text: str) -> str:
    """An end of the scripts as the page says it: their commands as its buttons, any other mention of a script left out."""
    for was, now in WORDS:
        text = was.sub(now, text)
    parts = [x for x in text.split(" — ") if ".py" not in x and " --" not in x]
    return " — ".join(parts) or "멈췄습니다"


BACK = "--- 못 읽어서 앞자리로 다시 가서 봅니다"  # tools/hwday/pallet_round.py: over the map to the pallet once more
SCANNED, LOOKS = "PLATFORM ", "플랫폼을 봅니다"  # tools/hwday/platform_scan.py: what the map is to have by now; a look begun
CUT, ON = "--- 잠깐 끊김", "--- 이어서 잽니다"  # and the scan waits for the console, and goes on
PLACED = re.compile(r"팔레트 앞면은 지도 (-?\d+\.\d+) (-?\d+\.\d+) (-?\d+)°")  # tools/hwday/pallet_put.py place(): as it arrives, and once more when one run does it all


class Said:
    """What the round's output says, line by line."""

    def __init__(self) -> None:
        self.stage = self.wait = self.why = self.again_from = self.doing = self.stage_at = None
        self.placed = None  # [x m, y m, deg] of the pallet put down
        self.waited = None  # s so far of a wait that ends when what it is for does
        self._step = None
        self.begun = 0  # how often the stage was begun again by itself
        self.going_back = False  # to the place before a pallet it could not read
        self.found = None  # how far the pallet was read from its mark, in words

    def line(self, text: str) -> bool:
        """Takes one line in; True when what is shown changed."""
        if (m := PLACED.search(text)) is not None:
            self.placed = [float(v) for v in m.groups()]
        was = (self.stage, self.wait, self.waited, self.why, self.again_from, self.doing, self.begun, self.going_back, self.found)
        if (m := STAGE.match(text)) is not None:
            self.going_back = self.going_back and m[1] in ("wheels", "goto")
            self.found = None
            if m[1] == "wheels":  # looked at in between: the page's step is the one it goes on with
                self.stage_at = self.stage_at or time.time()
            else:
                self.begun = self.begun + 1 if m[1] == self._step else 0
                if m[1] != self._step:
                    self._step, self.stage_at = m[1], time.time()
            self.stage, self.wait, self.why, self.again_from, self.doing = m[1], None, None, None, None
        elif text.startswith(BACK):
            self.going_back, self.why = True, None
        elif (m := COUNT.match(text)) is not None:
            self.doing = {"code": "countdown", "n": int(m[1]), "of": 3}
        elif (m := STAMPED.match(text)) is not None:
            said = m[1]
            if said.startswith("중단: "):
                self._ended(said[4:])
            elif (f := FOUND.match(said)) is not None:
                self.found = f[1]
            else:
                w, on = WAITS.match(said), WAITED.match(said)
                self.wait, self.waited = None if w is None and on is None else plain((w or on)[1]), None if on is None else int(on[2])
                for code, p in DOING:
                    if (m := p.search(said)) is not None:
                        self.doing = {"code": code, **{k: int(v) for k, v in m.groupdict().items()}}
                        break
        elif text.startswith(TOLD):
            self._ended(text)
        return was != (self.stage, self.wait, self.waited, self.why, self.again_from, self.doing, self.begun, self.going_back, self.found)

    def _ended(self, why: str) -> None:
        m = FROM.search(why)
        self.wait, self.why, self.again_from = None, plain(why), None if m is None else m[1]


@dataclass
class RoundConfig:
    port: int  # the hub's own: the scripts are clients of it like any page
    looks: Path = field(default_factory=lambda: Path.home() / "hwday_looks")
    logs: Path = field(default_factory=lambda: Path.home() / "hwday_logs")
    runs: Path = field(default_factory=lambda: Path(os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs"))))
    round_cmd: list = field(default_factory=lambda: [sys.executable, "-u", str(REPO / "tools/hwday/pallet_round.py")])
    cam_cmd: list = field(default_factory=lambda: [sys.executable, "-u", str(REPO / "tools/hwday/pallet_cam.py"), "--save-fps", "2"])
    map_id: Callable[[], str | None] = lambda: None  # of the map driven on now: a round's places are places on its map
    scan_cmd: list = field(default_factory=lambda: [sys.executable, "-u", str(REPO / "tools/hwday/platform_scan.py")])


def place(v) -> list | None:
    """[x m, y m, deg] of a mark, or None."""
    ok = isinstance(v, (list, tuple)) and len(v) == 3 and all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in v)
    return [float(x) for x in v] if ok else None


AISLE_M, BESIDE_M = (1.7, 4.0), (0.38, 3.0)  # what pallet_go.py takes of them


def walls_of(aisle, beside, drop_beside) -> list | None:
    """pallet_round.py's arguments for the walls round the places, [] for none; None: no such numbers."""
    def within(v, least, most):
        return isinstance(v, (int, float)) and not isinstance(v, bool) and least <= v <= most

    if aisle is not None and not within(aisle, *AISLE_M):
        return None
    out = [] if aisle is None else [f"--aisle={aisle:g}"]
    for name, v in (("--beside", beside), ("--drop-beside", drop_beside)):
        if v is None:
            continue
        if not isinstance(v, (list, tuple)) or len(v) != 2 or not all(within(x, *BESIDE_M) for x in v):
            return None
        out += [name, *(f"{x:g}" for x in v)]
    return out


class Round:
    def __init__(self, cfg: RoundConfig, changed, log=print) -> None:
        self.cfg, self.changed, self.log = cfg, changed, log
        self.proc = self.cam = None
        self._placed: tuple = (None, None)  # (round.json's "at", where its pallet stands): known until the hub ends
        self.said, self.code, self.ended_at, self.tail = Said(), None, None, collections.deque(maxlen=20)
        self.stopping = self.starting = False
        self.scan: dict | None = None  # the last platform gone round and measured, or the one it is at
        self._ended = {}  # how the last round ended, over a restart of the hub too (hub_round.json)
        self.cam_why: str | None = None
        self._tasks: set = set()
        self._cam_task: asyncio.Task | None = None
        self._cam_until = 0.0
        self._cam_for = 0.0  # a platform is measured: the camera is opened without a round until then
        self._measuring = False
        self.seeing: dict | None = None  # while one is measured: {looks: taken without having it whole, lacks: what the last one did not see}
        self._drawn: tuple[bytes | None, float, float] = (None, -math.inf, -math.inf)  # the last picture read, when it was new, when read
        self._key, self._kept = None, {}
        self._map: str | None = None  # the last one read: one failed reading neither hides a round nor begins one without its map

    # --- what the page is told ------------------------------------------------------------------------------------
    @property
    def running(self) -> bool:
        return self.proc is not None or self.starting

    def kept(self) -> dict:
        """round.json as pallet_round.py keeps it."""
        path = self.cfg.looks / "round.json"
        try:
            st = path.stat()
            if (key := (st.st_mtime_ns, st.st_size)) != self._key:
                got = json.loads(path.read_text())
                self._key, self._kept = key, got if isinstance(got, dict) else {}
        except (OSError, ValueError):
            return self._kept if self.running else {}
        return self._kept

    def map_now(self) -> str | None:
        self._map = self.cfg.map_id() or self._map
        return self._map

    def other_map(self, r: dict) -> bool:
        """The round kept is one on another map than the one driven on now: nothing of it holds here."""
        on, now = r.get("map"), self.map_now() if not self.running else None
        return on is not None and now is not None and on != now

    def carrying(self) -> bool:
        """A pallet is on the forks by the round kept, whatever map it was on."""
        done = self.kept().get("done") or []
        return "lift" in done and "down" not in done

    def lifting(self) -> bool:
        """The lift was begun and broken off: the pallet may hang on the forks though that stage is not done."""
        r = self.kept()
        try:
            m = json.loads((self.cfg.looks / "on_forks.json").read_text())
            return "lift" not in (r.get("done") or []) and any(t.get("stage") == "lift" for t in r.get("tries") or []) and bool(
                m.get("pose")) and not m.get("down") and not m.get("out")
        except (OSError, ValueError, AttributeError):
            return False

    def lowered(self) -> bool:
        """The pallet it carried is on the ground (or a platform) already, the forks still in it: told by the lowering itself."""
        try:
            return self.carrying() and json.loads((self.cfg.looks / "on_forks.json").read_text()).get("down") is True
        except (OSError, ValueError, AttributeError):
            return False

    def home(self, r: dict) -> list | None:
        """[x, y, deg] it comes back to: given, or where the truck stood at the first drive over the map."""
        if (h := place(r.get("home"))) is not None:
            return h
        try:
            path = self.cfg.looks / "home.json"
            if path.stat().st_mtime < float(r["at"]):
                return None  # another round's
            x, y, w = json.loads(path.read_text())["pose"]
            return [float(x), float(y), math.degrees(w)]
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def status(self) -> dict:
        r = self.kept()
        if self.other_map(r):
            r = {}
        done = [x for x in r.get("done") or [] if isinstance(x, str)]
        stages = [x for x in STAGES if (x != "home" or not r.get("no_home")) and (x != "ready" or r.get("ready", True)) and (x not in ("raise", "clear") or r.get("on_m"))]
        at = r.get("at") if isinstance(r.get("at"), (int, float)) else 0.0
        finished = stages[-1] in done
        tried = max((t.get("at", 0.0) for t in r.get("tries") or [] if isinstance(t, dict)), default=at)
        scans = self.scan is not None and self.scan["running"]
        going, stage = self.running and not scans, self.said.stage
        more = bool(r) and not self.running and not finished and time.time() - max(at, tried) < OLD_S
        if not going and not r:
            stage = None
        if stage is None and more:  # the hub was started again since
            stage = next((x for x in stages if x not in done), None)
        shown = {"wheels": next((x for x in stages if x not in done), None), "far": "in", "near": "in", "out": "down"}.get(stage, stage)
        why = None if going or not r and self.kept() else self.said.why or (self.ended(r).get("why") if more else None)
        doing, since = (self.said.doing or {}, self.said.stage_at) if going else ({}, None)
        return {
            "state": "stopping" if self.stopping and going else "running" if going else "stopped" if more else "done" if finished and r else "idle",
            "stage": None if finished and not going else stage, "step": stages.index(shown) + 1 if shown in stages and (going or more) else None, "steps": len(stages),
            "stages": stages, "done": done, "carrying": self.carrying(), "lowered": self.lowered(),
            "doing": doing.get("code"), "doing_n": doing.get("n"), "doing_of": doing.get("of"),
            "stage_at": since, "stage_s": None if since is None else round(max(0.0, time.time() - since), 1), "begun_again": self.said.begun if going else 0,
            "going_back": bool(going and self.said.going_back), "found": self.said.found if going else None,
            "wait": self.said.wait, "wait_s": None if self.said.wait is None else self.said.waited, "wait_code": None if self.said.wait is None else code_of(self.said.wait),
            "why": why, "why_code": None if why is None else code_of(why),
            "can": {"start": not self.running and not self.stopping, "next": more and not self.stopping, "stop": going and not self.stopping},
            "pallet": place(r.get("pallet")), "drop": place(r.get("drop")),
            "placed": self._placed[1] if r and "down" in done and self._placed[0] == r.get("at") else None,  # where it was put down: some cm off the drop
            "home": self.home(r) if r else None, "lift_cm": r.get("lift_cm"),
            "began_at": at or None, "ended_at": self.ended_at, "camera_why": self.cam_why, "scan": self.scan, "measuring": self.seeing}

    # --- the round ------------------------------------------------------------------------------------------------
    async def start(self, pallet, drop, *, home=None, lift_cm=None, aisle=None, beside=None, drop_beside=None) -> tuple[bool, str | None]:
        """``aisle``, ``beside``, ``drop_beside``: the walls round the two places, as pallet_round.py takes them; none: a wide floor."""
        a, b, h = place(pallet), place(drop), place(home)
        if a is None or b is None or home is not None and h is None:
            return False, "round_places_missing"
        if lift_cm is not None and not (isinstance(lift_cm, (int, float)) and 2.0 <= lift_cm <= 22.0):
            return False, "round_lift_cm"
        if (walls := walls_of(aisle, beside, drop_beside)) is None:
            return False, "round_walls"
        more = [*(() if h is None else ("--home", *(f"{v:.3f}" for v in h))), *(() if lift_cm is None else ("--lift-cm", f"{lift_cm:g}")),
                *(() if (m := self.map_now()) is None else ("--map", m)), *walls]
        return await self._run(["start", "--ready", "--pallet", *(f"{v:.3f}" for v in a), "--drop", *(f"{v:.3f}" for v in b), *more])

    async def next(self, drop=None, home=None) -> tuple[bool, str | None]:
        if not self.kept():
            return False, "round_none"
        if self.other_map(self.kept()):
            return False, "round_other_map"
        more = []
        for name, v in (("--drop", drop), ("--home", home)):
            if v is not None:
                if (b := place(v)) is None:
                    return False, "round_places_missing"
                more += [name, *(f"{x:.3f}" for x in b)]
        if (stage := self.said.again_from or self.ended(self.kept()).get("again_from")) is not None:
            more += ["--from", stage]
        return await self._run(["next", *more])

    def ended(self, r: dict) -> dict:
        """What was kept of how this round last ended, unless it went on since (from a terminal)."""
        path = self.cfg.looks / "hub_round.json"
        if not self._ended:
            with contextlib.suppress(OSError, ValueError):
                self._ended = json.loads(path.read_text())
        e = self._ended if isinstance(self._ended, dict) else {}
        return e if e.get("round") == [r.get("at"), len(r.get("tries") or [])] else {}

    def keep_end(self) -> None:
        r = self.kept()
        self._ended = {"round": [r.get("at"), len(r.get("tries") or [])], "why": self.said.why, "again_from": self.said.again_from}
        with contextlib.suppress(OSError):
            tmp = self.cfg.looks / "hub_round.tmp"
            tmp.write_text(json.dumps(self._ended, ensure_ascii=False))
            os.replace(tmp, self.cfg.looks / "hub_round.json")

    async def scan_start(self, at, keep) -> tuple[bool, str | None]:
        """The truck goes round the platform touched at ``at`` and measures it (tools/hwday/platform_scan.py). ``await keep(said, last)``:
        each of its lines, for the map; ``last``: it has ended, by itself or not (a third argument), with the last one's (None: none
        came). It gives whether that is on the map now, None where it could not be written."""
        if not isinstance(at, (list, tuple)) or len(at) != 2 or place([*at, 0.0]) is None:
            return False, "round_places_missing"
        if self.carrying() or self.lifting():
            return False, "round_carrying"
        was = self.scan
        if self.running:
            return False, "round_running"
        self.scan = {"running": True, "ok": None, "why": None, "looks": 0, "unseen": [], "drawn": False, "cut": False, "at": [float(v) for v in at]}
        ok, why = await self._run(["--at", *(f"{v:.3f}" for v in at)], keep)
        if not ok:
            self.scan = was
        return ok, why

    async def _run(self, args: list, scan=None) -> tuple[bool, str | None]:
        if self.running or self.stopping:
            return False, "round_running"
        self.starting = True  # a stop or a mode switch asked for from here on waits for it to be there, and ends it
        try:
            return await self._begin(args, scan)
        finally:
            self.starting = False

    async def _begin(self, args: list, scan=None) -> tuple[bool, str | None]:
        c = self.cfg
        c.logs.mkdir(parents=True, exist_ok=True)
        cmd = [*(c.round_cmd if scan is None else c.scan_cmd), *args, "--port", str(c.port), "--looks", str(c.looks), "--runs-dir", str(c.runs), "--log-dir", str(c.logs)]
        try:
            proc = await asyncio.create_subprocess_exec(*cmd, stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
                                                        stderr=asyncio.subprocess.STDOUT, start_new_session=True)
        except OSError as exc:
            return False, f"round_not_started:{exc}"
        was = self.said, self.code, self.ended_at  # the round's own words, there again after a scan
        self.proc, self.said, self.code, self.ended_at = proc, Said(), None, None
        self.tail.clear()
        self.log(f"round {args[0]}: pid {proc.pid}, {' '.join(args[1:])}")
        self._spawn(self._follow(proc, c.logs / f"{time.strftime('%Y%m%d_%H%M%S')}_{'round' if scan is None else 'scan'}_{proc.pid}.out", scan, was))
        self._open_camera()
        self.changed()
        return True, None

    async def _follow(self, proc, path: Path, scan=None, was=None) -> None:
        told = None
        with contextlib.ExitStack() as stack:
            try:
                out = stack.enter_context(open(path, "a", encoding="utf-8", buffering=1))
            except OSError:
                out = None
            while line := await proc.stdout.readline():
                text = line.decode(errors="replace").rstrip("\n")
                with contextlib.suppress(OSError, ValueError):
                    if out is not None:
                        out.write(text + "\n")
                if scan is not None and text.startswith(SCANNED):
                    with contextlib.suppress(ValueError):
                        told = json.loads(text[len(SCANNED):])
                        self.scan["unseen"] = sorted({k for r in told["seen"] for k in r[5]})
                        self.scan["drawn"] = bool(told["seen"])
                        await scan(told, False)
                    continue
                if scan is not None and text.startswith((CUT, ON)):
                    self.scan["cut"] = text.startswith(CUT)
                    self.said.why = None
                    self.changed()
                    continue
                if scan is not None and LOOKS in text:
                    self.scan["looks"] += 1
                if text.strip():
                    self.tail.append(text.strip())
                if self.said.line(text):
                    self.changed()
                if self.said.placed is not None:
                    self._placed = (self.kept().get("at"), self.said.placed)
            self.code = await proc.wait()
        self.ended_at = time.time()
        if self.code != 0 and self.said.why is None:
            self.said.why = "그만두었습니다" if self.code in (130, -signal.SIGTERM) else f"프로그램이 끝남({self.code}): {plain(self.tail[-1]) if self.tail else '출력 없음'}"
        if self.code != 0 and self.cam_why is not None and "카메라" in self.said.why:
            self.said.why = f"카메라가 안 열림: {self.cam_why}"
        self.said.wait = None
        self._cam_until = 0.0 if self.code == 0 else time.monotonic() + CAM_KEPT_S
        if scan is None:
            self.keep_end()
        else:
            drawn = await scan(told, True, self.code == 0)
            why = "그만두었습니다" if self.code in (130, -signal.SIGTERM) else self.said.why
            self.scan = {**self.scan, "running": False, "cut": False, "ok": self.code == 0 and drawn is not None, "drawn": bool(drawn),
                         "why": "지도에 저장하지 못했습니다" if drawn is None else why}
            self.said, self.code, self.ended_at = was
        self.log(f"round ended: {self.code}" + (f", {self.said.stage}: {self.said.why}" if self.code else ""))
        if self.proc is proc:
            self.proc = None
        self.changed()

    async def stop(self) -> tuple[bool, str | None]:
        """The round ended where it stands: its script disarms, gives the lease back and ends; ``next`` goes on."""
        while self.starting:
            await asyncio.sleep(0.01)
        proc = self.proc
        if proc is None:
            return False, "round_none"
        self.stopping = True
        self.changed()
        try:
            with contextlib.suppress(ProcessLookupError):
                proc.send_signal(signal.SIGTERM)
            end = time.monotonic() + STOP_S
            while self.proc is proc and time.monotonic() < end:
                await asyncio.sleep(0.05)
            if self.proc is proc:  # its connection closes with it: the bridge stops the truck
                with contextlib.suppress(ProcessLookupError, PermissionError):
                    os.killpg(proc.pid, signal.SIGKILL)
                while self.proc is proc:
                    await asyncio.sleep(0.05)
        finally:
            self.stopping = False
            self.changed()
        return True, None

    async def camera_off(self) -> None:
        """Ours let go, for what is started next: the operating run opens the camera itself."""
        self._cam_until = self._cam_for = 0.0
        if self._cam_task is not None:  # not cancelled: that would cut its own closing short and leave the camera's processes
            with contextlib.suppress(Exception):
                await self._cam_task

    async def close(self) -> None:
        if self.running:
            await self.stop()
        await self.camera_off()
        for t in list(self._tasks):
            with contextlib.suppress(Exception):
                await t

    # --- the camera -----------------------------------------------------------------------------------------------
    def _seen(self) -> bool:
        try:
            return time.time() - (self.cfg.looks / "live.jpg").stat().st_mtime < FRESH_S
        except OSError:
            return False

    def picture(self) -> tuple[bytes, float] | None:
        """The picture the camera process draws anyway, as it is, and its age in seconds; None when there is none and while none is drawn: with the
        truck driving over the map the camera rests and only touches its file, so the time of the file does not tell.
        Reads a file: off the event loop."""
        try:
            got = (self.cfg.looks / "live.jpg").read_bytes() if self._seen() else None
        except OSError:
            got = None
        (was, at, read), now = self._drawn, time.monotonic()
        if got != was:  # new since the last reading, when that was not long ago: else it may have stood there for long
            at = now if was is not None and now - read < PICTURE_S else -math.inf
        self._drawn = got, at, now
        return (got, now - at) if got and now - at < PICTURE_S else None

    def _open_camera(self) -> None:
        if self._cam_task is None or self._cam_task.done():
            self._cam_task = asyncio.get_running_loop().create_task(self._camera())

    async def measure(self) -> tuple[bool, str | None, dict | None]:
        """The platform before the truck as the camera sees it (pallet_look.py ``platform``), from the rear axle. Nothing moves; the
        camera is opened for it where none runs. One not seen whole is looked at again for as long as there is; what it lacked then comes
        with the reason, after a colon."""
        if self.running or self.stopping:
            return False, "round_running", None
        if self._measuring:
            return False, "measuring", None
        self._measuring, end, me = True, time.monotonic() + MEASURE_S, f"hub-{os.getpid()}-{time.time()}"
        ask, asked, base = self.cfg.looks / "ask.json", False, me
        self.seeing = {"looks": 0, "lacks": []}
        self.changed()
        try:
            self._cam_for = self._cam_until = max(self._cam_until, end + MEASURE_KEPT_S)
            self._open_camera()
            while time.monotonic() < end:
                if self.running:
                    return False, "round_running", None
                with contextlib.suppress(OSError, ValueError):
                    if (said := json.loads((self.cfg.looks / "answer.json").read_text())).get("id") == me:
                        if got := said.get("platform"):
                            return True, None, got
                        self.seeing = {"looks": self.seeing["looks"] + 1, "lacks": said.get("lacks") or []}
                        self.changed()
                        me, asked = f"{base}-{self.seeing['looks']}", False
                if self._seen() and (not asked or not ask.exists() and time.monotonic() - asked > 8.0):  # a camera opened later throws an older question away
                    tmp = ask.with_name("ask.json.tmp")
                    tmp.write_text(json.dumps({"id": me, "teach": None, "far": False, "platform": 0.0, "n": MEASURE_N}))
                    os.replace(tmp, ask)
                    asked = time.monotonic()
                await asyncio.sleep(0.05)
            if self.seeing["looks"]:
                return False, ":".join(("platform_not_seen", *filter(None, [",".join(self.seeing["lacks"])]))), None
            return False, "camera_no_answer" if self.cam_why is None else f"camera_not_open:{self.cam_why}", None
        except OSError as exc:
            return False, f"camera_no_answer:{exc}", None
        finally:
            self._measuring, self.seeing = False, None
            self.changed()
            with contextlib.suppress(OSError, ValueError):  # asked again while the camera was still at it: not for the next one to wait for
                if json.loads(ask.read_text()).get("id") == me:
                    ask.unlink()

    async def _camera(self) -> None:
        while self.running or time.monotonic() < self._cam_until:  # a round begun while the last one's camera was closing
            await self._one_camera()

    async def _one_camera(self) -> None:
        """One runs as long as the round does; ours is ended with it, one that was there already is left alone."""
        out: collections.deque = collections.deque(maxlen=5)
        try:
            while self.running or time.monotonic() < self._cam_until:
                if self.cam is not None and self.cam.returncode is not None:
                    self.log(f"round camera ended: {self.cam.returncode}, {out[-1] if out else ''}")
                    self._clear(self.cam)
                    self.cam_why, self.cam = (out[-1] if out else f"exit {self.cam.returncode}"), None
                    await asyncio.sleep(CAM_AGAIN_S)
                elif self.cam is None and (self.running or time.monotonic() < self._cam_for) and not self._seen():
                    out.clear()
                    self.cam = await asyncio.create_subprocess_exec(
                        *self.cfg.cam_cmd, "--out", str(self.cfg.looks), stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE,
                        stderr=asyncio.subprocess.STDOUT, start_new_session=True)
                    self.log(f"round camera started: pid {self.cam.pid}")
                    self._spawn(self._drain(self.cam, out))
                elif self.cam_why is not None and self._seen():
                    self.cam_why = None
                await asyncio.sleep(0.2)
        except OSError as exc:
            self.cam_why = f"{exc}"
            await asyncio.sleep(CAM_AGAIN_S)
        finally:
            cam, self.cam = self.cam, None
            if cam is not None and cam.returncode is None:
                with contextlib.suppress(ProcessLookupError):
                    cam.send_signal(signal.SIGTERM)
                end = time.monotonic() + 25.0  # it writes its last frames out first
                while cam.returncode is None and time.monotonic() < end:
                    await asyncio.sleep(0.05)
            if cam is not None:
                self._clear(cam)
                self.log("round camera ended")

    def _clear(self, cam) -> None:
        """What our camera process leaves, however it ended: its reading processes, and a picture that says one still runs."""
        with contextlib.suppress(ProcessLookupError, PermissionError):
            os.killpg(cam.pid, signal.SIGKILL)
        with contextlib.suppress(OSError):
            (self.cfg.looks / "live.jpg").unlink(missing_ok=True)

    @staticmethod
    async def _drain(proc, out) -> None:
        while line := await proc.stdout.readline():
            if text := line.decode(errors="replace").strip():
                out.append(text)

    def _spawn(self, coro) -> None:
        t = asyncio.get_running_loop().create_task(coro)
        self._tasks.add(t)
        t.add_done_callback(self._tasks.discard)
