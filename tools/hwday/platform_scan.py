#!/usr/bin/env python3
"""A low platform measured from all sides: the truck goes to a few stands round it and the camera's looks are put together on the map
(docs/plans/2026-12-30-platform-scan.md). It ends as soon as every side was seen, or when no stand is left to try: a side it could
not see is told as such. The hub starts it (console_hub.py ``platform_scan``) and keeps what the PLATFORM lines say; the drive over
the map goes round them: the LiDAR passes over a platform.

    python tools/hwday/platform_scan.py --at X Y        the point touched on the map (m)
"""
from __future__ import annotations

import argparse
import asyncio
import contextlib
import json
import math
import os
import sys
import time
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
import drive_run as d  # noqa: E402
import own_cores  # noqa: E402
import pallet_go as pg  # noqa: E402
import pallet_look as pl  # noqa: E402
import pallet_put as pp  # noqa: E402
import steer_lift_run as s  # noqa: E402
from drive_run import End, say  # noqa: E402

LINE = "PLATFORM "  # before the JSON of what is kept off by now and what was seen, for the hub
NEW_M = 0.05  # kept off as high until its height is seen
SHOWN_S = 4.0  # for what is kept off to come to the drive over the map
IN_VIEW = 0.45, 2.3, math.radians(30)  # the point touched from the lens: worth a look from where the truck stands
LOOKS_FROM = 0.45, 2.0, math.radians(35)  # and from where a drive ended that did not arrive
SERVES_RAD = math.radians(60)  # a stand moved for want of room still sees that side, looking this much another way at most
PLACE_S = 120.0  # for the truck's place on the map
ELSEWHERE_M = 0.3  # from another place there may be a way
CUT, ON = "--- 잠깐 끊김: 콘솔이 돌아오면 이어서 잽니다", "--- 이어서 잽니다"  # for the hub: waiting, and going on
PASSING_S = 300.0  # pallet_round.py's: cut again and again for so long without a new look or stand, it ends
LET_GO_S = 12.0  # less than hub_round.STOP_S, after which it is killed
clock = time.monotonic
AGAIN = 2  # looks from one stand, where the camera did not answer


def told(boxes, parts, surface_m):
    print(LINE + json.dumps({"off": [[round(v, 4) for v in b] for b in boxes], "surface_m": round(surface_m or NEW_M, 3),
                             "seen": [[*(round(v, 4) for v in (p.x, p.y, p.yaw, p.depth, p.width)), list(p.unseen)] for p in parts]}), flush=True)


def place_of(c, gid=None):
    """The truck's place on the map: where the drive that just ended stood, else what the map says now; None while it may be one of several."""
    g = c.state.get("goto") or {}
    st, here = g.get("status") or {}, g.get("localize") or {}
    if here.get("candidates"):
        return None
    if gid is not None and st.get("goal_id") == gid and st.get("pose"):
        return tuple(st["pose"])
    return None if here.get("pose") is None else tuple(here["pose"])


async def placed(c, gid=None):
    """``place_of``, waited for."""
    await pg.person(c, lambda: place_of(c, gid) is not None, lambda: "차가 지도의 어디에 있는지 모름 — 화면에서 차 위치를 잡으세요", PLACE_S)
    return place_of(c, gid)


async def shown(c, boxes):
    """Whether the drive over the map has read what is to be kept off, waited for; else it is told with the goal itself."""
    end = time.monotonic() + SHOWN_S
    while time.monotonic() < end:
        drawn = ((c.state.get("goto") or {}).get("localize") or {}).get("platforms") or ()
        if all(any(math.dist(q[:2], b[:2]) < 0.02 and abs(math.remainder(q[2] - b[2], math.pi)) < 0.02 and abs(q[3] - b[3]) < 0.02
                   and abs(q[4] - b[4]) < 0.02 for q in drawn) for b in boxes):
            return True
        c.check()
        await asyncio.sleep(0.05)
    say("  피할 자리가 지도에 아직 안 보여, 갈 곳과 함께 알려 주고 갑니다")
    return False


class Once(pg.Way):
    """A stand not reached is left for the next one, not driven to again; a place lost on the map is waited for as ever."""

    def rest(self, left_m=math.inf):
        return super().rest(left_m) if math.isinf(left_m) else None


def from_lens(at, here, lens):
    """(m, rad) of the point ``at`` on the map from the lens, the truck at ``here``."""
    x, y = at[0] - here[0] - lens * math.cos(here[2]), at[1] - here[1] - lens * math.sin(here[2])
    return math.hypot(x, y), math.remainder(math.atan2(y, x) - here[2], 2 * math.pi)


def in_view(at, here, lens, by):
    far, aside = from_lens(at, here, lens)
    return by[0] < far < by[1] and abs(aside) < by[2]


async def look(c, a, surface_m, here):
    """The camera's cells from here, {} where it saw no platform or gave no answer."""
    for _ in range(AGAIN):
        await pg.camera_on(c, a)
        dx, dy = a.at[0] - here[0], a.at[1] - here[1]
        near = [dx * math.cos(here[2]) + dy * math.sin(here[2]), dy * math.cos(here[2]) - dx * math.sin(here[2])]
        if got := await pp.platform_seen(c, a, surface_m or 0.0, cells=True, near=near):
            return got
    return {}


def serves(to, lens):
    """Whether a place shows what the stand ``to`` is meant to: that lies about ps.SPOT_M before its lens."""
    from forklift_core.survey.platform_scan import SPOT_M

    far = lens + SPOT_M
    at = to[0] + far * math.cos(to[2]), to[1] + far * math.sin(to[2])
    return lambda got: in_view(at, got, lens, LOOKS_FROM) and abs(math.remainder(got[2] - to[2], 2 * math.pi)) <= SERVES_RAD


async def drive(c, a, to, boxes=()):
    """pallet_go.goto to a stand, empty; NoWay where there is none from here. ``boxes``: gone round though not on the map."""
    a.pallet = [to[0], to[1], math.degrees(to[2])]
    mine = {"camera_on": pp.no_camera, "marked": lambda a, _: (to, None), "SPOT": ((-math.inf, math.inf), math.inf, math.inf), "MISSED": None, "SERVES": serves(to, pp.shape(a).axle_lens), "KEEP_OFF": tuple(map(list, boxes)),
            "say": lambda text, big=False: None if "렌즈" in text or "카메라" in text else say(text, big=big)}
    was = {k: getattr(pg, k) for k in mine}
    try:
        for k, v in mine.items():
            setattr(pg, k, v)
        await pg.goto(c, a, Once(), wait=False)
    finally:
        for k, v in was.items():
            setattr(pg, k, v)
    return await placed(c, ((c.state.get("goto") or {}).get("ended") or {}).get("goal_id"))


def nothing_yet(a):
    """What a scan has by now; one that was cut goes on with it."""
    from forklift_core.perception.platform_map import PlatformMap

    return SimpleNamespace(pm=PlatformMap(a.at), parts=[], surface=None, tried=[], looks=0, looked=[],
                           read_from=math.inf, noway={}, twice=set(),  # how far off the height was read; stands without a way, and from where; tried again
                           first=None, boxes=None, going=None, see=False)  # going: the stand it drives to; see: it is to look from where it stands


async def scan(c, a):
    import numpy as np

    from forklift_core.survey import platform_scan as ps

    sh = pp.shape(a)
    body, lens = (sh.axle_tip, pp.REAR_M, pp.HALF_M), sh.axle_lens
    a.kept = k = getattr(a, "kept", None) or nothing_yet(a)
    here = await placed(c)
    if k.first is None:
        k.first = math.atan2(a.at[1] - here[1], a.at[0] - here[0])
        k.boxes = [ps.first_box(a.at, here, body)]
        k.see = in_view(a.at, here, lens, IN_VIEW)
    told(k.boxes, k.parts, k.surface)
    while True:
        if k.see:
            say("플랫폼을 봅니다" if not k.looks else f"플랫폼을 봅니다 ({k.looks + 1} 번째 자리)", big=True)
            got = await look(c, a, k.surface, here)
            k.looks, k.see = k.looks + 1, False
            if got:
                k.pm.add(np.array(got["cells"], float).reshape(-1, 3) * (0.001, 0.001, 0.1), here, got["lens"], got["surface_m"], got["lens_m"])
                seen, far = k.pm.parts(), from_lens(a.at, here, lens)[0]
                k.looked.append(here)
                found = k.pm.is_there(seen)  # else another one before it: kept off, and on to where the point is seen; what was seen of this one stays
                k.parts = seen if found else k.parts
                if got["surface_m"] and far < k.read_from:  # 11 mm too low from 1.6 m on the truck day, right from 1.3 m
                    k.surface, k.read_from = got["surface_m"], far
                k.boxes = ps.kept_off(seen, here, body) + ([] if found else ps.kept_off(k.parts, here, body) or [ps.first_box(a.at, here, body)])
            c.put("scan_look", pose=here, cells=len(got.get("cells") or ()), surface_m=got.get("surface_m"), moved=k.pm.moved[-1:],
                  parts=[[p.x, p.y, p.yaw, p.depth, p.width, list(p.unseen)] for p in k.parts])
            told(k.boxes, k.parts, k.surface)
        if k.going is None:
            way = ps.stands(k.parts, a.at, here, lens, k.tried, k.first, k.looked)
            if not way:  # one there was no way to, once more from elsewhere
                back = [q for q, p in k.noway.items() if q not in k.twice and math.dist(p[:2], here[:2]) > ELSEWHERE_M]
                k.twice.update(back)
                k.tried = [q for q in k.tried if q not in back]
                if not back or not (way := ps.stands(k.parts, a.at, here, lens, k.tried, k.first, k.looked)):
                    break
            k.going = way[0]
            k.tried.append(k.going[0])
        there = await shown(c, k.boxes)
        key, to = k.going
        name = f"{key[0]}{math.degrees(key[1]):.0f}"
        say(f"다른 쪽에서 봅니다: 뒷바퀴 축이 지도 ({to[0]:.2f}, {to[1]:.2f}) {math.degrees(to[2]):.0f}°" if k.looks else "플랫폼이 보이는 자리로 갑니다")
        try:
            here, k.see = await drive(c, a, to, () if there else k.boxes), True
        except pg.NoWay as why:
            say(f"  그쪽은 갈 수 없음({why}) — 다른 자리를 봅니다")
            k.noway[key] = here
            c.put("scan_no_way", key=name, to=to, why=str(why))
        except pg.NotThere as why:
            here = await placed(c, ((c.state.get("goto") or {}).get("ended") or {}).get("goal_id"))
            k.see = in_view(a.at, here, lens, LOOKS_FROM)
            say(f"  {why} — " + ("선 자리에서 봅니다" if k.see else "다른 자리를 봅니다"))
            c.put("scan_not_there", key=name, to=to, why=str(why), pose=here)
        k.going = None
        if c.lease is not None:
            await pg.give_back(c)
    a.parts = k.parts
    if not k.parts:
        raise End("찍은 곳에서 플랫폼을 못 찾음 — 판 가운데쯤을 다시 찍거나 손으로 그리세요")
    left = sorted({q for p in k.parts for q in p.unseen})
    say(f"다 쟀습니다: 네모 {len(k.parts)} 개, {k.looks} 자리에서 봄" + (", 못 본 변은 추정으로 표시" if left else ""), big=True)


async def run(c, st, a):
    c.put("result", end="scan", parts=[[p.x, p.y, p.yaw, p.depth, p.width, list(p.unseen)] for p in a.parts])


async def rolled(a):
    """The wheels seen to count, as before a round: a console just started waits for that with every drive. Nothing where they have, nor
    while a drive of this scan is still kept there (``HWDAY_ME``: it knows that by the name)."""
    ready = await asyncio.create_subprocess_exec(sys.executable, "-u", str(Path(__file__).with_name("pallet_ready.py")), "wheels", "--counted", "--port", str(a.port),
                                                 "--repo", str(a.repo), "--looks", str(a.looks), "--runs-dir", str(a.runs_dir), "--log-dir", str(a.log_dir),
                                                 env={**os.environ, "HWDAY_ME": s.ME})
    try:
        if await ready.wait():
            say("  바퀴 확인이 끝나지 않았지만 이어 갑니다")
    except asyncio.CancelledError:
        with contextlib.suppress(ProcessLookupError):
            ready.terminate()  # it disarms and gives the lease back
        await ready.wait()
        raise


async def back(a, for_s):
    """Until the console's port takes a connection again, ``for_s`` at most."""
    end = clock() + for_s
    await asyncio.sleep(1.0)
    while clock() < end:
        with contextlib.suppress(OSError, TimeoutError):
            _, out = await asyncio.wait_for(asyncio.open_connection("127.0.0.1", a.port), 2.0)
            out.close()
            return
        await asyncio.sleep(0.5)


async def let_go(a, log):
    """The drive the console kept for this scan over a cut taken back: nobody goes on with it, and it would hold the lease."""
    async def cancel(c, a):
        goal = (c.state.get("goto") or {}).get("goal") or {}
        if goal.get("handed") and s.ME in (goal.get("watcher"), goal.get("setter")):
            await c.request("stop", source="goto_cancel", wait_s=1.5)
        return "done"

    async def until_told():
        while await d.main_async(a, log) == s.Passing.code:  # the console is not back yet
            await asyncio.sleep(0.5)

    was, d.before = d.before, cancel
    try:
        with contextlib.suppress(asyncio.TimeoutError):
            await asyncio.wait_for(until_told(), LET_GO_S)
    finally:
        d.before = was


async def measured(a, log):
    """The scan to its end: what passes by itself (steer_lift_run.Passing: the console gone, its states late, the lease run out) cuts it, and it
    goes on from where the truck stands."""
    try:
        return await attempts(a, log)
    except asyncio.CancelledError:
        if getattr(a, "cut", False):  # else the drive under way takes back its own
            await let_go(a, log)
        raise


async def attempts(a, log):
    since, was = None, None
    while True:
        await rolled(a)
        code = await d.main_async(a, log)
        if code != s.Passing.code:
            return code
        k, now = getattr(a, "kept", None), clock()
        on = None if k is None else (k.looks, len(k.tried))
        since, was = now if since is None or on != was else since, on
        if (left := since + PASSING_S - now) <= 0.0:
            say(f"{PASSING_S / 60:.0f}분 동안 다시 해도 같은 곳에서 끊깁니다")
            await let_go(a, log)
            return code
        a.cut = True
        print(CUT, flush=True)
        await back(a, left)
        print(ON, flush=True)


def parsed(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--at", nargs=2, type=float, required=True, metavar=("X", "Y"))
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args(argv)
    if not all(map(math.isfinite, a.at)):
        ap.error("--at takes numbers")
    a.kind, a.until, a.aisle, a.rearm, a.beside = "scan", "scan", None, False, None
    return a


def main():
    a = parsed()
    d.plan, d.run, d.before, d.arrived = lambda a: ("플랫폼 재기",), run, scan, lambda a: True
    own_cores.keep_off()
    a.setup = pl.setup(Path(a.repo))
    a.looks.mkdir(parents=True, exist_ok=True)
    Path(a.log_dir).mkdir(parents=True, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_platform_scan_{os.getpid()}.jsonl"

    async def go():
        task = asyncio.current_task()
        for sig in (d.signal.SIGINT, d.signal.SIGTERM, d.signal.SIGHUP):
            asyncio.get_running_loop().add_signal_handler(sig, task.cancel)
        with open(path, "x", encoding="utf-8", buffering=1) as log:
            return await measured(a, log)

    try:
        code = asyncio.run(go())
    except asyncio.CancelledError:
        say("중단: Ctrl+C 또는 종료 신호", big=True)
        code = 130
    except Exception as exc:  # noqa: BLE001
        say(f"중단: {type(exc).__name__}: {exc}", big=True)
        code = 1
    say(f"기록 {path}")
    return code


if __name__ == "__main__":
    sys.exit(main())
