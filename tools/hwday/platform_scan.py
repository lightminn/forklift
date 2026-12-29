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
import json
import math
import os
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import drive_run as d  # noqa: E402
import own_cores  # noqa: E402
import pallet_go as pg  # noqa: E402
import pallet_look as pl  # noqa: E402
import pallet_put as pp  # noqa: E402
from drive_run import End, say  # noqa: E402

LINE = "PLATFORM "  # before the JSON of what is kept off by now and what was seen, for the hub
NEW_M = 0.05  # kept off as high until its height is seen
SHOWN_S = 4.0  # for what is kept off to come to the drive over the map
IN_VIEW = 0.45, 2.3, math.radians(30)  # the point touched from the lens: worth a look from where the truck stands
LOOKS_FROM = 0.45, 2.0, math.radians(35)  # and from where a drive ended that did not arrive
AGAIN = 2  # looks from one stand, where the camera did not answer


def told(boxes, parts, surface_m):
    print(LINE + json.dumps({"off": [[round(v, 4) for v in b] for b in boxes], "surface_m": round(surface_m or NEW_M, 3),
                             "seen": [[*(round(v, 4) for v in (p.x, p.y, p.yaw, p.depth, p.width)), list(p.unseen)] for p in parts]}), flush=True)


def place_of(c, gid=None):
    """The truck's place on the map: where the drive that just ended stood, else what the map says now."""
    g = c.state.get("goto") or {}
    st = g.get("status") or {}
    if gid is not None and st.get("goal_id") == gid and st.get("pose"):
        return tuple(st["pose"])
    pose = (g.get("localize") or {}).get("pose")
    return None if pose is None else tuple(pose)


async def shown(c, boxes):
    """Until the drive over the map has what is to be kept off: it plans round what it has read."""
    end = time.monotonic() + SHOWN_S
    while time.monotonic() < end:
        drawn = ((c.state.get("goto") or {}).get("localize") or {}).get("platforms") or ()
        if all(any(math.dist(q[:2], b[:2]) < 0.02 and abs(q[3] - b[3]) < 0.02 and abs(q[4] - b[4]) < 0.02 for q in drawn) for b in boxes):
            return True
        c.check()
        await asyncio.sleep(0.05)
    say("  피할 자리가 지도에 아직 안 보이지만 이어 갑니다")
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


async def drive(c, a, to):
    """pallet_go.goto to a stand, empty; NoWay where there is none from here."""
    a.pallet = [to[0], to[1], math.degrees(to[2])]
    mine = {"camera_on": pp.no_camera, "marked": lambda a, _: (to, None), "SPOT": ((-math.inf, math.inf), math.inf, math.inf), "MISSED": None,
            "say": lambda text, big=False: None if "렌즈" in text or "카메라" in text else say(text, big=big)}
    was = {k: getattr(pg, k) for k in mine}
    try:
        for k, v in mine.items():
            setattr(pg, k, v)
        await pg.goto(c, a, Once(), wait=False)
    finally:
        for k, v in was.items():
            setattr(pg, k, v)
    return place_of(c, ((c.state.get("goto") or {}).get("ended") or {}).get("goal_id"))


async def scan(c, a):
    import numpy as np

    from forklift_core.perception.platform_map import PlatformMap
    from forklift_core.survey import platform_scan as ps

    sh = pp.shape(a)
    body, lens = (sh.axle_tip, pp.REAR_M, pp.HALF_M), sh.axle_lens
    pm, parts, surface, tried, looks = PlatformMap(a.at), [], None, [], 0
    here = place_of(c)
    if here is None:
        raise End("차가 지도의 어디에 있는지 모름 — 먼저 차 위치를 잡으세요")
    boxes = [ps.first_box(a.at, here, body)]
    told(boxes, parts, surface)
    see = in_view(a.at, here, lens, IN_VIEW)
    while True:
        if see:
            say("플랫폼을 봅니다" if not looks else f"플랫폼을 봅니다 ({looks + 1} 번째 자리)", big=True)
            got = await look(c, a, surface, here)
            looks += 1
            if got:
                pm.add(np.array(got["cells"], float).reshape(-1, 3) * (0.001, 0.001, 0.1), here, got["lens"], got["surface_m"], got["lens_m"])
                parts, surface = pm.parts(), surface or got["surface_m"]
            c.put("scan_look", pose=here, cells=len(got.get("cells") or ()), surface_m=got.get("surface_m"), moved=pm.moved[-1:],
                  parts=[[p.x, p.y, p.yaw, p.depth, p.width, list(p.unseen)] for p in parts])
            boxes = ps.kept_off(parts, here, body) if parts else [ps.first_box(a.at, here, body)]
            told(boxes, parts, surface)
        way = ps.stands(parts, a.at, here, lens, tried)
        if not way:
            break
        await shown(c, boxes)
        key, to = way[0]
        tried.append(key)
        say(f"다른 쪽에서 봅니다: 뒷바퀴 축이 지도 ({to[0]:.2f}, {to[1]:.2f}) {math.degrees(to[2]):.0f}°" if looks else "플랫폼이 보이는 자리로 갑니다")
        try:
            here, see = await drive(c, a, to) or here, True
        except pg.NoWay as why:
            say(f"  그쪽은 갈 수 없음({why}) — 다른 자리를 봅니다")
            c.put("scan_no_way", key=key, to=to, why=str(why))
            see = False
        except pg.NotThere as why:
            here = place_of(c, ((c.state.get("goto") or {}).get("ended") or {}).get("goal_id")) or here
            see = in_view(a.at, here, lens, LOOKS_FROM)
            say(f"  {why} — " + ("선 자리에서 봅니다" if see else "다른 자리를 봅니다"))
            c.put("scan_not_there", key=key, to=to, why=str(why), pose=here)
        if c.lease is not None:
            await pg.give_back(c)
    a.parts = parts
    if not parts:
        raise End("찍은 곳에서 플랫폼을 못 찾음 — 판 가운데쯤을 다시 찍거나 손으로 그리세요")
    left = sorted({k for p in parts for k in p.unseen})
    say(f"다 쟀습니다: 네모 {len(parts)} 개, {looks} 자리에서 봄" + (", 못 본 변은 추정으로 표시" if left else ""), big=True)


async def run(c, st, a):
    c.put("result", end="scan", parts=[[p.x, p.y, p.yaw, p.depth, p.width, list(p.unseen)] for p in a.parts])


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
            return await d.main_async(a, log)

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
