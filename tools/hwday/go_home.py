#!/usr/bin/env python3
"""Hardware day: the empty truck back to a place on the survey map after a round, the pallet it set down gone round. The
LiDAR (1.05 m up) does not see that pallet and the console page's own goal does not know of it, so this command does.

  go_home.py --at X Y YAW [--avoid X Y YAW]
          --at: the rear axle's place on the map (m) and its heading (deg); 0 0 0 is where the survey began
          --avoid: the pallet's front face as pallet_go.py go --pallet takes it; left out, where pallet_put.py set the last
          one down (LOOKS/placed.json); --no-pallet: nothing to go round

The console in goto mode with the truck's place found, nobody holding the lease; no camera is needed. Exit 0: it stands there."""
import argparse
import asyncio
import contextlib
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import drive_run as d  # noqa: E402
import own_cores  # noqa: E402
import pallet_go as pg  # noqa: E402
import pallet_look as pl  # noqa: E402
from drive_run import say  # noqa: E402


def avoid(a):
    """The boxes to go round: the pallet's own, none with --no-pallet."""
    from forklift_core.survey import pallet_align as pa

    if a.no_pallet or a.avoid is None:
        return []
    sh, w = pg.shape_of(a.setup, pa), math.radians(a.avoid[2])
    return [[a.avoid[0] + sh.depth / 2 * math.cos(w), a.avoid[1] + sh.depth / 2 * math.sin(w), w, sh.depth, sh.width]]


async def goto(c, a):
    """pallet_go.goto to ``--at``: no camera, no pallet to look at, the one that was put down to go round. A spot moved to
    where the truck can stand is taken as it is: nothing is lined up from there."""
    a.pallet, must = a.at, c.must
    goal, boxes = (a.at[0], a.at[1], math.radians(a.at[2])), avoid(a)

    async def empty(kind, **f):
        return await must(kind, **({**f, "avoid": boxes} if kind == "goto_set" and not f.get("confirm") else f))

    mine = {"camera_on": lambda a: None, "marked": lambda a, _: (goal, None), "SPOT": ((-math.inf, math.inf), math.inf, math.inf), "MISSED": None,
            "say": lambda text, big=False: None if "렌즈" in text or "카메라" in text else say(text, big=big)}
    was = {k: getattr(pg, k) for k in mine}
    say(f"돌아갈 곳: 뒷바퀴 축이 지도 ({goal[0]:.2f}, {goal[1]:.2f}) {a.at[2]:.0f}°" + ("" if boxes else " — 피해 갈 팔레트 없음"), big=True)
    c.must = empty
    try:
        for k, v in mine.items():
            setattr(pg, k, v)
        await pg.goto(c, a)
    finally:
        c.must = must
        for k, v in was.items():
            setattr(pg, k, v)
    ended = c.state["goto"]["ended"]
    c.put("home", at=a.at, avoid=boxes, ended=ended)
    say(f"돌아옴 (지도로 {ended.get('error_m')} m 어긋남)", big=True)


async def run(c, st, a):
    c.put("result", end="home")


def parsed(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--at", nargs=3, type=float, metavar=("X", "Y", "YAW"), required=True)
    ap.add_argument("--avoid", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    ap.add_argument("--no-pallet", action="store_true")
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--repo", default=str(pl.REPO))
    ap.add_argument("--looks", type=Path, default=pl.LOOKS)
    ap.add_argument("--runs-dir", default=os.environ.get("TELEOP_RUNS", str(Path.home() / "teleop_runs")))
    ap.add_argument("--log-dir", default=str(Path.home() / "hwday_logs"))
    a = ap.parse_args(argv)
    if not all(map(math.isfinite, [*a.at, *(a.avoid or ())])):
        ap.error("finite places")
    if a.avoid is None and not a.no_pallet:
        with contextlib.suppress(OSError, ValueError, KeyError):
            a.avoid = json.loads((a.looks / "placed.json").read_text())["face"]
    a.kind, a.until, a.rearm = "home", "there", False
    return a


def main():
    a = parsed()
    d.plan, d.run, d.before = (lambda a: (f"지도 ({a.at[0]:.2f}, {a.at[1]:.2f}) 로 돌아가기", 0.0)), run, goto
    own_cores.keep_off()
    a.setup = pl.setup(Path(a.repo))
    a.looks.mkdir(parents=True, exist_ok=True)
    Path(a.log_dir).mkdir(parents=True, exist_ok=True)
    path = Path(a.log_dir) / f"{time.strftime('%Y%m%d_%H%M%S')}_go_home_{os.getpid()}.jsonl"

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
