"""TEST ONLY: the person of the mock demo (deploy/slurm/mock_demo.sbatch) -- the presses of the final demonstration on the
hub's page, each phase one press or one wait of the order sheet (docs/plans/2026-12-23-final-demo-order.md).

    python person_demo.py PHASE PORT OUT [...]
      survey_mode   [조사 모드] with [자동 탐사] ticked          survey   [조사 시작] [자동 탐사] ... [조사 끝]
      build         [지도 만들기], to its end                     drive    [이 지도로 이동 모드]
      roll          the lease, W and S, the lease back, '위치 잡힘'
      put X Y YAW   a person sets the pallet down, its front face there (m, m, deg)
Each writes OUT/person_<phase>.json. Exit 0: the phase went to its end."""

from __future__ import annotations

import asyncio
import json
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]

import person as ps  # noqa: E402
from person import Stopped, connect, console, quiet_host  # noqa: E402

NAME = "demo"


async def ask(port: int, log: dict, msg: dict, *, wait_s=200.0, until=None) -> dict:
    """One request on the hub's socket and its reply; then its status until ``until`` holds."""
    async with connect(f"ws://127.0.0.1:{port}/hub/api", origin=f"http://127.0.0.1:{port}", max_size=None) as ws:
        st = json.loads(await ws.recv())
        await ws.send(json.dumps({**msg, "epoch": st["epoch"], "client_id": ps.CLIENT, "request_id": "d1"}))
        end, reply, said = time.monotonic() + wait_s, None, None
        while True:
            left = end - time.monotonic()
            if left <= 0:
                raise Stopped(f"{msg['t']}: no end in {wait_s:.0f} s, last {json.dumps(said)[:400]}")
            try:
                m = json.loads(await asyncio.wait_for(ws.recv(), left))
            except asyncio.TimeoutError:
                continue
            if m.get("t") == "hub_status":
                log["hub"] = m
                now = ((m.get("survey") or {}).get("build") or {}).get("state"), m.get("mode"), m.get("failed")
                if now != said:
                    said = now
                    print(f"{time.strftime('%T')} hub", json.dumps(now, ensure_ascii=False)[:300], flush=True)
            elif m.get("t") == "hub_reply" and m.get("request_id") == "d1":
                log["reply"] = reply = m
                print("reply", json.dumps(m)[:400], flush=True)
                if not m.get("ok"):
                    raise Stopped(f"{msg['t']}: {m.get('why')} {(log.get('hub') or {}).get('failed')}")
            if reply is not None and (until is None or until(log.get("hub") or {})):
                return log.get("hub") or {}


async def survey_mode(port, out, log):
    await quiet_host(log)
    await ask(port, log, {"t": "mode", "to": "teleop", "teleop": {"kind": "survey", "name": NAME, "explore": True}})


async def survey(port, out, log):
    async with console(port, out, log) as p:
        sv = lambda: (p.state or {}).get("survey") or {}  # noqa: E731
        ex = lambda: sv().get("explorer") or {}  # noqa: E731
        await p.until(lambda: bool(sv()) and int(sv().get("scans") or 0) > 5, 60, "no survey card or no scans")
        await p.press("lease_request")
        await p.until(lambda: ex().get("state") == "attached", 90, f"the explorer did not attach: {ex()}")
        p.saw("자동 탐사 준비됨")
        await asyncio.sleep(1.0)
        await p.press("survey_start")
        await p.until(lambda: ex().get("state") == "waiting", 60, "the start was not fixed")
        p.saw("[자동 탐사] can be pressed")
        await p.press("lease_release", handoff="explore")
        p.lease, t0 = None, time.monotonic()
        await p.until(lambda: ex().get("state") == "driving", 60, "the explorer did not set out")
        await p.until(lambda: ex().get("state") == "ended", 1200, "the explorer did not end in 1200 s")
        x, y, yaw = p.truth()[1:4]
        p.saw("the explorer ended", explorer=ex(), explore_end=sv().get("explore_end"), s=round(time.monotonic() - t0, 1),
              x=round(x, 3), y=round(y, 3), yaw_deg=round(math.degrees(yaw), 1))
        if ex().get("end") not in ("complete", "partial"):
            raise Stopped(f"the explorer stopped: {ex().get('end')}")  # by hand on the truck; here it is what is looked for
        await p.until(lambda: ((p.state or {}).get("lease") or {}).get("holder") is None, 30, "the lease did not come back")
        await p.press("lease_request")
        await asyncio.sleep(3.0)
        await p.press("survey_end")
        await p.until(lambda: sv().get("state") == "ended" and sv().get("record") is not None, 30, f"no record: {sv()}")
        (out / "survey_folder").write_text(str(sv().get("folder")))
        p.saw("the record", **{k: v for k, v in sv().items() if k in ("folder", "record", "scans", "dropped")})
        if (sv().get("record") or {}).get("complete") is not True:
            raise Stopped(f"the record is not complete: {sv().get('record')}")
        await p.press("lease_release")
        p.lease = None


def built(hub):
    return ((hub.get("survey") or {}).get("build") or {}).get("result")


async def build(port, out, log):
    folder = (out / "survey_folder").read_text()
    hub = await ask(port, log, {"t": "survey_build", "folder": folder}, wait_s=1200, until=lambda h: (built(h) or {}).get("folder") == folder)
    r = built(hub)
    (out / "build.json").write_text(json.dumps(r))
    print("build", json.dumps(r, ensure_ascii=False)[:1500], flush=True)
    if not r.get("drivable"):
        raise Stopped(f"not drivable: {r.get('refusals')}")


async def drive(port, out, log):
    r = json.loads((out / "build.json").read_text())
    await quiet_host(log)
    await ask(port, log, {"t": "drive_map", **{k: r[k] for k in ("folder", "build", "report_sha256")}})


async def roll(port, out, log):
    async with console(port, out, log) as p:
        g = lambda: (p.state or {}).get("goto") or {}  # noqa: E731
        await p.until(lambda: bool(g().get("map_id")), 60, "the console is not in the drive mode")
        await p.press("lease_request")
        await p.arm()
        # a console just started learns the board's clock first: the board is not armed before, whatever is pressed
        await p.until(lambda: not any("시계 확인 중" in n for n in p.state.get("notes") or []), 90, "the board's clock was not judged")
        p.saw("the board's clock judged", truth=p.truth()[1:4])
        for way in (1.0, -1.0):  # W, then S, 1 s each (2 s of W went 1.1 m)
            await p.stick(way, 0.0)
            await asyncio.sleep(1.0)
            await p.stick(0.0, 0.0)
            await asyncio.sleep(1.5)
        await p.press("mode_request", to="PAUSED")
        await p.press("lease_release")
        p.lease = None
        try:
            await p.until(lambda: g().get("ready") is True, 90, "위치 잡힘 did not come")
        finally:
            p.saw("goto", **{k: g().get(k) for k in ("ready", "wheels_ok", "localize", "zone", "erased")}, truth=p.truth()[1:4])


async def put(port, out, log, x, y, deg):
    from world import HALF_DEPTH

    x, y, w = float(x), float(y), math.radians(float(deg))
    tmp = out / "put.tmp"
    tmp.write_text(json.dumps([x + HALF_DEPTH * math.cos(w), y + HALF_DEPTH * math.sin(w), w]))
    os.replace(tmp, out / "put.json")
    await asyncio.sleep(1.0)
    events = [json.loads(e) for e in (out / "events.jsonl").read_text().splitlines()]
    if not any(e["event"] == "put" for e in events):
        raise Stopped(f"the pallet was not put down: {events[-1]}")


def main() -> int:
    phase, port, out = sys.argv[1], int(sys.argv[2]), Path(sys.argv[3])
    log: dict = {"phase": phase, "events": []}
    code = 0
    try:
        asyncio.run(globals()[phase](port, out, log, *sys.argv[4:]))
    except Exception as exc:  # noqa: BLE001 -- where it stopped is the result
        log["stopped"] = f"{type(exc).__name__}: {exc}"
        print("STOPPED", log["stopped"][:1500], flush=True)
        code = 1
    (out / f"person_{phase}.json").write_text(json.dumps(log, ensure_ascii=False, indent=1, default=str))
    return code


if __name__ == "__main__":
    sys.exit(main())
