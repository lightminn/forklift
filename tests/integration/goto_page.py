"""TEST ONLY: the console page of drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D5), its own process as the
browser is: waits until the goto client has placed the truck on the map, takes the lease, sets the goal (pressed
twice when the snap moved it), sends goto_watch every 0.25 s and gives the truck over ([이동]); waits for the goal's
end and writes what it saw.

It also loads the bridge as the browser page does (2026-12-22: the in-browser demo's extra allocation brought the
collector's pauses into the cycles of a harness that ran the loop bare): the page's own media subscription (camera
15 Hz, scan 10 Hz, grid 1 Hz) read for the whole run, and from the moment the truck is placed a teleop message every
33 ms -- as an armed page before the fix kept sending through the whole goto, each refused (stale lease) once the
lease is the goto client's.

    python goto_page.py PORT REPORT X Y [YAW|none]

GOTO_PAGE_ROLL_M: before the goal is set, this many metres back and forth under the page's own lease, as the pallet
round's program aligns and inserts.
"""

from __future__ import annotations

import asyncio
import json
import os
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

from goto_drive import wheel_of  # noqa: E402
from live_console_probe import Probe  # noqa: E402

MARKS = {"media": [], "stream": []}  # when each media message came and each teleop went (monotonic)
TELEOP_PERIOD_S = 1 / 30  # the page's frame-paced stream (main.js TELEOP_MIN_INTERVAL_MS)


async def console_media(p, rep: dict) -> None:
    """The page's media subscription (main.js), every message read and counted."""
    from websockets.asyncio.client import connect

    ws = await connect(f"ws://127.0.0.1:{p.port}/api/v1/media", max_size=None)
    await ws.send(json.dumps({"t": "media_subscribe", "client_id": p.client_id, "camera_rgb": {"hz": 15},
                              "scan": {"hz": 10}, "grid": {"hz": 1}}))
    rep["media_messages"] = 0
    try:
        async for _raw in ws:
            rep["media_messages"] += 1
            MARKS["media"].append(time.monotonic())
    finally:
        await ws.close()


async def teleop_stream(p, rep: dict) -> None:
    """A teleop message every 33 ms, zeros, whatever the lease (refused once the goto client holds it)."""
    rep["stream_sent"] = 0
    while p.closed_code is None:
        await p.teleop(0.0, 0.0, True)
        rep["stream_sent"] += 1
        MARKS["stream"].append(time.monotonic())
        await asyncio.sleep(TELEOP_PERIOD_S)


REST_M, NEAR_M, COAST_M = 0.058, 0.012, 0.02  # m on the rear encoders: a whole nudge rests 0.055-0.062 ahead


async def rest(p):
    """1.5 s of zeros, then the first rear encoder's place (m)."""
    for _ in range(30):
        await p.teleop(0.0, 0.0, True)
        await asyncio.sleep(0.05)
    w = wheel_of(p.state or {})
    return None if w is None else w[0]


async def nudge(p) -> dict:
    """Forward then back a little under the operator's lease, then PAUSED: the wheels are seen turning."""
    got = {"teleop": await p.request("mode_request", to="TELEOP")}
    for _ in range(40):
        if (got["teleop"] or {}).get("t") == "ack":
            break
        await asyncio.sleep(0.25)
        got["teleop"] = await p.request("mode_request", to="TELEOP")
    arm = await p.request("arm")
    got["arm"] = arm
    p.arm_gen = (arm or {}).get("arm_gen", 0)
    for ratio in (0.3, -0.3):
        for _ in range(30):  # 1.5 s each way at 20 Hz
            await p.teleop(ratio, 0.0, True)
            await asyncio.sleep(0.05)
    got["rests"] = [await rest(p)]
    # a way cut for part of its 1.5 s (state_delay_over_budget, layer_pending on a slow node) leaves the truck elsewhere --
    # 0.13-0.31 m ahead seen --, too near or too far from what the case put before it: back to where a whole nudge
    # rests, judged standing (a reading taken rolling sent whole nudges farther back too)
    for _ in range(4):
        w = got["rests"][-1]
        if w is None or abs(w - REST_M) <= NEAR_M:
            break
        d = 1 if w < REST_M else -1
        for _ in range(100):  # 5 s at most
            w = (wheel_of(p.state or {}) or [None])[0]
            if w is None or (REST_M - w) * d <= COAST_M:
                break
            await p.teleop(0.1 * d, 0.0, True)
            await asyncio.sleep(0.05)
        got["rests"].append(await rest(p))
    got["paused"] = await p.request("mode_request", to="PAUSED")
    got["left_at"] = wheel_of(p.state or {})
    got["wheels_ok"] = ((p.state or {}).get("goto") or {}).get("wheels_ok")
    return got


async def roll(p, way_m: float, leg_m: float = 0.7) -> dict:
    """``way_m`` in all, ``leg_m`` ahead and back in turn with the steering over, then standing 6 s and PAUSED."""
    got = {"teleop": await p.request("mode_request", to="TELEOP")}
    got["arm"] = await p.request("arm")
    p.arm_gen = (got["arm"] or {}).get("arm_gen", 0)
    w0 = wheel_of(p.state or {})
    d, end = 1, time.monotonic() + 40.0 * way_m
    while time.monotonic() < end and wheel_of(p.state)[4] - w0[4] < way_m:
        leg0 = wheel_of(p.state)[4]
        while time.monotonic() < end and wheel_of(p.state)[4] - leg0 < leg_m:
            await p.teleop(0.4 * d, 0.3 * d, True)
            await asyncio.sleep(0.05)
        await rest(p)
        d = -d
    got["way_m"] = wheel_of(p.state)[4] - w0[4]
    for _ in range(120):
        await p.teleop(0.0, 0.0, True)
        await asyncio.sleep(0.05)
    got["paused"] = await p.request("mode_request", to="PAUSED")
    return got


async def main(port: int, out: Path, goal: list, yaw) -> int:
    rep: dict = {"goal": goal, "yaw": yaw}
    p = Probe(port, rep)
    p.client_id, p.relock = "page-goto", False
    gid = "g1"
    tasks = []
    try:
        await p.open()
        tasks.append(asyncio.create_task(console_media(p, rep)))
        await p.until(lambda s: s.get("goto") is not None, 60, label="goto_view")
        lease = await p.request("lease_request")
        rep["lease"] = lease
        if not lease or lease.get("t") != "ack":
            return 1
        p.lease_id = lease["lease_id"]
        if ((p.state or {}).get("goto") or {}).get("wheels_ok") is False:
            # a DEGRADE session's MTs not seen turning yet (Codex BC r1 P1-5): the screen says so and the operator
            # nudges the truck by hand first (until then no speed is measured and the client cannot see it stand)
            rep["nudge"] = await nudge(p)
        rep["ready"] = await p.until(lambda s: (s.get("goto") or {}).get("ready"), 240, label="ready")
        rep["ready_view"] = (p.state or {}).get("goto")
        if os.environ.get("GOTO_PAGE_ROLL_M"):
            await p.until(lambda s: ((s.get("goto") or {}).get("localize") or {}).get("status") == "accepted", 240,
                          label="placed")
            await asyncio.sleep(8.0)  # the matching on the way is built
            rep["roll"] = await roll(p, float(os.environ["GOTO_PAGE_ROLL_M"]))
        tasks.append(asyncio.create_task(teleop_stream(p, rep)))
        rep["set"] = await p.request("goto_set", goal=goal, yaw=yaw, goal_id=gid)
        rep["snapped"] = await p.until(
            lambda s: ((s.get("goto") or {}).get("snap") or {}).get("goal_id") == gid, 120, label="snap")
        snap = ((p.state or {}).get("goto") or {}).get("snap") or {}
        rep["snap"] = snap
        if snap.get("pose") is None:
            await p.request("lease_release")
            return 0
        if snap.get("confirm"):
            rep["confirm"] = await p.request("goto_set", goal=goal, yaw=yaw, goal_id=gid, confirm=True,
                                             snap_pose=snap["pose"])

        async def watch():
            while p.closed_code is None:
                await p.ws.send(json.dumps({"t": "goto_watch", "session_epoch": p.epoch, "goal_id": gid}))
                await asyncio.sleep(0.25)

        watcher = asyncio.create_task(watch())
        await asyncio.sleep(0.3)
        rep["release"] = await p.request("lease_release", handoff="goto")
        p.lease_id = None
        rep["handed"] = await p.until(lambda s: ((s.get("goto") or {}).get("goal") or {}).get("handed"), 60,
                                      label="handed")
        handed_at = time.monotonic()
        statuses = []

        def ended(s):
            g = s.get("goto") or {}
            st = g.get("status")
            if st and (not statuses or statuses[-1].get("phase") != st.get("phase")):
                statuses.append({k: st.get(k) for k in ("phase", "remaining_m", "reason", "warning")})
            return (g.get("ended") or {}).get("goal_id") == gid
        rep["ended_seen"] = await p.until(ended, 900, label="ended")
        rep["statuses"] = statuses
        rep["view"] = (p.state or {}).get("goto")
        ended_at = time.monotonic()
        # the load through the goto itself (Codex E r4 P2-6): counts and the longest silence between the handover and
        # the end, and both tasks still running at the end (a task that died early fails the run)
        rep["during_s"] = ended_at - handed_at
        for k in ("media", "stream"):
            ts = [handed_at] + [t for t in MARKS[k] if handed_at <= t <= ended_at] + [ended_at]
            rep[f"{k}_during"] = len(ts) - 2
            rep[f"{k}_max_gap_s"] = round(max(b - a for a, b in zip(ts, ts[1:])), 3)
        rep["tasks_alive"] = [not t.done() for t in tasks]
        rep["task_errors"] = [repr(t.exception()) for t in tasks if t.done() and not t.cancelled() and t.exception()]
        rep["rejects"] = sorted({s_.get("reject") for s_ in p.states if s_.get("reject")})
        watcher.cancel()
        # the screen takes the truck back (goto.js gotoActions reclaim), and the truck is watched standing meanwhile
        rep["ended_mono"] = ended_at
        rep["reclaim"] = await p.request("lease_request")
        await asyncio.sleep(1.5)
        if (rep["reclaim"] or {}).get("lease_id"):
            await p.request("lease_release")
        return 0
    finally:
        for t in tasks:
            t.cancel()
        out.write_text(json.dumps(rep, indent=1, default=str), encoding="utf-8")


if __name__ == "__main__":
    port_, out_, x_, y_ = int(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
    yaw_ = None if len(sys.argv) < 6 or sys.argv[5] == "none" else float(sys.argv[5])
    raise SystemExit(asyncio.run(main(port_, out_, [x_, y_], yaw_)))
