"""TEST ONLY: the console page of drive to a spot (docs/plans/2026-12-22-drive-to-spot.md D5), its own process as the
browser is: waits until the goto client has placed the truck on the map, takes the lease, sets the goal (pressed
twice when the snap moved it), sends goto_watch every 0.25 s and gives the truck over ([이동]); waits for the goal's
end and writes what it saw.

    python goto_page.py PORT REPORT X Y [YAW|none]
"""

from __future__ import annotations

import asyncio
import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))

from live_console_probe import Probe  # noqa: E402


async def main(port: int, out: Path, goal: list, yaw) -> int:
    rep: dict = {"goal": goal, "yaw": yaw}
    p = Probe(port, rep)
    p.client_id, p.relock = "page-goto", False
    gid = "g1"
    try:
        await p.open()
        rep["ready"] = await p.until(lambda s: (s.get("goto") or {}).get("ready"), 240, label="ready")
        rep["ready_view"] = (p.state or {}).get("goto")
        lease = await p.request("lease_request")
        rep["lease"] = lease
        if not lease or lease.get("t") != "ack":
            return 1
        p.lease_id = lease["lease_id"]
        rep["set"] = await p.request("goto_set", goal=goal, yaw=yaw, goal_id=gid)
        rep["snapped"] = await p.until(
            lambda s: ((s.get("goto") or {}).get("snap") or {}).get("goal_id") == gid, 120, label="snap")
        snap = ((p.state or {}).get("goto") or {}).get("snap") or {}
        rep["snap"] = snap
        if snap.get("pose") is None:
            await p.request("lease_release")
            return 0
        if snap.get("confirm"):
            rep["confirm"] = await p.request("goto_set", goal=goal, yaw=yaw, goal_id=gid, confirm=True)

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
        watcher.cancel()
        return 0
    finally:
        out.write_text(json.dumps(rep, indent=1, default=str), encoding="utf-8")


if __name__ == "__main__":
    port_, out_, x_, y_ = int(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
    yaw_ = None if len(sys.argv) < 6 or sys.argv[5] == "none" else float(sys.argv[5])
    raise SystemExit(asyncio.run(main(port_, out_, [x_, y_], yaw_)))
