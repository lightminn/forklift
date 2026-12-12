"""The operator's page for tests/integration/test_teleop_explore_handoff.py, run as its own process (as the browser is
on the truck; in the test's process its 50 Hz state parsing shared the GIL with the bridge's cycle): the lease,
[조사 시작], the three marks at the start T, then [자동 탐사] -- the lease given up with handoff "explore". Writes the
replies to the report path and closes its connection.

    python explore_handoff_page.py <port> <report.json>
"""

from __future__ import annotations

import asyncio
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import live_console_probe as lcp  # noqa: E402


async def page(port: int, out: Path) -> None:
    rep: dict = {}
    pg = lcp.Probe(port, rep)
    pg.client_id = "page"  # its own console client (the explorer is "probe")
    await pg.open()
    try:
        await pg.until(lambda s: True, 10, label="first_state")
        lease = await pg.request("lease_request")
        pg.lease_id = lease["lease_id"]
        await asyncio.sleep(1.0)
        rep["start"] = await pg.request("survey_start")
        await asyncio.sleep(3.0)  # the start's stand (the explorer's start T: 2 s of it)
        for mark in ("M1", "M2", "M3"):  # at the start T: the handover pose is the start T here
            rep[mark] = await pg.request("survey_mark", mark=mark)
            await asyncio.sleep(0.5)
        await asyncio.sleep(2.0)
        rep["release"] = await pg.request("lease_release", handoff="explore")  # [자동 탐사]
        pg.lease_id = None
    finally:
        out.write_text(json.dumps({k: v for k, v in rep.items() if k != "clock"}, default=str))
        for task in (pg._reader, getattr(pg, "_echoer", None)):
            if task is not None:
                task.cancel()
        await pg.ws.close()


if __name__ == "__main__":
    asyncio.run(page(int(sys.argv[1]), Path(sys.argv[2])))
