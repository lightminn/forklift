"""Console hub PR-3's three-mode acceptance test (docs/plans/2026-12-10-console-hub.md P2-5) against the model MCU: the
hub runs the teleop bridge (hub_teleop_child.py), the operating run on its HIL path (``real_autonomy --run --hil``:
the real CLI refuses a pty, so the hand-over is tested here and its arguments in test_real_autonomy_tool) and the bench
console (``--model``). One page through the hub's proxy:

  teleop  leased and armed; the holder's switch to operating stops it (closing verdict confirmed);
  operating  leased through the hub, a mission submitted, the permit leaves OFF only after the hand-over stand; the
             holder's switch to bench stops it with its closing confirmed (``real_final``'s DISARM);
  bench   up behind the hand-over gate; the switch to off ends it.

Each mode's child is its own process with its own model: the board's continuity across the switch is not modelled
(each model starts at rest); what is checked is the hub's order -- the holder alone switches, the old child's stop
verdict read before the next starts -- and each backend's own gate and verdict on the hub's flags."""

from __future__ import annotations

import asyncio
import json
import os
import sys
import time
from pathlib import Path

from websockets.asyncio.client import connect
from websockets.asyncio.server import serve

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "tools"))
sys.path.insert(0, str(REPO / "tests" / "integration"))
import console_hub as ch  # noqa: E402
from test_bringup_tool import mcu_model  # noqa: E402,F401 -- the module-scoped model build
from test_console_hub_hil import CHILD as TELEOP, Page, free_port, until  # noqa: E402

ENV_CHILD = [sys.executable, str(Path(__file__).with_name("hub_env_child.py"))]
HIL_YAML = REPO / "config/real/s10a_hil.yaml"


async def ask(page: Page, kind: str, timeout_s: float = 15.0, **fields) -> dict:
    rid = await page.request(kind, **fields)
    await until(lambda: rid in page.replies, timeout_s, f"no answer to {kind}: {page.replies}")
    return page.replies[rid]


async def _page(port: int, origin: str, client: str):
    ws = await connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None)
    page = Page(ws, client)
    reader = asyncio.create_task(page.read())
    await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": client}))
    return ws, page, reader


def test_the_hub_hands_the_board_from_teleop_to_operating_to_bench_each_stop_confirmed(mcu_model, tmp_path):  # noqa: F811
    (tmp_path / "state").mkdir()
    device = tmp_path / "mcu"
    device.write_text("")  # no lock on it: each child takes its own pty
    runs = tmp_path / "runs"
    runs.mkdir()
    operating = [*ENV_CHILD, str(REPO / "tools/real_autonomy.py"), "--run", "--hil", "--hil-model", str(mcu_model),
                 "--duration-s", "120", "--config", str(HIL_YAML), "--stop-at-lift", "--out-dir", str(runs / "op")]
    bench = [*ENV_CHILD, str(REPO / "tools/bench_console.py"), "--model", str(mcu_model), "--runs-root", str(runs)]
    env = dict(os.environ, HUB_MCU_MODEL=str(mcu_model), HUB_RECORD=str(tmp_path / "teleop.jsonl"),
               FORKLIFT_STATE_DIR=str(tmp_path / "state"), PYTHONPATH=str(REPO / "src"))

    async def go():
        hub = ch.Hub({"teleop": TELEOP, "operating": operating, "bench": bench}, device=str(device),
                     child_port=free_port(), web_root=None, origins=frozenset(), env=env)
        server = await serve(hub.handler, "127.0.0.1", 0, process_request=hub.process_request, compression=None)
        port = server.sockets[0].getsockname()[1]
        origin = f"http://127.0.0.1:{port}"
        hub.origins = frozenset({origin})
        try:
            # --- teleop: leased and armed, the holder switches to operating
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            ws, page, reader = await _page(port, origin, "op")
            await until(lambda: page.welcome is not None and page.state is not None, 30, "no teleop welcome")
            await page.request("lease_request")
            await until(lambda: page.lease is not None and hub.lease_holder == "op", 10, f"no lease: {page.replies}")
            await asyncio.sleep(2.0)
            rid = await page.request("mode_request", to="TELEOP")
            await until(lambda: rid in page.replies, 10, "no answer to the mode request")
            end = time.monotonic() + 120
            while not (page.state or {}).get("armed"):
                assert time.monotonic() < end, page.state
                await page.request("arm")
                await asyncio.sleep(1.0)
            assert await hub.switch("operating", client_id="tab-b", epoch=hub.epoch) == (False, "lease_held_by_another")
            ok, why = await hub.switch("operating", client_id="op", lease_id=page.lease, epoch=hub.epoch)
            assert ok, (why, hub.failed)
            reader.cancel()
            await ws.close()
            stop = hub.last_stop
            assert stop["mode"] == "teleop" and stop["confirmed"] and not stop["killed"], stop

            # --- operating: leased through the hub, a mission submitted; the permit leaves OFF after the stand
            ws, op, reader = await _page(port, origin, "op")
            await until(lambda: op.welcome is not None and op.status is not None, 60, "no operating welcome")
            await until(lambda: (op.status.get("handover") or {}).get("opened"), 30, f"no stand: {op.status}")
            assert (await ask(op, "lease_request"))["t"] == "ack"
            await until(lambda: hub.lease_holder == "op", 10, f"the hub did not see the lease: {hub.lease_holder}")
            assert (await ask(op, "check_bypass", check="d5_pocket", on=True))["t"] == "ack"
            r = await ask(op, "pallet_register", pallet_id="P-S10", pose=[2.6, 0.0, 0.0])
            rev = r.get("targets_revision")
            await asyncio.sleep(0.8)
            assert (await ask(op, "operator_start"))["t"] == "ack"
            r = await ask(op, "mission_submit", pallet_id="P-S10", destination_id="D-S10",
                             targets_revision=rev if rev is not None else op.status["targets_revision"])
            assert r["t"] == "ack", r
            await until(lambda: op.status["permit"]["state"] != "OFF", 30, f"never armed: {op.status.get('permit')}")
            assert await hub.switch("bench", client_id="tab-b", epoch=hub.epoch) == (False, "lease_held_by_another")
            ok, why = await hub.switch("bench", client_id="op", lease_id=op.lease, epoch=hub.epoch)
            assert ok, (why, hub.failed)
            reader.cancel()
            await ws.close()
            stop = hub.last_stop
            assert stop["mode"] == "operating" and not stop["killed"], stop
            assert stop["confirmed"] and stop["verdict"]["stop"] == "confirmed", stop
            rows = [json.loads(x) for x in (runs / "op" / "run.jsonl").read_text().splitlines() if x.strip()]
            opened = next(k for k, x in enumerate(rows) if x.get("t") == "handover_open")
            armed = [k for k, x in enumerate(rows) if x.get("t") == "permit" and x["event"] == "arm_requested"]
            assert armed and armed[0] > opened, (armed[:1], opened)

            # --- bench: up behind its gate; off ends it
            assert hub.child is not None and hub.child.mode == "bench" and hub.child.listening
            ok, why = await hub.switch("off")
            assert ok, (why, hub.failed)
            assert hub.last_stop["mode"] == "bench" and not hub.last_stop["killed"], hub.last_stop
            assert hub.child is None and hub.failed is None
        finally:
            await hub.shutdown()
            server.close()
            await server.wait_closed()

    asyncio.run(asyncio.wait_for(go(), 420))
