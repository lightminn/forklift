"""The console hub against the model MCU (docs/plans/2026-12-10-console-hub.md: each PR passes HIL through the hub as
well as directly). The hub runs the real teleop bridge CLI (hub_teleop_child.py) as its child; a page speaks console/1
through the hub's proxy: hello, lease, mode, ARM. The hub reads the lease holder from the child's own messages, refuses
a switch from another page, and a switch by the holder stops the armed bridge through its own close: the closing
verdict is a confirmed stop (DISARM answered) and the record ends with its footer."""

from __future__ import annotations

import asyncio
import json
import os
import socket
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

CHILD = [sys.executable, str(Path(__file__).with_name("hub_teleop_child.py"))]


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Page:
    """The console page's side of console/1, as console/web/js/protocol.js does it: the welcome's epoch and token, the
    lease from its ack, the newest state's control generation, an echo of every tick while leased."""

    def __init__(self, ws, client_id: str) -> None:
        self.ws, self.client = ws, client_id
        self.welcome = self.state = None
        self.status = None  # the operating run's real_status (console hub PR-3's three-mode test)
        self.lease = None
        self.replies: dict = {}
        self.seq = 0

    async def read(self) -> None:
        async for raw in self.ws:
            if isinstance(raw, bytes):
                continue
            m = json.loads(raw)
            t = m.get("t")
            if t == "welcome":
                self.welcome = m
            elif t == "state":
                self.state = m
            elif t == "real_status":
                self.status = m
            elif t == "tick" and self.lease is not None:
                await self.ws.send(json.dumps({"t": "echo", "session_epoch": self.welcome["session_epoch"],
                                               "lease_id": self.lease,
                                               "echo": {"state_seq": m["state_seq"], "token": m["token"]}}))
            elif t in ("ack", "reject"):
                self.replies[m.get("request_id")] = m
                if isinstance(m.get("lease_id"), str):
                    self.lease = m["lease_id"]

    async def request(self, kind: str, **fields) -> str:
        self.seq += 1
        rid = f"{kind}-{self.seq}"
        msg = {"t": kind, "request_id": rid, "session_epoch": self.welcome["session_epoch"],
               "request_token": self.welcome["request_token"], "request_seq": self.seq}
        if self.lease is not None:
            msg["lease_id"] = self.lease
        gen = (self.state or self.status or {}).get("control_gen")
        if isinstance(gen, int):
            msg["control_gen"] = gen
        msg.update(fields)
        await self.ws.send(json.dumps(msg))
        return rid


async def until(pred, timeout_s: float, what: str) -> None:
    end = time.monotonic() + timeout_s
    while not pred():
        assert time.monotonic() < end, what
        await asyncio.sleep(0.05)


def test_through_the_hub_a_leased_page_arms_the_model_and_the_holders_switch_disarms_it(mcu_model, tmp_path):  # noqa: F811
    record = tmp_path / "teleop.jsonl"
    (tmp_path / "state").mkdir()
    device = tmp_path / "mcu"
    device.write_text("")  # no lock on it: the lock wait passes (the pty child takes no executor lock on this path)
    env = dict(os.environ, HUB_MCU_MODEL=str(mcu_model), HUB_RECORD=str(record),
               FORKLIFT_STATE_DIR=str(tmp_path / "state"))

    async def go():
        hub = ch.Hub({"teleop": CHILD}, device=str(device), child_port=free_port(), web_root=None,
                     origins=frozenset(), env=env)
        server = await serve(hub.handler, "127.0.0.1", 0, process_request=hub.process_request, compression=None)
        port = server.sockets[0].getsockname()[1]
        origin = f"http://127.0.0.1:{port}"
        hub.origins = frozenset({origin})
        try:
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            async with connect(f"ws://127.0.0.1:{port}/api/v1/control", origin=origin, max_size=None) as ws:
                page = Page(ws, "op")
                reader = asyncio.create_task(page.read())
                await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "op"}))
                await until(lambda: page.welcome is not None and page.state is not None, 30, "no welcome and state")
                await page.request("lease_request")
                await until(lambda: page.lease is not None, 10, f"no lease: {page.replies}")
                await until(lambda: hub.lease_holder == "op", 10, f"the hub did not see the lease: {hub.lease_holder}")
                assert hub.lease_id == page.lease  # the ack the hub relayed to this page's connection
                held = (False, "lease_held_by_another")
                assert await hub.switch("off", client_id="tab-b", epoch=hub.epoch) == held
                assert await hub.switch("off", client_id="op", epoch=hub.epoch) == held  # no lease id: not the holder
                await asyncio.sleep(2.0)  # a confirmed stand on this connection (the hand-over gate's evidence)
                rid = await page.request("mode_request", to="TELEOP")
                await until(lambda: rid in page.replies, 10, "no answer to the mode request")
                assert page.replies[rid]["t"] == "ack", page.replies[rid]
                # the ARM waits for the clock-rate check (~20 s on the model) and the gate: asked again until armed
                end = time.monotonic() + 120
                last = None
                while not (page.state or {}).get("armed"):
                    assert time.monotonic() < end, (page.replies.get(last), page.state)
                    last = await page.request("arm")
                    await asyncio.sleep(1.0)
                ok, why = await hub.switch("off", client_id="op", lease_id=page.lease, epoch=hub.epoch)
                assert ok, (why, hub.failed)
                reader.cancel()
            stop = hub.last_stop
            assert stop["mode"] == "teleop" and not stop["killed"], stop
            assert stop["confirmed"] and stop["verdict"]["stop"] == "confirmed", stop
            assert hub.lease_holder is None and hub.child is None
            rows = [json.loads(x) for x in record.read_text().splitlines()]
            assert rows[0]["t"] == "header" and rows[-1]["t"] == "footer"
        finally:
            await hub.shutdown()
            server.close()
            await server.wait_closed()

    asyncio.run(asyncio.wait_for(go(), 240))


def test_a_bridge_stuck_on_its_own_lock_is_seen_ended_and_started_again(mcu_model, tmp_path, capsys):  # noqa: F811
    """2026-12-22 23:13: the page opened, STOP and SIGTERM did nothing, and the hub took the console for running."""
    record, flag = tmp_path / "teleop.jsonl", tmp_path / "hung"
    (tmp_path / "state").mkdir()
    device = tmp_path / "mcu"
    device.write_text("")
    env = dict(os.environ, HUB_MCU_MODEL=str(mcu_model), HUB_RECORD=str(record), HUB_HANG_FLAG=str(flag),
               FORKLIFT_STATE_DIR=str(tmp_path / "state"))

    async def go():
        hub = ch.Hub({"teleop": CHILD}, device=str(device), child_port=free_port(), web_root=None,
                     origins=frozenset(), env=env)
        try:
            ok, why = await hub.switch("teleop")
            assert ok, (why, hub.failed)
            pid = hub.child.pid
            await until(flag.exists, 30, "the child never hung")
            hung = time.monotonic()
            await until(lambda: hub.child is not None and hub.child.stuck is not None, 10, "the stuck loop was not seen")
            await until(lambda: hub.child is not None and hub.child.pid != pid and hub.child.listening, 60, "no new console")
            took = time.monotonic() - hung
            assert hub.last_stop["killed"] and not hub.last_stop["confirmed"], hub.last_stop
            assert hub.stuck_restart["mode"] == "teleop" and hub.stuck_restart["survey_lost"] is False
            await asyncio.sleep(5.0)  # the new one's loop turns: it is left alone
            assert hub.child.stuck is None and hub.child.proc.returncode is None
            return took
        finally:
            await hub.shutdown()

    took = asyncio.run(asyncio.wait_for(go(), 200))
    out = capsys.readouterr().out
    assert "hub_teleop_child.py" in out and "in stuck" in out, "the stuck thread's stack is not in the log"
    assert '"mode": "DISARMED"' in out  # the last board state
    print(f"stuck to the new console: {took:.1f} s")
