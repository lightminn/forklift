"""The console hub (docs/plans/2026-12-10-console-hub.md PR-1b) with fake backends (fake_hub_child.py): the proxy, the
hand-over (stop, group, lock, start), the closing verdict, failed switches and revert, restarts, the switch rules."""

from __future__ import annotations

import asyncio
import fcntl
import json
import socket
import sys
import time
import urllib.request
from pathlib import Path

import pytest
from websockets.asyncio.client import connect
from websockets.asyncio.server import serve
from websockets.exceptions import InvalidStatus

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "tools"))
import console_hub as ch  # noqa: E402

FAKE = [sys.executable, str(Path(__file__).with_name("fake_hub_child.py"))]


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Rig:
    def __init__(self, tmp_path, *, modes=("teleop", "bench"), env=None, **kw):
        self.device = tmp_path / "mcu"
        self.device.write_text("")
        self.env = dict(env or {})
        self.kw = kw
        self.modes = modes

    async def __aenter__(self):
        self.child_port = free_port()
        import os

        self.hub = ch.Hub({m: FAKE for m in self.modes}, device=str(self.device), child_port=self.child_port,
                          web_root=None, origins=frozenset(), env=dict(os.environ, **self.env),
                          **dict({"stop_limits": {m: 3.0 for m in ch.MODES}, "start_limit_s": 8.0,
                                  "lock_wait_s": 1.0, "restart_delay_s": 0.2}, **self.kw))
        self.server = await serve(self.hub.handler, "127.0.0.1", 0, process_request=self.hub.process_request,
                                  compression=None)
        self.port = self.server.sockets[0].getsockname()[1]
        self.origin = f"http://127.0.0.1:{self.port}"
        self.hub.origins = frozenset({self.origin})
        return self

    async def __aexit__(self, *exc):
        await self.hub.shutdown()
        self.server.close()
        await self.server.wait_closed()

    def set_child(self, opts: str) -> None:
        self.hub.env["FAKE_CHILD"] = opts


def run(coro):
    return asyncio.run(asyncio.wait_for(coro, 60))


def test_a_switch_starts_the_child_and_the_proxy_relays_control_and_pages(tmp_path):
    async def go():
        async with Rig(tmp_path) as r:
            ok, why = await r.hub.switch("teleop")
            assert ok, (why, r.hub.failed)
            st = r.hub.status()
            assert st["mode"] == "teleop" and st["child"]["listening"] and st["switching"] is None
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.send("hello")
                assert await ws.recv() == "hello"
                await ws.send(b"\x00\x01")
                assert await ws.recv() == b"\x00\x01"
            page = await asyncio.to_thread(
                lambda: urllib.request.urlopen(f"http://127.0.0.1:{r.port}/index.html", timeout=5).read())
            assert page == f"fake page {r.child_port}".encode()
            status = await asyncio.to_thread(
                lambda: json.loads(urllib.request.urlopen(f"http://127.0.0.1:{r.port}/hub/status", timeout=5).read()))
            assert status["mode"] == "teleop"
    run(go())


def test_a_page_from_another_origin_is_refused_and_the_child_sees_its_own_origin(tmp_path):
    async def go():
        async with Rig(tmp_path) as r:
            assert (await r.hub.switch("bench"))[0]
            with pytest.raises(InvalidStatus):
                async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin="http://evil:1"):
                    pass
            with pytest.raises(InvalidStatus):
                async with connect(f"ws://127.0.0.1:{r.port}/hub/api"):  # the mode API needs an Origin
                    pass
            # the fake child refuses any Origin but its own loopback one: the hub's rewrite passes it
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.send("x")
                assert await ws.recv() == "x"
    run(go())


def test_a_mode_switch_waits_for_the_childs_verdict_and_reports_an_unconfirmed_stop(tmp_path):
    async def go():
        async with Rig(tmp_path) as r:
            r.set_child("unconfirmed")
            assert (await r.hub.switch("teleop"))[0]
            first = r.hub.child.pid
            r.set_child("")
            ok, _ = await r.hub.switch("bench")
            assert ok and r.hub.child.pid != first and r.hub.mode == "bench" and r.hub.previous_mode == "teleop"
            stop = r.hub.last_stop
            assert stop["mode"] == "teleop" and not stop["killed"] and stop["verdict"]["stop"] == "unconfirmed"
            assert not stop["confirmed"] and stop["warning"].startswith("이전 모드의 정지 확인 없음")
            assert (await r.hub.switch("teleop"))[0]
            assert r.hub.last_stop["confirmed"] and "warning" not in r.hub.last_stop
    run(go())


def test_a_child_that_ignores_sigterm_is_killed_at_its_stop_limit(tmp_path):
    async def go():
        async with Rig(tmp_path, stop_limits={m: 1.0 for m in ch.MODES}) as r:
            r.set_child("ignore_term")
            assert (await r.hub.switch("teleop"))[0]
            r.set_child("")
            t0 = time.monotonic()
            assert (await r.hub.switch("bench"))[0]
            assert r.hub.last_stop["killed"] and not r.hub.last_stop["confirmed"]
            assert time.monotonic() - t0 < 6.0
    run(go())


def test_a_board_held_by_another_process_fails_the_switch_with_its_holder_and_revert_restores(tmp_path):
    async def go():
        async with Rig(tmp_path) as r:
            assert (await r.hub.switch("teleop"))[0]
            with open(r.device) as f:  # a process the hub did not start holds the board
                fcntl.flock(f, fcntl.LOCK_EX)
                ok, why = await r.hub.switch("bench")
                assert not ok and why == "lock" and r.hub.child is None
                fail = r.hub.failed
                assert fail["step"] == "lock" and fail["holder"]["pid"] > 0 and "보드를" in fail["reason"]
            ok, _ = await r.hub.revert(epoch=r.hub.epoch)
            assert ok and r.hub.mode == "teleop" and r.hub.child.listening and r.hub.failed is None
    run(go())


def test_a_child_exiting_before_it_listens_is_a_failed_start_with_its_last_line(tmp_path):
    async def go():
        async with Rig(tmp_path) as r:
            r.set_child("exit_now")
            ok, why = await r.hub.switch("bench")
            assert not ok and why == "start"
            f = r.hub.failed
            assert f["code"] == 3 and "refused: fake failure" in f["reason"]
    run(go())


def test_a_child_not_listening_within_its_limit_is_reported_and_left_running(tmp_path):
    async def go():
        async with Rig(tmp_path, start_limit_s=1.0) as r:
            r.set_child("slow_listen")
            ok, why = await r.hub.switch("teleop")
            assert not ok and why == "start" and r.hub.child is not None and r.hub.child.proc.returncode is None
            assert "열리지 않음" in r.hub.failed["reason"]
    run(go())


def test_teleop_restarts_by_itself_and_operating_does_not(tmp_path):
    async def go():
        async with Rig(tmp_path, modes=("teleop", "operating")) as r:
            assert (await r.hub.switch("teleop"))[0]
            pid = r.hub.child.pid
            r.hub.child.proc.terminate()  # ends by itself, as far as the hub knows
            for _ in range(100):
                await asyncio.sleep(0.1)
                if r.hub.child is not None and r.hub.child.pid != pid and r.hub.child.listening:
                    break
            assert r.hub.child is not None and r.hub.child.pid != pid
            assert r.hub.last_exit["mode"] == "teleop"
            assert (await r.hub.switch("operating", epoch=r.hub.epoch))[0]
            r.hub.child.proc.terminate()
            await asyncio.sleep(1.5)
            assert r.hub.child is None and r.hub.last_exit["mode"] == "operating" and r.hub.mode == "operating"
    run(go())


def test_the_switch_rules_epoch_lease_and_unconfigured_mode(tmp_path):
    async def go():
        async with Rig(tmp_path, env={"FAKE_CHILD": "lease=tab-a"}) as r:
            assert (await r.hub.switch("teleop"))[0]
            assert await r.hub.switch("operating") == (False, "mode_not_configured:operating")
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.recv()  # the lease the child tells the page
                assert r.hub.lease_holder == "tab-a"
                assert await r.hub.switch("bench", client_id="tab-b", epoch=r.hub.epoch) == (
                    False, "lease_held_by_another")
                assert await r.hub.switch("bench", client_id="tab-a", epoch=r.hub.epoch - 1) == (False, "stale_epoch")
            async with connect(f"ws://127.0.0.1:{r.port}/hub/api", origin=r.origin) as api:
                st = json.loads(await api.recv())
                assert st["t"] == "hub_status" and st["lease_holder"] == "tab-a"
                await api.send(json.dumps({"t": "mode", "to": "bench", "epoch": st["epoch"], "client_id": "tab-a",
                                           "request_id": 7}))
                while True:
                    m = json.loads(await api.recv())
                    if m["t"] == "hub_reply":
                        break
                assert m == {"t": "hub_reply", "request_id": 7, "ok": True, "why": None}
            assert r.hub.mode == "bench"
            # the bench child (also lease=tab-a) is told nobody's page yet; with no child the lease is nobody's: a
            # switch from any page goes (a stale holder would refuse every page but the gone one)
            r.hub.lease_holder = "tab-a"
            assert (await r.hub.switch("off", client_id="tab-a"))[0]
            assert r.hub.lease_holder is None
            assert (await r.hub.switch("teleop", client_id="tab-b"))[0]
    run(go())


def test_a_child_that_ends_by_itself_leaves_no_lease_holder(tmp_path):
    async def go():
        async with Rig(tmp_path, modes=("operating",), env={"FAKE_CHILD": "lease=tab-a"}) as r:
            assert (await r.hub.switch("operating"))[0]
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.recv()
                assert r.hub.lease_holder == "tab-a"
                r.hub.child.proc.terminate()  # not the hub's stop: the child ends by itself
                for _ in range(100):
                    if r.hub.child is None:
                        break
                    await asyncio.sleep(0.05)
            assert r.hub.child is None and r.hub.lease_holder is None
            assert (await r.hub.switch("operating", client_id="tab-b"))[0]
    run(go())


def test_the_hub_passes_its_gate_and_fd_arguments_to_the_child(tmp_path):
    async def go():
        async with Rig(tmp_path) as r:
            assert (await r.hub.switch("teleop"))[0]
            for _ in range(50):  # the child's first line, read by the hub's output pump
                line = next((t for t in r.hub.child.tail if t.startswith("fake child up")), None)
                if line is not None:
                    break
                await asyncio.sleep(0.05)
            assert "'--handover-gate'" in line and "'--hub-fd'" in line
    run(go())
