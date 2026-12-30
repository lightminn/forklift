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
HELLO_A = json.dumps({"t": "hello", "client_id": "tab-a"})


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


def test_an_operating_refusal_is_shown_in_its_lists_words_not_its_json(tmp_path):
    """PR-3 (plan: "an operating start refused at assembly is shown in that list's words"): the hub_end line, not the
    printed JSON's closing brace."""
    async def go():
        async with Rig(tmp_path, modes=("operating",)) as r:
            r.set_child("refuse_now")
            ok, why = await r.hub.switch("operating")
            assert not ok and why == "start"
            f = r.hub.failed
            assert f["reason"] == "operating 시작 거부: current_site_stale:s10a · device_busy:77", f
            assert f["why"] == ["current_site_stale:s10a", "device_busy:77"] and f["code"] == 2
    run(go())


def test_a_console_that_ends_by_itself_keeps_its_own_end_reason(tmp_path):
    async def go():
        async with Rig(tmp_path, modes=("operating",), env={"FAKE_CHILD": "end_why"}) as r:
            assert (await r.hub.switch("operating"))[0]
            pid = r.hub.child.pid
            async with connect(f"ws://127.0.0.1:{r.child_port}/api/v1/control") as ws:
                await ws.send("exit")
            for _ in range(100):
                if r.hub.last_exit is not None:
                    break
                await asyncio.sleep(0.05)
            ex = r.hub.last_exit
            assert ex["pid"] == pid and ex["code"] == 0 and ex["why"] == ["mission_done"], ex
            assert r.hub.child is None and r.hub.mode == "operating"  # operating never starts again by itself
            # it is the last stop too: its confirmed verdict, no warning (Codex PR-3 r3 P2-3)
            assert r.hub.last_stop["mode"] == "operating" and r.hub.last_stop["confirmed"], r.hub.last_stop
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
                await ws.send(HELLO_A)
                await ws.recv()  # the lease the child tells every page
                await ws.recv()  # and the ack with the lease id it gives the holder's connection
                assert r.hub.lease_holder == "tab-a" and r.hub.lease_id == "L-tab-a"
                held = (False, "lease_held_by_another")
                assert await r.hub.switch("bench", client_id="tab-b", epoch=r.hub.epoch) == held
                # the holder's client id alone (anyone reads it off /hub/status) is not the holder (Codex r1 P2-6)
                assert await r.hub.switch("bench", client_id="tab-a", epoch=r.hub.epoch) == held
                assert await r.hub.switch("bench", client_id="tab-a", lease_id="L-other") == held
                assert await r.hub.switch("bench", client_id="tab-a", lease_id="L-tab-a",
                                          epoch=r.hub.epoch - 1) == (False, "stale_epoch")
            async with connect(f"ws://127.0.0.1:{r.port}/hub/api", origin=r.origin) as api:
                st = json.loads(await api.recv())
                assert st["t"] == "hub_status" and st["lease_holder"] == "tab-a" and "L-tab-a" not in json.dumps(st)
                await api.send(json.dumps({"t": "mode", "to": "bench", "epoch": st["epoch"], "client_id": "tab-a",
                                           "lease_id": "L-tab-a", "request_id": 7}))
                while True:
                    m = json.loads(await api.recv())
                    if m["t"] == "hub_reply":
                        break
                assert m == {"t": "hub_reply", "request_id": 7, "ok": True, "why": None}
            assert r.hub.mode == "bench"
            # with no child the lease is nobody's: a switch from any page goes (a stale holder would refuse every page
            # but the gone one)
            r.hub.lease_holder, r.hub.lease_ids = "tab-a", {"tab-a": "L-tab-a"}
            assert (await r.hub.switch("off", client_id="tab-a", lease_id="L-tab-a"))[0]
            assert r.hub.lease_holder is None and r.hub.lease_id is None
            assert (await r.hub.switch("teleop", client_id="tab-b"))[0]
            # a lease given up (bench: lease null) is nobody's either (Codex r1 P2-5)
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.send(HELLO_A)
                await ws.recv()
                await ws.recv()
                assert r.hub.lease_holder == "tab-a"
                await ws.send("release")
                await ws.recv()
                assert r.hub.lease_holder is None
                assert (await r.hub.switch("bench", client_id="tab-b"))[0]
    run(go())


def test_a_child_listening_after_its_start_limit_becomes_the_console(tmp_path):
    """Codex r1 P2-3: the start script may wait for the board past the limit; once it answers, the failure goes."""
    async def go():
        async with Rig(tmp_path, start_limit_s=1.0) as r:
            r.set_child("slow_listen=2.5")
            ok, why = await r.hub.switch("teleop")
            assert not ok and why == "start"
            for _ in range(80):
                if r.hub.child.listening:
                    break
                await asyncio.sleep(0.1)
            assert r.hub.child.listening and r.hub.failed is None
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.send("x")
                assert await ws.recv() == "x"
    run(go())


def test_a_child_that_ends_by_itself_has_its_process_group_ended(tmp_path):
    """Codex r1 P2-2: what it left in its group (the teleop SLAM bridge holding its lock) does not outlive it."""
    async def go():
        async with Rig(tmp_path, modes=("operating",), env={"FAKE_CHILD": "group_stays"}) as r:
            assert (await r.hub.switch("operating"))[0]
            pgid = r.hub.child.pid
            assert ch.group_alive(pgid)
            r.hub.child.proc.terminate()  # the child alone, as a crash would
            for _ in range(100):
                if r.hub.child is None and not ch.group_alive(pgid):
                    break
                await asyncio.sleep(0.05)
            assert r.hub.child is None and not ch.group_alive(pgid)
    run(go())


def test_a_backend_port_held_by_another_process_fails_the_switch(tmp_path):
    """Codex r1 P2-4: another listener would answer the start probe and take the relays."""
    async def go():
        async with Rig(tmp_path) as r:
            with socket.socket() as s:
                s.bind(("127.0.0.1", r.child_port))
                s.listen()
                ok, why = await r.hub.switch("teleop")
                assert not ok and why == "port" and r.hub.child is None
                assert str(r.child_port) in r.hub.failed["reason"]
    run(go())


def test_a_service_stop_during_a_switch_starts_nothing(tmp_path):
    """Codex r1 P2-1: a stop arriving while the switch waits for the old child ends with no new child."""
    async def go():
        async with Rig(tmp_path) as r:
            assert (await r.hub.switch("teleop"))[0]
            old = r.hub.child
            sw = asyncio.create_task(r.hub.switch("bench"))
            await asyncio.sleep(0.05)
            await r.hub.shutdown()
            assert await sw == (False, "closing")
            assert r.hub.child is None and old.proc.returncode is not None
            assert r.hub.last_stop["mode"] == "teleop"
    run(go())


def test_an_http_answer_in_pieces_is_relayed_whole(tmp_path):
    """Codex r1 P2-7: read(n) gives what came so far; the body ends at the backend's close."""
    async def go():
        body = b"0123456789" * 1000

        async def serve_slow(reader, writer):
            await reader.readuntil(b"\r\n\r\n")
            writer.write(b"HTTP/1.1 200 OK\r\nContent-Type: text/javascript\r\nContent-Length: %d\r\n\r\n" % len(body))
            for i in range(0, len(body), 3000):
                writer.write(body[i:i + 3000])
                await writer.drain()
                await asyncio.sleep(0.05)
            writer.close()

        server = await asyncio.start_server(serve_slow, "127.0.0.1", 0)
        port = server.sockets[0].getsockname()[1]
        async with Rig(tmp_path) as r:
            resp = await r.hub._http_get(port, "/x.js")
        server.close()
        assert resp.status_code == 200 and resp.body == body
        assert resp.headers["Content-Length"] == str(len(body))
    run(go())


def test_a_child_that_ends_by_itself_leaves_no_lease_holder(tmp_path):
    async def go():
        async with Rig(tmp_path, modes=("operating",), env={"FAKE_CHILD": "lease=tab-a"}) as r:
            assert (await r.hub.switch("operating"))[0]
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.send(HELLO_A)
                await ws.recv()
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


def test_the_hub_gives_the_child_its_own_web_root(tmp_path):
    # Codex PR-2 r1 P2-5: the page comes from the child while it listens -- an older bench tools copy would drop the bar
    async def go():
        async with Rig(tmp_path) as r:
            (tmp_path / "web dir").mkdir()
            r.hub.web_root = tmp_path / "web dir"  # a blank in it: its own value, not split (Codex PR-2 r2 P2-3)
            assert (await r.hub.switch("teleop"))[0]
            for _ in range(50):
                line = next((t for t in r.hub.child.tail if t.startswith("fake child up")), None)
                if line is not None:
                    break
                await asyncio.sleep(0.05)
            assert line.endswith(f"web root {(tmp_path / 'web dir').resolve()}"), line
    run(go())


def test_the_lease_ids_are_per_page_and_an_ack_counts_before_its_state():
    """Codex PR-1b r2 P2-4: an ack (to the asking page only) makes that page the holder before the next state; an older
    page's ack arriving late never takes the holder's lease id."""
    hub = ch.Hub({}, device="/nonexistent", child_port=1, web_root=None, origins=frozenset())
    ack = lambda lid: json.dumps({"t": "ack", "of": "lease_request", "request_id": "r", "lease_id": lid})  # noqa: E731
    hub._snoop_lease(ack("L-a"), "tab-a")
    assert hub.lease_holder == "tab-a" and hub.lease_id == "L-a"
    hub._snoop_lease(json.dumps({"t": "state", "lease": {"holder": "tab-b"}}), None)
    hub._snoop_lease(ack("L-b"), "tab-b")
    hub._snoop_lease(ack("L-a2"), "tab-a")  # late, from the page that held it before
    assert hub.lease_holder == "tab-b" and hub.lease_id == "L-b"
    hub._snoop_lease(ack("L-x"), None)  # a connection whose hello was not seen names nobody
    assert hub.lease_id == "L-b"


def test_the_last_page_leaving_leaves_no_lease_holder(tmp_path):
    """Codex PR-1b r2 P2-3: the backend takes the lease back when its last page goes; the hub hears nothing after."""
    async def go():
        async with Rig(tmp_path, env={"FAKE_CHILD": "lease=tab-a"}) as r:
            assert (await r.hub.switch("teleop"))[0]
            async with connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin) as ws:
                await ws.send(HELLO_A)
                await ws.recv()
                await ws.recv()
                assert r.hub.lease_holder == "tab-a"
            for _ in range(40):
                if r.hub.lease_holder is None:
                    break
                await asyncio.sleep(0.05)
            assert r.hub.lease_holder is None and (await r.hub.switch("bench", client_id="tab-b"))[0]
    run(go())


def test_a_switch_waits_while_an_exited_childs_group_is_ended(tmp_path):
    """Codex PR-1b r2 P2-2: no console starts beside what the exited child's group still holds."""
    async def go():
        async with Rig(tmp_path, modes=("operating", "teleop"), env={"FAKE_CHILD": "group_stays"},
                       stop_limits={m: 3.0 for m in ch.MODES}) as r:
            assert (await r.hub.switch("operating"))[0]
            pgid = r.hub.child.pid
            r.hub.child.proc.terminate()
            for _ in range(100):
                if (r.hub.switching or {}).get("step") == "reaping" or not ch.group_alive(pgid):
                    break
                await asyncio.sleep(0.02)
            if ch.group_alive(pgid):
                assert await r.hub.switch("teleop") == (False, "switching")
            for _ in range(100):
                if r.hub.switching is None and not ch.group_alive(pgid):
                    break
                await asyncio.sleep(0.05)
            assert not ch.group_alive(pgid) and (await r.hub.switch("teleop"))[0]
    run(go())


def test_a_service_stop_asked_before_the_switch_starts_its_child_starts_nothing(tmp_path):
    """Codex PR-1b r2 P2-1: the signal handler's request_close is seen by a switch waiting for the board or the port."""
    async def go():
        async with Rig(tmp_path, lock_wait_s=2.0) as r:
            with socket.socket() as s:
                s.bind(("127.0.0.1", r.child_port))
                s.listen()
                sw = asyncio.create_task(r.hub.switch("teleop"))
                await asyncio.sleep(0.3)
                r.hub.request_close()
            ok, _why = await sw
            assert not ok
            assert r.hub.child is None
    run(go())


def test_a_listener_is_told_apart_by_its_process_group():
    """Codex PR-1b r2 P2-5: an HTTP answer on the backend port from another process is not the child."""
    import os

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        s.listen()
        port = s.getsockname()[1]
        assert ch.listener_in_group(port, os.getpgid(0)) is True
        assert ch.listener_in_group(port, 999999999) is False
    assert ch.listener_in_group(port, os.getpgid(0)) is False  # closed: nobody listens


def test_a_state_from_another_page_never_undoes_the_holders_fresh_lease():
    """Codex PR-1b r3 P2-1: a state made before the grant, delivered late on another page's relay, is not taken while
    the holder's page is connected; its own connection's states are."""
    hub = ch.Hub({}, device="/nonexistent", child_port=1, web_root=None, origins=frozenset())
    hub._open_pages.update({"tab-a": 1, "tab-b": 1})
    hub._snoop_lease(json.dumps({"t": "ack", "of": "lease_request", "request_id": "r", "lease_id": "L-a"}), "tab-a")
    hub._snoop_lease(json.dumps({"t": "state", "lease": {"holder": None}}), "tab-b")
    assert hub.lease_holder == "tab-a"
    hub._snoop_lease(json.dumps({"t": "state", "lease": {"holder": None}}), "tab-a")
    assert hub.lease_holder is None


def test_a_switch_away_from_a_child_already_gone_terms_its_group(tmp_path):
    """Codex PR-1b r3 P2-2: what a dead child left gets SIGTERM (its own stop), not only the SIGKILL at the limit."""
    async def go():
        async with Rig(tmp_path, modes=("teleop", "bench"), env={"FAKE_CHILD": "group_stays"},
                       stop_limits={m: 10.0 for m in ch.MODES}) as r:
            assert (await r.hub.switch("teleop"))[0]
            c = r.hub.child
            c.stopping = True  # the switch below is what sees the exit, not the hub's watch
            c.proc.terminate()
            await ch.exited(c.proc, 5.0)
            t0 = time.monotonic()
            stop = await r.hub._stop_child(c)
            assert time.monotonic() - t0 < 5.0 and not stop["killed"] and not ch.group_alive(c.pid)
    run(go())


# --- a child whose main loop stopped turning (2026-12-22, the truck) ---------------------------------------------------

async def until(cond, timeout_s=20.0, what="timed out"):
    end = time.monotonic() + timeout_s
    while not cond():
        assert time.monotonic() < end, what
        await asyncio.sleep(0.02)


@pytest.mark.parametrize("opts", ("loop=0.5,ignore_term", "loop,silent=1"))
def test_a_stuck_console_is_shown_ended_and_started_again(tmp_path, monkeypatch, capfd, opts):
    monkeypatch.setattr(ch, "STUCK_AGE_S", 0.6)
    monkeypatch.setattr(ch, "STUCK_SILENT_S", 1.0)
    monkeypatch.setattr(ch, "STUCK_KILL_S", 0.5)
    monkeypatch.setattr(ch, "STUCK_STOP_S", 0.5)

    async def go():
        async with Rig(tmp_path, stuck_poll_s=0.1) as r:
            r.set_child(opts)
            assert (await r.hub.switch("teleop"))[0]
            pid = r.hub.child.pid
            r.set_child("loop")
            await until(lambda: r.hub.child is not None and r.hub.child.stuck is not None)
            seen = r.hub.status()["child"]
            assert seen["pid"] == pid and seen["stuck"]["age_s"] > 0.5
            await until(lambda: r.hub.child is not None and r.hub.child.pid != pid and r.hub.child.listening)
            st = r.hub.status()
            assert st["last_stop"]["killed"] and "강제로 끔" in st["last_stop"]["warning"]
            assert st["stuck_restart"]["mode"] == "teleop" and not st["stuck_restart"]["survey_lost"]
            await asyncio.sleep(1.5)
            assert r.hub.child.stuck is None and r.hub.status()["child"]["pid"] == st["child"]["pid"]
            assert (await r.hub.switch("bench"))[0]  # a mode chosen: the notice goes
            assert r.hub.status()["stuck_restart"] is None
    run(go())
    out = capfd.readouterr().out
    assert "fake_hub_child.py" in out and '{"mode": "ARMED"}' in out  # the stacks and the last board state


def test_a_loop_that_turns_again_in_time_is_left_alone_and_one_without_a_word_is_never_judged(tmp_path, monkeypatch):
    monkeypatch.setattr(ch, "STUCK_AGE_S", 0.3)
    monkeypatch.setattr(ch, "STUCK_KILL_S", 5.0)

    async def go():
        async with Rig(tmp_path, stuck_poll_s=0.1) as r:
            r.set_child("loop=0.5,loop_back=1.5")
            assert (await r.hub.switch("teleop"))[0]
            pid = r.hub.child.pid
            await until(lambda: r.hub.child.stuck is not None)
            await until(lambda: r.hub.child.stuck is None)
            await asyncio.sleep(0.5)
            assert r.hub.child.pid == pid and r.hub.stuck_restart is None
            r.set_child("")
            assert (await r.hub.switch("bench"))[0]
            await asyncio.sleep(1.0)
            assert r.hub.child.stuck is None and r.hub.child.proc.returncode is None
    run(go())


def test_a_switch_away_from_a_stuck_console_does_not_wait_for_the_modes_stop_limit(tmp_path, monkeypatch):
    monkeypatch.setattr(ch, "STUCK_AGE_S", 0.3)
    monkeypatch.setattr(ch, "STUCK_KILL_S", 60.0)
    monkeypatch.setattr(ch, "STUCK_STOP_S", 0.5)

    async def go():
        async with Rig(tmp_path, stuck_poll_s=0.1, stop_limits={m: 30.0 for m in ch.MODES}) as r:
            r.set_child("loop=0.3,ignore_term")
            assert (await r.hub.switch("teleop"))[0]
            await until(lambda: r.hub.child.stuck is not None)
            r.set_child("")
            t0 = time.monotonic()
            assert (await r.hub.switch("bench"))[0]
            assert time.monotonic() - t0 < 10.0 and r.hub.last_stop["killed"]
    run(go())


def test_consoles_that_stick_again_and_again_end_at_the_restart_limit(tmp_path, monkeypatch):
    for name, v in (("STUCK_AGE_S", 0.2), ("STUCK_KILL_S", 0.1), ("STUCK_STOP_S", 0.2), ("RESTART_BURST", 2)):
        monkeypatch.setattr(ch, name, v)

    async def go():
        async with Rig(tmp_path, stuck_poll_s=0.05) as r:
            r.set_child("loop=0.2")
            assert (await r.hub.switch("teleop"))[0]
            await until(lambda: (r.hub.failed or {}).get("step") == "restart_limit", 40)
            assert r.hub.child is None and r.hub.switching is None
    run(go())


def test_the_operating_run_is_started_for_a_narrow_aisle_only_when_the_page_asks(tmp_path):
    async def go():
        async with Rig(tmp_path, modes=("operating", "teleop")) as r:
            def told():
                return [x for x in r.hub.child.tail if "fake child up" in x][0].split("web root")[0].endswith("'--narrow-aisle', 'on'], ")

            async def to(mode, **kw):
                assert (await r.hub.switch(mode, **kw))[0]
                return r.hub.status()["narrow_aisle"], told()
            assert await to("operating") == (False, False)
            assert await to("operating", narrow_aisle=True) == (True, True)
            assert await to("operating") == (True, True)  # started anew ([다시 켜기]): as it was
            assert (await to("teleop"))[1] is False
            assert (await r.hub.revert())[0] and (r.hub.narrow_aisle, told()) == (True, True)
            assert (await to("teleop"))[1] is False
            assert await to("operating") == (False, False)  # opened by itself, from the old page: none
            assert await to("operating", narrow_aisle="yes") == (False, False)
    run(go())


def test_a_page_that_stopped_reading_leaves_no_connection_to_the_console_behind(tmp_path):
    """2026-12-30: a sleeping tab's, a lost radio's. The console's answer to the close waits behind what the page never took, the hub
    gave the close up after a second and its socket stayed for some 20 s more."""
    from types import SimpleNamespace

    async def go():
        async def console(ws):
            async def talk():
                while True:
                    await ws.send("y" * 200_000)
                    await asyncio.sleep(0.01)
            t = asyncio.create_task(talk())
            try:
                async for _ in ws:
                    pass
            finally:
                t.cancel()

        backend = await serve(console, "127.0.0.1", 0, compression=None)
        async with Rig(tmp_path) as r:
            r.hub.child = SimpleNamespace(port=backend.sockets[0].getsockname()[1], listening=True)
            page = await connect(f"ws://127.0.0.1:{r.port}/api/v1/control", origin=r.origin, max_size=None, max_queue=1, compression=None)
            await until(lambda: r.hub._relays, 5.0, "no relay")  # noqa: SLF001
            (_ws, up), = r.hub._relays  # noqa: SLF001
            await until(lambda: not up.transport.is_reading(), 10.0, "never full")
            page.transport.abort()
            await until(lambda: not r.hub._relays, 5.0, "still relayed")  # noqa: SLF001
            await asyncio.sleep(0.05)
            assert up.transport.is_closing() and up.protocol.state.name == "CLOSED"
            r.hub.child = None
        backend.close()

    run(go())
