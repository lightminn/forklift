"""M-c3: the console server inside the live runner, against a stand-in control loop (plan C3)."""

import asyncio
import itertools
import json
import threading
import time

import numpy as np
import pytest

pytest.importorskip("websockets")
pytest.importorskip("PIL")

from websockets.asyncio.client import connect  # noqa: E402

from console.live.server import LiveServer, MediaStore, camera_item, write_port_file  # noqa: E402
from forklift_core.live.link import Channels, Link  # noqa: E402
from forklift_core.mission.commands import Context, MissionCommands  # noqa: E402
from forklift_core.safety.arbiter import Arbiter, ArbiterConfig, Feedback  # noqa: E402

EPOCH = 77
SAFE = {"load": {"loaded": False}, "fork_in_pocket": {"value": False}, "near": None,
        "frame": {"hold": "none", "slam": True}, "mission": {"phase": "observe"}}


class StandIn:
    """The runner's control thread: the link's cycle every 10 ms, a camera frame every 100 ms."""

    def __init__(self):
        counter = itertools.count(1)
        self.m = MissionCommands()
        self.a = Arbiter(EPOCH, ArbiterConfig(), lambda: f"tok{next(counter)}", mission=self.m)
        self.ch = Channels()
        self.link = Link(self.a, self.ch)
        self.store = MediaStore()
        self.welcome = {"t": "welcome", "api": "console/1", "vehicle_id": "isaac", "session_epoch": EPOCH,
                        "backend": "isaac", "capabilities": {"control": True}}
        self.server = LiveServer(self.ch, self.store, self.welcome)
        self._stop = threading.Event()
        self.frames = 0

    def run(self):
        k = 0
        while not self._stop.is_set():
            now = time.monotonic()
            stop_kind = self.link.begin(now, Feedback(now, 0.0))
            records = self.m.apply(k / 100, Context(stop_kind=stop_kind))
            self.link.end(now, records, SAFE, (0.0, 0.0))
            if k % 10 == 0:
                self.frames += 1
                rgb = np.full((40, 64, 3), self.frames % 255, dtype=np.uint8)
                self.store.put("camera_rgb", self.frames, camera_item(self.frames, rgb, now, k / 100, EPOCH))
            k += 1
            time.sleep(0.01)

    def __enter__(self):
        self.port = self.server.start()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()
        return self

    def __exit__(self, *exc):
        self._stop.set()
        self.thread.join(2)
        self.server.stop()


async def recv_until(ws, pred, timeout=3.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        msg = json.loads(await asyncio.wait_for(ws.recv(), end - time.monotonic()))
        if pred(msg):
            return msg
    raise TimeoutError


def test_hello_lease_stop_and_a_camera_frame_through_the_live_server(tmp_path):
    async def client(port):
        async with connect(f"ws://127.0.0.1:{port}/api/v1/control") as ws:
            await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "laptop"}))
            welcome = json.loads(await ws.recv())
            assert welcome["session_epoch"] == EPOCH
            await recv_until(ws, lambda m: m.get("t") == "tick")
            await ws.send(json.dumps({"t": "lease_request", "request_id": "L", "session_epoch": EPOCH}))
            lease = await recv_until(ws, lambda m: m.get("of") == "lease_request")
            assert lease["t"] == "ack" and lease["lease_id"]
            await ws.send(json.dumps({"t": "stop", "request_id": "S", "source": "key"}))
            stop = await recv_until(ws, lambda m: m.get("of") == "stop")
            assert stop["t"] == "ack"
        async with connect(f"ws://127.0.0.1:{port}/api/v1/media") as media:
            await media.send(json.dumps({"t": "media_subscribe", "camera_rgb": {"max_hz": 10}}))
            return await asyncio.wait_for(media.recv(), 3.0)

    with StandIn() as s:
        write_port_file(tmp_path / "port.json", {"port": s.port, "session_epoch": EPOCH, "state": "running"})
        assert json.loads((tmp_path / "port.json").read_text())["port"] == s.port
        data = asyncio.run(client(s.port))
        assert isinstance(data, bytes) and b'"frame_id"' in data and b"\xff\xd8" in data
        assert s.a.mode == "STOPPED"


def test_the_depth_picture_goes_only_to_a_connection_that_subscribed_it_with_its_age_at_send():
    """Teleop console (d): camera_depth takes the server's plain body path; the colour connection, which never asks
    for it, never carries it (Codex plan review P2: its slow frame must not close the colour socket)."""
    import sys
    from pathlib import Path

    sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "tools"))
    import teleop_depth as td

    async def client(port):
        async with connect(f"ws://127.0.0.1:{port}/api/v1/media") as colour, \
                connect(f"ws://127.0.0.1:{port}/api/v1/media") as depth:
            await colour.send(json.dumps({"t": "media_subscribe", "camera_rgb": {"hz": 10}}))
            await depth.send(json.dumps({"t": "media_subscribe", "camera_depth": {"hz": 5}}))
            got = await asyncio.wait_for(depth.recv(), 3.0)
            colours = [await asyncio.wait_for(colour.recv(), 3.0) for _ in range(3)]
            return got, colours

    with StandIn() as s:
        d = td.DepthDisplay(s.store, epoch=EPOCH)
        d.tap(time.monotonic_ns(), np.full((40, 64), 1500, dtype=np.uint16), 1, 1.0, 0.001)
        d.step(time.monotonic_ns())
        got, colours = asyncio.run(client(s.port))
    n = int.from_bytes(got[:4], "big")  # console/wire.frame: length, JSON head, body
    head = json.loads(got[4:4 + n])
    assert head["t"] == "depth" and head["frame_id"] == 1 and head["age_s"] >= 0.0 and got[4 + n:][:2] == b"\xff\xd8"
    assert all(json.loads(c[4:4 + int.from_bytes(c[:4], "big")])["t"] == "camera" for c in colours)


def test_stopping_the_server_closes_connections_with_1001():
    async def client(port, stopped):
        async with connect(f"ws://127.0.0.1:{port}/api/v1/control") as ws:
            await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "laptop"}))
            await ws.recv()
            stopped.set()
            try:
                while True:
                    await asyncio.wait_for(ws.recv(), 5.0)
            except Exception:  # noqa: BLE001
                return ws.close_code

    with StandIn() as s:
        stopped = threading.Event()
        result = {}
        t = threading.Thread(target=lambda: result.setdefault("code", asyncio.run(client(s.port, stopped))))
        t.start()
        assert stopped.wait(3)
        s._stop.set()
        s.thread.join(2)
        assert s.server.stop() is True
        t.join(5)
    assert result["code"] == 1001


def test_many_clients_are_closed_within_the_stop_budget():
    async def clients(port, n, ready):
        conns = [await connect(f"ws://127.0.0.1:{port}/api/v1/control") for _ in range(n)]
        for k, ws in enumerate(conns):
            await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": f"c{k}"}))
            await ws.recv()
        ready.set()
        await asyncio.sleep(10)  # never read again: closes must not wait on them one by one

    with StandIn() as s:
        ready = threading.Event()
        threading.Thread(target=lambda: asyncio.run(clients(s.port, 20, ready)), daemon=True).start()
        assert ready.wait(5)
        s._stop.set()
        s.thread.join(2)
        start = time.monotonic()
        assert s.server.stop(timeout_s=5.0) is True
        assert time.monotonic() - start < 4.0


def test_a_client_connecting_later_gets_the_targets_after_the_welcome():
    async def client(port):
        async with connect(f"ws://127.0.0.1:{port}/api/v1/control") as ws:
            await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "late"}))
            assert json.loads(await ws.recv())["t"] == "welcome"
            return json.loads(await ws.recv())

    with StandIn() as s:
        s.store.put("targets", 3, {"t": "targets", "targets_revision": 3, "pallets": [], "destinations": []})
        assert asyncio.run(client(s.port))["targets_revision"] == 3


def test_a_client_connecting_later_gets_the_mission_results_after_the_targets():
    """Persistent console plan D1 step 9: a page connecting later still sees how the missions ended."""
    async def client(port):
        async with connect(f"ws://127.0.0.1:{port}/api/v1/control") as ws:
            await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": "late"}))
            return [json.loads(await ws.recv())["t"] for _ in range(3)]

    with StandIn() as s:
        s.store.put("targets", 3, {"t": "targets", "targets_revision": 3, "pallets": [], "destinations": []})
        s.store.put("missions", 1, {"t": "missions", "missions_seq": 1, "results": []})
        assert asyncio.run(client(s.port)) == ["welcome", "targets", "missions"]


def test_each_connection_gets_its_own_token_and_a_request_right_after_the_welcome_is_taken():
    """Persistent console plan D7 (stage 4c): the token is the connection's (issued by the server, registered in the
    arbiter's ledger through the connect event, which the ordered channel delivers first)."""
    async def client(port, name):
        async with connect(f"ws://127.0.0.1:{port}/api/v1/control") as ws:
            await ws.send(json.dumps({"t": "hello", "api": "console/1", "client_id": name}))
            welcome = json.loads(await ws.recv())
            token = welcome["request_token"]
            await ws.send(json.dumps({"t": "lease_request", "request_id": "L1", "session_epoch": EPOCH,
                                      "request_token": token, "request_seq": 1}))
            while True:
                reply = json.loads(await ws.recv())
                if reply.get("request_id") == "L1":
                    return token, reply

    with StandIn() as s:
        s.a.config = __import__("dataclasses").replace(s.a.config, request_tokens=True)
        first = asyncio.run(client(s.port, "one"))
        second = asyncio.run(client(s.port, "two"))
    assert first[0] != second[0]
    assert first[1]["t"] == "ack"  # the first client got the lease with its own token
    assert second[1]["t"] == "reject" and second[1]["reason"] in ("no_lease", "lease_reserved")
    assert s.welcome.get("request_token") is None  # the shared welcome is not changed


def test_a_server_bound_after_its_caller_gave_up_closes_itself():
    """6a-2b (design 10.7): the cancel flag set before the bind -- the late server closes its socket and says so."""
    import socket

    cancel = threading.Event()
    cancel.set()
    server = LiveServer(Channels(), MediaStore(), {"t": "welcome"}, cancel=cancel)
    with pytest.raises(RuntimeError, match="cancelled"):
        server.start(timeout_s=5.0)
    assert server.stop()
    port = server.port
    assert port
    with socket.socket() as s:
        assert s.connect_ex(("127.0.0.1", port)) != 0  # nobody listens there


def test_scan_item_carries_the_explorer_fields_only_when_given():
    # plan 2026-10-27 A-v6 PR-2a: scan id, acquisition time and the odometry origin are optional head fields
    from console.live.server import scan_item

    plain = scan_item([1.0, 2.0], -1.0, 0.1, 8.0, {"x_m": 0.0}, 3, "map", age_s=0.2)
    assert not {"scan_id", "stamp_s", "odom_pose"} & set(plain["head"])
    odom = {"x_m": 1.0, "y_m": 2.0, "yaw_rad": 0.5}
    full = scan_item([1.0, 2.0], -1.0, 0.1, 8.0, {"x_m": 0.0}, 3, "map", age_s=0.2, scan_id=41, stamp_s=12.5,
                     odom_pose=odom)
    assert full["head"] == {**plain["head"], "scan_id": 41, "stamp_s": 12.5, "odom_pose": odom}
    assert full["body"] == plain["body"]
