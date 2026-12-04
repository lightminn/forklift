"""P4b-2b-3b (Codex round 1 P2-1): the control outboxes say when nothing is queued or being sent, so the run's end can
give a settled answer its chance to go out before the server is stopped."""

import asyncio

from console import wire


class _Transport:
    def abort(self):
        pass


class _Ws:
    def __init__(self):
        self.transport = _Transport()
        self.gate = asyncio.Event()
        self.sent = []

    async def send(self, text):
        await self.gate.wait()
        self.sent.append(text)


class Box(wire.ControlOutboxMixin):
    def __init__(self):
        self.control, self.outbox, self.writers = {}, {}, {}


def test_drained_only_when_every_queue_is_empty_and_no_send_is_in_flight():
    async def body():
        box = Box()
        assert box.control_drained() is True
        ws = _Ws()
        box.attach_control("c1", ws, "client")
        box._send_control("c1", {"t": "ack", "request_id": "q"})
        assert box.control_drained() is False  # queued
        await asyncio.sleep(0)
        await asyncio.sleep(0)
        assert box.control_drained() is False  # taken by the writer, the send in flight
        ws.gate.set()
        for _ in range(5):
            await asyncio.sleep(0)
        assert ws.sent and box.control_drained() is True
        box.detach_control("c1")
        assert box.control_drained() is True

    asyncio.run(body())


def test_the_server_checks_drained_on_its_own_loop_thread():
    """Round 2 P2-1: the run's end asks the LiveServer (what the runner holds), which checks the Channels queue, the
    connection queues and the send in flight in one step on its loop thread; a server not running is drained."""
    import threading

    from console.live.server import LiveServer
    from forklift_core.live.link import Channels

    loop = asyncio.new_event_loop()
    th = threading.Thread(target=loop.run_forever, daemon=True)
    th.start()
    try:
        box = Box()
        srv = LiveServer.__new__(LiveServer)
        srv.loop, srv.handle, srv._thread, srv.channels = loop, box, th, Channels()
        assert srv.control_drained() is True
        ws = asyncio.run_coroutine_threadsafe(_make_ws(), loop).result(1)

        def attach_and_queue():
            box.attach_control("c1", ws, "client")
            box._send_control("c1", {"t": "ack", "request_id": "q"})

        loop.call_soon_threadsafe(attach_and_queue)
        assert srv.control_drained() is False  # queued, then in flight (the send waits on its gate)
        srv.channels.put("c1", {"t": "ack", "request_id": "q2"})
        assert srv.control_drained() is False  # put out, not yet taken
        srv.channels.take_out()
        loop.call_soon_threadsafe(ws.gate.set)
        for _ in range(50):
            if srv.control_drained():
                break
        assert srv.control_drained() is True and ws.sent
    finally:
        async def detach():
            box.detach_control("c1")
            await asyncio.sleep(0)  # the writer's cancellation runs

        asyncio.run_coroutine_threadsafe(detach(), loop).result(1)
        loop.call_soon_threadsafe(loop.stop)
        th.join(1)
        loop.close()
    dead = LiveServer.__new__(LiveServer)
    dead.loop, dead.handle, dead._thread, dead.channels = None, None, None, Channels()
    assert dead.control_drained() is True


async def _make_ws():
    return _Ws()
