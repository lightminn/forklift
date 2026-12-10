"""A backend as the console hub starts it (tests/unit/tools/test_console_hub.py): serves CONSOLE_HUB_PORT, writes its
closing verdict on the --hub-fd it was given. Behaviour from FAKE_CHILD (comma separated):
  exit_now     exits 3 at once, after a line on stdout
  ignore_term  ignores SIGTERM (the hub must SIGKILL it)
  unconfirmed  its verdict says the stop was not confirmed
  lease=<id>   tells every control client that <id> holds the lease
  hold=<path>  takes an exclusive flock on <path> and keeps it
  slow_listen  waits 30 s before it listens
"""

from __future__ import annotations

import asyncio
import fcntl
import json
import os
import signal
import sys

from websockets.asyncio.server import serve
from websockets.datastructures import Headers
from websockets.http11 import Response


def main() -> int:
    opts = [o for o in os.environ.get("FAKE_CHILD", "").split(",") if o]
    hub_args = os.environ.get("CONSOLE_HUB_ARGS", "").split()
    fd = int(hub_args[hub_args.index("--hub-fd") + 1]) if "--hub-fd" in hub_args else None
    port = int(os.environ["CONSOLE_HUB_PORT"])
    print(f"fake child up, args {hub_args}", flush=True)
    if "exit_now" in opts:
        print("refused: fake failure", flush=True)
        return 3
    held = None
    for o in opts:
        if o.startswith("hold="):
            held = open(o[5:], "w")  # noqa: SIM115 -- kept open for the lock
            fcntl.flock(held, fcntl.LOCK_EX)
    lease = next((o[6:] for o in opts if o.startswith("lease=")), None)
    stop = asyncio.Event()

    async def handler(ws):
        if lease is not None and ws.request.path.startswith("/api/v1/control"):
            await ws.send(json.dumps({"t": "state", "lease": {"holder": lease}}))
        async for m in ws:
            await ws.send(m)  # echo, text or binary

    def http(connection, request):
        if request.path == "/index.html":
            body = f"fake page {port}".encode()
            return Response(200, "OK", Headers([("Content-Type", "text/html"), ("Content-Length", str(len(body)))]),
                            body)
        if request.path == "/api/v1/control" and request.headers.get("Origin") not in (
                None, f"http://127.0.0.1:{port}"):
            return connection.respond(403, "origin not allowed\n")
        return None

    async def run():
        loop = asyncio.get_running_loop()
        if "ignore_term" in opts:
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
        else:
            loop.add_signal_handler(signal.SIGTERM, stop.set)
        if "slow_listen" in opts:
            await asyncio.sleep(30)
        async with serve(handler, "127.0.0.1", port, process_request=http):
            await stop.wait()
        if fd is not None:
            verdict = {"t": "hub_close", "mode": "fake", "stop": "unconfirmed" if "unconfirmed" in opts else "confirmed",
                       "reason": "fake_reason" if "unconfirmed" in opts else None}
            os.write(fd, (json.dumps(verdict) + "\n").encode())

    asyncio.run(run())
    return 0


if __name__ == "__main__":
    sys.exit(main())
